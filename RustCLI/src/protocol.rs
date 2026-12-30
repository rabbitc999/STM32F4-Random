//! STM32 硬件 RNG 的 HEX 帧协议编解码。
//!
//! 帧格式（与固件 Middleware/Command/cmd_user_hex.h 一致）如下。
//!   55 AA | cmd(1)=0x01 | func(1) | len(2,BE) | timestamp(8,BE) | payload | CRC32(4,BE) | FF FE
//! CRC32 覆盖 cmd 到 payload 末尾，多项式 0xEDB88320，初值 0xFFFFFFFF，末异或。
//!
//! 请求 payload: mode(1) count(1) [params...]
//! 回应 payload: seq(4,BE) mode(1) count(1) values(4*count,BE)
//! 浮点以 IEEE754 单精度位模式承载于 u32。

pub const CMD_RNG: u8 = 0x01;
pub const FUNC_REQUEST: u8 = 0x00;
pub const FUNC_ERROR: u8 = 0x01;
pub const FUNC_DATA: u8 = 0x02;

pub const HEADER: [u8; 2] = [0x55, 0xAA];
pub const FOOTER: [u8; 2] = [0xFF, 0xFE];
pub const MAX_PAYLOAD: usize = 4084;
pub const MAX_COUNT: u8 = 100;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Raw,
    UniformInt,
    UniformF32,
    Normal,
    Exponential,
    Bernoulli,
    Bytes,
    DmaStatus,
    Status,
}

impl Mode {
    /// 返回与固件一致的 1 字节模式码，供请求 payload 与应答校验使用。
    pub fn code(self) -> u8 {
        match self {
            Mode::Raw => 0x00,
            Mode::UniformInt => 0x01,
            Mode::UniformF32 => 0x02,
            Mode::Normal => 0x03,
            Mode::Exponential => 0x04,
            Mode::Bernoulli => 0x05,
            Mode::Bytes => 0x06,
            Mode::DmaStatus => 0x7E,
            Mode::Status => 0x7F,
        }
    }

    /// 把应答中的模式码还原为 Mode。
    /// 参数 `code` 为固件模式码，匹配 0x00..0x06、0x7E、0x7F 时返回 Some，未知码返回 None。
    pub fn from_code(code: u8) -> Option<Self> {
        match code {
            0x00 => Some(Mode::Raw),
            0x01 => Some(Mode::UniformInt),
            0x02 => Some(Mode::UniformF32),
            0x03 => Some(Mode::Normal),
            0x04 => Some(Mode::Exponential),
            0x05 => Some(Mode::Bernoulli),
            0x06 => Some(Mode::Bytes),
            0x7E => Some(Mode::DmaStatus),
            0x7F => Some(Mode::Status),
            _ => None,
        }
    }

    /// 返回用于命令行显示与 JSON 输出的规范模式名。
    pub fn name(self) -> &'static str {
        match self {
            Mode::Raw => "raw",
            Mode::UniformInt => "uniform_int",
            Mode::UniformF32 => "uniform_f32",
            Mode::Normal => "normal",
            Mode::Exponential => "exponential",
            Mode::Bernoulli => "bernoulli",
            Mode::Bytes => "bytes",
            Mode::DmaStatus => "dma_status",
            Mode::Status => "status",
        }
    }

    /// 解析命令行模式名，忽略大小写并把连字符转成下划线，同时接受简短别名。
    /// 参数 `s` 为用户输入的模式名，无法识别时返回 None。
    pub fn parse(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().replace('-', "_").as_str() {
            "raw" => Some(Mode::Raw),
            "uniform_int" | "uniformint" | "uint" => Some(Mode::UniformInt),
            "uniform_f32" | "uniformf32" | "uf32" => Some(Mode::UniformF32),
            "normal" | "gauss" => Some(Mode::Normal),
            "exponential" | "exp" => Some(Mode::Exponential),
            "bernoulli" | "bern" => Some(Mode::Bernoulli),
            "bytes" => Some(Mode::Bytes),
            "dma_status" | "dmastatus" | "dma" => Some(Mode::DmaStatus),
            "status" => Some(Mode::Status),
            _ => None,
        }
    }
}

/// 计算 CRC32 校验值。
/// 参数 `data` 为覆盖区间，按反射多项式 0xEDB88320、初值 0xFFFFFFFF 逐位计算并返回末异或结果。
/// 帧校验时传入 cmd 至 payload 末尾的字节段，与固件侧算法一致。
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xEDB8_8320 & 0u32.wrapping_sub(crc & 1));
        }
    }
    !crc
}

/// 构造完整的 HEX 请求帧，包含帧头、长度、时间戳、payload、CRC32 与帧尾。
/// 参数 `payload` 为模式与参数字节，为空时等价于 RAW + count=1（自动发现探测帧）；
/// `timestamp_ms` 以大端 8 字节写入并纳入 CRC32 覆盖区间。
/// 返回可直接写入串口的帧字节序列。
pub fn build_frame(payload: &[u8], timestamp_ms: u64) -> Vec<u8> {
    let length = payload.len() as u16;
    let mut frame = Vec::with_capacity(20 + payload.len());
    frame.extend_from_slice(&HEADER);
    frame.push(CMD_RNG);
    frame.push(FUNC_REQUEST);
    frame.extend_from_slice(&length.to_be_bytes());
    frame.extend_from_slice(&timestamp_ms.to_be_bytes());
    frame.extend_from_slice(payload);
    let crc = crc32(&frame[2..]);
    frame.extend_from_slice(&crc.to_be_bytes());
    frame.extend_from_slice(&FOOTER);
    frame
}

/// 从字节流中解出的单帧，字段对应 func、timestamp 与 payload。
#[derive(Debug, Clone)]
pub struct Frame {
    pub func: u8,
    pub timestamp_ms: u64,
    pub payload: Vec<u8>,
}

/// 字节流解析结果。NeedMore 表示帧尚未收齐，Frame 表示已消费一整帧并给出校验结果。
pub enum ParseOutcome {
    NeedMore,
    Frame(Result<Frame, String>),
}

/// 从字节流中取出一整帧；会丢弃帧头之前的噪声并在 CRC 错误后重新同步。
/// 参数 `stream` 为累积的串口接收缓冲，函数会消费已定位的帧字节（或帧头前的噪声）。
/// 收齐前返回 NeedMore；CRC32 或帧尾校验失败时返回 Frame(Err) 并消费该错误帧，
/// 下一次调用可从后续字节重新寻找 55 AA。
pub fn take_frame(stream: &mut Vec<u8>) -> ParseOutcome {
    loop {
        // 定位 55 AA
        let start = match stream.windows(2).position(|w| w == HEADER) {
            Some(pos) => pos,
            None => {
                if stream.len() > 1 {
                    stream.remove(0);
                }
                return ParseOutcome::NeedMore;
            }
        };
        if start > 0 {
            stream.drain(..start);
        }
        if stream.len() < 6 {
            return ParseOutcome::NeedMore;
        }

        let length = u16::from_be_bytes([stream[4], stream[5]]) as usize;
        // 噪声误凑出 55 AA 时长度字段可能超大，丢弃首字节继续搜索，避免缓冲无限等待
        if length > MAX_PAYLOAD {
            stream.remove(0);
            continue;
        }
        let total = 20 + length;
        if stream.len() < total {
            return ParseOutcome::NeedMore;
        }

        let frame: Vec<u8> = stream.drain(..total).collect();
        // CRC32 覆盖 cmd、func、长度、时间戳与 payload，不含帧头与帧尾
        let body = &frame[2..14 + length];
        let expected = crc32(body);
        let received = u32::from_be_bytes([
            frame[14 + length],
            frame[15 + length],
            frame[16 + length],
            frame[17 + length],
        ]);
        if expected != received {
            return ParseOutcome::Frame(Err(format!(
                "CRC 校验失败: 期望 0x{:08X}, 实际 0x{:08X}",
                expected, received
            )));
        }
        if frame[18 + length..20 + length] != FOOTER {
            return ParseOutcome::Frame(Err("帧尾不是 FF FE".into()));
        }

        let timestamp_ms = u64::from_be_bytes([
            frame[6], frame[7], frame[8], frame[9], frame[10], frame[11], frame[12], frame[13],
        ]);
        return ParseOutcome::Frame(Ok(Frame {
            func: frame[3],
            timestamp_ms,
            payload: body[12..].to_vec(),
        }));
    }
}

/// 解析后的随机数应答，values 为按大端还原的 u32 字，浮点模式以 IEEE754 位模式承载。
#[derive(Debug, Clone)]
pub struct RngResponse {
    pub seq: u32,
    pub mode: u8,
    pub count: u8,
    pub values: Vec<u32>,
}

/// 把数据帧解成 RngResponse。
/// 参数 `frame` 为已通过 CRC32 与帧尾校验的帧。
/// 成功时返回 seq、mode、count 与 count 个 u32 值；
/// func 为 FUNC_ERROR 时返回固件错误码，其他 func、payload 过短、未知模式或长度与 count 不符时返回 Err。
pub fn parse_rng_response(frame: &Frame) -> Result<RngResponse, String> {
    if frame.func == FUNC_ERROR {
        let code = frame.payload.first().copied().unwrap_or(0);
        return Err(format!("固件返回错误码 0x{:02X}", code));
    }
    if frame.func != FUNC_DATA {
        return Err(format!("非数据应答 func=0x{:02X}", frame.func));
    }
    if frame.payload.len() < 6 {
        return Err("应答 payload 长度不足".into());
    }

    let seq = u32::from_be_bytes([
        frame.payload[0],
        frame.payload[1],
        frame.payload[2],
        frame.payload[3],
    ]);
    let mode = frame.payload[4];
    if Mode::from_code(mode).is_none() {
        return Err(format!("应答中包含未知模式 0x{:02X}", mode));
    }
    let count = frame.payload[5];
    let expected_len = 6 + 4 * count as usize;
    if frame.payload.len() != expected_len {
        return Err(format!(
            "应答 payload 长度不符: 期望 {}, 实际 {}",
            expected_len,
            frame.payload.len()
        ));
    }

    let mut values = Vec::with_capacity(count as usize);
    for i in 0..count as usize {
        let off = 6 + 4 * i;
        values.push(u32::from_be_bytes([
            frame.payload[off],
            frame.payload[off + 1],
            frame.payload[off + 2],
            frame.payload[off + 3],
        ]));
    }

    Ok(RngResponse {
        seq,
        mode,
        count,
        values,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_matches_known_vector() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn frame_roundtrip_and_crc_error() {
        let mut stream = build_frame(&[0x00, 0x02], 0x0102_0304_0506_0708);
        stream.extend_from_slice(&build_frame(&[0x7F, 0x01], 0));
        let mut buf = stream;
        let first = match take_frame(&mut buf) {
            ParseOutcome::Frame(Ok(f)) => f,
            _ => panic!("first frame missing"),
        };
        assert_eq!(first.func, FUNC_REQUEST);
        assert_eq!(first.timestamp_ms, 0x0102_0304_0506_0708);
        assert_eq!(first.payload, vec![0x00, 0x02]);
        assert!(matches!(take_frame(&mut buf), ParseOutcome::Frame(Ok(_))));

        // 篡改 CRC 一字节，应报 CRC 错
        let mut bad = build_frame(&[0x00, 0x01], 7);
        let idx = bad.len() - 5;
        bad[idx] ^= 0x01;
        assert!(matches!(
            take_frame(&mut bad),
            ParseOutcome::Frame(Err(_))
        ));
    }
}
