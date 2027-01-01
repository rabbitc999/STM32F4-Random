//! 操作系统真随机熵源, Windows 使用 BCryptGenRandom, 其余平台使用 /dev/urandom。
//!
//! Unix 侧 /dev/urandom 即内核 getrandom 熵池的用户态接口, 与 Rust getrandom
//! crate 走同一路系统熵, 保持零外部依赖以支持离线构建。该熵源属于操作系统
//! CSPRNG, 不是确定性伪随机算法, 仅在未检测到 STM32 时回退使用, 并在输出中
//! 标明当前熵源。

use std::time::{SystemTime, UNIX_EPOCH};

use crate::protocol::{FUNC_DATA, Frame, Mode, MAX_COUNT};

#[cfg(windows)]
mod bcrypt {
    use std::ffi::c_void;

    const BCRYPT_USE_SYSTEM_PREFERRED_RNG: u32 = 0x0000_0002;

    #[link(name = "bcrypt")]
    extern "system" {
        fn BCryptGenRandom(
            h_algorithm: *mut c_void,
            pb_buffer: *mut u8,
            cb_buffer: u32,
            dw_flags: u32,
        ) -> i32;
    }

    /// 调用 BCryptGenRandom 填充缓冲, 返回 0 表示成功。
    pub fn fill(out: &mut [u8]) -> Result<(), String> {
        if out.is_empty() {
            return Ok(());
        }
        let status = unsafe {
            BCryptGenRandom(
                std::ptr::null_mut(),
                out.as_mut_ptr(),
                out.len() as u32,
                BCRYPT_USE_SYSTEM_PREFERRED_RNG,
            )
        };
        if status == 0 {
            Ok(())
        } else {
            Err(format!("BCryptGenRandom 失败, 状态码 0x{:08X}", status as u32))
        }
    }
}

#[cfg(not(windows))]
fn fill_urandom(out: &mut [u8]) -> Result<(), String> {
    use std::io::Read;
    let mut file = std::fs::File::open("/dev/urandom")
        .map_err(|e| format!("打开 /dev/urandom 失败: {}", e))?;
    file.read_exact(out)
        .map_err(|e| format!("读取 /dev/urandom 失败: {}", e))
}

/// 返回当前系统熵源的后端名, 用于命令行状态提示与排障。
pub fn backend_name() -> &'static str {
    if cfg!(windows) {
        "Windows BCryptGenRandom"
    } else {
        "getrandom (/dev/urandom)"
    }
}

/// 从操作系统熵源填充随机字节, Windows 走 BCryptGenRandom, 其余平台走 getrandom 熵池。
/// 参数 `out` 为目标缓冲, 零长度直接返回 Ok; 系统调用失败返回 Err。
pub fn system_bytes(out: &mut [u8]) -> Result<(), String> {
    if out.is_empty() {
        return Ok(());
    }
    #[cfg(windows)]
    {
        bcrypt::fill(out)
    }
    #[cfg(not(windows))]
    {
        fill_urandom(out)
    }
}

/// 当前 Unix 毫秒时间戳, 用于构造应答帧头, 早于纪元时返回 0。
fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

fn read_u32_be(payload: &[u8], offset: usize) -> Result<u32, String> {
    let bytes = payload
        .get(offset..offset + 4)
        .ok_or_else(|| "请求参数长度不足".to_string())?;
    Ok(u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
}

fn read_f32_be(payload: &[u8], offset: usize) -> Result<f32, String> {
    Ok(f32::from_bits(read_u32_be(payload, offset)?))
}

fn fill_words(out: &mut Vec<u32>, count: usize) -> Result<(), String> {
    let mut bytes = vec![0u8; count * 4];
    system_bytes(&mut bytes)?;
    for chunk in bytes.chunks_exact(4) {
        out.push(u32::from_be_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
    }
    Ok(())
}

/// 把系统熵按固件模式编码为应答帧, 供上层沿用同一套协议与派生算法。
///
/// 每帧按请求 payload 指定的 mode 与 count 生成 u32 值, seq 自增 count,
/// 使 EntropySource 的 CRC 与 seq 连续性校验在无板子时依然成立。
pub struct SystemEntropy {
    seq: u32,
}

impl SystemEntropy {
    /// 创建从 seq=0 开始的系统熵源。
    pub fn new() -> Self {
        Self { seq: 0 }
    }

    /// 处理一帧请求 payload, 返回与固件格式一致的数据应答帧。
    /// 参数 `payload` 为 mode(1) count(1) 加模式参数, 直接对接 Session::exchange。
    /// 模式或参数非法、系统熵读取失败时返回 Err。
    pub fn next_frame(&mut self, payload: &[u8]) -> Result<Frame, String> {
        if payload.len() < 2 {
            return Err("请求 payload 至少需要 mode 与 count 两个字节".into());
        }
        let mode = Mode::from_code(payload[0])
            .ok_or_else(|| format!("未知模式码 0x{:02X}", payload[0]))?;
        let count = payload[1] as usize;
        if count == 0 || count > MAX_COUNT as usize {
            return Err(format!("count 须在 1..{} 之间", MAX_COUNT));
        }
        if matches!(mode, Mode::Status | Mode::DmaStatus) {
            return Err("status 与 dma-status 需要 STM32 硬件设备, 当前使用系统熵源".into());
        }

        let mut values = Vec::with_capacity(count);
        match mode {
            Mode::Raw | Mode::Bytes => {
                fill_words(&mut values, count)?;
            }
            Mode::UniformInt => {
                let min = read_u32_be(payload, 2)?;
                let max = read_u32_be(payload, 6)?;
                if min > max {
                    return Err("min 不能大于 max".into());
                }
                let span = (max as u64) - (min as u64) + 1;
                let zone = (1u64 << 32) - ((1u64 << 32) % span);
                while values.len() < count {
                    let mut buf = [0u8; 4];
                    system_bytes(&mut buf)?;
                    let word = u32::from_be_bytes(buf);
                    if (word as u64) < zone {
                        values.push(min + (word as u64 % span) as u32);
                    }
                }
            }
            Mode::UniformF32 | Mode::Normal | Mode::Exponential | Mode::Bernoulli => {
                let mut params = vec![0u8; count * 4];
                system_bytes(&mut params)?;
                for chunk in params.chunks_exact(4) {
                    let word = u32::from_be_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
                    let unit = (word >> 8) as f32 / ((1u32 << 24) as f32);
                    let open = ((word >> 8) as f32 + 0.5) / ((1u32 << 24) as f32);
                    let value = match mode {
                        Mode::UniformF32 => {
                            let a = read_f32_be(payload, 2)?;
                            let b = read_f32_be(payload, 6)?;
                            a + (b - a) * unit
                        }
                        Mode::Normal => {
                            let mu = read_f32_be(payload, 2)?;
                            let sigma = read_f32_be(payload, 6)?;
                            mu + sigma * (-2.0 * open.ln()).sqrt()
                                * (2.0 * std::f32::consts::PI * unit).cos()
                        }
                        Mode::Exponential => {
                            let lambda = read_f32_be(payload, 2)?;
                            -open.ln() / lambda
                        }
                        Mode::Bernoulli => {
                            let p = read_f32_be(payload, 2)?;
                            if unit < p { 1.0 } else { 0.0 }
                        }
                        _ => unreachable!(),
                    };
                    values.push(value.to_bits());
                }
            }
            Mode::Status | Mode::DmaStatus => unreachable!(),
        }

        let seq = self.seq;
        self.seq = self.seq.wrapping_add(count as u32);
        let mut body = Vec::with_capacity(6 + 4 * count);
        body.extend_from_slice(&seq.to_be_bytes());
        body.push(mode.code());
        body.push(count as u8);
        for value in &values {
            body.extend_from_slice(&value.to_be_bytes());
        }
        Ok(Frame {
            func: FUNC_DATA,
            timestamp_ms: now_ms(),
            payload: body,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::{backend_name, system_bytes, SystemEntropy};
    use crate::protocol::{parse_rng_response, Mode, MAX_COUNT};

    #[test]
    fn system_bytes_returns_distinct_entropy() {
        let mut first = [0u8; 32];
        let mut second = [0u8; 32];
        system_bytes(&mut first).unwrap();
        system_bytes(&mut second).unwrap();
        assert!(first.iter().any(|&b| b != 0));
        assert_ne!(first, second);
        assert!(!backend_name().is_empty());
    }

    #[test]
    fn system_frame_matches_firmware_protocol_and_seq() {
        let mut source = SystemEntropy::new();
        let first = source
            .next_frame(&[Mode::Raw.code(), MAX_COUNT])
            .unwrap();
        let second = source
            .next_frame(&[Mode::Raw.code(), 10])
            .unwrap();
        let r1 = parse_rng_response(&first).unwrap();
        let r2 = parse_rng_response(&second).unwrap();
        assert_eq!(r1.mode, Mode::Raw.code());
        assert_eq!(r1.count, MAX_COUNT);
        assert_eq!(r2.seq, r1.seq.wrapping_add(r1.count as u32));
        assert_eq!(r2.count, 10);
        assert_eq!(r1.values.len(), MAX_COUNT as usize);
        assert!(source.next_frame(&[Mode::Status.code(), 1]).is_err());
    }
}
