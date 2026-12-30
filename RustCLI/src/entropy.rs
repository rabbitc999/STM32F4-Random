//! 基于固件硬件 RNG（RAW 模式）的真随机熵源。
//!
//! 所有派生分布只从此处取熵，不做任何伪随机回退；批量拉取 RAW 帧并校验 CRC32 与
//! seq 连续性，用完自动续拉。整数区间使用拒绝采样，避免取模偏置。

use crate::protocol::{parse_rng_response, Frame, Mode, MAX_COUNT};

/// 由固件 RAW 帧驱动的熵源。
/// 泛型 `F` 是向串口发送请求 payload 并返回已解帧 Frame 的闭包，
/// 所有派生分布都通过它取熵，缓冲耗尽时自动续拉。
pub struct EntropySource<F>
where
    F: FnMut(&[u8]) -> Result<Frame, String>,
{
    fetch: F,
    buffer: Vec<u32>,
    index: usize,
    seq: Option<(u32, u8)>,
}

impl<F> EntropySource<F>
where
    F: FnMut(&[u8]) -> Result<Frame, String>,
{
    /// 以给定的取帧闭包创建空缓冲熵源，首次取数时才会向固件请求。
    pub fn new(fetch: F) -> Self {
        Self {
            fetch,
            buffer: Vec::new(),
            index: 0,
            seq: None,
        }
    }

    /// 向固件请求一帧 RAW，校验模式、个数与 seq 连续性。
    /// 取帧、CRC32 解析、模式或个数不符、seq 跳变时返回 Err。
    fn refill(&mut self) -> Result<(), String> {
        // 每次按 MAX_COUNT 批量拉取 RAW，摊薄单帧开销；固件 seq 每帧递增 count，
        // 用 wrapping_add 比对上一帧期望值，可发现丢帧或重复帧
        let payload = [Mode::Raw.code(), MAX_COUNT];
        let frame = (self.fetch)(&payload)?;
        let response = parse_rng_response(&frame)?;
        if response.mode != Mode::Raw.code() || response.count != MAX_COUNT {
            return Err("熵源 refill 应答模式或个数不符".into());
        }
        if let Some((prev_seq, prev_count)) = self.seq {
            let expected = prev_seq.wrapping_add(prev_count as u32);
            if response.seq != expected {
                return Err(format!("熵源 seq 不连续: 期望 {}, 实际 {}", expected, response.seq));
            }
        }
        self.seq = Some((response.seq, MAX_COUNT));
        self.buffer = response.values;
        self.index = 0;
        Ok(())
    }

    /// 返回下一个 32 位硬件随机数，缓冲耗尽时先 refill。
    /// 续拉失败返回 Err。
    pub fn next_u32(&mut self) -> Result<u32, String> {
        if self.index >= self.buffer.len() {
            self.refill()?;
        }
        let value = self.buffer[self.index];
        self.index += 1;
        Ok(value)
    }

    /// 拼接两个 u32 生成 64 位随机数，先取的字放在高 32 位。
    /// 任一次取字失败返回 Err。
    pub fn next_u64(&mut self) -> Result<u64, String> {
        let hi = self.next_u32()? as u64;
        let lo = self.next_u32()? as u64;
        Ok((hi << 32) | lo)
    }

    /// [0, 1) 均匀分布，53 位精度（来自 u64 高 53 位）。
    /// 取熵失败时返回 Err。
    pub fn uniform_unit(&mut self) -> Result<f64, String> {
        Ok((self.next_u64()? >> 11) as f64 / ((1u64 << 53) as f64))
    }

    /// (0, 1) 开区间均匀分布，供 log 变换避免取到 0。
    /// 在 53 位整数上补 0.5 使结果严格落在开区间内；取熵失败返回 Err。
    pub fn uniform_unit_open(&mut self) -> Result<f64, String> {
        Ok(((self.next_u64()? >> 11) as f64 + 0.5) / ((1u64 << 53) as f64))
    }

    /// [0, n) 无偏置均匀整数（拒绝采样；n == 0 返回错误）。
    /// 参数 `n` 为上界，n == 1 直接返回 0；取熵失败返回 Err。
    pub fn uniform_below(&mut self, n: u64) -> Result<u64, String> {
        if n == 0 {
            return Err("uniform_below 的上界不能为 0".into());
        }
        if n == 1 {
            return Ok(0);
        }
        // 截去 u64 全域不能整除 n 的尾部余数区间，拒绝落入尾部的样本以消除取模偏置
        let limit = u64::MAX - (u64::MAX % n);
        loop {
            let value = self.next_u64()?;
            if value < limit {
                return Ok(value % n);
            }
        }
    }

    /// 按大端字节序填充任意长度的随机字节缓冲。
    /// 参数 `out` 为输出切片，每 4 字节取一个 u32，末段不足 4 字节时取大端序的前几个字节；
    /// 取熵失败返回 Err。
    pub fn fill_bytes(&mut self, out: &mut [u8]) -> Result<(), String> {
        let mut chunks = out.chunks_mut(4);
        for chunk in chunks.by_ref() {
            let word = self.next_u32()?;
            let bytes = word.to_be_bytes();
            chunk.copy_from_slice(&bytes[..chunk.len()]);
        }
        Ok(())
    }

    /// 标准正态 N(0,1)，Box–Muller 变换。
    /// 使用开区间均匀量保证 ln 参数大于 0；取熵失败返回 Err。
    pub fn standard_normal(&mut self) -> Result<f64, String> {
        let u1 = self.uniform_unit_open()?;
        let u2 = self.uniform_unit()?;
        Ok((-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos())
    }

    /// 标准指数分布 Exp(1)，由 -ln(U) 逆变换得到，U 取自开区间。
    /// 取熵失败返回 Err。
    pub fn standard_exponential(&mut self) -> Result<f64, String> {
        Ok(-self.uniform_unit_open()?.ln())
    }
}
