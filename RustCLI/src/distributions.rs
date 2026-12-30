//! 基于硬件 RNG 熵源的派生分布与抽样算法。
//! 全部为确定性变换 + 拒绝采样，熵源耗尽时自动从固件拉取新的 RAW 帧。

use crate::entropy::EntropySource;

const LANCZOS_G: f64 = 7.0;
const LANCZOS_COEFF: [f64; 9] = [
    0.99999999999980993,
    676.5203681218851,
    -1259.1392167224028,
    771.32342877765313,
    -176.61502916214059,
    12.507343278686905,
    -0.13857109526572012,
    9.9843695780195716e-6,
    1.5056327351493116e-7,
];

/// Lanczos 近似的 ln(Gamma(z))，供泊松 PTRS 算法使用。
/// 参数 `z` 为正实数，z < 0.5 时用反射公式递归到足够大的区间，
/// 其余走 g=7 的 9 项 Lanczos 展开；返回自然对数结果。
fn ln_gamma(z: f64) -> f64 {
    if z < 0.5 {
        return std::f64::consts::PI.ln()
            - (std::f64::consts::PI * z).sin().ln()
            - ln_gamma(1.0 - z);
    }
    let x = z - 1.0;
    let mut sum = LANCZOS_COEFF[0];
    for (i, &coeff) in LANCZOS_COEFF.iter().enumerate().skip(1) {
        sum += coeff / (x + i as f64);
    }
    let t = x + LANCZOS_G + 0.5;
    0.5 * (2.0 * std::f64::consts::PI).ln() + (x + 0.5) * t.ln() - t + sum.ln()
}

/// 泊松分布 Poisson(lambda)，lambda < 30 用 Knuth，>= 30 用 PTRS（Hörmann）。
/// 参数 `source` 提供硬件熵，`lambda` 为 (0, 1e9] 内的有限均值。
/// 返回一次非负整数采样；lambda 非法或熵源取数失败返回 Err。
pub fn poisson<F>(source: &mut EntropySource<F>, lambda: f64) -> Result<u64, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if !lambda.is_finite() || lambda <= 0.0 || lambda > 1.0e9 {
        return Err("poisson 的 lambda 须为 (0, 1e9] 内的有限值".into());
    }

    // 小均值用连续均匀量乘积与 exp(-lambda) 比较的 Knuth 算法，避免三角函数开销
    if lambda < 30.0 {
        let limit = (-lambda).exp();
        loop {
            let mut k: u64 = 0;
            let mut product = 1.0f64;
            loop {
                k += 1;
                product *= source.uniform_unit()?;
                if product <= limit {
                    return Ok(k - 1);
                }
            }
        }
    }

    // 大均值走 PTRS，先用快速挤压判据接受多数候选，余下用 ln_gamma 做精确对数似然比较
    let b = 0.931 + 2.53 * lambda.sqrt();
    let a = -0.059 + 0.02483 * b;
    let inv_alpha = 1.1239 + 1.1328 / (b - 3.4);
    let vr = 0.9277 - 3.6224 / (b - 2.0);

    loop {
        let u = source.uniform_unit()? - 0.5;
        let v = source.uniform_unit()?;
        let us = 0.5 - u.abs();
        let k = ((2.0 * a / us + b) * u + lambda + 0.43).floor() as i64;
        if us >= 0.07 && v <= vr {
            // 挤压接受前先排掉负候选，防止作为 u64 返回时发生回绕
            if k >= 0 {
                return Ok(k as u64);
            }
            continue;
        }
        if k < 0 || (us < 0.013 && v > us) {
            continue;
        }
        let k = k as u64;
        let lhs = (v * inv_alpha / (a / (us * us) + b)).ln();
        let rhs = -lambda + k as f64 * lambda.ln() - ln_gamma(k as f64 + 1.0);
        if lhs <= rhs {
            return Ok(k);
        }
    }
}

/// 二项分布 Binomial(n, p)，逐次伯努利求和。
/// 参数 `source` 提供硬件熵，`n` 不超过 1000000，`p` 在 [0, 1] 内。
/// 返回 [0, n] 内的成功次数；参数越界或取熵失败返回 Err。
pub fn binomial<F>(source: &mut EntropySource<F>, n: u64, p: f64) -> Result<u64, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if !p.is_finite() || p < 0.0 || p > 1.0 {
        return Err("binomial 的 p 须在 [0, 1] 内".into());
    }
    if n > 1_000_000 {
        return Err("binomial 的 n 不能超过 1000000".into());
    }
    let mut successes = 0u64;
    for _ in 0..n {
        if source.uniform_unit()? < p {
            successes += 1;
        }
    }
    Ok(successes)
}

/// 几何分布，首次成功所需的试验次数，取值 1, 2, ...。
/// 参数 `source` 提供硬件熵，`p` 为 (0, 1] 内的成功概率。
/// 返回至少为 1 的试验次数；p 越界或取熵失败返回 Err。
pub fn geometric<F>(source: &mut EntropySource<F>, p: f64) -> Result<u64, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if !p.is_finite() || p <= 0.0 || p > 1.0 {
        return Err("geometric 的 p 须在 (0, 1] 内".into());
    }
    // 开区间 U 保证 ln(U) 有限，p=1 时 ln(1-p) 为负无穷，向下取整得到 0 次失败
    let trials = (source.uniform_unit_open()?.ln() / (1.0 - p).ln()).floor() as u64;
    Ok(trials + 1)
}

/// Gamma 分布 Gamma(shape, scale)，Marsaglia–Tsang 拒绝采样。
/// 参数 `source` 提供硬件熵，`shape` 与 `scale` 须为正有限数。
/// 返回正值样本；参数非法或取熵失败返回 Err。
pub fn gamma<F>(source: &mut EntropySource<F>, shape: f64, scale: f64) -> Result<f64, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if !shape.is_finite() || shape <= 0.0 || !scale.is_finite() || scale <= 0.0 {
        return Err("gamma 的 shape 与 scale 须为正有限数".into());
    }
    // shape < 1 时先抬到 shape + 1 采样，再乘 U^(1/shape) 缩回目标分布
    if shape < 1.0 {
        let boosted = gamma(source, shape + 1.0, 1.0)?;
        return Ok(boosted * source.uniform_unit_open()?.powf(1.0 / shape) * scale);
    }

    let d = shape - 1.0 / 3.0;
    let c = 1.0 / (9.0 * d).sqrt();
    loop {
        let x = source.standard_normal()?;
        // v_base 必须为正，否则三次方会翻转符号并产生负值样本
        let v_base = 1.0 + c * x;
        if v_base <= 0.0 {
            continue;
        }
        let v = v_base * v_base * v_base;
        let u = source.uniform_unit()?;
        let x2 = x * x;
        if u < 1.0 - 0.0331 * x2 * x2 {
            return Ok(d * v * scale);
        }
        if u.ln() < 0.5 * x2 + d * (1.0 - v + v.ln()) {
            return Ok(d * v * scale);
        }
    }
}

/// Beta 分布 Beta(alpha, beta)，两个 Gamma(·, 1) 之比。
/// 参数 `source` 提供硬件熵，`alpha` 与 `beta` 须为正有限数。
/// 返回 (0, 1) 内样本；参数非法或取熵失败返回 Err。
pub fn beta<F>(source: &mut EntropySource<F>, alpha: f64, beta: f64) -> Result<f64, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if !alpha.is_finite() || alpha <= 0.0 || !beta.is_finite() || beta <= 0.0 {
        return Err("beta 的 alpha 与 beta 须为正有限数".into());
    }
    let x = gamma(source, alpha, 1.0)?;
    let y = gamma(source, beta, 1.0)?;
    Ok(x / (x + y))
}

/// 卡方分布 Chi-squared(k)，等价于 Gamma(k/2, 2)。
/// 参数 `source` 提供硬件熵，`k` 为正有限自由度。
/// 返回正样本；k 非法或取熵失败返回 Err。
pub fn chi_squared<F>(source: &mut EntropySource<F>, k: f64) -> Result<f64, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if !k.is_finite() || k <= 0.0 {
        return Err("chi-squared 的自由度 k 须为正有限数".into());
    }
    gamma(source, k / 2.0, 2.0)
}

/// 对数正态分布 Lognormal(mu, sigma^2)，先取标准正态再指数变换。
/// 参数 `source` 提供硬件熵，`mu` 须有限，`sigma` 须为正有限数。
/// 返回正值样本，指数溢出时可能为 inf；参数非法或取熵失败返回 Err。
pub fn lognormal<F>(source: &mut EntropySource<F>, mu: f64, sigma: f64) -> Result<f64, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if !mu.is_finite() || !sigma.is_finite() || sigma <= 0.0 {
        return Err("lognormal 的 mu 须有限，sigma 须为正有限数".into());
    }
    Ok((mu + sigma * source.standard_normal()?).exp())
}

/// Weibull 分布 Weibull(shape, scale)，由标准指数样本做逆变换。
/// 参数 `source` 提供硬件熵，`shape` 与 `scale` 须为正有限数。
/// 返回非负样本；参数非法或取熵失败返回 Err。
pub fn weibull<F>(source: &mut EntropySource<F>, shape: f64, scale: f64) -> Result<f64, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if !shape.is_finite() || shape <= 0.0 || !scale.is_finite() || scale <= 0.0 {
        return Err("weibull 的 shape 与 scale 须为正有限数".into());
    }
    Ok(scale * source.standard_exponential()?.powf(1.0 / shape))
}

/// 柯西分布 Cauchy(x0, gamma)，逆变换法。
/// 参数 `source` 提供硬件熵，`x0` 须有限，`gamma` 须为正有限数。
/// 返回任意实数样本；参数非法或取熵失败返回 Err。
pub fn cauchy<F>(source: &mut EntropySource<F>, x0: f64, gamma: f64) -> Result<f64, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if !x0.is_finite() || !gamma.is_finite() || gamma <= 0.0 {
        return Err("cauchy 的 x0 须有限，gamma 须为正有限数".into());
    }
    // 开区间把 pi*(u-0.5) 限制在 (-pi/2, pi/2)，避免 tan 在端点发散
    let u = source.uniform_unit_open()?;
    Ok(x0 + gamma * (std::f64::consts::PI * (u - 0.5)).tan())
}

/// Pareto 分布 Pareto(xm, alpha)，逆变换法。
/// 参数 `source` 提供硬件熵，`xm` 与 `alpha` 须为正有限数。
/// 返回不小于 xm 的样本；参数非法或取熵失败返回 Err。
pub fn pareto<F>(source: &mut EntropySource<F>, xm: f64, alpha: f64) -> Result<f64, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if !xm.is_finite() || xm <= 0.0 || !alpha.is_finite() || alpha <= 0.0 {
        return Err("pareto 的 xm 与 alpha 须为正有限数".into());
    }
    // uniform_unit 小于 1，1-U 恒为正，负幂指数不会触发除零
    Ok(xm * (1.0 - source.uniform_unit()?).powf(-1.0 / alpha))
}

/// 按非负权重进行离散采样，返回 0 基索引；权重至少有一个正数。
/// 参数 `source` 提供硬件熵，`weights` 为各桶非负有限权重。
/// 返回落在 [0, weights.len()) 内的索引；权重非法、总和溢出或取熵失败返回 Err。
pub fn discrete<F>(source: &mut EntropySource<F>, weights: &[f64]) -> Result<usize, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    let total: f64 = weights.iter().sum();
    if !total.is_finite() || total <= 0.0 || weights.iter().any(|w| !w.is_finite() || *w < 0.0) {
        return Err("discrete 需要非负有限权重且总和大于 0".into());
    }
    let mut target = source.uniform_unit()? * total;
    for (index, &weight) in weights.iter().enumerate() {
        if target < weight {
            return Ok(index);
        }
        target -= weight;
    }
    // 浮点累减可能因舍入使 target 未归零，兜底返回末尾的非负权重桶
    Ok(weights.len() - 1)
}

/// Fisher–Yates 洗牌，返回 0..n 的一个随机排列。
/// 参数 `source` 提供硬件熵，`n` 不超过 100000。
/// 返回长度 n 的排列；n 超限或取熵失败返回 Err。
pub fn shuffle<F>(source: &mut EntropySource<F>, n: usize) -> Result<Vec<u32>, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if n > 100_000 {
        return Err("shuffle 的 n 不能超过 100000".into());
    }
    let mut items: Vec<u32> = (0..n as u32).collect();
    // 从后往前在 [0, i] 内选交换位置，保证每个排列等概率
    for i in (1..n).rev() {
        let j = source.uniform_below(i as u64 + 1)? as usize;
        items.swap(i, j);
    }
    Ok(items)
}

/// 无放回抽样，从 0..n 中均匀抽取 k 个不重复元素。
/// 参数 `source` 提供硬件熵，须满足 0 <= k <= n <= 100000。
/// 返回长度 k 的结果向量；k 或 n 越界、取熵失败返回 Err。
pub fn sample<F>(source: &mut EntropySource<F>, n: usize, k: usize) -> Result<Vec<u32>, String>
where
    F: FnMut(&[u8]) -> Result<crate::protocol::Frame, String>,
{
    if k > n || n > 100_000 {
        return Err("sample 需要 0 <= k <= n <= 100000".into());
    }
    let mut items: Vec<u32> = (0..n as u32).collect();
    let mut chosen = Vec::with_capacity(k);
    // 只做前 k 轮部分 Fisher–Yates，每轮在剩余区间 [i, n) 取一个位置
    for i in 0..k {
        let j = i + source.uniform_below((n - i) as u64)? as usize;
        items.swap(i, j);
        chosen.push(items[i]);
    }
    Ok(chosen)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::{build_frame, Frame, Mode, FUNC_DATA};

    fn next_mock(state: &mut u64) -> u32 {
        // xorshift64* 仅用于单元测试算法边界，生产路径全部来自硬件 RAW
        let mut x = *state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        *state = x;
        (x.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 32) as u32
    }

    fn mock_source() -> EntropySource<impl FnMut(&[u8]) -> Result<Frame, String>> {
        let mut state = 0x1234_5678_9ABC_DEF0u64;
        let mut seq = 0u32;
        EntropySource::new(move |payload: &[u8]| {
            let count = payload[1] as usize;
            let mut values = Vec::with_capacity(count);
            for _ in 0..count {
                values.push(next_mock(&mut state));
            }
            let current_seq = seq;
            seq = seq.wrapping_add(count as u32);
            let mut body = Vec::new();
            body.extend_from_slice(&current_seq.to_be_bytes());
            body.push(Mode::Raw.code());
            body.push(count as u8);
            for v in values {
                body.extend_from_slice(&v.to_be_bytes());
            }
            Ok(Frame {
                func: FUNC_DATA,
                timestamp_ms: 0,
                payload: body,
            })
        })
    }

    #[test]
    fn distributions_produce_finite_values() {
        let _ = build_frame(&[], 0);
        let mut src = mock_source();
        assert!(poisson(&mut src, 5.0).unwrap() < 100);
        assert!(poisson(&mut src, 45.0).unwrap() > 10);
        assert!(binomial(&mut src, 20, 0.5).unwrap() <= 20);
        assert!(geometric(&mut src, 0.5).unwrap() >= 1);
        assert!(gamma(&mut src, 2.0, 1.0).unwrap() > 0.0);
        assert!(gamma(&mut src, 0.5, 1.0).unwrap() > 0.0);
        let b = beta(&mut src, 2.0, 3.0).unwrap();
        assert!((0.0..=1.0).contains(&b));
        assert!(chi_squared(&mut src, 4.0).unwrap() > 0.0);
        assert!(lognormal(&mut src, 0.0, 1.0).unwrap() > 0.0);
        assert!(weibull(&mut src, 2.0, 1.0).unwrap() > 0.0);
        assert!(cauchy(&mut src, 0.0, 1.0).unwrap().is_finite());
        assert!(pareto(&mut src, 1.0, 2.0).unwrap() >= 1.0);
        assert!(discrete(&mut src, &[1.0, 2.0, 3.0]).unwrap() < 3);
    }

    #[test]
    fn shuffle_and_sample_are_unique() {
        let mut src = mock_source();
        let perm = shuffle(&mut src, 50).unwrap();
        assert_eq!(perm.len(), 50);
        let mut sorted = perm.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, (0..50).collect::<Vec<u32>>());

        let picked = sample(&mut src, 100, 10).unwrap();
        let mut sorted = picked.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), 10);
        assert!(sorted.iter().all(|&v| v < 100));
    }

    #[test]
    fn invalid_parameters_are_rejected() {
        let mut src = mock_source();
        assert!(poisson(&mut src, 0.0).is_err());
        assert!(binomial(&mut src, 10, 1.5).is_err());
        assert!(gamma(&mut src, -1.0, 1.0).is_err());
        assert!(discrete(&mut src, &[0.0, 0.0]).is_err());
        assert!(sample(&mut src, 5, 6).is_err());
    }
}
