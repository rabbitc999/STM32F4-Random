"""基于硬件 RNG 熵源的派生分布与抽样算法。

与 Rust CLI 的 distributions.rs 保持算法一致，全部为确定性变换 + 拒绝采样，
熵源耗尽时自动从固件拉取新的 RAW 帧；生产路径不做任何伪随机回退。

各采样函数先检查参数边界，再按分布选取算法，例如泊松在低 lambda 下用
Knuth 乘积、高 lambda 下用 PTRS，Gamma 在 shape < 1 时先提升形状再回代；
所有均匀随机值都经 HardwareEntropySource 获取，拒绝采样只丢弃不合格候选值。
"""

from __future__ import annotations

import math
import uuid
from typing import Callable, Sequence, TypeVar

from .client import Stm32RngClient
from .entropy import HardwareEntropySource, _EntropyCore
from .system_client import SystemRngClient

T = TypeVar("T")

LANCZOS_G = 7.0
LANCZOS_COEFF = (
    0.99999999999980993,
    676.5203681218851,
    -1259.1392167224028,
    771.32342877765313,
    -176.61502916214059,
    12.507343278686905,
    -0.13857109526572012,
    9.9843695780195716e-6,
    1.5056327351493116e-7,
)


def ln_gamma(z: float) -> float:
    """Lanczos 近似的 ln(Gamma(z))，供泊松 PTRS 算法使用。

    z < 0.5 时先用反射公式转到 z >= 0.5 区间，保证 Lanczos 多项式收敛。

    :param z: 正实数
    :return: ln(Gamma(z)) 的近似值
    """
    if z < 0.5:
        return (
            math.log(math.pi)
            - math.log(math.sin(math.pi * z))
            - ln_gamma(1.0 - z)
        )
    x = z - 1.0
    total = LANCZOS_COEFF[0]
    for i, coeff in enumerate(LANCZOS_COEFF[1:], start=1):
        total += coeff / (x + i)
    t = x + LANCZOS_G + 0.5
    return (
        0.5 * math.log(2.0 * math.pi)
        + (x + 0.5) * math.log(t)
        - t
        + math.log(total)
    )


def poisson(source: HardwareEntropySource, lam: float) -> int:
    """泊松分布 Poisson(lambda)，lambda < 30 用 Knuth，>= 30 用 PTRS（Hörmann）。

    Knuth 通过连乘均匀值直到低于 exp(-lambda) 得到样本；高 lambda 下连乘次数
    过多，改用 PTRS 拒绝采样，并用 ln_gamma 计算候选值的对数概率。

    :param source: 真随机熵源
    :param lam: 泊松均值，须为 (0, 1e9] 内的有限值
    :return: 非负整数样本
    :raises ValueError: lam 非有限、不大于 0 或大于 1e9
    """
    if not math.isfinite(lam) or lam <= 0.0 or lam > 1.0e9:
        raise ValueError("poisson 的 lambda 须为 (0, 1e9] 内的有限值")

    if lam < 30.0:
        limit = math.exp(-lam)
        while True:
            k = 0
            product = 1.0
            while True:
                k += 1
                product *= source.uniform_unit()
                if product <= limit:
                    return k - 1

    b = 0.931 + 2.53 * math.sqrt(lam)
    a = -0.059 + 0.02483 * b
    inv_alpha = 1.1239 + 1.1328 / (b - 3.4)
    vr = 0.9277 - 3.6224 / (b - 2.0)

    while True:
        u = source.uniform_unit() - 0.5
        v = source.uniform_unit()
        us = 0.5 - abs(u)
        k = int(math.floor((2.0 * a / us + b) * u + lam + 0.43))
        if us >= 0.07 and v <= vr:
            if k >= 0:
                return k
            continue
        if k < 0 or (us < 0.013 and v > us):
            continue
        lhs = math.log(v * inv_alpha / (a / (us * us) + b))
        rhs = -lam + k * math.log(lam) - ln_gamma(k + 1.0)
        if lhs <= rhs:
            return k


def binomial(source: HardwareEntropySource, n: int, p: float) -> int:
    """二项分布 Binomial(n, p)，逐次伯努利求和。

    :param source: 真随机熵源
    :param n: 试验次数，0..1000000
    :param p: 单次成功概率，[0, 1]
    :return: 成功次数，范围 0..n
    :raises ValueError: n 或 p 越界
    """
    if not math.isfinite(p) or p < 0.0 or p > 1.0:
        raise ValueError("binomial 的 p 须在 [0, 1] 内")
    if n < 0 or n > 1_000_000:
        raise ValueError("binomial 的 n 须在 0..1000000 内")
    return sum(1 for _ in range(n) if source.uniform_unit() < p)


def geometric(source: HardwareEntropySource, p: float) -> int:
    """几何分布，首次成功所需的试验次数，取值 1, 2, ...。

    使用开区间均匀值做逆变换，p == 1 时 log(1 - p) 为负无穷，结果恒为 1。

    :param source: 真随机熵源
    :param p: 单次成功概率，(0, 1]
    :return: 首次成功所需的试验次数（正整数）
    :raises ValueError: p 非有限或不在 (0, 1] 内
    """
    if not math.isfinite(p) or p <= 0.0 or p > 1.0:
        raise ValueError("geometric 的 p 须在 (0, 1] 内")
    return int(math.floor(math.log(source.uniform_unit_open()) / math.log(1.0 - p))) + 1


def gamma(source: HardwareEntropySource, shape: float, scale: float) -> float:
    """Gamma 分布 Gamma(shape, scale)，Marsaglia–Tsang 拒绝采样。

    shape < 1 时先抽取 Gamma(shape + 1, 1) 再乘 U^(1/shape) 降回原形状，
    避免直接采样小形状参数时的数值问题。

    :param source: 真随机熵源
    :param shape: 形状参数，正有限数
    :param scale: 尺度参数，正有限数
    :return: 非负浮点样本
    :raises ValueError: shape 或 scale 非正或非有限
    """
    if (
        not math.isfinite(shape)
        or shape <= 0.0
        or not math.isfinite(scale)
        or scale <= 0.0
    ):
        raise ValueError("gamma 的 shape 与 scale 须为正有限数")
    if shape < 1.0:
        boosted = gamma(source, shape + 1.0, 1.0)
        return boosted * source.uniform_unit_open() ** (1.0 / shape) * scale

    d = shape - 1.0 / 3.0
    c = 1.0 / math.sqrt(9.0 * d)
    while True:
        x = source.standard_normal()
        v_base = 1.0 + c * x
        if v_base <= 0.0:
            continue
        v = v_base * v_base * v_base
        u = source.uniform_unit()
        x2 = x * x
        if u < 1.0 - 0.0331 * x2 * x2:
            return d * v * scale
        if math.log(u) < 0.5 * x2 + d * (1.0 - v + math.log(v)):
            return d * v * scale


def beta(source: HardwareEntropySource, alpha: float, beta_param: float) -> float:
    """Beta 分布 Beta(alpha, beta)，两个 Gamma(·, 1) 之比。

    :param source: 真随机熵源
    :param alpha: 第一形状参数，正有限数
    :param beta_param: 第二形状参数，正有限数
    :return: 范围 (0, 1) 的浮点样本
    :raises ValueError: alpha 或 beta_param 非正或非有限
    """
    if (
        not math.isfinite(alpha)
        or alpha <= 0.0
        or not math.isfinite(beta_param)
        or beta_param <= 0.0
    ):
        raise ValueError("beta 的 alpha 与 beta 须为正有限数")
    x = gamma(source, alpha, 1.0)
    y = gamma(source, beta_param, 1.0)
    return x / (x + y)


def chi_squared(source: HardwareEntropySource, k: float) -> float:
    """卡方分布 Chi-squared(k)，Gamma(k/2, 2)。

    :param source: 真随机熵源
    :param k: 自由度，正有限数
    :return: 非负浮点样本
    :raises ValueError: k 非正或非有限
    """
    if not math.isfinite(k) or k <= 0.0:
        raise ValueError("chi-squared 的自由度 k 须为正有限数")
    return gamma(source, k / 2.0, 2.0)


def lognormal(source: HardwareEntropySource, mu: float, sigma: float) -> float:
    """对数正态分布 Lognormal(mu, sigma^2)。

    :param source: 真随机熵源
    :param mu: 对数尺度均值，须有限
    :param sigma: 对数尺度标准差，须为正有限数
    :return: 正浮点样本
    :raises ValueError: mu 或 sigma 非法
    """
    if not math.isfinite(mu) or not math.isfinite(sigma) or sigma <= 0.0:
        raise ValueError("lognormal 的 mu 须有限，sigma 须为正有限数")
    return math.exp(mu + sigma * source.standard_normal())


def weibull(source: HardwareEntropySource, shape: float, scale: float) -> float:
    """Weibull 分布 Weibull(shape, scale)，逆变换法。

    :param source: 真随机熵源
    :param shape: 形状参数，正有限数
    :param scale: 尺度参数，正有限数
    :return: 非负浮点样本
    :raises ValueError: shape 或 scale 非正或非有限
    """
    if (
        not math.isfinite(shape)
        or shape <= 0.0
        or not math.isfinite(scale)
        or scale <= 0.0
    ):
        raise ValueError("weibull 的 shape 与 scale 须为正有限数")
    return scale * source.standard_exponential() ** (1.0 / shape)


def cauchy(source: HardwareEntropySource, x0: float, gamma_param: float) -> float:
    """柯西分布 Cauchy(x0, gamma)，逆变换法。

    :param source: 真随机熵源
    :param x0: 位置参数，须有限
    :param gamma_param: 尺度参数，须为正有限数
    :return: 浮点样本
    :raises ValueError: x0 或 gamma_param 非法
    """
    if not math.isfinite(x0) or not math.isfinite(gamma_param) or gamma_param <= 0.0:
        raise ValueError("cauchy 的 x0 须有限，gamma 须为正有限数")
    return x0 + gamma_param * math.tan(math.pi * (source.uniform_unit_open() - 0.5))


def pareto(source: HardwareEntropySource, xm: float, alpha: float) -> float:
    """Pareto 分布 Pareto(xm, alpha)，逆变换法。

    :param source: 真随机熵源
    :param xm: 最小值参数，正有限数
    :param alpha: 形状参数，正有限数
    :return: 不小于 xm 的浮点样本
    :raises ValueError: xm 或 alpha 非正或非有限
    """
    if not math.isfinite(xm) or xm <= 0.0 or not math.isfinite(alpha) or alpha <= 0.0:
        raise ValueError("pareto 的 xm 与 alpha 须为正有限数")
    return xm * (1.0 - source.uniform_unit()) ** (-1.0 / alpha)


def discrete(source: HardwareEntropySource, weights: Sequence[float]) -> int:
    """按非负权重离散采样，返回 0 基索引；权重至少有一个正数。

    用均匀值乘以权重总和后逐项扣减，落在哪个权重的累计区间就返回其下标。

    :param source: 真随机熵源
    :param weights: 非负有限权重序列
    :return: 0..len(weights)-1 范围内的索引
    :raises ValueError: 权重含负数或非有限值，或总和不大于 0
    """
    total = sum(weights)
    if (
        not math.isfinite(total)
        or total <= 0.0
        or any((not math.isfinite(w)) or w < 0.0 for w in weights)
    ):
        raise ValueError("discrete 需要非负有限权重且总和大于 0")
    target = source.uniform_unit() * total
    for index, weight in enumerate(weights):
        if target < weight:
            return index
        target -= weight
    return len(weights) - 1


def shuffle(source: HardwareEntropySource, n: int) -> list[int]:
    """Fisher–Yates 洗牌，返回 0..n-1 的一个随机排列。

    每步用 uniform_below 抽取无偏置下标，避免对 2^64 直接取模带来的偏差。

    :param source: 真随机熵源
    :param n: 元素个数，0..100000
    :return: 长度为 n 的整数排列
    :raises ValueError: n 越界
    """
    if n < 0 or n > 100_000:
        raise ValueError("shuffle 的 n 须在 0..100000 内")
    items = list(range(n))
    for i in range(n - 1, 0, -1):
        j = source.uniform_below(i + 1)
        items[i], items[j] = items[j], items[i]
    return items


def sample(source: HardwareEntropySource, n: int, k: int) -> list[int]:
    """无放回抽样，从 0..n-1 中均匀抽取 k 个不重复元素。

    只执行前 k 步部分 Fisher–Yates 交换，抽取下标同样经 uniform_below
    拒绝采样获得。

    :param source: 真随机熵源
    :param n: 总体大小，须不超过 100000
    :param k: 抽样个数，须满足 0 <= k <= n
    :return: 长度为 k 的不重复整数列表
    :raises ValueError: n 或 k 越界
    """
    if k < 0 or k > n or n > 100_000:
        raise ValueError("sample 需要 0 <= k <= n <= 100000")
    items = list(range(n))
    chosen: list[int] = []
    for i in range(k):
        j = i + source.uniform_below(n - i)
        items[i], items[j] = items[j], items[i]
        chosen.append(items[i])
    return chosen


def uuid4(source: HardwareEntropySource) -> str:
    """基于 128 位真随机熵生成 UUID v4。

    :param source: 真随机熵源
    :return: 标准 UUID 字符串，版本位由 uuid.UUID 设置为 4
    """
    return str(uuid.UUID(bytes=source.fill_bytes(16), version=4))


def token(source: HardwareEntropySource, n_bytes: int) -> str:
    """生成指定字节数的随机十六进制 token。

    :param source: 真随机熵源
    :param n_bytes: 随机字节数，1..4096
    :return: 长度为 2 * n_bytes 的小写十六进制字符串
    :raises ValueError: n_bytes 越界
    """
    if not 1 <= n_bytes <= 4096:
        raise ValueError("token 的字节数须在 1..4096 内")
    return source.fill_bytes(n_bytes).hex()


class DerivedRng:
    """面向对象的高层封装，绑定客户端或熵源，按 size 批量生成派生分布样本。

    所有方法共享同一个真随机熵源实例，板子路径缓冲区耗尽时自动拉取 RAW 帧，
    系统路径从 BCryptGenRandom 或 os.urandom/secrets 补充；参数校验由各采样
    函数完成。

    :param client: 已连接的 Stm32RngClient 或 SystemRngClient
    :param source: 直接指定的 _EntropyCore 子类实例，优先于 client
    """

    def __init__(
        self,
        client: Stm32RngClient | SystemRngClient | None = None,
        source: _EntropyCore | None = None,
    ) -> None:
        if source is not None:
            self.source: _EntropyCore = source
            self.client = client
        elif isinstance(client, SystemRngClient):
            self.source = client.source
            self.client = client
        elif client is not None:
            self.source = HardwareEntropySource(client)
            self.client = client
        else:
            raise ValueError("DerivedRng 需要 client 或 source")

    def _draw(self, fn: Callable[..., T], size: int, *args: object) -> list[T]:
        """按 size 重复调用采样函数并汇总结果。

        :param fn: 采样函数，首参为 HardwareEntropySource
        :param size: 样本个数，须 >= 1
        :param args: 传给 fn 的其余位置参数
        :return: 长度为 size 的样本列表
        :raises ValueError: size 小于 1，或采样函数校验参数失败
        """
        if size < 1:
            raise ValueError("size 须为正整数")
        return [fn(self.source, *args) for _ in range(size)]

    def poisson(self, lam: float, size: int = 1) -> list[int]:
        """批量生成泊松分布样本。

        :param lam: 泊松均值，须为 (0, 1e9] 内的有限值
        :param size: 样本个数，须 >= 1
        :return: 长度为 size 的非负整数列表
        :raises ValueError: 参数越界
        """
        return self._draw(poisson, size, lam)

    def binomial(self, n: int, p: float, size: int = 1) -> list[int]:
        """批量生成二项分布样本。

        :param n: 试验次数，0..1000000
        :param p: 单次成功概率，[0, 1]
        :param size: 样本个数，须 >= 1
        :return: 长度为 size 的成功次数列表
        :raises ValueError: 参数越界
        """
        return self._draw(binomial, size, n, p)

    def geometric(self, p: float, size: int = 1) -> list[int]:
        """批量生成几何分布样本。

        :param p: 单次成功概率，(0, 1]
        :param size: 样本个数，须 >= 1
        :return: 长度为 size 的试验次数列表
        :raises ValueError: 参数越界
        """
        return self._draw(geometric, size, p)

    def gamma(self, shape: float, scale: float, size: int = 1) -> list[float]:
        """批量生成 Gamma 分布样本。

        :param shape: 形状参数，正有限数
        :param scale: 尺度参数，正有限数
        :param size: 样本个数，须 >= 1
        :return: 长度为 size 的非负浮点列表
        :raises ValueError: 参数越界
        """
        return self._draw(gamma, size, shape, scale)

    def beta(self, alpha: float, beta_param: float, size: int = 1) -> list[float]:
        """批量生成 Beta 分布样本。

        :param alpha: 第一形状参数，正有限数
        :param beta_param: 第二形状参数，正有限数
        :param size: 样本个数，须 >= 1
        :return: 长度为 size 的 (0, 1) 区间浮点列表
        :raises ValueError: 参数越界
        """
        return self._draw(beta, size, alpha, beta_param)

    def chi_squared(self, k: float, size: int = 1) -> list[float]:
        """批量生成卡方分布样本。

        :param k: 自由度，正有限数
        :param size: 样本个数，须 >= 1
        :return: 长度为 size 的非负浮点列表
        :raises ValueError: 参数越界
        """
        return self._draw(chi_squared, size, k)

    def lognormal(self, mu: float, sigma: float, size: int = 1) -> list[float]:
        """批量生成对数正态分布样本。

        :param mu: 对数尺度均值，须有限
        :param sigma: 对数尺度标准差，须为正有限数
        :param size: 样本个数，须 >= 1
        :return: 长度为 size 的正浮点列表
        :raises ValueError: 参数越界
        """
        return self._draw(lognormal, size, mu, sigma)

    def weibull(self, shape: float, scale: float, size: int = 1) -> list[float]:
        """批量生成 Weibull 分布样本。

        :param shape: 形状参数，正有限数
        :param scale: 尺度参数，正有限数
        :param size: 样本个数，须 >= 1
        :return: 长度为 size 的非负浮点列表
        :raises ValueError: 参数越界
        """
        return self._draw(weibull, size, shape, scale)

    def cauchy(self, x0: float, gamma_param: float, size: int = 1) -> list[float]:
        """批量生成柯西分布样本。

        :param x0: 位置参数，须有限
        :param gamma_param: 尺度参数，须为正有限数
        :param size: 样本个数，须 >= 1
        :return: 长度为 size 的浮点列表
        :raises ValueError: 参数越界
        """
        return self._draw(cauchy, size, x0, gamma_param)

    def pareto(self, xm: float, alpha: float, size: int = 1) -> list[float]:
        """批量生成 Pareto 分布样本。

        :param xm: 最小值参数，正有限数
        :param alpha: 形状参数，正有限数
        :param size: 样本个数，须 >= 1
        :return: 长度为 size 的浮点列表
        :raises ValueError: 参数越界
        """
        return self._draw(pareto, size, xm, alpha)

    def discrete(self, weights: Sequence[float], size: int = 1) -> list[int]:
        """按权重批量离散采样。

        :param weights: 非负有限权重序列，总和大于 0
        :param size: 样本个数，须 >= 1
        :return: 长度为 size 的 0 基索引列表
        :raises ValueError: 参数越界
        """
        return self._draw(discrete, size, weights)

    def shuffle(self, n: int, size: int = 1) -> list[list[int]]:
        """批量生成 0..n-1 的随机排列。

        :param n: 元素个数，0..100000
        :param size: 排列个数，须 >= 1
        :return: 长度为 size 的排列列表
        :raises ValueError: 参数越界
        """
        return self._draw(shuffle, size, n)

    def sample(self, n: int, k: int, size: int = 1) -> list[list[int]]:
        """批量执行无放回抽样。

        :param n: 总体大小，须不超过 100000
        :param k: 抽样个数，须满足 0 <= k <= n
        :param size: 抽样轮数，须 >= 1
        :return: 长度为 size 的抽样结果列表
        :raises ValueError: 参数越界
        """
        return self._draw(sample, size, n, k)

    def uuid4(self, size: int = 1) -> list[str]:
        """批量生成 UUID v4 字符串。

        :param size: 生成个数，须 >= 1
        :return: 长度为 size 的 UUID 字符串列表
        :raises ValueError: size 小于 1
        """
        return self._draw(uuid4, size)

    def token(self, n_bytes: int, size: int = 1) -> list[str]:
        """批量生成十六进制随机 token。

        :param n_bytes: 每个 token 的随机字节数，1..4096
        :param size: 生成个数，须 >= 1
        :return: 长度为 size 的十六进制字符串列表
        :raises ValueError: 参数越界
        """
        return self._draw(token, size, n_bytes)
