"""未检测到 STM32 时回退使用的系统熵源客户端。

提供与 Stm32RngClient 同名的产数接口, 使命令行与派生分布无需区分两条路径。
熵源来自 Windows BCryptGenRandom 或 os.urandom/secrets, 属于操作系统 CSPRNG,
不做确定性伪随机回退。status 与 dma_status 是板级诊断模式, 系统回退下明确报错。
"""

from __future__ import annotations

import math
from typing import Iterable

from .client import Stm32RngClient, Stm32RngError
from .entropy import SystemEntropySource
from .protocol import MAX_COUNT, values_to_bytes
from .system_entropy import backend_name

U32_SPACE = 1 << 32


class SystemRngClient:
    """由操作系统熵源驱动的客户端（非线程安全）, 接口对齐 Stm32RngClient。

    :param source: 可选的 SystemEntropySource, 省略时内部新建
    """

    def __init__(self, source: SystemEntropySource | None = None) -> None:
        self.source = source if source is not None else SystemEntropySource()
        self.port = "SYSTEM"
        self.baudrate = 0
        self.is_hardware = False
        self.source_tag = "system"
        self.protocol_errors = 0
        self.backend = backend_name()

    @property
    def is_open(self) -> bool:
        """系统熵源始终可用。"""
        return True

    def close(self) -> None:
        """关闭接口, 系统熵源无需释放串口资源。"""

    def __enter__(self) -> "SystemRngClient":
        """进入上下文。"""
        return self

    def __exit__(self, *_exc: object) -> None:
        """退出上下文。"""
        self.close()

    @staticmethod
    def _require_hardware(command: str) -> None:
        """板级诊断命令在系统回退下拒绝执行。

        :param command: 命令名
        :raises Stm32RngError: 当前没有 STM32 硬件设备
        """
        raise Stm32RngError(f"{command} 需要 STM32 硬件设备, 当前使用系统熵源")

    def discover(
        self,
        include_bt: bool | None = None,
        baudrates: Iterable[int] | None = None,
    ) -> list[object]:
        """系统回退模式下没有串口设备可枚举。"""
        return []

    def probe(self) -> int:
        """读取 1 个 32 位系统真随机整数。"""
        return self.source.next_u32()

    def raw(self, count: int = 1) -> list[int]:
        """生成 count 个原始 32 位系统真随机整数。"""
        if count < 1:
            raise ValueError("count 须为正整数")
        return [self.source.next_u32() for _ in range(count)]

    def uniform_int(self, minimum: int, maximum: int, count: int = 1) -> list[int]:
        """闭区间 [min, max] 均匀整数, 与固件一致使用 u32 拒绝采样。

        :param minimum: 下界（含）, 须在 u32 范围内
        :param maximum: 上界（含）, 须不小于 minimum
        :param count: 生成个数
        :return: 闭区间内的整数列表
        """
        if count < 1:
            raise ValueError("count 须为正整数")
        if not 0 <= minimum <= maximum <= 0xFFFF_FFFF:
            raise ValueError("uniform_int 的区间须在 u32 范围内且 min <= max")
        span = maximum - minimum + 1
        if span == U32_SPACE:
            return [self.source.next_u32() for _ in range(count)]
        zone = U32_SPACE - (U32_SPACE % span)
        out: list[int] = []
        while len(out) < count:
            value = self.source.next_u32()
            if value < zone:
                out.append(minimum + value % span)
        return out

    def uniform_f32(self, a: float, b: float, count: int = 1) -> list[float]:
        """均匀浮点 [a, b), 使用 u32 高 24 位映射到 float 尾数。

        :param a: 下界（含）
        :param b: 上界（不含）, 须大于 a
        :param count: 生成个数
        :return: 浮点列表
        """
        if count < 1:
            raise ValueError("count 须为正整数")
        if not (math.isfinite(a) and math.isfinite(b)) or b <= a:
            raise ValueError("uniform_f32 需要有限参数且 b > a")
        return [a + (b - a) * ((self.source.next_u32() >> 8) / float(1 << 24)) for _ in range(count)]

    def normal(self, mu: float, sigma: float, count: int = 1) -> list[float]:
        """正态分布 N(mu, sigma^2), Box–Muller 变换。

        :param mu: 均值
        :param sigma: 标准差, 须大于 0
        :param count: 生成个数
        :return: 浮点列表
        """
        if count < 1:
            raise ValueError("count 须为正整数")
        if not (math.isfinite(mu) and math.isfinite(sigma)) or sigma <= 0:
            raise ValueError("normal 需要有限参数且 sigma > 0")
        return [mu + sigma * self.source.standard_normal() for _ in range(count)]

    def exponential(self, lam: float, count: int = 1) -> list[float]:
        """指数分布 Exp(lambda), 开区间逆变换。

        :param lam: 率参数, 须大于 0
        :param count: 生成个数
        :return: 浮点列表
        """
        if count < 1:
            raise ValueError("count 须为正整数")
        if not math.isfinite(lam) or lam <= 0:
            raise ValueError("exponential 的 lambda 须为正有限数")
        return [-math.log(self.source.uniform_unit_open()) / lam for _ in range(count)]

    def bernoulli(self, p: float, count: int = 1) -> list[int]:
        """伯努利分布, 返回 0/1 整数。

        :param p: 取 1 的概率, [0, 1]
        :param count: 生成个数
        :return: 由 0 与 1 组成的整数列表
        """
        if count < 1:
            raise ValueError("count 须为正整数")
        if not math.isfinite(p) or not 0.0 <= p <= 1.0:
            raise ValueError("bernoulli 的 p 须在 [0, 1] 内")
        return [1 if self.source.uniform_unit() < p else 0 for _ in range(count)]

    def random_bytes(self, count: int = 1) -> bytes:
        """按大端字节序生成 4*count 字节系统真随机流。

        :param count: u32 字数
        :return: 长度为 4*count 的 bytes
        """
        if count < 1:
            raise ValueError("count 须为正整数")
        return values_to_bytes(self.raw(count))

    def stream(self, total: int, chunk: int = MAX_COUNT) -> list[int]:
        """连续生成 total 个系统真随机 u32。

        :param total: 生成个数, 须 >= 1
        :param chunk: 保留参数以对齐 Stm32RngClient 接口
        :return: 长度为 total 的 u32 整数列表
        """
        if total < 1 or not 1 <= chunk <= MAX_COUNT:
            raise ValueError("total 须 >= 1, chunk 须在 1..100 内")
        return self.raw(total)

    def status(self) -> dict[str, int]:
        """系统回退无板级 RNG 状态。"""
        self._require_hardware("status")
        return {}

    def dma_status(self) -> dict[str, int]:
        """系统回退无板级 DMA 统计。"""
        self._require_hardware("dma-status")
        return {}
