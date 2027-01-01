"""真随机熵源, 支持 STM32 硬件 RNG 与操作系统熵源两条路径。

所有派生分布只从此处取熵, 不做确定性伪随机回退。板子路径按 RAW x100 帧批量
拉取并校验 CRC32、模式、个数与 seq 连续性; 系统路径由 BCryptGenRandom 或
os.urandom/secrets 提供同样的 32 位字流, 仅在未检测到 STM32 时启用。
两条路径共享同一套 64 位拼接、拒绝采样与分布变换实现。

缓冲区按 100 个 u32 批量补充, 减少往返; 每次 refill 都核对上一帧的 seq 增量,
防止中途丢帧导致熵流被静默拼接。uniform_below 对 2^64 取值空间按 n 取最大
整数倍作为接受上界, 落入尾部余数区间的样本直接丢弃重抽。
"""

from __future__ import annotations

import math

from .client import Stm32RngClient, Stm32RngError
from .protocol import MAX_COUNT, Mode, RngResponse
from .system_entropy import system_random_bytes

WORDS_PER_REFILL = MAX_COUNT


class _EntropyCore:
    """32 位真随机字流的公共变换层, 具体 refill 由子类实现。

    子类只需维护 _buffer 与 _index 并在缓冲区耗尽时 refill, 其余均匀量、
    拒绝采样与基础分布变换全部复用。
    """

    def __init__(self) -> None:
        self._buffer: tuple[int, ...] = ()
        self._index = 0

    def refill(self) -> None:
        """补充一批真随机字, 由子类实现。

        :raises RuntimeError: 熵源补充失败
        """
        raise NotImplementedError

    def next_u32(self) -> int:
        """返回下一个 32 位真随机字, 缓冲区耗尽时自动 refill。

        :return: 0..0xFFFF_FFFF 范围内的整数
        :raises RuntimeError: 补充熵源失败
        """
        if self._index >= len(self._buffer):
            self.refill()
        value = self._buffer[self._index]
        self._index += 1
        return value

    def next_u64(self) -> int:
        """拼接两个 32 位随机字为 64 位整数, 高 32 位取自先读出的字。

        :return: 0..0xFFFF_FFFF_FFFF_FFFF 范围内的整数
        :raises RuntimeError: 补充熵源失败
        """
        hi = self.next_u32()
        lo = self.next_u32()
        return (hi << 32) | lo

    def uniform_unit(self) -> float:
        """[0, 1) 均匀分布, 53 位精度（来自 u64 高 53 位）。

        :return: 范围为 [0, 1) 的浮点数, 53 位尾数可精确映射为 float
        """
        return (self.next_u64() >> 11) / float(1 << 53)

    def uniform_unit_open(self) -> float:
        """(0, 1) 开区间均匀分布, 供 log 变换避免取到 0。

        :return: 范围为 (0, 1) 的浮点数, 取 53 位格点中点保证严格大于 0
        """
        return ((self.next_u64() >> 11) + 0.5) / float(1 << 53)

    def uniform_below(self, n: int) -> int:
        """[0, n) 无偏置均匀整数；n == 0 抛 ValueError。

        拒绝采样丢弃落在最大 n 整数倍之外的 64 位候选值, 避免取模让较低
        的余数区间出现更高概率。

        :param n: 上界（不含）, 须为正整数
        :return: 范围为 [0, n) 的整数, n == 1 时直接返回 0
        :raises ValueError: n 为负或为 0
        """
        if n < 0:
            raise ValueError("uniform_below 的上界不能为负")
        if n == 0:
            raise ValueError("uniform_below 的上界不能为 0")
        if n == 1:
            return 0
        limit = (1 << 64) - ((1 << 64) % n)
        while True:
            value = self.next_u64()
            if value < limit:
                return value % n

    def fill_bytes(self, length: int) -> bytes:
        """按大端字节序生成任意长度的随机字节串。

        末次只截取 u32 大端表示的前几个字节, 保证输出长度精确。

        :param length: 所需字节数
        :return: 长度为 length 的 bytes
        :raises ValueError: length 为负
        """
        if length < 0:
            raise ValueError("字节长度不能为负")
        out = bytearray()
        while len(out) < length:
            need = length - len(out)
            chunk = min(need, 4)
            out.extend(self.next_u32().to_bytes(4, "big")[:chunk])
        return bytes(out)

    def standard_normal(self) -> float:
        """标准正态 N(0,1), Box–Muller 变换。

        :return: 标准正态样本
        """
        u1 = self.uniform_unit_open()
        u2 = self.uniform_unit()
        return math.sqrt(-2.0 * math.log(u1)) * math.cos(2.0 * math.pi * u2)

    def standard_exponential(self) -> float:
        """标准指数分布 Exp(1)。

        使用开区间均匀值做逆变换, 保证 log 参数严格大于 0。

        :return: 标准指数样本
        """
        return -math.log(self.uniform_unit_open())


class HardwareEntropySource(_EntropyCore):
    """由 STM32 固件 RAW 帧驱动的 32 位真随机字流。

    :param client: 已连接的 Stm32RngClient, 随机字全部取自其 RAW 模式
    """

    def __init__(self, client: Stm32RngClient) -> None:
        super().__init__()
        self._client = client
        self._seq: tuple[int, int] | None = None

    def refill(self) -> None:
        """拉取一帧 RAW x100 并校验 seq 连续性。

        固件按应答序号递增 seq, 步长为该帧 count, 据此可发现丢帧或错帧。

        :raises Stm32RngError: 应答模式或个数不符, 或 seq 与上一帧不连续
        """
        resp: RngResponse = self._client.request(Mode.RAW, MAX_COUNT)
        if resp.mode != int(Mode.RAW) or resp.count != MAX_COUNT:
            raise Stm32RngError("熵源 refill 应答模式或个数不符")
        if self._seq is not None:
            expected = (self._seq[0] + self._seq[1]) & 0xFFFF_FFFF
            if resp.seq != expected:
                raise Stm32RngError(f"熵源 seq 不连续: 期望 {expected}, 实际 {resp.seq}")
        self._seq = (resp.seq, resp.count)
        self._buffer = resp.values
        self._index = 0


class SystemEntropySource(_EntropyCore):
    """由操作系统熵源驱动的 32 位真随机字流, 供无板子时回退使用。

    每次按 100 个 u32 向系统熵源取 400 字节, 解包为大端 u32 缓冲, 与板子
    RAW x100 帧保持同样的批量与消费节奏。后端由 system_random_bytes 选择。
    """

    def refill(self) -> None:
        """从系统熵源补充 100 个 u32 随机字。

        :raises SystemEntropyError: 系统熵源读取失败
        """
        data = system_random_bytes(WORDS_PER_REFILL * 4)
        self._buffer = tuple(
            int.from_bytes(data[i : i + 4], "big")
            for i in range(0, len(data), 4)
        )
        self._index = 0
