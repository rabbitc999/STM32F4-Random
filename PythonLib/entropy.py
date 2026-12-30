"""基于固件硬件 RNG（RAW 模式）的真随机熵源。

所有派生分布只从此处取熵，不做任何伪随机回退；缓冲区耗尽时自动向固件
批量拉取 RAW x100 帧，校验 CRC32、模式、个数与 seq 连续性。
整数区间使用拒绝采样，避免取模偏置。

缓冲区按 RAW x100 帧批量补充，减少串口往返；每次 refill 都核对上一帧的
seq 增量，防止中途丢帧导致熵流被静默拼接。uniform_below 对 2^64 取值空间
按 n 取最大整数倍作为接受上界，落入尾部余数区间的样本直接丢弃重抽。
"""

from __future__ import annotations

import math

from .client import Stm32RngClient, Stm32RngError
from .protocol import MAX_COUNT, Mode, RngResponse


class HardwareEntropySource:
    """为派生分布提供 32 位真随机字的流式熵源。

    :param client: 已连接的 Stm32RngClient，随机字全部取自其 RAW 模式
    """

    def __init__(self, client: Stm32RngClient) -> None:
        self._client = client
        self._buffer: tuple[int, ...] = ()
        self._index = 0
        self._seq: tuple[int, int] | None = None

    def refill(self) -> None:
        """拉取一帧 RAW x100 并校验 seq 连续性。

        固件按应答序号递增 seq，步长为该帧 count，据此可发现丢帧或错帧。

        :raises Stm32RngError: 应答模式或个数不符，或 seq 与上一帧不连续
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

    def next_u32(self) -> int:
        """返回下一个 32 位硬件随机字，缓冲区耗尽时自动 refill。

        :return: 0..0xFFFF_FFFF 范围内的整数
        :raises Stm32RngError: 补充熵源时探测失败或 seq 不连续
        """
        if self._index >= len(self._buffer):
            self.refill()
        value = self._buffer[self._index]
        self._index += 1
        return value

    def next_u64(self) -> int:
        """拼接两个 32 位随机字为 64 位整数，高 32 位取自先读出的字。

        :return: 0..0xFFFF_FFFF_FFFF_FFFF 范围内的整数
        :raises Stm32RngError: 补充熵源失败
        """
        hi = self.next_u32()
        lo = self.next_u32()
        return (hi << 32) | lo

    def uniform_unit(self) -> float:
        """[0, 1) 均匀分布，53 位精度（来自 u64 高 53 位）。

        :return: 范围为 [0, 1) 的浮点数，53 位尾数可精确映射为 float
        """
        return (self.next_u64() >> 11) / float(1 << 53)

    def uniform_unit_open(self) -> float:
        """(0, 1) 开区间均匀分布，供 log 变换避免取到 0。

        :return: 范围为 (0, 1) 的浮点数，取 53 位格点中点保证严格大于 0
        """
        return ((self.next_u64() >> 11) + 0.5) / float(1 << 53)

    def uniform_below(self, n: int) -> int:
        """[0, n) 无偏置均匀整数；n == 0 抛 ValueError。

        拒绝采样丢弃落在最大 n 整数倍之外的 64 位候选值，避免取模让较低
        的余数区间出现更高概率。

        :param n: 上界（不含），须为正整数
        :return: 范围为 [0, n) 的整数，n == 1 时直接返回 0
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

        末次只截取 u32 大端表示的前几个字节，保证输出长度精确。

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
        """标准正态 N(0,1)，Box–Muller 变换。

        :return: 标准正态样本
        """
        u1 = self.uniform_unit_open()
        u2 = self.uniform_unit()
        return math.sqrt(-2.0 * math.log(u1)) * math.cos(2.0 * math.pi * u2)

    def standard_exponential(self) -> float:
        """标准指数分布 Exp(1)。

        使用开区间均匀值做逆变换，保证 log 参数严格大于 0。

        :return: 标准指数样本
        """
        return -math.log(self.uniform_unit_open())
