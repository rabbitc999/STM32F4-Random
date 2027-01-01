"""STM32 硬件 RNG 上位机客户端。

封装串口自动探测、HEX 帧交换、分块请求与 seq 连续性校验，提供固件全部
随机数模式的便捷方法。所有返回值均源自 STM32 片内硬件 RNG，不做伪随机回退。

自动探测发送空 payload 探测帧，固件按 RAW + count=1 回应；蓝牙 BTHENUM
虚拟串口默认跳过，避免打开时长时间挂起。分块请求按上一帧 seq 加 count
核对下一帧 seq，用于发现串口丢帧或串帧。
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Iterable

from .protocol import (
    MAX_COUNT,
    Frame,
    Mode,
    ProtocolError,
    RngResponse,
    build_frame,
    decode_f32,
    encode_request_payload,
    parse_rng_response,
    take_frame,
    values_to_bytes,
)
from .serial_transport import PortInfo, SerialTransport, enumerate_ports

DEFAULT_BAUDRATES: tuple[int, ...] = (460800, 115200, 9600)

STATUS_FIELDS: tuple[str, ...] = ("seq", "error_count", "rng_sr")
DMA_STATUS_FIELDS: tuple[str, ...] = (
    "seq",
    "rxDmaEnabled",
    "txDmaEnabled",
    "rxDmaSize",
    "txDmaSize",
    "rxBytes",
    "rxHalfEvents",
    "rxFullEvents",
    "rxIdleEvents",
    "rxDroppedBytes",
    "rxErrors",
    "txBytes",
    "txCompleteEvents",
    "txDroppedBytes",
    "txErrors",
)


class Stm32RngError(RuntimeError):
    """设备探测、串口通信或应答校验失败。"""


@dataclass(frozen=True)
class ProbeResult:
    """一个候选串口的探测结果。

    port 与 baudrate 为命中探测的端口配置，seq 为应答序号，
    value 为探测帧返回的单个 32 位硬件随机数。
    """

    port: str
    baudrate: int
    seq: int
    value: int


class Stm32RngClient:
    """与 STM32 硬件 RNG 固件通信的客户端（非线程安全）。

    与 SystemRngClient 共享 is_hardware 与 source_tag 标记, 供 CLI 输出
    统一标注当前熵源, 硬件路径固定为 stm32。

    :param port: 串口名（如 ``COM7`` 或 ``/dev/ttyUSB0``），``None`` 表示自动探测
    :param baudrate: 指定端口时的波特率，默认 460800
    :param timeout: 单帧应答超时（秒）
    :param include_bt: 自动探测时是否包含蓝牙虚拟串口（默认跳过，避免挂起）
    :param probe_baudrates: 自动探测时依次尝试的波特率列表
    :raises Stm32RngError: 自动探测未发现可用设备，或指定串口打开失败

    便捷方法统一通过 request 与固件交换帧，可能抛出 Stm32RngError、
    ProtocolError 与 ValueError。
    """

    def __init__(
        self,
        port: str | None = None,
        baudrate: int = 460800,
        timeout: float = 0.8,
        include_bt: bool = False,
        probe_baudrates: Iterable[int] = DEFAULT_BAUDRATES,
    ) -> None:
        self.timeout = timeout
        self.include_bt = include_bt
        self.probe_baudrates = tuple(probe_baudrates)
        self.protocol_errors = 0
        self.is_hardware = True
        self.source_tag = "stm32"
        self._transport: SerialTransport | None = None
        self.port: str = ""
        self.baudrate: int = 0

        if port is None:
            self.connectAuto()
        else:
            self.connect(port, baudrate)

    @property
    def is_open(self) -> bool:
        """底层串口是否已打开。"""
        return self._transport is not None and self._transport.is_open

    def connect(self, port: str, baudrate: int = 460800) -> None:
        """连接指定串口，不发送探测帧。

        打开后清空输入缓冲，避免上一次残留的应答字节干扰后续帧解析。

        :param port: 串口名，例如 COM7 或 /dev/ttyUSB0
        :param baudrate: 波特率，默认 460800
        :raises Stm32RngError: 串口打开失败
        """
        self.close()
        transport = SerialTransport(port, baudrate=baudrate, timeout=self.timeout)
        try:
            transport.open()
        except Exception as exc:
            raise Stm32RngError(f"无法打开串口 {port}: {exc}") from exc
        self._transport = transport
        self.port = port
        self.baudrate = baudrate
        transport.reset_input_buffer()

    def connectAuto(self) -> ProbeResult:
        """自动探测并锁定第一个可用的串口与波特率。

        :return: 首个通过探测的 ProbeResult，同时作为当前连接的端口配置
        :raises Stm32RngError: 没有候选串口通过探测
        """
        results = self.discover()
        if not results:
            raise Stm32RngError("未发现可用的 STM32 硬件 RNG 设备")
        best = results[0]
        self.connect(best.port, best.baudrate)
        return best

    def close(self) -> None:
        """关闭底层串口并清空句柄，可重复调用。"""
        if self._transport is not None:
            self._transport.close()
            self._transport = None

    def discover(
        self,
        include_bt: bool | None = None,
        baudrates: Iterable[int] | None = None,
    ) -> list[ProbeResult]:
        """枚举并探测所有候选串口，返回按枚举顺序排列的成功列表。

        每个端口按波特率顺序尝试空 payload 探测帧，命中 RAW + count=1
        的有效应答即停止该端口的后续波特率尝试；蓝牙串口默认跳过。

        :param include_bt: 是否包含蓝牙虚拟串口，None 表示沿用实例配置
        :param baudrates: 依次尝试的波特率，None 表示沿用实例配置
        :return: 所有通过探测的 ProbeResult 列表
        """
        include_bt_flag = self.include_bt if include_bt is None else include_bt
        rates = tuple(baudrates) if baudrates is not None else self.probe_baudrates
        results: list[ProbeResult] = []

        for info in enumerate_ports():
            if info.is_bluetooth and not include_bt_flag:
                continue
            for baud in rates:
                try:
                    with SerialTransport(info.name, baud, timeout=self.timeout) as transport:
                        transport.reset_input_buffer()
                        transport.write(build_frame(b"", 0))
                        frame = self._read_frame(transport, timeout=self.timeout)
                        resp = parse_rng_response(frame)
                        if resp.mode != int(Mode.RAW) or resp.count != 1:
                            continue
                        results.append(
                            ProbeResult(info.name, baud, resp.seq, resp.values[0])
                        )
                        break
                except (OSError, RuntimeError, ProtocolError, Stm32RngError):
                    continue
        return results

    def probe(self) -> int:
        """用空 payload 探测帧读取 1 个原始硬件随机数。

        :return: 单个 32 位硬件随机整数
        :raises Stm32RngError: 通信失败或应答校验失败
        """
        resp = self.request(Mode.RAW, 1, raw_payload=b"")
        return resp.values[0]

    @staticmethod
    def _read_frame(transport: SerialTransport, timeout: float) -> Frame:
        """从串口读取一整帧，跨越 pyserial 的短读并容忍噪声/坏 CRC 帧。

        单次读到的字节可能只覆盖帧的一部分，因此循环累积到 take_frame
        解析出整帧或超过 deadline；坏 CRC 帧会被消耗并记下最后一次错误，
        超时错误信息带上该原因便于定位。

        :param transport: 已打开的串口传输对象
        :param timeout: 最长等待时间（秒）
        :return: 通过 CRC 与帧尾校验的 Frame
        :raises Stm32RngError: 超时仍未收到完整有效帧
        """
        deadline = time.monotonic() + timeout
        buffer = bytearray()
        last_error: str = ""
        while True:
            remain = deadline - time.monotonic()
            if remain <= 0:
                if last_error:
                    raise Stm32RngError(f"等待应答超时，最后一次错误 {last_error}")
                raise Stm32RngError("等待应答超时")
            # pyserial 的 read(n) 会等到收满 n 字节才返回；按可用字节数读取，
            # 避免为 30~426 字节的帧空等整个超时周期。
            available = int(getattr(transport, "in_waiting", 0) or 0)
            if available == 0 and hasattr(transport, "set_timeout"):
                transport.set_timeout(remain)
            chunk = transport.read(max(1, min(available, 256)))
            if not chunk:
                continue
            buffer.extend(chunk)
            try:
                frame = take_frame(buffer)
            except ProtocolError as exc:
                last_error = str(exc)
                continue
            if frame is not None:
                return frame

    def exchange(self, payload: bytes, timeout: float | None = None) -> Frame:
        """发送一帧并等待对应的数据应答帧。

        帧时间戳取当前毫秒时间，应答的 func 与错误码由 parse_rng_response
        进一步检查。

        :param payload: 请求 payload
        :param timeout: 覆盖实例默认超时（秒），None 时使用 self.timeout
        :return: 从串口解析出的 Frame
        :raises Stm32RngError: 串口未连接或等待应答超时
        """
        if self._transport is None:
            raise Stm32RngError("串口未连接")
        frame = build_frame(payload, int(time.time() * 1000) & 0xFFFF_FFFF_FFFF_FFFF)
        self._transport.write(frame)
        return self._read_frame(
            self._transport, self.timeout if timeout is None else timeout
        )

    def request(
        self,
        mode: Mode | int | str,
        count: int = 1,
        *params: object,
        raw_payload: bytes | None = None,
    ) -> RngResponse:
        """向固件请求任意模式，自动按 MAX_COUNT 分块并校验 seq 连续性。

        ``count > 100`` 时会自动拆分为多帧请求；若应答 seq 不连续则抛出
        :class:`Stm32RngError`。STATUS 与 DMA_STATUS 为诊断模式，固定按
        count=1 请求，返回值个数由固件决定，因此跳过个数一致性校验。

        :param mode: Mode 成员、模式整数值或模式名字符串
        :param count: 请求的结果个数；诊断模式固定为 1
        :param params: 随模式变化的附加参数
        :param raw_payload: 覆盖编码后的请求 payload，供探测帧使用
        :return: 合并后的 RngResponse，seq 取首帧序号，count 为实际总个数
        :raises ValueError: count 小于 1 或 mode 非法
        :raises ProtocolError: 请求编码或应答解析失败
        :raises Stm32RngError: 应答模式不符、个数不符或 seq 不连续
        """
        mode = Mode.parse(mode) if isinstance(mode, str) else Mode(mode)
        diagnostic = mode in (Mode.STATUS, Mode.DMA_STATUS)
        if diagnostic:
            count = 1
        if count < 1:
            raise ValueError("count 须为正整数")

        payload = (
            bytes(raw_payload)
            if raw_payload is not None
            else encode_request_payload(mode, min(count, MAX_COUNT), *params)
        )
        first: RngResponse | None = None
        merged: list[int] = []
        prev_seq: int | None = None
        prev_count = 0
        remaining = count

        while remaining > 0:
            chunk_count = min(remaining, MAX_COUNT)
            # 分块时每块都要重写 count 字节；探测帧保持原始空 payload
            chunk_payload = (
                encode_request_payload(mode, chunk_count, *params)
                if raw_payload is None
                else payload
            )
            resp = parse_rng_response(self.exchange(chunk_payload))
            if resp.mode != int(mode):
                raise Stm32RngError(
                    f"应答模式不符: 期望 0x{int(mode):02X}, 实际 0x{resp.mode:02X}"
                )
            if prev_seq is not None and resp.seq != (prev_seq + prev_count) & 0xFFFF_FFFF:
                raise Stm32RngError(
                    f"seq 不连续: 期望 {(prev_seq + prev_count) & 0xFFFF_FFFF}, 实际 {resp.seq}"
                )
            if first is None:
                first = resp
            prev_seq = resp.seq
            prev_count = resp.count
            merged.extend(resp.values)
            remaining -= resp.count
            if not diagnostic and resp.count != chunk_count:
                raise Stm32RngError("应答个数与请求不符")

        assert first is not None
        return RngResponse(
            seq=first.seq, mode=first.mode, count=len(merged), values=tuple(merged)
        )

    # ---- 固件模式便捷方法 ----

    def raw(self, count: int = 1) -> list[int]:
        """原始硬件 32 位真随机数。

        :param count: 请求个数，超过 MAX_COUNT 时自动分块
        :return: 长度为 count 的 u32 整数列表
        :raises Stm32RngError: 通信或应答校验失败
        """
        return list(self.request(Mode.RAW, count).values)

    def uniform_int(self, minimum: int, maximum: int, count: int = 1) -> list[int]:
        """拒绝采样实现的 [min, max] 均匀整数。

        :param minimum: 区间下界（含），须不超过 maximum
        :param maximum: 区间上界（含）
        :param count: 生成个数
        :return: 闭区间内的整数列表
        :raises Stm32RngError: 通信或应答校验失败
        """
        return list(self.request(Mode.UNIFORM_INT, count, minimum, maximum).values)

    def uniform_f32(self, a: float, b: float, count: int = 1) -> list[float]:
        """均匀浮点 [a, b)。

        :param a: 区间下界（含）
        :param b: 区间上界（不含），须大于 a
        :param count: 生成个数
        :return: 解码后的浮点列表
        :raises Stm32RngError: 通信或应答校验失败
        """
        return [decode_f32(v) for v in self.request(Mode.UNIFORM_F32, count, a, b).values]

    def normal(self, mu: float, sigma: float, count: int = 1) -> list[float]:
        """正态分布 N(mu, sigma^2)（固件 Box–Muller）。

        :param mu: 均值
        :param sigma: 标准差，须大于 0
        :param count: 生成个数
        :return: 解码后的浮点列表
        :raises Stm32RngError: 通信或应答校验失败
        """
        return [decode_f32(v) for v in self.request(Mode.NORMAL, count, mu, sigma).values]

    def exponential(self, lam: float, count: int = 1) -> list[float]:
        """指数分布 Exp(lambda)（固件逆变换）。

        :param lam: 率参数，须大于 0
        :param count: 生成个数
        :return: 解码后的浮点列表
        :raises Stm32RngError: 通信或应答校验失败
        """
        return [decode_f32(v) for v in self.request(Mode.EXPONENTIAL, count, lam).values]

    def bernoulli(self, p: float, count: int = 1) -> list[int]:
        """伯努利分布，返回 0/1 整数。

        :param p: 取 1 的概率，须在 [0, 1] 内
        :param count: 生成个数
        :return: 由 0 与 1 组成的整数列表
        :raises Stm32RngError: 通信或应答校验失败
        """
        return list(self.request(Mode.BERNOULLI, count, p).values)

    def random_bytes(self, count: int = 1) -> bytes:
        """原始真随机字节流，count 为 u32 字数（输出 4*count 字节）。

        :param count: 请求的 u32 字数
        :return: 按大端字节序拼接的字节串
        :raises Stm32RngError: 通信或应答校验失败
        """
        return values_to_bytes(self.request(Mode.BYTES, count).values)

    def status(self) -> dict[str, int]:
        """读取硬件 RNG 状态。

        :return: 以 STATUS_FIELDS 为键的状态字典（seq、error_count、rng_sr）
        :raises Stm32RngError: 通信或应答校验失败
        """
        resp = self.request(Mode.STATUS)
        return dict(zip(STATUS_FIELDS, resp.values))

    def dma_status(self) -> dict[str, int]:
        """读取 USART1 DMA 吞吐与错误统计。

        :return: 以 DMA_STATUS_FIELDS 为键的统计字典
        :raises Stm32RngError: 通信或应答校验失败
        """
        resp = self.request(Mode.DMA_STATUS)
        return dict(zip(DMA_STATUS_FIELDS, resp.values))

    def stream(self, total: int, chunk: int = MAX_COUNT) -> list[int]:
        """连续读取 total 个原始 u32 并逐帧校验 CRC 与 seq。

        每帧按 chunk 分块，除了 request 内部的 seq 校验，还在帧间复核
        seq 增量，防止中途插入或丢失整帧。

        :param total: 需要读取的总个数，须 >= 1
        :param chunk: 单帧请求个数，须在 1..MAX_COUNT 内
        :return: 长度为 total 的 u32 整数列表
        :raises ValueError: total 或 chunk 越界
        :raises Stm32RngError: 串口通信或 seq 校验失败
        """
        if total < 1 or not 1 <= chunk <= MAX_COUNT:
            raise ValueError("total 须 >= 1，chunk 须在 1..100 内")
        out: list[int] = []
        prev: tuple[int, int] | None = None
        while len(out) < total:
            n = min(chunk, total - len(out))
            resp = self.request(Mode.RAW, n)
            if prev is not None and resp.seq != (prev[0] + prev[1]) & 0xFFFF_FFFF:
                raise Stm32RngError(
                    f"seq 不连续: 期望 {(prev[0] + prev[1]) & 0xFFFF_FFFF}, 实际 {resp.seq}"
                )
            prev = (resp.seq, resp.count)
            out.extend(resp.values)
        return out

    def __enter__(self) -> "Stm32RngClient":
        """进入上下文，串口未连接时执行自动探测。"""
        if not self.is_open:
            self.connectAuto()
        return self

    def __exit__(self, *_exc: object) -> None:
        """退出上下文并关闭串口。"""
        self.close()
