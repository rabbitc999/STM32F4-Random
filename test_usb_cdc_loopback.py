"""USB CDC 虚拟串口闭环收发测试。

不接开发板时按 Libraries/STM32_USB_Device_Library/App/usbd_cdc_if.c 的真实参数
建立主机侧环回模型，验证 HEX 帧、FIFO 背压、64 字节分包与 10ms 调度节拍。
接上开发板并烧录固件后传入 --port COMx，对真机 CDC 端口跑同一套请求-应答闭环。

用法::

    python test_usb_cdc_loopback.py
    python test_usb_cdc_loopback.py --port COM7

环回模型与真机模式共用 PythonLib/protocol.py 的帧编解码和校验逻辑，
不生成伪造的板级状态寄存器或 DMA 统计值。
"""

from __future__ import annotations

import argparse
import sys
import time

from PythonLib.entropy import SystemEntropySource
from PythonLib.protocol import (
    ERROR_DATA_LENGTH,
    FUNC_ERROR,
    Mode,
    ProtocolError,
    build_frame,
    encode_request_payload,
    encode_u32,
    parse_rng_response,
    take_frame,
    values_to_bytes,
)
from PythonLib.serial_transport import SerialTransport

# 与 usbd_cdc_if.c / usbd_cdc_if.h / User/run_tasks.c 保持一致
CDC_RX_FIFO_SIZE = 2048
CDC_TX_FIFO_SIZE = 2048
CDC_IN_PACKET_SIZE = 64
CDC_PARSE_STAGE_SIZE = 512
CDC_TASK_PERIOD_MS = 10


class VirtualCdcDevice:
    """按固件 CDC 接口层参数建模的虚拟设备。

    receive_fs() 对应 CDC_Receive_FS()，task() 对应每 10ms 执行一次的 CDC_Task()，
    transmit_cplt() 对应 CDC_TransmitCplt_FS()。发送 FIFO 不足时按 CDC_SendArray()
    的语义整帧拒收并累计 tx_dropped，不做阻塞等待或分片入队。
    """

    def __init__(self) -> None:
        """初始化收发 FIFO、端点状态与统计计数。"""
        self._rx_fifo = bytearray()
        self._tx_fifo = bytearray()
        self._parse_buf = bytearray()
        self.source = SystemEntropySource()
        self.tx_state = 0
        self.seq = 0
        self.rx_bytes = 0
        self.tx_bytes = 0
        self.rx_dropped = 0
        self.tx_dropped = 0
        self.replies = 0
        self.rejected = 0
        self.bad_frames = 0

    def receive_fs(self, data: bytes) -> None:
        """模拟 USB OUT 中断回调，只入队并重新布防。

        :param data: 主机发来的原始字节
        """
        if len(self._rx_fifo) + len(data) <= CDC_RX_FIFO_SIZE:
            self._rx_fifo.extend(data)
            self.rx_bytes += len(data)
        else:
            self.rx_dropped += len(data)

    def _send_array(self, data: bytes) -> bool:
        """模拟 CDC_SendArray()，空间不足时拒收整帧。

        :param data: 完整应答帧
        :return: 入队成功返回 True，空间不足返回 False
        """
        if len(self._tx_fifo) + len(data) > CDC_TX_FIFO_SIZE:
            self.tx_dropped += len(data)
            self.rejected += 1
            return False
        self._tx_fifo.extend(data)
        return True

    def _handle_frame(self, frame: object) -> None:
        """按 cmd_user_hex.c 的规则生成应答帧或错误帧。

        只处理数据模式，板级 STATUS 与 DMA_STATUS 不由虚拟设备伪造。

        :param frame: 通过 CRC 校验的请求 Frame
        """
        payload = frame.payload  # type: ignore[attr-defined]
        if not payload:
            mode, count = Mode.RAW, 1
        elif len(payload) >= 2:
            mode, count = payload[0], payload[1]
        else:
            self._send_array(build_frame(bytes((ERROR_DATA_LENGTH,)), func=FUNC_ERROR))
            return

        try:
            mode_enum = Mode(mode)
        except ValueError:
            self._send_array(build_frame(bytes((ERROR_DATA_LENGTH,)), func=FUNC_ERROR))
            return
        if not 1 <= count <= 100 or mode_enum in (Mode.STATUS, Mode.DMA_STATUS):
            self._send_array(build_frame(bytes((ERROR_DATA_LENGTH,)), func=FUNC_ERROR))
            return

        # 固件 RNG_GetSequence() 每消耗一个硬件 u32 递增一次, 错误帧不推进序号。
        seq = self.seq
        consumed = count * (2 if mode_enum == Mode.NORMAL else 1)
        self.seq = (self.seq + consumed) & 0xFFFF_FFFF

        # 环回只验证传输链路，载荷直接用系统 CSPRNG 字填充，不伪造板级寄存器。
        values = tuple(self.source.next_u32() for _ in range(count))
        reply_payload = encode_u32(seq) + bytes((mode, count)) + values_to_bytes(values)
        if self._send_array(build_frame(reply_payload, func=2)):
            self.replies += 1

    def _process_cmd(self, chunk: bytes) -> None:
        """模拟 CMD_ProcessDFA() 对一片接收数据做帧提取与分派。"""
        self._parse_buf.extend(chunk)
        while True:
            try:
                frame = take_frame(self._parse_buf)
            except ProtocolError:
                self.bad_frames += 1
                continue
            if frame is None:
                return
            self._handle_frame(frame)

    def task(self) -> bytes:
        """模拟一次 CDC_Task()，返回本周期提交的 USB IN 整包数据。

        :return: 最多 64 字节的 IN 端点数据，端点忙或队列空时返回空串
        """
        while self._rx_fifo:
            chunk = bytes(self._rx_fifo[:CDC_PARSE_STAGE_SIZE])
            del self._rx_fifo[: len(chunk)]
            self._process_cmd(chunk)

        if self.tx_state != 0:
            return b""
        packet = bytes(self._tx_fifo[:CDC_IN_PACKET_SIZE])
        if not packet:
            return b""
        del self._tx_fifo[: len(packet)]
        self.tx_state = 1
        self.tx_bytes += len(packet)
        return packet

    def transmit_cplt(self) -> None:
        """模拟 CDC_TransmitCplt_FS()，释放 IN 端点缓冲。"""
        self.tx_state = 0


class CdcLink:
    """统一封装虚拟环回与真机串口的请求-应答接口。"""

    def __init__(self, port: str | None) -> None:
        """选择链路模式，port 为 None 时启用主机侧虚拟环回。

        :param port: 真机 CDC 串口名，例如 COM7
        """
        self.port = port
        self.device: VirtualCdcDevice | None = None
        self.transport: SerialTransport | None = None
        if port is None:
            self.device = VirtualCdcDevice()
        else:
            self.transport = SerialTransport(port, baudrate=460800, timeout=0.05)
            self.transport.open()
            self.transport.reset_input_buffer()

    @property
    def is_hardware(self) -> bool:
        """是否运行在真机 CDC 串口上。"""
        return self.port is not None

    def close(self) -> None:
        """释放真机串口句柄。"""
        if self.transport is not None:
            self.transport.close()

    def exchange(self, request: bytes, timeout_ms: int = 2000) -> tuple[object, float]:
        """发送一帧请求并等待一帧完整应答。

        :param request: build_frame() 生成的请求帧
        :param timeout_ms: 等待应答的超时上限（毫秒）
        :return: (Frame, 实际耗时毫秒)
        :raises TimeoutError: 超时未收到完整应答帧
        :raises ProtocolError: CRC 或帧尾校验失败
        """
        if self.device is not None:
            return self._exchange_virtual(request, timeout_ms)
        assert self.transport is not None
        return self._exchange_real(request, timeout_ms)

    def _exchange_virtual(self, request: bytes, timeout_ms: int) -> tuple[object, float]:
        """在虚拟 CDC 上按 10ms 节拍推进任务并收集 IN 包。"""
        assert self.device is not None
        self.device.receive_fs(request)
        rx = bytearray()
        ticks = 0
        while ticks * CDC_TASK_PERIOD_MS < timeout_ms:
            rx.extend(self.device.task())
            self.device.transmit_cplt()
            frame = take_frame(rx)
            if frame is not None:
                return frame, ticks * CDC_TASK_PERIOD_MS
            ticks += 1
        raise TimeoutError("虚拟 CDC 环回超时")

    def _exchange_real(self, request: bytes, timeout_ms: int) -> tuple[object, float]:
        """在真机 CDC 串口上收发，按当前可用字节数读取避免白等整次超时。"""
        assert self.transport is not None
        started = time.monotonic()
        self.transport.write(request)
        rx = bytearray()
        while (time.monotonic() - started) * 1000 < timeout_ms:
            waiting = self.transport.in_waiting
            chunk = self.transport.read(min(waiting, 256) if waiting > 0 else 1)
            if not chunk:
                continue
            rx.extend(chunk)
            frame = take_frame(rx)
            if frame is not None:
                return frame, (time.monotonic() - started) * 1000
        raise TimeoutError("真机 CDC 应答超时")

    def burst(self, requests: list[bytes], timeout_ms: int = 3000) -> tuple[int, int]:
        """一次性连续写入多帧请求，随后统一收取应答。

        虚拟模式按 10ms 调度节拍推进，真机模式按实时超时读取。
        返回值依次为解析成功的应答帧数和 CRC 或格式错误的帧数。

        :param requests: 待连续写入的请求帧列表
        :param timeout_ms: 收取应答的总超时上限
        :return: (成功帧数, 错误帧数)
        """
        rx = bytearray()
        ok = 0
        bad = 0
        if self.device is not None:
            for request in requests:
                self.device.receive_fs(request)
            ticks = timeout_ms // CDC_TASK_PERIOD_MS
            for _ in range(ticks):
                rx.extend(self.device.task())
                self.device.transmit_cplt()
                ok, bad = self._drain_frames(rx, ok, bad)
                if ok + bad >= len(requests):
                    break
            return ok, bad

        assert self.transport is not None
        for request in requests:
            self.transport.write(request)
        started = time.monotonic()
        while (time.monotonic() - started) * 1000 < timeout_ms:
            waiting = self.transport.in_waiting
            chunk = self.transport.read(min(waiting, 256) if waiting > 0 else 1)
            if chunk:
                rx.extend(chunk)
                ok, bad = self._drain_frames(rx, ok, bad)
            if ok + bad >= len(requests):
                break
        return ok, bad

    @staticmethod
    def _drain_frames(rx: bytearray, ok: int, bad: int) -> tuple[int, int]:
        """从接收缓冲中尽可能取出完整帧并计数校验结果。"""
        while True:
            try:
                frame = take_frame(rx)
            except ProtocolError:
                bad += 1
                continue
            if frame is None:
                return ok, bad
            try:
                parse_rng_response(frame)
                ok += 1
            except ProtocolError:
                bad += 1


def run_suite(link: CdcLink) -> dict[str, object]:
    """执行全套 CDC 闭环用例并返回统计结果。

    依次覆盖空 payload 探测、最大 426 字节应答分包、连续帧 seq 连续性、
    突发背压以及非法参数错误帧。
    """
    stats: dict[str, object] = {
        "sent": 0,
        "ok": 0,
        "errors": 0,
        "timeouts": 0,
        "seq_gaps": 0,
        "reply_bytes": 0,
        "elapsed_ms": 0.0,
    }
    last_seq: int | None = None
    last_step: int = 0

    def send(payload: bytes, expect_error: bool = False) -> tuple[object | None, float]:
        nonlocal last_seq, last_step
        request = build_frame(payload)
        stats["sent"] += 1  # type: ignore[operator]
        try:
            frame, elapsed_ms = link.exchange(request)
        except TimeoutError:
            stats["timeouts"] += 1  # type: ignore[operator]
            return None, 0.0
        except ProtocolError as exc:
            stats["errors"] += 1  # type: ignore[operator]
            print(f"  [FAIL] 帧校验失败: {exc}")
            return None, elapsed_ms
        stats["ok"] += 1  # type: ignore[operator]
        stats["elapsed_ms"] += elapsed_ms  # type: ignore[operator]
        stats["reply_bytes"] += 20 + len(frame.payload)  # type: ignore[attr-defined]
        if expect_error:
            if frame.func != FUNC_ERROR:
                stats["errors"] += 1  # type: ignore[operator]
                print(f"  [FAIL] 期望错误帧, 实际 func=0x{frame.func:02X}")
            return frame, elapsed_ms
        try:
            resp = parse_rng_response(frame)
        except ProtocolError as exc:
            stats["errors"] += 1  # type: ignore[operator]
            print(f"  [FAIL] 应答解析失败: {exc}")
            return frame, elapsed_ms
        # 固件按实际消耗的硬件 u32 数递增 seq, RAW 每值推进 1。
        if last_seq is not None and last_step > 0:
            expected = (last_seq + last_step) & 0xFFFF_FFFF
            if resp.seq != expected:
                stats["seq_gaps"] += 1  # type: ignore[operator]
                print(f"  [FAIL] seq 不连续: 期望 {expected}, 实际 {resp.seq}")
        last_seq = resp.seq
        last_step = resp.count if resp.mode in (int(Mode.RAW), int(Mode.BYTES)) else 0
        return resp, elapsed_ms

    print("[1] probe 空 payload 闭环")
    resp, ms = send(b"")
    if resp is not None and hasattr(resp, "values"):
        print(f"  seq={resp.seq} mode={resp.mode} count={resp.count} 耗时={ms:.1f}ms")

    print("[2] raw count=100 最大应答帧（426 字节，按 64 字节分包）")
    resp, ms = send(encode_request_payload(Mode.RAW, 100))
    if resp is not None and hasattr(resp, "values"):
        print(f"  seq={resp.seq} count={resp.count} 帧长={20 + 6 + 4 * resp.count}B 耗时={ms:.1f}ms")

    print("[3] 连续 20 帧 raw count=100，校验 CRC 与 seq 连续性")
    batch_ms = 0.0
    batch_bytes = 0
    for _ in range(20):
        resp, ms = send(encode_request_payload(Mode.RAW, 100))
        batch_ms += ms
        if resp is not None and hasattr(resp, "values"):
            batch_bytes += 20 + 6 + 4 * resp.count
    clock_note = "实测" if link.is_hardware else "按 10ms 节拍折算"
    print(f"  成功帧 20 帧, 应答 {batch_bytes}B, 累计耗时 {batch_ms:.0f}ms, {clock_note} {batch_bytes / (batch_ms / 1000.0) / 1024:.1f} kB/s")

    print("[4] 突发 12 帧连续写入，观察发送 FIFO 整帧拒收")
    burst_requests = [build_frame(encode_request_payload(Mode.RAW, 100)) for _ in range(12)]
    burst_ok, burst_bad = link.burst(burst_requests)
    stats["burst"] = {"sent": len(burst_requests), "ok": burst_ok, "bad": burst_bad}
    rejected = link.device.rejected if link.device is not None else 0
    print(f"  成功应答 {burst_ok}/{len(burst_requests)} 帧, 坏帧 {burst_bad}, 发送 FIFO 整帧拒收 {rejected} 帧")

    print("[5] 非法参数帧（count=0）错误闭环")
    send(bytes((Mode.RAW, 0)), expect_error=True)

    return stats


def main(argv: list[str] | None = None) -> int:
    """解析参数、建立闭环链路并打印汇总结果。"""
    parser = argparse.ArgumentParser(description="USB CDC 虚拟串口闭环收发测试")
    parser.add_argument(
        "--port",
        default=None,
        help="真机 CDC 串口名，例如 COM7；不传则运行主机侧虚拟 CDC 环回",
    )
    args = parser.parse_args(argv)

    mode_name = f"真机 CDC 闭环 ({args.port})" if args.port else "主机侧虚拟 CDC 环回（按固件参数建模）"
    print(f"模式: {mode_name}")
    link = CdcLink(args.port)
    try:
        stats = run_suite(link)
    finally:
        link.close()

    print("--- 汇总 ---")
    for key in ("sent", "ok", "errors", "timeouts", "seq_gaps", "reply_bytes"):
        print(f"{key}={stats[key]}")
    elapsed_ms = float(stats["elapsed_ms"])
    print(f"累计应答耗时={elapsed_ms:.1f}ms")
    if link.device is not None:
        print(
            f"虚拟设备计数: rx_bytes={link.device.rx_bytes} tx_bytes={link.device.tx_bytes} "
            f"rx_dropped={link.device.rx_dropped} tx_dropped={link.device.tx_dropped} "
            f"rejected={link.device.rejected} bad_frames={link.device.bad_frames}"
        )
    ok = (
        int(stats["sent"]) == int(stats["ok"])
        and int(stats["errors"]) == 0
        and int(stats["timeouts"]) == 0
        and int(stats["seq_gaps"]) == 0
    )
    print("结论: 闭环通过" if ok else "结论: 闭环存在丢帧或校验错误")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
