"""STM32F407 硬件 RNG 的 HEX 帧协议编解码。

帧格式（与固件 Middleware/Command/cmd_user_hex.h 一致）::

    55 AA | cmd(1)=0x01 | func(1) | len(2,BE) | timestamp(8,BE)
          | payload | CRC32(4,BE) | FF FE

CRC32 覆盖 cmd 到 payload 末尾，多项式 0xEDB88320、初值 0xFFFFFFFF、末异或。

请求 payload: ``mode(1) count(1) [params...]``；空 payload 等价于 RAW + count=1，
供上位机自动发现串口时探测。
回应 payload: ``seq(4,BE) mode(1) count(1) values(4*count,BE)``。
浮点数以 IEEE754 单精度位模式承载于 u32，所有多字节数值均为大端序。
CRC32 覆盖 cmd 到 payload 末尾，帧头与帧尾不参与计算；take_frame 按帧头定位
并依据长度字段截取整帧，校验失败时消耗坏帧以便继续同步下一帧。
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum
from typing import Iterable

HEADER = b"\x55\xAA"
FOOTER = b"\xFF\xFE"

CMD_RNG = 0x01
FUNC_REQUEST = 0x00
FUNC_ERROR = 0x01
FUNC_DATA = 0x02

MAX_PAYLOAD = 4084
MAX_COUNT = 100
FRAME_OVERHEAD = 20  # 2 + 1 + 1 + 2 + 8 + 4 + 2

# 固件错误码（Middleware/Command/cmd_config.h）
ERROR_DATA_LENGTH = 0x02
ERROR_PARAM = 0x03
ERROR_UNKNOWN_CMD = 0x04
ERROR_RNG = 0x06


class ProtocolError(RuntimeError):
    """HEX 帧校验、解析或参数编码失败。"""


class Mode(IntEnum):
    """固件支持的随机数模式。"""

    RAW = 0x00
    UNIFORM_INT = 0x01
    UNIFORM_F32 = 0x02
    NORMAL = 0x03
    EXPONENTIAL = 0x04
    BERNOULLI = 0x05
    BYTES = 0x06
    DMA_STATUS = 0x7E
    STATUS = 0x7F

    @classmethod
    def parse(cls, name: str) -> "Mode":
        """把命令行模式名解析为 Mode 成员。

        忽略大小写与首尾空白，支持下划线、连字符及常见缩写。

        :param name: 模式名，例如 raw、uniform_int、dma-status
        :return: 对应的 Mode 枚举值
        :raises ValueError: 模式名不在别名表中
        """
        key = name.strip().lower().replace("-", "_")
        aliases = {
            "raw": cls.RAW,
            "uniform_int": cls.UNIFORM_INT,
            "uniformint": cls.UNIFORM_INT,
            "uint": cls.UNIFORM_INT,
            "uniform_f32": cls.UNIFORM_F32,
            "uniformf32": cls.UNIFORM_F32,
            "uf32": cls.UNIFORM_F32,
            "normal": cls.NORMAL,
            "gauss": cls.NORMAL,
            "exponential": cls.EXPONENTIAL,
            "exp": cls.EXPONENTIAL,
            "bernoulli": cls.BERNOULLI,
            "bern": cls.BERNOULLI,
            "bytes": cls.BYTES,
            "dma_status": cls.DMA_STATUS,
            "dmastatus": cls.DMA_STATUS,
            "dma": cls.DMA_STATUS,
            "status": cls.STATUS,
        }
        if key not in aliases:
            raise ValueError(f"未知模式: {name}")
        return aliases[key]


def _make_crc_table() -> tuple[int, ...]:
    """预生成 256 项 CRC32 查找表，避免逐位计算带来的帧解析开销。"""
    table = []
    for byte in range(256):
        crc = byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB8_8320 if crc & 1 else 0)
        table.append(crc)
    return tuple(table)


_CRC_TABLE = _make_crc_table()


def crc32(data: bytes | bytearray | memoryview) -> int:
    """与固件一致的 CRC32（多项式 0xEDB88320，初值 0xFFFFFFFF，末异或）。

    :param data: 待校验字节序列，对应 HEX 帧中 cmd 到 payload 末尾的部分
    :return: 32 位无符号 CRC 值
    """
    crc = 0xFFFF_FFFF
    for byte in data:
        crc = (crc >> 8) ^ _CRC_TABLE[(crc ^ byte) & 0xFF]
    return crc ^ 0xFFFF_FFFF


def encode_u32(value: int) -> bytes:
    """将 u32 编码为大端 4 字节。

    :param value: 0..0xFFFF_FFFF 范围内的整数
    :return: 大端 4 字节
    :raises ValueError: value 超出 u32 范围
    """
    if not 0 <= value <= 0xFFFF_FFFF:
        raise ValueError(f"u32 超出范围: {value}")
    return struct.pack(">I", value)


def encode_f32(value: float) -> bytes:
    """将 Python float 转为 IEEE754 单精度大端位模式。

    打包后再解包比对原值，拒绝舍入后失真的双精度输入，避免固件收到
    与调用者预期不同的参数。

    :param value: 可用单精度精确表示的浮点数
    :return: 大端 4 字节位模式
    :raises ValueError: 舍入后与原值不等
    :raises OverflowError: 数值超出单精度表示范围
    """
    packed = struct.pack(">f", value)
    result = struct.unpack(">f", packed)[0]
    if value != result:
        raise ValueError(f"浮点值无法用单精度表示: {value}")
    return packed


def decode_f32(word: int) -> float:
    """将 IEEE754 单精度 u32 位模式解码为 float。

    :param word: 承载单精度位模式的 32 位无符号整数
    :return: 解码后的 Python float
    """
    return struct.unpack(">f", struct.pack(">I", word & 0xFFFF_FFFF))[0]


def build_frame(
    payload: bytes | bytearray = b"",
    timestamp_ms: int = 0,
    func: int = FUNC_REQUEST,
) -> bytes:
    """构造完整 HEX 请求/应答帧。

    CRC32 只覆盖 cmd 到 payload 末尾的 body 部分，帧头与帧尾不参与计算。

    :param payload: 应用数据（请求时为 mode + count + params）
    :param timestamp_ms: 8 字节大端时间戳（毫秒）
    :param func: 功能码，默认 FUNC_REQUEST；模拟设备应答时可传 FUNC_DATA
    :return: 含帧头、CRC32 与帧尾的完整帧字节串
    :raises ProtocolError: payload 超过 MAX_PAYLOAD 或 timestamp_ms 超出 u64 范围
    """
    if len(payload) > MAX_PAYLOAD:
        raise ProtocolError(f"payload 过长: {len(payload)} > {MAX_PAYLOAD}")
    if not 0 <= timestamp_ms <= 0xFFFF_FFFF_FFFF_FFFF:
        raise ProtocolError(f"timestamp_ms 超出 u64 范围: {timestamp_ms}")

    body = (
        bytes((CMD_RNG, func))
        + struct.pack(">H", len(payload))
        + struct.pack(">Q", timestamp_ms)
        + bytes(payload)
    )
    return HEADER + body + encode_u32(crc32(body)) + FOOTER


def encode_request_payload(mode: Mode, count: int, *params: object) -> bytes:
    """编码请求 payload, mode(1) count(1) [params...]。

    参数形式随模式而定。
      * RAW / BYTES / STATUS / DMA_STATUS: 无
      * UNIFORM_INT: min(u32), max(u32)
      * UNIFORM_F32 / NORMAL: a(f32), b(f32)
      * EXPONENTIAL: lambda(f32)
      * BERNOULLI: p(f32)

    :param mode: 固件模式，Mode 成员或其整数值
    :param count: 请求个数，须在 1..MAX_COUNT 内
    :param params: 各模式所需的附加参数，形式见上文
    :return: 编码后的请求 payload
    :raises ProtocolError: count 越界、模式不接受参数或参数个数与边界不合法
    :raises ValueError: mode 不是有效的 Mode 值
    """
    mode = Mode(mode)
    if not 1 <= count <= MAX_COUNT:
        raise ProtocolError(f"count 须在 1..{MAX_COUNT} 内: {count}")

    out = bytearray((int(mode), count))
    if mode in (Mode.RAW, Mode.BYTES, Mode.STATUS, Mode.DMA_STATUS):
        if params:
            raise ProtocolError(f"模式 {mode.name} 不接受参数")
    elif mode == Mode.UNIFORM_INT:
        if len(params) != 2:
            raise ProtocolError("UNIFORM_INT 需要 min, max 两个参数")
        lo, hi = int(params[0]), int(params[1])
        if lo > hi:
            raise ProtocolError("UNIFORM_INT 的 min 不能大于 max")
        out += encode_u32(lo) + encode_u32(hi)
    elif mode in (Mode.UNIFORM_F32, Mode.NORMAL):
        if len(params) != 2:
            raise ProtocolError(f"{mode.name} 需要两个浮点参数")
        a, b = float(params[0]), float(params[1])
        if mode == Mode.UNIFORM_F32 and b <= a:
            raise ProtocolError("UNIFORM_F32 的 b 须大于 a")
        if mode == Mode.NORMAL and b <= 0.0:
            raise ProtocolError("NORMAL 的 sigma 须大于 0")
        out += encode_f32(a) + encode_f32(b)
    elif mode == Mode.EXPONENTIAL:
        if len(params) != 1:
            raise ProtocolError("EXPONENTIAL 需要 lambda 参数")
        lam = float(params[0])
        if lam <= 0.0:
            raise ProtocolError("EXPONENTIAL 的 lambda 须大于 0")
        out += encode_f32(lam)
    elif mode == Mode.BERNOULLI:
        if len(params) != 1:
            raise ProtocolError("BERNOULLI 需要 p 参数")
        p = float(params[0])
        if not 0.0 <= p <= 1.0:
            raise ProtocolError("BERNOULLI 的 p 须在 [0, 1] 内")
        out += encode_f32(p)
    return bytes(out)


@dataclass(frozen=True)
class Frame:
    """解码后的 HEX 帧。

    func 为功能码，timestamp_ms 为帧内 8 字节大端毫秒时间戳，
    payload 为去除 CRC 与帧尾后的应用数据。
    """

    func: int
    timestamp_ms: int
    payload: bytes


@dataclass(frozen=True)
class RngResponse:
    """RNG 数据应答。

    seq 为固件递增的应答序号，mode 与 count 来自 payload，
    values 为按大端解析出的 u32 结果序列，长度为 count。
    """

    seq: int
    mode: int
    count: int
    values: tuple[int, ...]


def take_frame(buffer: bytearray) -> Frame | None:
    """从字节流缓冲中取出一整帧。

    会丢弃帧头之前的噪声；数据不足返回 ``None``，CRC 或帧尾错误抛出
    :class:`ProtocolError`（坏帧已被消耗，便于继续同步下一帧）。

    长度字段超过 MAX_PAYLOAD 时只推进 1 字节重新搜索帧头，避免把伪帧头
    之后的大段数据一次性吞掉。CRC32 覆盖 cmd 到 payload 末尾。

    :param buffer: 累积的串口接收缓冲，原地删除已消费字节
    :return: 校验通过的 Frame，或数据不足时的 None
    :raises ProtocolError: CRC 校验失败或帧尾不是 FF FE
    """
    while True:
        start = buffer.find(HEADER)
        if start < 0:
            if len(buffer) > 1:
                del buffer[:-1]
            return None
        if start > 0:
            del buffer[:start]
        if len(buffer) < 6:
            return None

        length = struct.unpack_from(">H", buffer, 4)[0]
        if length > MAX_PAYLOAD:
            del buffer[:1]
            continue
        total = FRAME_OVERHEAD + length
        if len(buffer) < total:
            return None

        frame = bytes(buffer[:total])
        del buffer[:total]
        body = frame[2 : 14 + length]
        expected = crc32(body)
        received = struct.unpack_from(">I", frame, 14 + length)[0]
        if expected != received:
            raise ProtocolError(f"CRC 校验失败: 期望 0x{expected:08X}, 实际 0x{received:08X}")
        if frame[18 + length : 20 + length] != FOOTER:
            raise ProtocolError("帧尾不是 FF FE")

        return Frame(
            func=frame[3],
            timestamp_ms=struct.unpack_from(">Q", frame, 6)[0],
            payload=frame[14 : 14 + length],
        )


def parse_rng_response(frame: Frame) -> RngResponse:
    """解析 RNG 数据应答，固件错误帧会转为 :class:`ProtocolError`。

    :param frame: 已通过 CRC 与帧尾校验的 HEX 帧
    :return: 解析出的 RngResponse
    :raises ProtocolError: 错误帧、非数据帧、模式未知或 payload 长度与 count 不符
    """
    if frame.func == FUNC_ERROR:
        code = frame.payload[0] if frame.payload else 0
        raise ProtocolError(f"固件返回错误码 0x{code:02X}")
    if frame.func != FUNC_DATA:
        raise ProtocolError(f"非数据应答 func=0x{frame.func:02X}")
    if len(frame.payload) < 6:
        raise ProtocolError("应答 payload 长度不足")

    seq, mode, count = struct.unpack_from(">IBB", frame.payload, 0)
    try:
        Mode(mode)
    except ValueError as exc:
        raise ProtocolError(f"应答中包含未知模式 0x{mode:02X}") from exc

    expected_len = 6 + 4 * count
    if len(frame.payload) != expected_len:
        raise ProtocolError(f"应答 payload 长度不符: 期望 {expected_len}, 实际 {len(frame.payload)}")
    values = struct.unpack_from(f">{count}I", frame.payload, 6)
    return RngResponse(seq=seq, mode=mode, count=count, values=values)


def values_to_bytes(values: Iterable[int]) -> bytes:
    """将 u32 输出序列按大端字节序拼接为原始字节流。

    :param values: u32 整数序列
    :return: 长度为 4 倍元素个数的 bytes
    :raises ValueError: 序列中存在超出 u32 范围的值
    """
    return b"".join(encode_u32(v) for v in values)
