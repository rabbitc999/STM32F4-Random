"""STM32F407 硬件 RNG Python 库。

通过 USART1 @ 460800 的 HEX 协议读取片内硬件随机数，并提供基于真随机熵的
各类派生分布。库函数与工程 RustCLI、固件命令协议完全兼容。

快速用法::

    from PythonLib import Stm32RngClient, DerivedRng

    with Stm32RngClient() as dev:          # 自动探测串口
        print(dev.raw(4))                  # 原始硬件 u32
        print(dev.normal(0.0, 1.0, 3))     # 固件正态分布
        print(dev.dma_status())            # DMA 吞吐统计
        rng = DerivedRng(dev)
        print(rng.poisson(5.0, size=10))   # 派生泊松分布
        print(rng.uuid4(size=2))           # UUID v4

无 pyserial 时 Windows 下自动回退到 ctypes + Win32 API；未检测到 STM32 时
自动回退到操作系统熵源（Windows BCryptGenRandom 或 os.urandom/secrets），
输出中标明当前熵源，全程不做确定性伪随机回退。

导出接口按职责分层，serial_transport 负责串口字节流，protocol 负责 HEX 帧与
CRC32，client 负责自动探测与分块请求，system_entropy 与 system_client 负责
系统熵源回退，entropy 与 distributions 负责派生分布，__main__ 提供与 RustCLI
命令对齐的入口。
"""

from .client import (
    DEFAULT_BAUDRATES,
    DMA_STATUS_FIELDS,
    STATUS_FIELDS,
    ProbeResult,
    Stm32RngClient,
    Stm32RngError,
)
from .distributions import (
    DerivedRng,
    beta,
    binomial,
    cauchy,
    chi_squared,
    discrete,
    gamma,
    geometric,
    lognormal,
    pareto,
    poisson,
    sample,
    shuffle,
    token,
    uuid4,
    weibull,
)
from .entropy import HardwareEntropySource, SystemEntropySource
from .system_client import SystemRngClient
from .system_entropy import SystemEntropyError, backend_name, system_random_bytes
from .protocol import (
    CMD_RNG,
    FOOTER,
    HEADER,
    MAX_COUNT,
    MAX_PAYLOAD,
    FUNC_DATA,
    FUNC_ERROR,
    FUNC_REQUEST,
    Frame,
    Mode,
    ProtocolError,
    RngResponse,
    build_frame,
    crc32,
    decode_f32,
    encode_f32,
    encode_request_payload,
    encode_u32,
    parse_rng_response,
    take_frame,
    values_to_bytes,
)
from .serial_transport import PortInfo, SerialTransport, enumerate_ports

__version__ = "0.1.0"

__all__ = [
    "__version__",
    "Stm32RngClient",
    "Stm32RngError",
    "ProbeResult",
    "DerivedRng",
    "HardwareEntropySource",
    "SystemEntropySource",
    "SystemRngClient",
    "SystemEntropyError",
    "backend_name",
    "system_random_bytes",
    "SerialTransport",
    "PortInfo",
    "enumerate_ports",
    "DEFAULT_BAUDRATES",
    "STATUS_FIELDS",
    "DMA_STATUS_FIELDS",
    "Mode",
    "Frame",
    "RngResponse",
    "ProtocolError",
    "HEADER",
    "FOOTER",
    "CMD_RNG",
    "FUNC_REQUEST",
    "FUNC_ERROR",
    "FUNC_DATA",
    "MAX_PAYLOAD",
    "MAX_COUNT",
    "crc32",
    "build_frame",
    "encode_request_payload",
    "take_frame",
    "parse_rng_response",
    "encode_u32",
    "encode_f32",
    "decode_f32",
    "values_to_bytes",
    "beta",
    "binomial",
    "cauchy",
    "chi_squared",
    "discrete",
    "gamma",
    "geometric",
    "lognormal",
    "pareto",
    "poisson",
    "sample",
    "shuffle",
    "token",
    "uuid4",
    "weibull",
]
