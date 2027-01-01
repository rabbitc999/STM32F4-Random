"""命令行入口, python -m PythonLib [选项] [命令] [参数...]。

与 RustCLI 的命令与参数保持一致，便于交叉验证。

选项解析与命令分派集中在 main 中，固件命令直接调用 Stm32RngClient，
派生命令经 DerivedRng 从固件 RAW 熵源取样；输出格式与 RustCLI 对齐，
便于两套实现交叉比对。
"""

from __future__ import annotations

import json
import sys
import time

from .client import DMA_STATUS_FIELDS, STATUS_FIELDS, Stm32RngClient, Stm32RngError
from .distributions import DerivedRng
from .system_client import SystemRngClient

_ACTIVE_SOURCE = "stm32"

USAGE = """STM32 硬件 RNG Python 库（USART1 460800 HEX 协议，自动探测串口）

用法: python -m PythonLib [选项] [命令] [参数...]

选项:
  -p, --port <PORT>        指定串口（如 COM7），默认自动探测
  -b, --baud <BAUD>        指定波特率（默认 460800；探测时依次试 460800/115200/9600）
  -t, --timeout <MS>       应答/探测超时（默认 800 ms）
  -n, --count <N>          生成个数 1..100（默认 1）
  -f, --format <FMT>       auto | hex | dec | f32 | bytes | json
  -q, --quiet              仅输出数值，省略状态信息
  --include-bt             自动探测时包含蓝牙虚拟串口（默认跳过）
  --no-fallback            检测不到 STM32 时直接报错，不回退系统熵源
  --system-entropy         跳过串口探测，直接使用操作系统熵源
  -h, --help               显示帮助
  -V, --version            显示版本

未检测到 STM32 时默认回退到操作系统 CSPRNG（Windows BCryptGenRandom 或
os.urandom/secrets），并在状态输出与 json 的 source 字段标明当前熵源。
status 与 dma-status 为板级诊断命令，系统熵源下不可用。

固件命令（缺省为 probe）:
  probe / discover / status / dma-status / raw / uniform-int MIN MAX
  uniform-f32 A B / normal MU SIGMA / exponential LAMBDA / bernoulli P
  bytes / stream TOTAL

派生命令（基于真随机熵）:
  poisson LAMBDA / binomial N P / geometric P / gamma SHAPE SCALE
  beta ALPHA BETA / chi-squared K (chisq) / lognormal MU SIGMA
  weibull SHAPE SCALE / cauchy X0 GAMMA / pareto XM ALPHA
  discrete W1 [W2...] / shuffle N / sample N K / uuid / token BYTES
"""


def _format_line(value: object, fmt: str) -> str:
    """按输出格式把单个值或列表渲染为一行文本。

    hex 将 u32 写成带 0x 前缀的 8 位十六进制，bytes 按大端拆为字节序列，
    浮点在 auto 与 f32 下输出 6 位小数；json 由 _print_values 单独处理。

    :param value: 待格式化的数值、字符串或列表
    :param fmt: 输出格式，取 auto、hex、dec、f32、bytes 或 json
    :return: 单行文本
    """
    if fmt == "json":
        return json.dumps(value)
    if isinstance(value, str):
        return value.encode("utf-8").hex() if fmt in ("hex", "bytes") else value
    if isinstance(value, list):
        if fmt == "hex":
            return " ".join(f"0x{v:08X}" for v in value)
        if fmt == "bytes":
            return " ".join(f"{b:02X}" for v in value for b in int(v).to_bytes(4, "big"))
        return " ".join(str(v) for v in value)
    if isinstance(value, int):
        if fmt == "hex":
            return f"0x{value:08X}"
        if fmt == "bytes":
            return " ".join(f"{b:02X}" for b in value.to_bytes(4, "big"))
        return str(value)
    if isinstance(value, float):
        if fmt == "hex":
            return f"0x{struct_f32_bits(value):016X}"
        if fmt == "bytes":
            return " ".join(f"{b:02X}" for b in struct_f32_bytes(value))
        return f"{value:.6f}"
    return str(value)


def struct_f32_bits(value: float) -> int:
    """把 Python float 转为 IEEE754 单精度大端 u32 位模式。

    :param value: 浮点数
    :return: 单精度位模式对应的无符号整数
    """
    import struct

    return struct.unpack(">I", struct.pack(">f", value))[0]


def struct_f32_bytes(value: float) -> bytes:
    """把 Python float 编码为 IEEE754 单精度大端字节串。

    :param value: 浮点数
    :return: 大端 4 字节
    """
    import struct

    return struct.pack(">f", value)


def _print_values(
    values: list[object], fmt: str, quiet: bool, mode: str, diagnostic: tuple[str, ...] | None
) -> None:
    """按格式输出一组结果，状态信息写到 stderr 以免污染数值流。

    json 模式输出包含 mode、count 与 values 的单个对象；诊断模式在
    quiet 为 False 时按 STATUS_FIELDS 或 DMA_STATUS_FIELDS 逐项展开。

    :param values: 待输出的值列表
    :param fmt: 输出格式
    :param quiet: 为 True 时仅输出数值
    :param mode: 写入 json 或状态行的模式名
    :param diagnostic: 诊断字段名序列，非 None 时按字段名展开输出
    """
    if fmt == "json":
        print(
            json.dumps(
                {
                    "mode": mode,
                    "source": _ACTIVE_SOURCE,
                    "count": len(values),
                    "values": values,
                },
                ensure_ascii=False,
            )
        )
        return
    if not quiet:
        if diagnostic is not None:
            for name, value in zip(diagnostic, values):
                print(f"{name} = 0x{int(value):08X} ({int(value)})")
            return
        print(f"mode={mode} count={len(values)}", file=sys.stderr)
    for value in values:
        print(_format_line(value, fmt))


def _f(args: list[str], index: int, name: str) -> float:
    """从位置参数中读取浮点数，缺失时抛 ValueError。

    :param args: 命令参数列表
    :param index: 参数下标
    :param name: 错误信息中显示的参数名
    :return: 转换后的浮点数
    :raises ValueError: 下标越界或字符串无法转换为 float
    """
    if index >= len(args):
        raise ValueError(f"缺少参数 {name}")
    return float(args[index])


def _i(args: list[str], index: int, name: str) -> int:
    """从位置参数中读取整数，缺失时抛 ValueError。

    :param args: 命令参数列表
    :param index: 参数下标
    :param name: 错误信息中显示的参数名
    :return: 转换后的整数
    :raises ValueError: 下标越界或字符串无法转换为 int
    """
    if index >= len(args):
        raise ValueError(f"缺少参数 {name}")
    return int(args[index])


def _open_client(opts: dict[str, object]) -> tuple[Stm32RngClient | SystemRngClient, str]:
    """按选项建立硬件会话或在未检测到板子时回退系统熵源。

    :param opts: 已解析的命令行选项字典
    :return: (客户端对象, 状态提示文本), 正常连接板子时提示为空
    :raises Stm32RngError: 指定 --no-fallback 且未检测到 STM32
    """
    if opts["system_entropy"]:
        dev = SystemRngClient()
        return dev, f"显式使用系统熵源: {dev.backend}"
    try:
        dev = Stm32RngClient(
            port=str(opts["port"]) if opts["port"] else None,
            baudrate=int(opts["baud"]),
            timeout=int(opts["timeout"]) / 1000.0,
            include_bt=bool(opts["include_bt"]),
        )
        return dev, ""
    except Stm32RngError as exc:
        if opts["no_fallback"]:
            raise
        fallback = SystemRngClient()
        return fallback, f"未检测到 STM32 ({exc})，回退系统熵源: {fallback.backend}"


def main(argv: list[str] | None = None) -> int:
    """解析选项与命令，连接设备并输出结果。

    :param argv: 命令行参数列表，None 时取 sys.argv[1:]
    :return: 进程退出码，正常完成为 0
    :raises ValueError: 选项、格式、个数或命令参数非法
    :raises RuntimeError: 设备探测、串口通信或应答校验失败
    :raises OSError: 串口打开或读写失败
    """
    from . import __version__

    global _ACTIVE_SOURCE
    args = list(sys.argv[1:] if argv is None else argv)
    opts: dict[str, object] = {
        "port": None,
        "baud": 460800,
        "timeout": 800,
        "count": 1,
        "format": "auto",
        "quiet": False,
        "include_bt": False,
        "no_fallback": False,
        "system_entropy": False,
    }
    positional: list[str] = []
    index = 0
    # 支持 --key=value 与 -k value 两种形式，数值选项先以字符串保存，
    # 扫描结束后统一转 int，保证参数顺序不影响解析。
    value_opts = {
        "-p": "port",
        "--port": "port",
        "-b": "baud",
        "--baud": "baud",
        "-t": "timeout",
        "--timeout": "timeout",
        "-n": "count",
        "--count": "count",
        "-f": "format",
        "--format": "format",
    }
    while index < len(args):
        token = args[index]
        if token in ("-h", "--help"):
            print(USAGE)
            return 0
        if token in ("-V", "--version"):
            print(f"stm32-rng-python {__version__}")
            return 0
        if token == "-q" or token == "--quiet":
            opts["quiet"] = True
            index += 1
            continue
        if token == "--include-bt":
            opts["include_bt"] = True
            index += 1
            continue
        if token == "--no-fallback":
            opts["no_fallback"] = True
            index += 1
            continue
        if token == "--system-entropy":
            opts["system_entropy"] = True
            index += 1
            continue
        if token.startswith("--") and "=" in token:
            key, value = token[2:].split("=", 1)
            if key in ("port", "baud", "timeout", "count", "format"):
                opts[key] = value
                index += 1
                continue
        if token in value_opts:
            if index + 1 >= len(args):
                raise ValueError(f"选项 {token} 缺少值")
            opts[value_opts[token]] = args[index + 1]
            index += 2
            continue
        positional.append(token)
        index += 1

    for key in ("baud", "timeout", "count"):
        opts[key] = int(opts[key])  # type: ignore[arg-type]
    fmt = str(opts["format"]).lower()
    if fmt not in ("auto", "hex", "dec", "f32", "bytes", "json"):
        raise ValueError(f"未知输出格式: {fmt}")
    opts["format"] = fmt
    count = int(opts["count"])
    if not 1 <= count <= 100:
        raise ValueError("count 须在 1..100 内")

    command = positional[0] if positional else "probe"
    cmd_args = positional[1:]

    # discover 单独处理，因为它需要列出所有候选设备而不建立长连接。
    if command == "discover":
        client = Stm32RngClient(
            port=str(opts["port"]) if opts["port"] else None,
            baudrate=int(opts["baud"]),
            timeout=int(opts["timeout"]) / 1000.0,
        )
        try:
            for result in client.discover():
                print(f"{result.port} @ {result.baudrate} seq={result.seq} value=0x{result.value:08X}")
        finally:
            client.close()
        return 0

    dev, notice = _open_client(opts)
    _ACTIVE_SOURCE = dev.source_tag
    with dev:
        if not opts["quiet"]:
            if notice:
                print(notice, file=sys.stderr)
            else:
                print(f"已连接 {dev.port} @ {dev.baudrate} baud", file=sys.stderr)
        out_fmt = "dec" if fmt == "auto" else fmt
        derived = DerivedRng(dev)

        # 固件模式
        if command == "probe":
            _print_values([dev.probe()], "hex" if fmt == "auto" else fmt, True, "probe", None)
        elif command == "status":
            data = dev.status()
            _print_values(list(data.values()), out_fmt, True, "status", STATUS_FIELDS)
        elif command in ("dma-status", "dma_status", "dma"):
            data = dev.dma_status()
            _print_values(
                list(data.values()), out_fmt, True, "dma_status", DMA_STATUS_FIELDS
            )
        elif command == "raw":
            _print_values(
                dev.raw(count), "hex" if fmt == "auto" else out_fmt, bool(opts["quiet"]), "raw", None
            )
        elif command in ("uniform-int", "uniform_int", "uint"):
            _print_values(
                dev.uniform_int(_i(cmd_args, 0, "min"), _i(cmd_args, 1, "max"), count),
                out_fmt, bool(opts["quiet"]), "uniform_int", None,
            )
        elif command in ("uniform-f32", "uniform_f32", "uf32"):
            _print_values(
                dev.uniform_f32(_f(cmd_args, 0, "a"), _f(cmd_args, 1, "b"), count),
                out_fmt, bool(opts["quiet"]), "uniform_f32", None,
            )
        elif command == "normal":
            _print_values(
                dev.normal(_f(cmd_args, 0, "mu"), _f(cmd_args, 1, "sigma"), count),
                out_fmt, bool(opts["quiet"]), "normal", None,
            )
        elif command in ("exponential", "exp"):
            _print_values(
                dev.exponential(_f(cmd_args, 0, "lambda"), count),
                out_fmt, bool(opts["quiet"]), "exponential", None,
            )
        elif command in ("bernoulli", "bern"):
            _print_values(
                dev.bernoulli(_f(cmd_args, 0, "p"), count),
                out_fmt, bool(opts["quiet"]), "bernoulli", None,
            )
        elif command == "bytes":
            raw = dev.random_bytes(count)
            values = list(int.from_bytes(raw[i : i + 4], "big") for i in range(0, len(raw), 4))
            _print_values(values, "bytes" if out_fmt == "auto" else out_fmt, bool(opts["quiet"]), "bytes", None)
        elif command == "stream":
            total = _i(cmd_args, 0, "total")
            started = time.monotonic()
            values = dev.stream(total)
            elapsed = time.monotonic() - started
            _print_values(values, out_fmt, True, "stream", None)
            if not opts["quiet"]:
                print(
                    f"总字节={4 * len(values)} 耗时={elapsed:.3f}s "
                    f"吞吐={4 * len(values) / max(elapsed, 1e-6) / 1024:.1f} kB/s",
                    file=sys.stderr,
                )
        # 派生模式
        elif command == "poisson":
            _print_values(derived.poisson(_f(cmd_args, 0, "lambda"), count), out_fmt, bool(opts["quiet"]), command, None)
        elif command == "binomial":
            _print_values(derived.binomial(_i(cmd_args, 0, "n"), _f(cmd_args, 1, "p"), count), out_fmt, bool(opts["quiet"]), command, None)
        elif command in ("geometric", "geom"):
            _print_values(derived.geometric(_f(cmd_args, 0, "p"), count), out_fmt, bool(opts["quiet"]), "geometric", None)
        elif command == "gamma":
            _print_values(derived.gamma(_f(cmd_args, 0, "shape"), _f(cmd_args, 1, "scale"), count), out_fmt, bool(opts["quiet"]), command, None)
        elif command == "beta":
            _print_values(derived.beta(_f(cmd_args, 0, "alpha"), _f(cmd_args, 1, "beta"), count), out_fmt, bool(opts["quiet"]), command, None)
        elif command in ("chi-squared", "chi_squared", "chisq"):
            _print_values(derived.chi_squared(_f(cmd_args, 0, "k"), count), out_fmt, bool(opts["quiet"]), "chi-squared", None)
        elif command in ("lognormal", "log-normal"):
            _print_values(derived.lognormal(_f(cmd_args, 0, "mu"), _f(cmd_args, 1, "sigma"), count), out_fmt, bool(opts["quiet"]), "lognormal", None)
        elif command == "weibull":
            _print_values(derived.weibull(_f(cmd_args, 0, "shape"), _f(cmd_args, 1, "scale"), count), out_fmt, bool(opts["quiet"]), command, None)
        elif command == "cauchy":
            _print_values(derived.cauchy(_f(cmd_args, 0, "x0"), _f(cmd_args, 1, "gamma"), count), out_fmt, bool(opts["quiet"]), command, None)
        elif command == "pareto":
            _print_values(derived.pareto(_f(cmd_args, 0, "xm"), _f(cmd_args, 1, "alpha"), count), out_fmt, bool(opts["quiet"]), command, None)
        elif command == "discrete":
            if not cmd_args:
                raise ValueError("discrete 至少需要一个权重")
            _print_values(derived.discrete([float(w) for w in cmd_args], count), out_fmt, bool(opts["quiet"]), command, None)
        elif command == "shuffle":
            _print_values(derived.shuffle(_i(cmd_args, 0, "n"), count), out_fmt, bool(opts["quiet"]), command, None)
        elif command == "sample":
            _print_values(derived.sample(_i(cmd_args, 0, "n"), _i(cmd_args, 1, "k"), count), out_fmt, bool(opts["quiet"]), command, None)
        elif command == "uuid":
            _print_values(derived.uuid4(count), out_fmt, bool(opts["quiet"]), command, None)
        elif command == "token":
            _print_values(derived.token(_i(cmd_args, 0, "bytes"), count), out_fmt, bool(opts["quiet"]), command, None)
        else:
            raise ValueError(f"未知命令: {command}")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, RuntimeError, OSError) as exc:
        print(f"错误: {exc}", file=sys.stderr)
        sys.exit(1)
