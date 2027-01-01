"""操作系统真随机熵源, Windows 使用 BCryptGenRandom, 其余平台使用 os.urandom 与 secrets。

系统熵源自底层硬件噪声与设备时序混熵, 经操作系统密码学算法扩展后输出,
属于 CSPRNG, 不是确定性伪随机算法。仅在未检测到 STM32 硬件 RNG 时作为回退,
并向命令行与库调用方标明当前熵源, 避免把系统熵输出误当作板子实测数据。
"""

from __future__ import annotations

import ctypes
import os
import secrets
import sys

BCRYPT_USE_SYSTEM_PREFERRED_RNG = 0x00000002
REFILL_BYTES = 400  # 100 个 u32, 与固件 RAW x100 帧批量对齐


class SystemEntropyError(RuntimeError):
    """操作系统熵源调用失败。"""


def _bcrypt_random_bytes(length: int) -> bytes | None:
    """在 Windows 上调用 BCryptGenRandom 获取随机字节。

    :param length: 所需字节数, 须为正整数
    :return: 成功返回 bytes, 非 Windows 或调用失败时返回 None
    """
    if sys.platform != "win32" or length <= 0:
        return None
    try:
        bcrypt = ctypes.WinDLL("bcrypt.dll")
        fn = bcrypt.BCryptGenRandom
        fn.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_ubyte),
            ctypes.c_ulong,
            ctypes.c_ulong,
        ]
        fn.restype = ctypes.c_long
        buf = (ctypes.c_ubyte * length)()
        status = fn(None, buf, length, BCRYPT_USE_SYSTEM_PREFERRED_RNG)
        if status != 0:
            return None
        return bytes(buf)
    except (AttributeError, OSError, ValueError):
        return None


def backend_name() -> str:
    """返回当前可用的系统熵源后端名, 用于输出标注与排障。

    :return: Windows BCryptGenRandom 或 os.urandom (secrets)
    """
    if sys.platform == "win32" and _bcrypt_random_bytes(1) is not None:
        return "Windows BCryptGenRandom"
    return "os.urandom (secrets)"


def system_random_bytes(length: int) -> bytes:
    """从操作系统熵源读取随机字节。

    Windows 优先走 BCryptGenRandom 的 BCRYPT_USE_SYSTEM_PREFERRED_RNG; 其他平台
    或 BCryptGenRandom 不可用时走 secrets.token_bytes, 其底层调用 os.urandom。
    全程不使用 random 模块, 也不设置任何固定种子。

    :param length: 所需字节数, 须为非负整数
    :return: 长度为 length 的 bytes
    :raises ValueError: length 为负
    :raises SystemEntropyError: 系统熵源读取失败
    """
    if length < 0:
        raise ValueError("字节长度不能为负")
    if length == 0:
        return b""

    data = _bcrypt_random_bytes(length)
    if data is not None:
        return data
    try:
        return secrets.token_bytes(length)
    except Exception:
        try:
            return os.urandom(length)
        except Exception as exc:
            raise SystemEntropyError(f"系统熵源读取失败: {exc}") from exc
