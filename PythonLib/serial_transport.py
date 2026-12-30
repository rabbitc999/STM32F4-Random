"""串口枚举、自动探测与底层字节传输。

优先使用 pyserial；若环境未安装 pyserial，在 Windows 上自动回退到标准库
ctypes + Win32 API，保证库在离线环境也可直接使用。

Win32 回退路径调用 CreateFileW、GetCommState、SetCommState、SetCommTimeouts
与 ReadFile/WriteFile，保持 8N1 无流控的同步 IO 行为；非 Windows 且缺少
pyserial 时打开串口会抛 RuntimeError。
"""

from __future__ import annotations

import glob
import sys
from dataclasses import dataclass

try:
    import serial as _pyserial
except ImportError:  # pragma: no cover - 取决于运行环境
    _pyserial = None


@dataclass(frozen=True)
class PortInfo:
    """枚举到的串口信息。

    name 为打开串口时使用的端口名，device_path 为内核设备路径，
    is_bluetooth 标记 BTHENUM/BTHMODEM 蓝牙虚拟串口。
    """

    name: str
    is_bluetooth: bool = False
    device_path: str = ""


def enumerate_ports() -> list[PortInfo]:
    """枚举系统串口；Windows 下根据内核设备名标记蓝牙虚拟串口。

    蓝牙 BTHENUM 虚拟串口打开时可能长时间挂起，默认自动发现会跳过它们。

    :return: 按 COM 号或 glob 路径排序后的 PortInfo 列表
    """
    if sys.platform == "win32":
        return _enumerate_win32_ports()
    ports: list[PortInfo] = []
    for pattern in ("/dev/ttyUSB*", "/dev/ttyACM*", "/dev/serial/by-id/*"):
        for path in sorted(glob.glob(pattern)):
            ports.append(PortInfo(name=path, device_path=path))
    return ports


def _enumerate_win32_ports() -> list[PortInfo]:
    """读取注册表的 SERIALCOMM 键枚举 COM 端口。

    内核设备路径含 BTHMODEM 时标记为蓝牙串口，结果按 COM 号升序排列；
    注册表不可读时返回空列表。

    :return: Windows 下的 PortInfo 列表
    """
    import winreg

    result: list[PortInfo] = []
    key_path = r"HARDWARE\DEVICEMAP\SERIALCOMM"
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, key_path) as key:
            index = 0
            while True:
                try:
                    device_path, name, _ = winreg.EnumValue(key, index)
                except OSError:
                    break
                index += 1
                if isinstance(name, str) and name.upper().startswith("COM"):
                    result.append(
                        PortInfo(
                            name=name,
                            is_bluetooth="BTHMODEM" in device_path.upper(),
                            device_path=device_path,
                        )
                    )
    except OSError:
        pass
    result.sort(key=lambda p: int(p.name[3:]) if p.name[3:].isdigit() else 9999)
    return result


class SerialTransport:
    """串口字节流传输（8N1，无流控）。

    :param port: 串口名，例如 COM7 或 /dev/ttyUSB0
    :param baudrate: 波特率，默认 460800
    :param timeout: 读超时（秒）
    :param write_timeout: 写超时（秒）
    """

    def __init__(
        self,
        port: str,
        baudrate: int = 460800,
        timeout: float = 0.8,
        write_timeout: float = 1.0,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.write_timeout = write_timeout
        self._handle: object = None

    @property
    def is_open(self) -> bool:
        """底层串口对象或句柄是否仍有效。"""
        return self._handle is not None

    @property
    def in_waiting(self) -> int:
        """当前接收缓冲区中的字节数。

        :return: 可读字节数，串口未打开时返回 0
        """
        if self._handle is None:
            return 0
        return int(getattr(self._handle, "in_waiting", 0) or 0)

    def open(self) -> None:
        """打开串口，已打开时直接返回。

        优先使用 pyserial 的 8N1 无流控配置；缺少 pyserial 且运行在 Windows
        下回退到 _Win32RawSerial，其余平台抛 RuntimeError。

        :raises RuntimeError: 未安装 pyserial 且系统不是 Windows
        :raises OSError: 底层串口打开或配置失败
        """
        if self._handle is not None:
            return
        if _pyserial is not None:
            self._handle = _pyserial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=_pyserial.EIGHTBITS,
                parity=_pyserial.PARITY_NONE,
                stopbits=_pyserial.STOPBITS_ONE,
                timeout=self.timeout,
                write_timeout=self.write_timeout,
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
            )
        elif sys.platform == "win32":
            self._handle = _Win32RawSerial(
                self.port, self.baudrate, self.timeout, self.write_timeout
            )
        else:
            raise RuntimeError("未安装 pyserial，无法打开串口")

    def close(self) -> None:
        """关闭底层串口并清空句柄，可重复调用。"""
        if self._handle is not None:
            self._handle.close()
            self._handle = None

    def write(self, data: bytes) -> int:
        """写入完整帧字节串。

        :param data: 待发送的字节串
        :return: 实际写入的字节数
        :raises RuntimeError: 串口未打开
        :raises OSError: 底层写操作失败
        """
        if self._handle is None:
            raise RuntimeError("串口未打开")
        return int(self._handle.write(data))

    def read(self, size: int = 1) -> bytes:
        """从串口读取最多 size 字节。

        :param size: 期望读取的字节数
        :return: 本次实际读到的字节串，可能短于 size
        :raises RuntimeError: 串口未打开
        :raises OSError: 底层读操作失败
        """
        if self._handle is None:
            raise RuntimeError("串口未打开")
        return bytes(self._handle.read(size))

    def reset_input_buffer(self) -> None:
        """丢弃接收缓冲中的残留字节，避免旧应答混入当前帧。"""
        if self._handle is None:
            return
        if hasattr(self._handle, "reset_input_buffer"):
            self._handle.reset_input_buffer()
        elif hasattr(self._handle, "purge_rx"):
            self._handle.purge_rx()

    def set_timeout(self, seconds: float) -> None:
        """动态调整底层读超时（秒），用于单帧剩余 deadline 控制。

        同步更新实例属性与底层句柄，调用方在每次读之前按剩余时间缩小超时。
        """
        self.timeout = seconds
        if self._handle is None:
            return
        if hasattr(self._handle, "timeout"):
            self._handle.timeout = seconds
        elif hasattr(self._handle, "set_timeout"):
            self._handle.set_timeout(seconds)

    def __enter__(self) -> "SerialTransport":
        """进入上下文并打开串口。"""
        self.open()
        return self

    def __exit__(self, *_exc: object) -> None:
        """退出上下文并关闭串口。"""
        self.close()


class _Win32RawSerial:
    """无 pyserial 时的 Windows 串口最小实现（标准库 ctypes）。

    通过 Win32 DCB 配置 8N1 无流控，并关闭 DTR 与 RTS，避免打开串口时
    拉住开发板复位线路。
    """

    def __init__(
        self, port: str, baudrate: int, timeout: float, write_timeout: float
    ) -> None:
        """配置 Win32 DCB 与通信超时并打开串口句柄。

        :param port: 串口名，例如 COM7
        :param baudrate: 波特率
        :param timeout: 读总超时（秒）
        :param write_timeout: 写总超时（秒）
        :raises OSError: CreateFileW、GetCommState 或 SetCommState 失败
        """
        import ctypes
        from ctypes import wintypes

        self._ctypes = ctypes
        self._wintypes = wintypes
        kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self._kernel32 = kernel32

        kernel32.CreateFileW.argtypes = [
            wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
            wintypes.LPVOID, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
        ]
        kernel32.CreateFileW.restype = wintypes.HANDLE
        kernel32.WriteFile.argtypes = [
            wintypes.HANDLE, wintypes.LPCVOID, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID,
        ]
        kernel32.WriteFile.restype = wintypes.BOOL
        kernel32.ReadFile.argtypes = [
            wintypes.HANDLE, wintypes.LPVOID, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID,
        ]
        kernel32.ReadFile.restype = wintypes.BOOL
        kernel32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(_DCB)]
        kernel32.SetCommState.restype = wintypes.BOOL
        kernel32.GetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(_DCB)]
        kernel32.GetCommState.restype = wintypes.BOOL
        kernel32.SetCommTimeouts.argtypes = [
            wintypes.HANDLE, ctypes.POINTER(_COMMTIMEOUTS),
        ]
        kernel32.SetCommTimeouts.restype = wintypes.BOOL
        kernel32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]
        kernel32.PurgeComm.restype = wintypes.BOOL
        kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
        kernel32.CloseHandle.restype = wintypes.BOOL

        path = port if port.startswith("\\\\.\\") else f"\\\\.\\{port}"
        handle = kernel32.CreateFileW(
            path,
            0xC0000000,  # GENERIC_READ | GENERIC_WRITE
            0,
            None,
            3,  # OPEN_EXISTING
            0x80000000,  # FILE_FLAG_OVERLAPPED 不使用；普通同步 IO
            None,
        )
        if handle == wintypes.HANDLE(-1).value or not handle:
            raise OSError(f"无法打开串口 {port}, Win32 错误 {ctypes.get_last_error()}")
        self._handle = handle

        # 先读取当前 DCB 再改写波特率与流控位，保留设备其余默认配置；
        # DTR 与 RTS 关闭可避免打开串口时拉低开发板复位或 BOOT 控制线。
        dcb = _DCB()
        dcb.DCBlength = ctypes.sizeof(_DCB)
        if not kernel32.GetCommState(handle, ctypes.byref(dcb)):
            kernel32.CloseHandle(handle)
            raise OSError("GetCommState 失败")
        dcb.BaudRate = baudrate
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        dcb.fBinary = 1
        dcb.fParity = 0
        dcb.fOutxCtsFlow = 0
        dcb.fOutxDsrFlow = 0
        dcb.fDtrControl = 0  # DTR_CONTROL_DISABLE，避免拉住开发板复位
        dcb.fDsrSensitivity = 0
        dcb.fTXContinueOnXoff = 0
        dcb.fOutX = 0
        dcb.fInX = 0
        dcb.fErrorChar = 0
        dcb.fNull = 0
        dcb.fRtsControl = 0  # RTS_CONTROL_DISABLE
        dcb.fAbortOnError = 0
        if not kernel32.SetCommState(handle, ctypes.byref(dcb)):
            kernel32.CloseHandle(handle)
            raise OSError("SetCommState 失败")

        def ms_to_dword(seconds: float) -> int:
            return max(1, int(seconds * 1000))

        timeouts = _COMMTIMEOUTS(
            ReadIntervalTimeout=10,
            ReadTotalTimeoutMultiplier=0,
            ReadTotalTimeoutConstant=ms_to_dword(timeout),
            WriteTotalTimeoutMultiplier=0,
            WriteTotalTimeoutConstant=ms_to_dword(write_timeout),
        )
        self._set_timeouts(timeout, write_timeout)

    def _set_timeouts(self, timeout: float, write_timeout: float) -> None:
        """使用 Win32 COMMTIMEOUTS 配置读间隔与读写总超时。

        ReadIntervalTimeout 设为 10 ms，使 ReadFile 在帧内字节停顿后即可返回；
        总超时按毫秒取整且下限 1 ms，避免 0 值变成无限等待。
        """
        ctypes = self._ctypes

        def ms_to_dword(seconds: float) -> int:
            return max(1, int(seconds * 1000))

        timeouts = _COMMTIMEOUTS(
            ReadIntervalTimeout=10,
            ReadTotalTimeoutMultiplier=0,
            ReadTotalTimeoutConstant=ms_to_dword(timeout),
            WriteTotalTimeoutMultiplier=0,
            WriteTotalTimeoutConstant=ms_to_dword(write_timeout),
        )
        self._kernel32.SetCommTimeouts(self._handle, ctypes.byref(timeouts))

    def set_timeout(self, seconds: float) -> None:
        """更新读总超时，写超时保持 1.0 秒。"""
        self._set_timeouts(seconds, 1.0)

    def write(self, data: bytes) -> int:
        """调用 WriteFile 发送数据，失败时抛 OSError。"""
        written = self._wintypes.DWORD(0)
        if not self._kernel32.WriteFile(
            self._handle, data, len(data), self._ctypes.byref(written), None
        ):
            raise OSError(f"WriteFile 失败: {self._ctypes.get_last_error()}")
        return written.value

    def read(self, size: int = 1) -> bytes:
        """调用 ReadFile 读取最多 size 字节，返回实际读到的字节串。"""
        buf = (self._ctypes.c_ubyte * size)()
        got = self._wintypes.DWORD(0)
        if not self._kernel32.ReadFile(
            self._handle, buf, size, self._ctypes.byref(got), None
        ):
            raise OSError(f"ReadFile 失败: {self._ctypes.get_last_error()}")
        return bytes(buf[: got.value])

    def purge_rx(self) -> None:
        """调用 PurgeComm 清空接收队列，对应 PURGE_RXCLEAR。"""
        # PURGE_RXCLEAR = 0x0008
        self._kernel32.PurgeComm(self._handle, 0x0008)

    def close(self) -> None:
        """关闭 Win32 句柄并清空引用。"""
        if self._handle:
            self._kernel32.CloseHandle(self._handle)
            self._handle = None


def _build_dcb_type():  # pragma: no cover - 仅在无 pyserial 时使用
    """构造 Win32 DCB 与 COMMTIMEOUTS 的 ctypes 结构体定义。

    按位域声明 DCB 的控制标志，保证与 Win32 SDK 中的结构布局一致。

    :return: (_DCB 类型, _COMMTIMEOUTS 类型)
    """
    import ctypes
    from ctypes import wintypes

    class _DCB(ctypes.Structure):
        _fields_ = [
            ("DCBlength", wintypes.DWORD),
            ("BaudRate", wintypes.DWORD),
            ("fBinary", wintypes.DWORD, 1),
            ("fParity", wintypes.DWORD, 1),
            ("fOutxCtsFlow", wintypes.DWORD, 1),
            ("fOutxDsrFlow", wintypes.DWORD, 1),
            ("fDtrControl", wintypes.DWORD, 2),
            ("fDsrSensitivity", wintypes.DWORD, 1),
            ("fTXContinueOnXoff", wintypes.DWORD, 1),
            ("fOutX", wintypes.DWORD, 1),
            ("fInX", wintypes.DWORD, 1),
            ("fErrorChar", wintypes.DWORD, 1),
            ("fNull", wintypes.DWORD, 1),
            ("fRtsControl", wintypes.DWORD, 2),
            ("fAbortOnError", wintypes.DWORD, 1),
            ("fDummy2", wintypes.DWORD, 17),
            ("wReserved", wintypes.WORD),
            ("XonLim", wintypes.WORD),
            ("XoffLim", wintypes.WORD),
            ("ByteSize", ctypes.c_ubyte),
            ("Parity", ctypes.c_ubyte),
            ("StopBits", ctypes.c_ubyte),
            ("XonChar", ctypes.c_char),
            ("XoffChar", ctypes.c_char),
            ("ErrorChar", ctypes.c_char),
            ("EofChar", ctypes.c_char),
            ("EvtChar", ctypes.c_char),
            ("wReserved1", wintypes.WORD),
        ]

    class _COMMTIMEOUTS(ctypes.Structure):
        _fields_ = [
            ("ReadIntervalTimeout", wintypes.DWORD),
            ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
            ("ReadTotalTimeoutConstant", wintypes.DWORD),
            ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
            ("WriteTotalTimeoutConstant", wintypes.DWORD),
        ]

    return _DCB, _COMMTIMEOUTS


if sys.platform == "win32":
    _DCB, _COMMTIMEOUTS = _build_dcb_type()
