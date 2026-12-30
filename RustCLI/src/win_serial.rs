//! Win32 串口封装，零外部依赖，直接调用 kernel32 / advapi32。
//! 使用同步 ReadFile + COMMTIMEOUTS 实现带超时的读写，不引入第三方 crate。

use std::ffi::c_void;
use std::os::windows::ffi::OsStrExt;
use std::ptr::{null, null_mut};

type Handle = *mut c_void;
type Dword = u32;

const INVALID_HANDLE_VALUE: Handle = !0usize as Handle;
const GENERIC_READ: Dword = 0x8000_0000;
const GENERIC_WRITE: Dword = 0x4000_0000;
const OPEN_EXISTING: Dword = 3;
const FILE_ATTRIBUTE_NORMAL: Dword = 0x80;
const KEY_READ: Dword = 0x0002_0019;
const PURGE_RXCLEAR: Dword = 0x0001;
const PURGE_TXCLEAR: Dword = 0x0002;

#[repr(C)]
#[derive(Clone, Copy)]
struct Dcb {
    dcb_length: Dword,
    baud_rate: Dword,
    flags: Dword,
    w_reserved: u16,
    xon_lim: u16,
    xoff_lim: u16,
    byte_size: u8,
    parity: u8,
    stop_bits: u8,
    xon_char: u8,
    xoff_char: u8,
    error_char: u8,
    eof_char: u8,
    evt_char: u8,
    w_reserved1: u16,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct CommTimeouts {
    read_interval_timeout: Dword,
    read_total_timeout_multiplier: Dword,
    read_total_timeout_constant: Dword,
    write_total_timeout_multiplier: Dword,
    write_total_timeout_constant: Dword,
}

#[link(name = "advapi32")]
extern "system" {
    fn CreateFileW(
        lp_file_name: *const u16,
        dw_desired_access: Dword,
        dw_share_mode: Dword,
        lp_security_attributes: *const c_void,
        dw_creation_disposition: Dword,
        dw_flags_and_attributes: Dword,
        h_template_file: Handle,
    ) -> Handle;
    fn CloseHandle(h_object: Handle) -> i32;
    fn GetCommState(h_file: Handle, lp_dcb: *mut Dcb) -> i32;
    fn SetCommState(h_file: Handle, lp_dcb: *const Dcb) -> i32;
    fn SetCommTimeouts(h_file: Handle, lp_comm_timeouts: *const CommTimeouts) -> i32;
    fn SetupComm(h_file: Handle, dw_in_queue: Dword, dw_out_queue: Dword) -> i32;
    fn PurgeComm(h_file: Handle, dw_flags: Dword) -> i32;
    fn ReadFile(
        h_file: Handle,
        lp_buffer: *mut u8,
        n_number_of_bytes_to_read: Dword,
        lp_number_of_bytes_read: *mut Dword,
        lp_overlapped: *mut c_void,
    ) -> i32;
    fn WriteFile(
        h_file: Handle,
        lp_buffer: *const u8,
        n_number_of_bytes_to_write: Dword,
        lp_number_of_bytes_written: *mut Dword,
        lp_overlapped: *mut c_void,
    ) -> i32;
    fn RegOpenKeyExW(
        h_key: Handle,
        lp_sub_key: *const u16,
        ul_options: Dword,
        sam_desired: Dword,
        ph_result: *mut Handle,
    ) -> i32;
    fn RegEnumValueW(
        h_key: Handle,
        dw_index: Dword,
        lp_value_name: *mut u16,
        lpcch_value_name: *mut Dword,
        lp_reserved: *mut Dword,
        lp_type: *mut Dword,
        lp_data: *mut u8,
        lpcb_data: *mut Dword,
    ) -> i32;
    fn RegCloseKey(h_key: Handle) -> i32;
}

/// 将 Rust 字符串转为带结尾 NUL 的 UTF-16 序列，供 Win32 W 系列接口使用。
fn to_wide(s: &str) -> Vec<u16> {
    use std::ffi::OsStr;
    OsStr::new(s)
        .encode_wide()
        .chain(std::iter::once(0))
        .collect()
}

/// 将 Win32 返回的 UTF-16 缓冲截到首个 NUL 并转为 String，非法码点替换为 U+FFFD。
fn from_wide(words: &[u16]) -> String {
    let len = words.iter().position(|&w| w == 0).unwrap_or(words.len());
    String::from_utf16_lossy(&words[..len])
}

/// 串口句柄封装。打开时配置 8N1、指定波特率与读超时，Drop 时关闭句柄。
/// `port` 接受 `COM7` 或 `7`；内部统一使用 `\\.\COM7` 命名空间绕过 DOS 设备名限制。
pub struct SerialPort {
    handle: Handle,
}

impl SerialPort {
    /// 打开串口并完成参数配置，成功后清空收发缓冲。
    /// 参数 `baud` 为波特率，`read_timeout_ms` 为 ReadFile 的总超时上限。
    /// 打开失败或配置失败返回 Err，已打开的句柄由 Drop 自动关闭。
    pub fn open(port: &str, baud: u32, read_timeout_ms: u32) -> Result<Self, String> {
        let name = normalize_port_name(port);
        let wide = to_wide(&name);
        let handle = unsafe {
            CreateFileW(
                wide.as_ptr(),
                GENERIC_READ | GENERIC_WRITE,
                0,
                null(),
                OPEN_EXISTING,
                FILE_ATTRIBUTE_NORMAL,
                null_mut(),
            )
        };
        if handle == INVALID_HANDLE_VALUE || handle.is_null() {
            return Err(format!("打开 {} 失败", name));
        }

        let mut serial = Self { handle };
        if let Err(err) = serial.configure(baud, read_timeout_ms) {
            return Err(format!("{} 配置失败: {}", name, err));
        }
        let _ = serial.clear_buffers();
        Ok(serial)
    }

    /// 读取当前 DCB 后设置波特率、8N1 与 DTR/RTS 控制位，并配置读写超时与队列大小。
    /// 参数 `baud` 为波特率，`read_timeout_ms` 为读总超时常量。
    /// GetCommState、SetCommState 或 SetCommTimeouts 失败时返回 Err。
    fn configure(&mut self, baud: u32, read_timeout_ms: u32) -> Result<(), String> {
        let mut dcb = Dcb {
            dcb_length: std::mem::size_of::<Dcb>() as Dword,
            ..unsafe { std::mem::zeroed() }
        };
        if unsafe { GetCommState(self.handle, &mut dcb) } == 0 {
            return Err("GetCommState 失败".into());
        }

        dcb.baud_rate = baud;
        dcb.byte_size = 8;
        dcb.parity = 0; // NONE
        dcb.stop_bits = 0; // ONE
        // fBinary=1；清除 fDtrControl/fRtsControl 位域，避免开发板一键下载电路被拉住复位
        dcb.flags = (dcb.flags & !((0x3 << 16) | (0x3 << 30))) | 0x1;

        if unsafe { SetCommState(self.handle, &dcb) } == 0 {
            return Err("SetCommState 失败".into());
        }

        // 读间隔 20 ms 与总超时 read_timeout_ms 共同限制 ReadFile 阻塞时长，写总超时 1000 ms
        let timeouts = CommTimeouts {
            read_interval_timeout: 20,
            read_total_timeout_multiplier: 0,
            read_total_timeout_constant: read_timeout_ms,
            write_total_timeout_multiplier: 0,
            write_total_timeout_constant: 1000,
        };
        if unsafe { SetCommTimeouts(self.handle, &timeouts) } == 0 {
            return Err("SetCommTimeouts 失败".into());
        }
        // 建议 4096 字节收发队列，SetupComm 失败不影响后续读写
        let _ = unsafe { SetupComm(self.handle, 4096, 4096) };
        Ok(())
    }

    /// 清空驱动层的收发缓冲，避免上一轮残留字节混入本次应答。
    /// PurgeComm 失败返回 Err。
    pub fn clear_buffers(&self) -> Result<(), String> {
        if unsafe { PurgeComm(self.handle, PURGE_RXCLEAR | PURGE_TXCLEAR) } == 0 {
            return Err("PurgeComm 失败".into());
        }
        Ok(())
    }

    /// 同步写入全部字节。
    /// 参数 `data` 为待发送帧；WriteFile 返回失败或实际写入长度不足时返回 Err。
    pub fn write_all(&self, data: &[u8]) -> Result<(), String> {
        let mut written: Dword = 0;
        let ok = unsafe {
            WriteFile(
                self.handle,
                data.as_ptr(),
                data.len() as Dword,
                &mut written,
                null_mut(),
            )
        };
        if ok == 0 || written as usize != data.len() {
            return Err(format!("WriteFile 写入 {} 字节失败", data.len()));
        }
        Ok(())
    }

    /// 同步读取一次串口数据，返回实际读到的字节数，超时返回 Ok(0)。
    /// 参数 `buf` 为接收缓冲；ReadFile 调用失败返回 Err。
    pub fn read_some(&self, buf: &mut [u8]) -> Result<usize, String> {
        let mut read: Dword = 0;
        let ok = unsafe {
            ReadFile(
                self.handle,
                buf.as_mut_ptr(),
                buf.len() as Dword,
                &mut read,
                null_mut(),
            )
        };
        if ok == 0 {
            return Err("ReadFile 失败".into());
        }
        Ok(read as usize)
    }
}

impl Drop for SerialPort {
    fn drop(&mut self) {
        unsafe {
            CloseHandle(self.handle);
        }
    }
}

/// 把 COM7 或 7 统一规范化为 Win32 设备路径 `\\.\COM7`。
fn normalize_port_name(port: &str) -> String {
    let upper = port.trim().to_ascii_uppercase();
    let number = upper.strip_prefix("COM").unwrap_or(&upper);
    format!(r"\\.\COM{}", number)
}

/// 串口信息，包含名称与是否为蓝牙虚拟串口（\Device\BthModem* / BTHENUM）。
#[derive(Debug, Clone)]
pub struct PortInfo {
    pub name: String,
    pub is_bluetooth: bool,
}

/// 从 HKLM\HARDWARE\DEVICEMAP\SERIALCOMM 枚举当前有效串口，按编号排序并去重。
/// 注册表值名是内核设备路径（如 \Device\Serial2、\Device\USBSER000、\Device\BthModem0），
/// 据此可识别蓝牙串口；蓝牙端口的 CreateFileW 可能长时间挂起，默认探测时跳过。
/// 若注册表不可读或没有有效条目则回退 COM1..COM32。
/// 返回按 COM 编号升序排列的候选端口列表。
pub fn enumerate_ports() -> Vec<PortInfo> {
    let hk_lm = 0x8000_0002usize as Handle;
    let sub_key = to_wide(r"HARDWARE\DEVICEMAP\SERIALCOMM");
    let mut key: Handle = null_mut();
    let mut ports = Vec::new();

    if unsafe { RegOpenKeyExW(hk_lm, sub_key.as_ptr(), 0, KEY_READ, &mut key) } == 0 {
        let mut index: Dword = 0;
        loop {
            let mut name_buf = [0u16; 128];
            let mut name_len = name_buf.len() as Dword;
            let mut data_buf = [0u16; 128];
            let mut data_len = (data_buf.len() * 2) as Dword;
            let mut value_type: Dword = 0;
            let ret = unsafe {
                RegEnumValueW(
                    key,
                    index,
                    name_buf.as_mut_ptr(),
                    &mut name_len,
                    null_mut(),
                    &mut value_type,
                    data_buf.as_mut_ptr().cast::<u8>(),
                    &mut data_len,
                )
            };
            if ret != 0 {
                break;
            }
            let device_path = from_wide(&name_buf[..name_len as usize]).to_ascii_uppercase();
            let name = from_wide(&data_buf);
            if name.starts_with("COM") && name[3..].chars().all(|c| c.is_ascii_digit()) {
                // \Device\BthModem* 对应 BTHENUM 枚举出的蓝牙虚拟串口，打开时容易挂起，
                // 标记后由自动探测跳过，discover 仍会显示并注明
                ports.push(PortInfo {
                    name,
                    is_bluetooth: device_path.contains("BTH"),
                });
            }
            index += 1;
        }
        unsafe {
            RegCloseKey(key);
        }
    }

    ports.sort_by_key(|p| port_number(&p.name));
    ports.dedup_by(|a, b| a.name == b.name);
    if ports.is_empty() {
        for i in 1..=32 {
            ports.push(PortInfo {
                name: format!("COM{}", i),
                is_bluetooth: false,
            });
        }
    }
    ports
}

/// 把端口名转成整数编号，用于由小到大优先探测（USB 串口通常编号更小）。
/// 参数 `port` 为 COM 名称，无法解析时返回 u32::MAX 以排在末尾。
pub fn port_number(port: &str) -> u32 {
    let upper = port.to_ascii_uppercase();
    upper
        .strip_prefix("COM")
        .and_then(|s| s.parse::<u32>().ok())
        .unwrap_or(u32::MAX)
}
