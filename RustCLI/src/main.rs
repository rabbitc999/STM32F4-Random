//! STM32F407 硬件 RNG 串口 CLI（HEX 协议，自动探测串口）。
//!
//! 用法示例
//!   stm32-rng-cli                       自动探测串口并输出 1 个原始随机数
//!   stm32-rng-cli discover              列出所有候选串口及探测结果
//!   stm32-rng-cli normal 0 1 -n 100     生成 100 个 N(0,1) 样本
//!   stm32-rng-cli -p COM7 raw -n 10 -f json

mod distributions;
mod entropy;
mod protocol;
mod system_entropy;
mod win_serial;

use std::io::{self, Write};
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use distributions::{
    beta, binomial, cauchy, chi_squared, discrete, gamma, geometric, lognormal, pareto, poisson,
    sample, shuffle, weibull,
};
use entropy::EntropySource;
use protocol::{
    build_frame, parse_rng_response, take_frame, Frame, Mode, ParseOutcome, MAX_COUNT,
};
use system_entropy::{backend_name, SystemEntropy};
use win_serial::{enumerate_ports, port_number, SerialPort};

const DEFAULT_BAUD: u32 = 460800;
const DISCOVERY_BAUDS: [u32; 3] = [DEFAULT_BAUD, 115200, 9600];
const DEFAULT_TIMEOUT_MS: u32 = 800;

const REPL_USAGE: &str = "交互模式，启动时探测一次并复用同一会话。\n\
\n\
产数命令与单次运行一致: probe / raw / uniform-int / normal / poisson / uuid / token 等\n\
交互控制命令:\n\
  info                 显示当前熵源与连接状态\n\
  set count N          设置默认生成个数 1..100\n\
  set format FMT       设置默认输出格式 auto | hex | dec | f32 | bytes | json\n\
  set quiet on | off   设置是否省略状态信息\n\
  discover             重新枚举串口设备，不改变当前会话\n\
  reconnect            重新探测串口或回退系统熵源\n\
  help                 显示本帮助\n\
  exit / quit / q      退出交互模式，也可按 Ctrl-D\n\
行内 -n / -f / -q 选项只对本行生效，例如: raw -n 5 -f json\n";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Format {
    Auto,
    Hex,
    Dec,
    F32,
    Bytes,
    Json,
}

impl Format {
    /// 解析输出格式名，接受简写 dec/int 与 f32/float。
    /// 参数 `s` 为命令行 -f 的取值，未知格式返回 Err。
    fn parse(s: &str) -> Result<Self, String> {
        match s.to_ascii_lowercase().as_str() {
            "auto" => Ok(Format::Auto),
            "hex" => Ok(Format::Hex),
            "dec" | "int" => Ok(Format::Dec),
            "f32" | "float" => Ok(Format::F32),
            "bytes" => Ok(Format::Bytes),
            "json" => Ok(Format::Json),
            _ => Err(format!("未知输出格式: {}", s)),
        }
    }
}

#[derive(Debug, Clone)]
struct Options {
    port: Option<String>,
    baud: Option<u32>,
    timeout_ms: u32,
    count: u8,
    format: Format,
    quiet: bool,
    include_bt: bool,
    no_fallback: bool,
    system_entropy: bool,
    repl: bool,
    command: String,
    args: Vec<String>,
}

/// 返回当前 Unix 时间戳的毫秒数，系统时间早于纪元时返回 0。
fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

/// 向标准输出打印选项、固件模式与 Rust 派生模式的帮助文本。
fn print_usage() {
    println!(
        "STM32 硬件 RNG CLI（USART1 460800 HEX 协议，自动探测串口）\n\
         \n\
         用法: stm32-rng-cli [选项] [命令] [参数...]\n\
         \n\
         选项:\n\
           -p, --port <PORT>        指定串口（如 COM7），默认自动探测\n\
           -b, --baud <BAUD>        指定波特率（默认 460800；探测时依次试 460800/115200/9600）\n\
           -t, --timeout <MS>       应答/探测超时（默认 {} ms）\n\
           -n, --count <N>          生成个数 1..{}（默认 1）\n\
           -f, --format <FMT>       auto | hex | dec | f32 | bytes | json\n\
           -q, --quiet              仅输出数值，省略状态信息\n\
          --include-bt             自动探测时包含蓝牙虚拟串口（默认跳过，避免挂起）\n\
          --no-fallback            检测不到 STM32 时直接报错，不回退系统熵源\n\
          --system-entropy         跳过串口探测，直接使用操作系统熵源\n\
          --repl                   进入交互模式，等效于 repl 子命令\n\
          -h, --help               显示帮助\n\
          -V, --version            显示版本\n\
         \n\
         未检测到 STM32 时默认回退到操作系统 CSPRNG（Windows BCryptGenRandom 或\n\
         getrandom 熵池），并在输出中标注当前熵源；status 与 dma-status 仅板子可用。\n\
         \n\
         交互命令:\n\
           repl                     启动交互模式，复用一次探测到的会话\n\
         \n\
         命令（缺省为 probe）:\n\
           probe                    探测锁定设备并输出 1 个原始随机数\n\
           discover                 列出所有候选串口的探测结果\n\
           status                   查询硬件 RNG 状态（seq/err/sr）\n\
           dma-status               查询 DMA 吞吐与错误统计\n\
           raw                      原始硬件 u32\n\
           uniform-int <MIN> <MAX>  均匀整数 [min, max]\n\
           uniform-f32 <A> <B>      均匀浮点 [a, b)\n\
           normal <MU> <SIGMA>      正态分布 N(mu, sigma^2)\n\
           exponential <LAMBDA>     指数分布 Exp(lambda)\n\
           bernoulli <P>            伯努利分布 p\n\
           bytes                    原始随机字节流（按 u32 输出）\n\
           stream <TOTAL>           连续生成 TOTAL 个 u32，输出吞吐与完整性统计\n\
         \n\
         以下模式由 Rust CLI 基于固件 RAW 真随机熵派生（不修改固件协议）\n\
           poisson <LAMBDA>         泊松分布 Poisson(lambda)\n\
           binomial <N> <P>         二项分布 Binomial(n, p)\n\
           geometric <P>            几何分布（首次成功试验次数）\n\
           gamma <SHAPE> <SCALE>    Gamma 分布\n\
           beta <ALPHA> <BETA>      Beta 分布\n\
           chi-squared <K>          卡方分布（别名 chisq）\n\
           lognormal <MU> <SIGMA>   对数正态分布\n\
           weibull <SHAPE> <SCALE>  Weibull 分布\n\
           cauchy <X0> <GAMMA>      柯西分布\n\
           pareto <XM> <ALPHA>      Pareto 分布\n\
           discrete <W1> [W2...]    按权重离散采样，输出 0 基索引\n\
           shuffle <N>              Fisher-Yates 洗牌，输出 0..N-1 排列\n\
           sample <N> <K>           无放回抽样 K 个 0..N-1\n\
           uuid                     基于 128 位真随机熵生成 UUID v4\n\
           token <BYTES>            生成指定字节数的随机十六进制 token",
        DEFAULT_TIMEOUT_MS, MAX_COUNT
    );
}

/// 解析命令行参数并返回 Options。
/// -h/--help 与 -V/--version 打印信息后直接退出；count 限定在 1..MAX_COUNT，
/// 命令缺省为 probe。参数缺失或数值非法时返回 Err。
fn parse_args() -> Result<Options, String> {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let mut opts = Options {
        port: None,
        baud: None,
        timeout_ms: DEFAULT_TIMEOUT_MS,
        count: 1,
        format: Format::Auto,
        quiet: false,
        include_bt: false,
        no_fallback: false,
        system_entropy: false,
        repl: false,
        command: "probe".into(),
        args: Vec::new(),
    };

    let mut i = 0;
    let mut positional: Vec<String> = Vec::new();
    while i < argv.len() {
        let arg = argv[i].as_str();
        match arg {
            "-h" | "--help" => {
                print_usage();
                std::process::exit(0);
            }
            "-V" | "--version" => {
                println!("stm32-rng-cli {}", env!("CARGO_PKG_VERSION"));
                std::process::exit(0);
            }
            "-q" | "--quiet" => opts.quiet = true,
            "--include-bt" => opts.include_bt = true,
            "--no-fallback" => opts.no_fallback = true,
            "--system-entropy" => opts.system_entropy = true,
            "--repl" => opts.repl = true,
            "-p" | "--port" | "-b" | "--baud" | "-t" | "--timeout" | "-n" | "--count"
            | "-f" | "--format" => {
                i += 1;
                let val = argv
                    .get(i)
                    .ok_or_else(|| format!("选项 {} 缺少参数", arg))?;
                match arg {
                    "-p" | "--port" => opts.port = Some(val.clone()),
                    "-b" | "--baud" => {
                        opts.baud = Some(val.parse::<u32>().map_err(|_| format!("非法波特率: {}", val))?);
                    }
                    "-t" | "--timeout" => {
                        opts.timeout_ms = val.parse::<u32>().map_err(|_| format!("非法超时: {}", val))?;
                    }
                    "-n" | "--count" => {
                        let n = val.parse::<u8>().map_err(|_| format!("非法个数: {}", val))?;
                        if n == 0 || n > MAX_COUNT {
                            return Err(format!("个数须在 1..{} 之间", MAX_COUNT));
                        }
                        opts.count = n;
                    }
                    "-f" | "--format" => opts.format = Format::parse(val)?,
                    _ => unreachable!(),
                }
            }
            _ if arg.starts_with("--") && arg.contains('=') => {
                let (key, val) = arg.split_once('=').unwrap();
                let expanded = vec![key.to_string(), val.to_string()];
                // 把 --port=COM7 拆成键与值两段，复用同一套解析逻辑
                let mut k = 0;
                while k < expanded.len() {
                    let a = expanded[k].as_str();
                    if matches!(a, "-p" | "--port" | "-b" | "--baud" | "-t" | "--timeout" | "-n" | "--count" | "-f" | "--format") {
                        k += 1;
                        match a {
                            "-p" | "--port" => opts.port = Some(expanded[k].clone()),
                            "-b" | "--baud" => opts.baud = Some(expanded[k].parse::<u32>().map_err(|_| "非法波特率".to_string())?),
                            "-t" | "--timeout" => opts.timeout_ms = expanded[k].parse::<u32>().map_err(|_| "非法超时".to_string())?,
                            "-n" | "--count" => opts.count = expanded[k].parse::<u8>().map_err(|_| "非法个数".to_string())?,
                            "-f" | "--format" => opts.format = Format::parse(&expanded[k])?,
                            _ => unreachable!(),
                        }
                    }
                    k += 1;
                }
            }
            _ => positional.push(arg.to_string()),
        }
        i += 1;
    }

    if !positional.is_empty() {
        opts.command = positional.remove(0);
        opts.args = positional;
    }
    if opts.command == "help" {
        print_usage();
        std::process::exit(0);
    }
    Ok(opts)
}

/// 工作线程收到的指令
enum WorkerCmd {
    Exchange { payload: Vec<u8>, timeout_ms: u32 },
    Close,
}

/// 工作线程返回的结果
enum WorkerResp {
    Ready {
        port: String,
        baud: u32,
        probe: Frame,
    },
    Frame(Frame),
    Err(String),
}

/// 探测成功后的活动会话；所有收发在专用线程中执行，主线程用 recv_timeout 兜底，
/// 避免蓝牙虚拟串口（BTHENUM）在 CreateFileW/ReadFile 上无限阻塞。
struct Session {
    port: String,
    baud: u32,
    probe: Frame,
    tx: Sender<WorkerCmd>,
    rx: Receiver<WorkerResp>,
}

impl Session {
    /// 向工作线程发送一次请求并等待完整帧。
    /// 参数 `payload` 为请求内容，`timeout_ms` 为串口侧等待应答的超时上限，
    /// 主线程额外放宽 400 ms 覆盖线程调度与串口超时开销。
    /// 工作线程报错、等待超时或通道断开时返回 Err。
    fn exchange(&mut self, payload: &[u8], timeout_ms: u32) -> Result<Frame, String> {
        self.tx
            .send(WorkerCmd::Exchange {
                payload: payload.to_vec(),
                timeout_ms,
            })
            .map_err(|_| "工作线程已退出".to_string())?;
        match self.rx.recv_timeout(Duration::from_millis(timeout_ms as u64 + 400)) {
            Ok(WorkerResp::Frame(frame)) => Ok(frame),
            Ok(WorkerResp::Err(err)) => Err(err),
            Ok(_) => Err("工作线程返回了非预期的响应".into()),
            Err(mpsc::RecvTimeoutError::Timeout) => Err("等待应答超时（可能已断开或波特率不符）".into()),
            Err(mpsc::RecvTimeoutError::Disconnected) => Err("串口工作线程已断开".into()),
        }
    }

    /// 通知工作线程退出；发送失败时忽略，交由 Drop 兜底。
    fn close(&mut self) {
        let _ = self.tx.send(WorkerCmd::Close);
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        self.close();
    }
}

/// 在指定串口上依次尝试各波特率，探测帧为空 payload（等价 RAW count=1）。
/// 参数 `bauds` 为候选波特率列表，`timeout_ms` 为单个波特率的探测超时。
/// 返回主线程接收端与指令发送端；探测成功时仅当应答解析为 RAW x1 才发 Ready，
/// 之后工作线程常驻并处理 Exchange 指令，全部失败发 Err。
/// 串口读写都放在独立线程，主线程用 recv_timeout 兜底，避免 BTHENUM 句柄挂起整个进程。
fn spawn_probe(
    port: String,
    bauds: Vec<u32>,
    timeout_ms: u32,
) -> (Receiver<WorkerResp>, Sender<WorkerCmd>) {
    let (to_worker, from_main) = mpsc::channel::<WorkerCmd>();
    let (to_main, from_worker) = mpsc::channel::<WorkerResp>();

    thread::spawn(move || {
        let mut serial: Option<(SerialPort, u32)> = None;
        let mut last_err = String::from("无可用波特率");

        // 按候选波特率逐个发空 payload，只有 CRC32 通过且模式为 RAW x1 才算定位到固件
        for baud in &bauds {
            match SerialPort::open(&port, *baud, timeout_ms) {
                Ok(sp) => {
                    let frame = build_frame(&[], now_ms());
                    if let Err(err) = sp.write_all(&frame) {
                        last_err = err;
                        continue;
                    }
                    let deadline = Instant::now() + Duration::from_millis(timeout_ms as u64);
                    let mut stream = Vec::new();
                    let mut buf = [0u8; 4096];
                    let mut probe_frame: Option<Frame> = None;
                    while Instant::now() < deadline {
                        match sp.read_some(&mut buf) {
                            Ok(0) => continue,
                            Ok(n) => stream.extend_from_slice(&buf[..n]),
                            Err(err) => {
                                last_err = err;
                                break;
                            }
                        }
                        match take_frame(&mut stream) {
                            ParseOutcome::NeedMore => {}
                            ParseOutcome::Frame(Ok(frame)) => {
                                if let Ok(resp) = parse_rng_response(&frame) {
                                    if resp.mode == Mode::Raw.code() && resp.count == 1 {
                                        probe_frame = Some(frame);
                                        break;
                                    }
                                }
                                last_err = format!("{} 应答内容不是 RAW x1", port);
                            }
                            ParseOutcome::Frame(Err(err)) => {
                                last_err = err;
                            }
                        }
                    }
                    if let Some(probe) = probe_frame {
                        serial = Some((sp, *baud));
                        let _ = to_main.send(WorkerResp::Ready {
                            port: port.clone(),
                            baud: *baud,
                            probe,
                        });
                        break;
                    }
                }
                Err(err) => last_err = err,
            }
        }

        let sp = match serial {
            Some((sp, _)) => sp,
            None => {
                let _ = to_main.send(WorkerResp::Err(format!("{}: {}", port, last_err)));
                return;
            }
        };

        // 探测成功，常驻工作线程处理后续命令
        loop {
            match from_main.recv() {
                Ok(WorkerCmd::Close) | Err(_) => break,
                Ok(WorkerCmd::Exchange { payload, timeout_ms }) => {
                    // 每轮发送前清掉驱动缓冲，避免上一帧残留或上电噪声污染本次应答
                    let _ = sp.clear_buffers();
                    let frame = build_frame(&payload, now_ms());
                    if let Err(err) = sp.write_all(&frame) {
                        let _ = to_main.send(WorkerResp::Err(err));
                        continue;
                    }
                    let deadline = Instant::now() + Duration::from_millis(timeout_ms as u64);
                    let mut stream = Vec::new();
                    let mut buf = [0u8; 4096];
                    let mut answer: Option<Result<Frame, String>> = None;
                    while Instant::now() < deadline {
                        match sp.read_some(&mut buf) {
                            Ok(0) => continue,
                            Ok(n) => stream.extend_from_slice(&buf[..n]),
                            Err(err) => {
                                answer = Some(Err(err));
                                break;
                            }
                        }
                        match take_frame(&mut stream) {
                            ParseOutcome::NeedMore => {}
                            ParseOutcome::Frame(res) => {
                                answer = Some(res);
                                break;
                            }
                        }
                    }
                    let resp = match answer {
                        Some(Ok(frame)) => WorkerResp::Frame(frame),
                        Some(Err(err)) => WorkerResp::Err(err),
                        None => WorkerResp::Err("等待应答超时".into()),
                    };
                    if to_main.send(resp).is_err() {
                        break;
                    }
                }
            }
        }
    });

    (from_worker, to_worker)
}

/// 探测线程句柄集合
struct ProbeWorker {
    port: String,
    rx: Receiver<WorkerResp>,
    tx: Sender<WorkerCmd>,
}

/// 活动熵源会话, 统一硬件串口会话与系统熵源回退两条路径。
/// 除板级诊断命令外, 上层只通过 exchange 获取帧, 不必关心当前熵源来自哪里。
enum ActiveRng {
    Hardware(Session),
    System(SystemEntropy),
}

impl ActiveRng {
    /// 发送一次请求并得到应答帧; 系统路径下板级诊断命令明确报错。
    fn exchange(&mut self, payload: &[u8], timeout_ms: u32) -> Result<Frame, String> {
        match self {
            ActiveRng::Hardware(session) => session.exchange(payload, timeout_ms),
            ActiveRng::System(system) => {
                if matches!(payload.first().copied(), Some(c) if c == Mode::Status.code() || c == Mode::DmaStatus.code()) {
                    return Err("status 与 dma-status 需要 STM32 硬件设备, 当前使用系统熵源".into());
                }
                system.next_frame(payload)
            }
        }
    }

    /// 返回探测帧, 硬件路径复用 detect 阶段缓存的首帧, 系统路径即时生成。
    fn probe_frame(&mut self, timeout_ms: u32) -> Result<Frame, String> {
        match self {
            ActiveRng::Hardware(session) => Ok(session.probe.clone()),
            ActiveRng::System(_) => self.exchange(&[Mode::Raw.code(), 1], timeout_ms),
        }
    }

    /// 返回用于 JSON 输出的端口名, 系统路径固定为 SYSTEM。
    fn port(&self) -> &str {
        match self {
            ActiveRng::Hardware(session) => &session.port,
            ActiveRng::System(_) => "SYSTEM",
        }
    }

    /// 返回用于 JSON 输出的波特率, 系统路径为 0。
    fn baud(&self) -> u32 {
        match self {
            ActiveRng::Hardware(session) => session.baud,
            ActiveRng::System(_) => 0,
        }
    }

    /// 返回 JSON 的 source 字段, 明确区分板子真随机与系统 CSPRNG。
    fn source_tag(&self) -> &'static str {
        match self {
            ActiveRng::Hardware(_) => "stm32",
            ActiveRng::System(_) => "system",
        }
    }

    /// 返回状态提示文本。
    fn label(&self) -> String {
        match self {
            ActiveRng::Hardware(session) => {
                format!("已连接 {} @ {} baud", session.port, session.baud)
            }
            ActiveRng::System(_) => format!("使用系统熵源: {}", backend_name()),
        }
    }

    /// 关闭底层串口资源, 系统熵源无需释放。
    fn shutdown(&mut self) {
        if let ActiveRng::Hardware(session) = self {
            session.close();
        }
    }
}

/// 自动探测并锁定设备。
/// 为每个候选串口并发启动探测线程，按编号升序在默认配置下跳过蓝牙虚拟串口，
/// 第一个返回 Ready 的端口成为活动 Session，其余线程收到 Close。
/// 成功返回 Session，全部失败或超时返回 Err（附各端口失败原因）。
fn detect(opts: &Options) -> Result<Session, String> {
    let bauds = match opts.baud {
        Some(b) => vec![b],
        None => DISCOVERY_BAUDS.to_vec(),
    };
    let candidates: Vec<String> = match &opts.port {
        Some(p) => vec![p.clone()],
        None => enumerate_ports()
            .into_iter()
            .filter(|p| opts.include_bt || !p.is_bluetooth)
            .map(|p| p.name)
            .collect(),
    };
    if candidates.is_empty() {
        return Err("未找到任何候选串口".into());
    }

    let probe_timeout = if opts.port.is_some() {
        opts.timeout_ms
    } else {
        opts.timeout_ms.min(600)
    };
    let deadline = Instant::now()
        + if opts.port.is_some() {
            Duration::from_millis(opts.timeout_ms as u64 * bauds.len() as u64 + 1000)
        } else {
            Duration::from_millis(4500)
        };

    let mut workers: Vec<ProbeWorker> = candidates
        .iter()
        .map(|port| {
            let (rx, tx) = spawn_probe(port.clone(), bauds.clone(), probe_timeout);
            ProbeWorker {
                port: port.clone(),
                rx,
                tx,
            }
        })
        .collect();

    let mut failures = Vec::new();
    while Instant::now() < deadline && !workers.is_empty() {
        let mut found = None;
        let mut index = 0;
        while index < workers.len() {
            match workers[index].rx.recv_timeout(Duration::from_millis(20)) {
                Ok(WorkerResp::Ready { port, baud, probe }) => {
                    found = Some((index, port, baud, probe));
                    break;
                }
                Ok(WorkerResp::Err(err)) => {
                    failures.push(format!("{}: {}", workers[index].port, err));
                    workers.remove(index);
                    continue;
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => {
                    failures.push(format!("{}: 工作线程提前退出", workers[index].port));
                    workers.remove(index);
                    continue;
                }
                Err(mpsc::RecvTimeoutError::Timeout) => index += 1,
                Ok(_) => index += 1,
            }
        }

        if let Some((index, port, baud, probe)) = found {
            let active = workers.remove(index);
            // 关闭其余工作线程（卡在 CreateFileW 的线程会随进程退出结束）
            for worker in workers {
                let _ = worker.tx.send(WorkerCmd::Close);
            }
            return Ok(Session {
                port,
                baud,
                probe,
                tx: active.tx,
                rx: active.rx,
            });
        }
    }

    let detail = if failures.is_empty() {
        "超时未收到有效应答".to_string()
    } else {
        failures.join("; ")
    };
    Err(format!("自动探测失败: {}", detail))
}

/// 程序入口，参数错误以退出码 2 结束，运行错误以退出码 1 结束。
fn main() {
    let opts = match parse_args() {
        Ok(o) => o,
        Err(err) => {
            eprintln!("参数错误: {}", err);
            std::process::exit(2);
        }
    };

    if let Err(err) = run(&opts) {
        eprintln!("错误: {}", err);
        std::process::exit(1);
    }
}

/// 按选项建立活动熵源会话，未检测到板子且未禁止回退时切到系统熵源。
/// 参数 `opts` 提供串口、超时、回退策略；探测失败且指定 --no-fallback 返回 Err。
fn open_rng(opts: &Options) -> Result<ActiveRng, String> {
    if opts.system_entropy {
        return Ok(ActiveRng::System(SystemEntropy::new()));
    }
    match detect(opts) {
        Ok(session) => Ok(ActiveRng::Hardware(session)),
        Err(err) => {
            if opts.no_fallback {
                return Err(err);
            }
            eprintln!("未检测到 STM32 ({}), 回退系统熵源: {}", err, backend_name());
            Ok(ActiveRng::System(SystemEntropy::new()))
        }
    }
}

/// 分发 discover、repl 与普通命令。普通命令先探测锁定设备，执行完毕后关闭会话。
fn run(opts: &Options) -> Result<(), String> {
    if opts.command == "discover" {
        return run_discover(opts);
    }
    if opts.command == "repl" || opts.repl {
        return run_repl(opts);
    }

    let mut rng = open_rng(opts)?;
    if !opts.quiet && (rng.source_tag() == "stm32" || opts.system_entropy) {
        eprintln!("{}", rng.label());
    }

    let result = execute(opts, &mut rng);
    rng.shutdown();
    result
}

/// REPL 单行解析结果。
#[derive(Debug)]
enum ReplAction {
    Exit,
    Help,
    Info,
    Set(String, String),
    Discover,
    Reconnect,
    Command(Options),
}

/// 解析 REPL 单行输入，行内 -n / -f / -q 只覆盖该行的默认设置。
/// 参数 `line` 为用户输入，`state` 为当前默认选项；选项非法时返回 Err。
fn parse_repl_line(line: &str, state: &Options) -> Result<ReplAction, String> {
    let tokens: Vec<&str> = line.split_whitespace().collect();
    let mut positional: Vec<String> = Vec::new();
    let mut line_opts = state.clone();
    let mut i = 0;
    while i < tokens.len() {
        let token = tokens[i];
        match token {
            "-q" | "--quiet" => line_opts.quiet = true,
            "-n" | "--count" | "-f" | "--format" => {
                i += 1;
                let val = tokens
                    .get(i)
                    .ok_or_else(|| format!("选项 {} 缺少参数", token))?;
                if token == "-n" || token == "--count" {
                    let n = val
                        .parse::<u8>()
                        .map_err(|_| format!("非法个数: {}", val))?;
                    if n == 0 || n > MAX_COUNT {
                        return Err(format!("个数须在 1..{} 之间", MAX_COUNT));
                    }
                    line_opts.count = n;
                } else {
                    line_opts.format = Format::parse(val)?;
                }
            }
            _ if token.starts_with("--count=") => {
                let val = &token["--count=".len()..];
                let n = val
                    .parse::<u8>()
                    .map_err(|_| format!("非法个数: {}", val))?;
                if n == 0 || n > MAX_COUNT {
                    return Err(format!("个数须在 1..{} 之间", MAX_COUNT));
                }
                line_opts.count = n;
            }
            _ if token.starts_with("--format=") => {
                line_opts.format = Format::parse(&token["--format=".len()..])?;
            }
            _ => positional.push(token.to_string()),
        }
        i += 1;
    }
    if positional.is_empty() {
        return Ok(ReplAction::Command(line_opts));
    }
    let cmd = positional.remove(0);
    match cmd.as_str() {
        "exit" | "quit" | "q" => Ok(ReplAction::Exit),
        "help" | "?" => Ok(ReplAction::Help),
        "info" | "source" => Ok(ReplAction::Info),
        "discover" => Ok(ReplAction::Discover),
        "reconnect" => Ok(ReplAction::Reconnect),
        "set" => {
            if positional.len() != 2 {
                return Err("用法: set count N | set format FMT | set quiet on|off".into());
            }
            Ok(ReplAction::Set(
                positional[0].to_ascii_lowercase(),
                positional[1].to_ascii_lowercase(),
            ))
        }
        _ => {
            line_opts.command = cmd;
            line_opts.args = positional;
            Ok(ReplAction::Command(line_opts))
        }
    }
}

/// 应用 REPL 的 set 命令，更新默认选项。
fn apply_repl_set(state: &mut Options, key: &str, value: &str) -> Result<(), String> {
    match key {
        "count" => {
            let n = value.parse::<u8>().map_err(|_| format!("非法个数: {}", value))?;
            if n == 0 || n > MAX_COUNT {
                return Err(format!("个数须在 1..{} 之间", MAX_COUNT));
            }
            state.count = n;
        }
        "format" => state.format = Format::parse(value)?,
        "quiet" => match value {
            "on" | "1" => state.quiet = true,
            "off" | "0" => state.quiet = false,
            _ => return Err("quiet 仅接受 on 或 off".into()),
        },
        _ => return Err(format!("未知设置项: {}", key)),
    }
    println!("已设置 {}={}", key, value);
    Ok(())
}

/// 启动交互模式，复用一次探测到的会话反复执行命令。
/// 参数 `opts` 提供初始熵源设置与默认输出选项；EOF 或 exit 正常退出。
fn run_repl(opts: &Options) -> Result<(), String> {
    let mut state = opts.clone();
    let mut rng = open_rng(&state)?;
    if state.system_entropy || rng.source_tag() == "stm32" {
        eprintln!("{}", rng.label());
    }
    eprintln!("交互模式已启动，输入 help 查看命令，exit 退出");

    let stdin = io::stdin();
    loop {
        print!("rng> ");
        io::stdout()
            .flush()
            .map_err(|e| format!("刷新标准输出失败: {}", e))?;
        let mut line = String::new();
        match stdin.read_line(&mut line) {
            Ok(0) => break,
            Ok(_) => {}
            Err(e) => return Err(format!("读取输入失败: {}", e)),
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        match parse_repl_line(trimmed, &state) {
            Ok(ReplAction::Exit) => break,
            Ok(ReplAction::Help) => print!("{}", REPL_USAGE),
            Ok(ReplAction::Info) => {
                let link = match &rng {
                    ActiveRng::Hardware(session) => format!("{} @ {} baud", session.port, session.baud),
                    ActiveRng::System(_) => backend_name().to_string(),
                };
                println!(
                    "source={} link={} count={} format={}",
                    rng.source_tag(),
                    link,
                    state.count,
                    format!("{:?}", state.format).to_ascii_lowercase()
                );
            }
            Ok(ReplAction::Set(key, value)) => {
                if let Err(err) = apply_repl_set(&mut state, &key, &value) {
                    eprintln!("错误: {}", err);
                }
            }
            Ok(ReplAction::Discover) => {
                if let Err(err) = run_discover(&state) {
                    eprintln!("错误: {}", err);
                }
            }
            Ok(ReplAction::Reconnect) => {
                rng.shutdown();
                match open_rng(&state) {
                    Ok(next) => {
                        rng = next;
                        if state.system_entropy || rng.source_tag() == "stm32" {
                            eprintln!("{}", rng.label());
                        }
                    }
                    Err(err) => eprintln!("错误: {}", err),
                }
            }
            Ok(ReplAction::Command(line_opts)) => {
                if let Err(err) = execute(&line_opts, &mut rng) {
                    eprintln!("错误: {}", err);
                }
            }
            Err(err) => eprintln!("错误: {}", err),
        }
    }
    rng.shutdown();
    Ok(())
}

/// 并发探测所有候选串口并打印每个端口的波特率与 seq 或失败原因。
/// 参数 `opts` 提供波特率、超时与是否包含蓝牙端口的配置。
/// 结果按 COM 编号升序输出，即使没有端口可用也返回 Ok(())（仅打印统计）。
fn run_discover(opts: &Options) -> Result<(), String> {
    let bauds = match opts.baud {
        Some(b) => vec![b],
        None => DISCOVERY_BAUDS.to_vec(),
    };
    let all_ports = enumerate_ports();
    println!(
        "候选串口: {}",
        all_ports
            .iter()
            .map(|p| format!("{}{}", p.name, if p.is_bluetooth { "(BT)" } else { "" }))
            .collect::<Vec<_>>()
            .join(", ")
    );

    let (tx, rx) = mpsc::channel::<(String, Result<(u32, u32), String>)>();
    let mut count = 0usize;
    let mut skipped_bt = Vec::new();
    for port in &all_ports {
        if port.is_bluetooth && !opts.include_bt {
            skipped_bt.push(port.name.clone());
            continue;
        }
        let p = port.name.clone();
        let b = bauds.clone();
        let t = tx.clone();
        let timeout = opts.timeout_ms.min(600);
        // 每个端口独立线程探测，结果通过通道汇总，超时不再追加等待
        let wait_ms = timeout as u64 * b.len() as u64 + 600;
        thread::spawn(move || {
            let (worker_rx, worker_tx) = spawn_probe(p.clone(), b, timeout);
            let outcome = match worker_rx.recv_timeout(Duration::from_millis(wait_ms)) {
                Ok(WorkerResp::Ready { baud, probe, .. }) => {
                    let _ = worker_tx.send(WorkerCmd::Close);
                    match parse_rng_response(&probe) {
                        Ok(resp) => Ok((baud, resp.seq)),
                        Err(err) => Err(err),
                    }
                }
                Ok(WorkerResp::Err(err)) => Err(err),
                Err(_) => Err("探测超时".into()),
                _ => Err("意外响应".into()),
            };
            let _ = t.send((p, outcome));
        });
        count += 1;
    }
    drop(tx);

    let deadline = Instant::now() + Duration::from_millis(3500);
    let mut results = Vec::new();
    while results.len() < count && Instant::now() < deadline {
        match rx.recv_timeout(Duration::from_millis(50)) {
            Ok(item) => results.push(item),
            Err(mpsc::RecvTimeoutError::Timeout) => continue,
            Err(_) => break,
        }
    }
    results.sort_by_key(|(p, _)| port_number(p));

    let mut found = 0usize;
    for (port, outcome) in results {
        match outcome {
            Ok((baud, seq)) => {
                println!("  [OK]   {} @ {} baud (seq={})", port, baud, seq);
                found += 1;
            }
            Err(err) => println!("  [SKIP] {} ({})", port, err),
        }
    }
    for port in skipped_bt {
        println!("  [SKIP] {} (蓝牙虚拟串口，默认跳过；加 --include-bt 可探测)", port);
    }
    println!("探测完成: {}/{} 个端口可用", found, count);
    Ok(())
}

/// 在已连接的会话上执行具体命令。
/// 依次处理 probe、Rust 派生模式、固件模式与 stream，参数解析或串口应答失败时返回 Err。
fn execute(opts: &Options, rng: &mut ActiveRng) -> Result<(), String> {
    let cmd = opts.command.as_str();
    if cmd == "probe" {
        let frame = rng.probe_frame(opts.timeout_ms)?;
        let resp = parse_rng_response(&frame)?;
        if !opts.quiet {
            if rng.source_tag() == "system" {
                eprintln!(
                    "系统熵源输出: {}, ts={} ms, seq={} mode=RAW value=0x{:08X}",
                    backend_name(), frame.timestamp_ms, resp.seq, resp.values[0]
                );
            } else {
                eprintln!(
                    "探测成功: {} @ {} baud, ts={} ms, seq={} mode=RAW value=0x{:08X}",
                    rng.port(), rng.baud(), frame.timestamp_ms, resp.seq, resp.values[0]
                );
            }
        }
        print_output(
            opts,
            rng.port(),
            rng.baud(),
            rng.source_tag(),
            "raw",
            Some(resp.seq),
            &[Value::U32(resp.values[0])],
            None,
        );
        return Ok(());
    }

    if run_derived_command(opts, rng)? {
        return Ok(());
    }

    let mode = match Mode::parse(cmd) {
        Some(m) => m,
        None if cmd == "stream" => return run_stream(opts, rng),
        None => return Err(format!("未知命令: {}", cmd)),
    };

    // 浮点参数按 IEEE754 单精度位模式大端写入，与固件协议保持一致
    let params: Vec<u8> = match mode {
        Mode::Raw | Mode::Bytes | Mode::Status | Mode::DmaStatus => Vec::new(),
        Mode::UniformInt => {
            let min = parse_u32_arg(&opts.args, 0, "min")?;
            let max = parse_u32_arg(&opts.args, 1, "max")?;
            if min > max {
                return Err("min 不能大于 max".into());
            }
            let mut p = Vec::with_capacity(8);
            p.extend_from_slice(&min.to_be_bytes());
            p.extend_from_slice(&max.to_be_bytes());
            p
        }
        Mode::UniformF32 => {
            let a = parse_f32_arg(&opts.args, 0, "a")?;
            let b = parse_f32_arg(&opts.args, 1, "b")?;
            let mut p = Vec::with_capacity(8);
            p.extend_from_slice(&a.to_bits().to_be_bytes());
            p.extend_from_slice(&b.to_bits().to_be_bytes());
            p
        }
        Mode::Normal => {
            let mu = parse_f32_arg(&opts.args, 0, "mu")?;
            let sigma = parse_f32_arg(&opts.args, 1, "sigma")?;
            let mut p = Vec::with_capacity(8);
            p.extend_from_slice(&mu.to_bits().to_be_bytes());
            p.extend_from_slice(&sigma.to_bits().to_be_bytes());
            p
        }
        Mode::Exponential => {
            let lambda = parse_f32_arg(&opts.args, 0, "lambda")?;
            lambda.to_bits().to_be_bytes().to_vec()
        }
        Mode::Bernoulli => {
            let prob = parse_f32_arg(&opts.args, 0, "p")?;
            prob.to_bits().to_be_bytes().to_vec()
        }
    };

    let count = if matches!(mode, Mode::Status | Mode::DmaStatus) {
        1
    } else {
        opts.count
    };
    let mut payload = Vec::with_capacity(2 + params.len());
    payload.push(mode.code());
    payload.push(count);
    payload.extend_from_slice(&params);

    let frame = rng.exchange(&payload, opts.timeout_ms)?;
    let resp = parse_rng_response(&frame)?;
    let values: Vec<Value> = match mode {
        Mode::Raw | Mode::Bytes | Mode::Status | Mode::DmaStatus => resp
            .values
            .iter()
            .map(|&v| Value::U32(v))
            .collect(),
        Mode::UniformInt | Mode::Bernoulli => resp
            .values
            .iter()
            .map(|&v| Value::Int(v as i64))
            .collect(),
        _ => resp
            .values
            .iter()
            .map(|&v| Value::Float(f32::from_bits(v) as f64))
            .collect(),
    };
    let diag = diagnostic_names(mode);
    print_output(
        opts,
        rng.port(),
        rng.baud(),
        rng.source_tag(),
        mode.name(),
        Some(resp.seq),
        &values,
        diag,
    );
    Ok(())
}

/// 连续拉取 RAW 帧并逐行输出 0xXXXXXXXX 格式的 u32。
/// 参数 `total` 取自 opts.args[0]，须为正整数；每帧最多 MAX_COUNT 个值，
/// 逐帧校验模式、个数与 seq 连续性（按 count 递增且允许回绕）。
/// 参数非法、应答不符、seq 断档或标准输出写入失败时返回 Err；
/// quiet 为 false 时向 stderr 打印帧数、下行字节数与吞吐速率。
fn run_stream(opts: &Options, rng: &mut ActiveRng) -> Result<(), String> {
    let total: usize = opts
        .args
        .first()
        .ok_or_else(|| "stream 需要指定生成个数".to_string())?
        .parse()
        .map_err(|_| "stream 的个数须为正整数".to_string())?;
    if total == 0 {
        return Err("stream 的个数须为正整数".into());
    }

    let started = Instant::now();
    let mut remaining = total;
    let mut prev: Option<(u32, u8)> = None;
    let mut total_bytes = 0usize;
    let mut requests = 0usize;
    let mut out = io::stdout().lock();

    while remaining > 0 {
        let chunk = remaining.min(MAX_COUNT as usize) as u8;
        let payload = [Mode::Raw.code(), chunk];
        let frame = rng.exchange(&payload, opts.timeout_ms)?;
        let resp = parse_rng_response(&frame)?;
        if resp.mode != Mode::Raw.code() || resp.count != chunk {
            return Err("stream 应答模式或个数不符".into());
        }
        // 固件 seq 按本帧实际返回的个数推进，用 wrapping_add 兼容 32 位回绕
        if let Some((prev_seq, prev_chunk)) = prev {
            let expected = prev_seq.wrapping_add(prev_chunk as u32);
            if resp.seq != expected {
                return Err(format!("seq 不连续: 期望 {}, 实际 {}", expected, resp.seq));
            }
        }
        prev = Some((resp.seq, chunk));
        // 加上 20 字节帧开销（帧头 2 + cmd/func/长度/时间戳 12 + CRC32 4 + 帧尾 2）以统计真实下行量
        total_bytes += frame.payload.len() + 20;
        requests += 1;

        for &value in &resp.values {
            writeln!(out, "0x{:08X}", value).map_err(|e| e.to_string())?;
        }
        remaining -= chunk as usize;
    }
    out.flush().map_err(|e| e.to_string())?;

    let elapsed = started.elapsed().as_secs_f64();
    if !opts.quiet {
        eprintln!(
            "完成: {} 个 u32 / {} 帧, 下行 {} 字节, 耗时 {:.3}s, 速率 {:.1} kB/s, seq 连续, source={}",
            total,
            requests,
            total_bytes,
            elapsed,
            total_bytes as f64 / elapsed.max(0.001) / 1000.0,
            rng.source_tag()
        );
    }
    Ok(())
}

/// 读取第 index 个 u32 参数，接受 0x 前缀的十六进制写法。
/// 参数 `name` 用于错误信息；缺参或解析失败返回 Err。
fn parse_u32_arg(args: &[String], index: usize, name: &str) -> Result<u32, String> {
    let raw = args
        .get(index)
        .ok_or_else(|| format!("缺少参数 {}", name))?;
    if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).map_err(|_| format!("非法参数 {}: {}", name, raw))
    } else {
        raw.parse::<u32>().map_err(|_| format!("非法参数 {}: {}", name, raw))
    }
}

/// 读取第 index 个 f32 参数，供固件浮点模式编码 IEEE754 位模式使用。
/// 参数 `name` 用于错误信息；缺参或解析失败返回 Err。
fn parse_f32_arg(args: &[String], index: usize, name: &str) -> Result<f32, String> {
    let raw = args
        .get(index)
        .ok_or_else(|| format!("缺少参数 {}", name))?;
    raw.parse::<f32>().map_err(|_| format!("非法参数 {}: {}", name, raw))
}

/// 统一输出值类型，固件模式与 Rust 派生模式共用同一套格式化逻辑。
#[derive(Clone, Debug)]
enum Value {
    U32(u32),       // 原始硬件字，Auto 输出 0xXXXXXXXX
    Int(i64),       // 整数，Auto 输出十进制
    Float(f64),     // 浮点，Auto 输出 6 位小数
    Text(String),   // 文本（UUID / token）
    List(Vec<u32>), // 排列或抽样结果，Auto 输出空格分隔整数
}

impl Value {
    /// 生成 JSON 数组元素文本，非有限浮点写为 null，Text 做 JSON 转义。
    fn to_json(&self) -> String {
        match self {
            Value::U32(v) => v.to_string(),
            Value::Int(v) => v.to_string(),
            Value::Float(v) => {
                if v.is_finite() {
                    format!("{:.6}", v)
                } else {
                    "null".into()
                }
            }
            Value::Text(s) => format!("\"{}\"", escape_json(s)),
            Value::List(items) => format!(
                "[{}]",
                items
                    .iter()
                    .map(|v| v.to_string())
                    .collect::<Vec<_>>()
                    .join(",")
            ),
        }
    }

    /// 按指定格式输出单行文本。Hex 把浮点按 64 位位模式打印，
    /// Bytes 统一按大端字节序列打印，Format::Json 由 print_output 单独处理。
    fn format_line(&self, fmt: Format) -> String {
        match (self, fmt) {
            (Value::U32(v), Format::Hex) => format!("0x{:08X}", v),
            (Value::Int(v), Format::Hex) => format!("0x{:X}", v),
            (Value::Float(v), Format::Hex) => format!("0x{:016X}", v.to_bits()),
            (Value::Text(s), Format::Hex) => s
                .as_bytes()
                .iter()
                .map(|b| format!("{:02X}", b))
                .collect(),
            (Value::List(items), Format::Hex) => items
                .iter()
                .map(|v| format!("0x{:08X}", v))
                .collect::<Vec<_>>()
                .join(" "),

            (Value::U32(v), Format::Dec) => v.to_string(),
            (Value::Int(v), Format::Dec) => v.to_string(),
            (Value::Float(v), Format::Dec) => format!("{:.6}", v),
            (Value::Text(s), Format::Dec) | (Value::Text(s), Format::F32) => s.clone(),
            (Value::List(items), Format::Dec) | (Value::List(items), Format::F32) => items
                .iter()
                .map(|v| v.to_string())
                .collect::<Vec<_>>()
                .join(" "),

            (Value::U32(v), Format::F32) => format!("{:.6}", f32::from_bits(*v)),
            (Value::Int(v), Format::F32) => format!("{:.6}", *v as f64),
            (Value::Float(v), Format::F32) => format!("{:.6}", v),

            (Value::U32(v), Format::Bytes) => format!(
                "{:02X} {:02X} {:02X} {:02X}",
                (v >> 24) as u8,
                (v >> 16) as u8,
                (v >> 8) as u8,
                *v as u8
            ),
            (Value::Int(v), Format::Bytes) => {
                let bytes = (*v as u64).to_be_bytes();
                bytes.iter().map(|b| format!("{:02X}", b)).collect::<Vec<_>>().join(" ")
            }
            (Value::Float(v), Format::Bytes) => v
                .to_bits()
                .to_be_bytes()
                .iter()
                .map(|b| format!("{:02X}", b))
                .collect::<Vec<_>>()
                .join(" "),
            (Value::Text(s), Format::Bytes) => s
                .as_bytes()
                .iter()
                .map(|b| format!("{:02X}", b))
                .collect::<Vec<_>>()
                .join(" "),
            (Value::List(items), Format::Bytes) => items
                .iter()
                .flat_map(|v| v.to_be_bytes())
                .map(|b| format!("{:02X}", b))
                .collect::<Vec<_>>()
                .join(" "),

            (Value::U32(v), Format::Auto) => format!("0x{:08X}", v),
            (Value::Int(v), Format::Auto) => v.to_string(),
            (Value::Float(v), Format::Auto) => format!("{:.6}", v),
            (Value::Text(s), Format::Auto) => s.clone(),
            (Value::List(items), Format::Auto) => items
                .iter()
                .map(|v| v.to_string())
                .collect::<Vec<_>>()
                .join(" "),

            (_, Format::Json) => unreachable!(),
        }
    }
}

/// 对 JSON 字符串做转义，处理引号、反斜杠与小于 0x20 的控制字符。
fn escape_json(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out
}

/// 按 opts.format 输出采样结果。
/// Json 模式输出含 port、baud、mode、count、可选 seq 与 values 的单行 JSON 对象；
/// diagnostic 非空且非 quiet 时按字段名逐一打印状态值；其余情况逐行输出格式化数值。
fn print_output(
    opts: &Options,
    port: &str,
    baud: u32,
    source: &str,
    mode: &str,
    seq: Option<u32>,
    values: &[Value],
    diagnostic: Option<&'static [&'static str]>,
) {
    if opts.format == Format::Json {
        let seq_str = seq.map(|s| format!(",\"seq\":{}", s)).unwrap_or_default();
        println!(
            "{{\"port\":\"{}\",\"baud\":{},\"source\":\"{}\",\"mode\":\"{}\",\"count\":{}{},\"values\":[{}]}}",
            port,
            baud,
            source,
            mode,
            values.len(),
            seq_str,
            values
                .iter()
                .map(|v| v.to_json())
                .collect::<Vec<_>>()
                .join(",")
        );
        return;
    }

    if !opts.quiet {
        if let Some(names) = diagnostic {
            for (name, value) in names.iter().zip(values.iter()) {
                if let Value::U32(v) = value {
                    println!("{} = 0x{:08X} ({})", name, v, v);
                }
            }
            return;
        }
        eprintln!("mode={} count={}", mode, values.len());
    }

    for value in values {
        println!("{}", value.format_line(opts.format));
    }
}

/// 返回 Status 与 DmaStatus 模式各 u32 字段对应的诊断名称，其他模式返回 None。
fn diagnostic_names(mode: Mode) -> Option<&'static [&'static str]> {
    match mode {
        Mode::Status => Some(&["seq", "error_count", "rng_sr"]),
        Mode::DmaStatus => Some(&[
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
        ]),
        _ => None,
    }
}

/// 派生模式共用的熵源会话，批量拉取 RAW 帧、校验 CRC/seq，按 count 生成样本。
type FetchDyn<'a> = &'a mut dyn FnMut(&[u8]) -> Result<Frame, String>;

/// 用共享的硬件熵源连续执行 sampler 共 opts.count 次并输出结果。
/// 参数 `sampler` 负责解析模式参数并生成单个 Value；采样或取熵失败返回 Err。
fn run_derived<S>(
    opts: &Options,
    rng: &mut ActiveRng,
    name: &str,
    mut sampler: S,
) -> Result<(), String>
where
    S: for<'a> FnMut(&mut EntropySource<FetchDyn<'a>>) -> Result<Value, String>,
{
    let timeout_ms = opts.timeout_ms;
    let mut fetch = |payload: &[u8]| rng.exchange(payload, timeout_ms);
    let fetch_dyn: FetchDyn<'_> = &mut fetch;
    let mut source = EntropySource::new(fetch_dyn);
    let mut values = Vec::with_capacity(opts.count as usize);
    for _ in 0..opts.count {
        values.push(sampler(&mut source)?);
    }
    // 释放 source 对 rng 的可变借用，随后输出才能读取端口与熵源标签
    drop(source);
    print_output(opts, rng.port(), rng.baud(), rng.source_tag(), name, None, &values, None);
    Ok(())
}

/// 读取第 index 个 f64 参数，供 Rust 派生分布使用。
/// 参数 `name` 用于错误信息；缺参或解析失败返回 Err。
fn parse_f64_arg(args: &[String], index: usize, name: &str) -> Result<f64, String> {
    let raw = args
        .get(index)
        .ok_or_else(|| format!("缺少参数 {}", name))?;
    raw.parse::<f64>()
        .map_err(|_| format!("非法参数 {}: {}", name, raw))
}

/// 读取第 index 个 usize 参数，用于 n、k 或 token 字节数。
/// 参数 `name` 用于错误信息；缺参或解析失败返回 Err。
fn parse_usize_arg(args: &[String], index: usize, name: &str) -> Result<usize, String> {
    let raw = args
        .get(index)
        .ok_or_else(|| format!("缺少参数 {}", name))?;
    raw.parse::<usize>()
        .map_err(|_| format!("非法参数 {}: {}", name, raw))
}

/// 由 16 字节硬件熵生成 UUID v4 字符串。
/// 参数 `source` 提供随机字节；设置 version 4 与 RFC 4122 variant 位后输出小写连字符格式。
/// 取熵失败返回 Err。
fn generate_uuid<F>(source: &mut EntropySource<F>) -> Result<String, String>
where
    F: FnMut(&[u8]) -> Result<Frame, String>,
{
    let mut bytes = [0u8; 16];
    source.fill_bytes(&mut bytes)?;
    bytes[6] = (bytes[6] & 0x0F) | 0x40; // version 4
    bytes[8] = (bytes[8] & 0x3F) | 0x80; // RFC 4122 variant
    Ok(format!(
        "{:02x}{:02x}{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
        bytes[0], bytes[1], bytes[2], bytes[3],
        bytes[4], bytes[5], bytes[6], bytes[7],
        bytes[8], bytes[9], bytes[10], bytes[11],
        bytes[12], bytes[13], bytes[14], bytes[15]
    ))
}

/// 处理所有由 Rust 派生的扩展模式；返回 true 表示命令已处理，未匹配时返回 Ok(false)。
/// 参数解析越界、熵源取数或采样失败时返回 Err。
fn run_derived_command(opts: &Options, rng: &mut ActiveRng) -> Result<bool, String> {
    let cmd = opts.command.as_str();
    let args = &opts.args;

    match cmd {
        "poisson" => {
            let lambda = parse_f64_arg(args, 0, "lambda")?;
            run_derived(opts, rng, cmd, |src| {
                Ok(Value::Int(poisson(src, lambda)? as i64))
            })?;
        }
        "binomial" => {
            let n = parse_usize_arg(args, 0, "n")? as u64;
            let p = parse_f64_arg(args, 1, "p")?;
            run_derived(opts, rng, cmd, |src| {
                Ok(Value::Int(binomial(src, n, p)? as i64))
            })?;
        }
        "geometric" | "geom" => {
            let p = parse_f64_arg(args, 0, "p")?;
            run_derived(opts, rng, "geometric", |src| {
                Ok(Value::Int(geometric(src, p)? as i64))
            })?;
        }
        "gamma" => {
            let shape = parse_f64_arg(args, 0, "shape")?;
            let scale = parse_f64_arg(args, 1, "scale")?;
            run_derived(opts, rng, cmd, |src| {
                Ok(Value::Float(gamma(src, shape, scale)?))
            })?;
        }
        "beta" => {
            let alpha = parse_f64_arg(args, 0, "alpha")?;
            let beta_param = parse_f64_arg(args, 1, "beta")?;
            run_derived(opts, rng, cmd, |src| {
                Ok(Value::Float(beta(src, alpha, beta_param)?))
            })?;
        }
        "chi-squared" | "chisq" => {
            let k = parse_f64_arg(args, 0, "k")?;
            run_derived(opts, rng, "chi-squared", |src| {
                Ok(Value::Float(chi_squared(src, k)?))
            })?;
        }
        "lognormal" | "log-normal" => {
            let mu = parse_f64_arg(args, 0, "mu")?;
            let sigma = parse_f64_arg(args, 1, "sigma")?;
            run_derived(opts, rng, "lognormal", |src| {
                Ok(Value::Float(lognormal(src, mu, sigma)?))
            })?;
        }
        "weibull" => {
            let shape = parse_f64_arg(args, 0, "shape")?;
            let scale = parse_f64_arg(args, 1, "scale")?;
            run_derived(opts, rng, cmd, |src| {
                Ok(Value::Float(weibull(src, shape, scale)?))
            })?;
        }
        "cauchy" => {
            let x0 = parse_f64_arg(args, 0, "x0")?;
            let gamma_param = parse_f64_arg(args, 1, "gamma")?;
            run_derived(opts, rng, cmd, |src| {
                Ok(Value::Float(cauchy(src, x0, gamma_param)?))
            })?;
        }
        "pareto" => {
            let xm = parse_f64_arg(args, 0, "xm")?;
            let alpha = parse_f64_arg(args, 1, "alpha")?;
            run_derived(opts, rng, cmd, |src| {
                Ok(Value::Float(pareto(src, xm, alpha)?))
            })?;
        }
        "discrete" => {
            if args.is_empty() {
                return Err("discrete 至少需要一个权重".into());
            }
            let mut weights = Vec::with_capacity(args.len());
            for index in 0..args.len() {
                weights.push(parse_f64_arg(args, index, &format!("w{}", index + 1))?);
            }
            run_derived(opts, rng, cmd, |src| {
                Ok(Value::Int(discrete(src, &weights)? as i64))
            })?;
        }
        "shuffle" => {
            let n = parse_usize_arg(args, 0, "n")?;
            run_derived(opts, rng, cmd, |src| {
                Ok(Value::List(shuffle(src, n)?))
            })?;
        }
        "sample" => {
            let n = parse_usize_arg(args, 0, "n")?;
            let k = parse_usize_arg(args, 1, "k")?;
            run_derived(opts, rng, cmd, |src| {
                Ok(Value::List(sample(src, n, k)?))
            })?;
        }
        "uuid" => {
            run_derived(opts, rng, cmd, |src| {
                Ok(Value::Text(generate_uuid(src)?))
            })?;
        }
        "token" => {
            let bytes_len = parse_usize_arg(args, 0, "bytes")?;
            if bytes_len == 0 || bytes_len > 4096 {
                return Err("token 的字节数须在 1..4096 内".into());
            }
            run_derived(opts, rng, cmd, |src| {
                let mut buf = vec![0u8; bytes_len];
                src.fill_bytes(&mut buf)?;
                Ok(Value::Text(
                    buf.iter().map(|b| format!("{:02x}", b)).collect(),
                ))
            })?;
        }
        _ => return Ok(false),
    }
    Ok(true)
}

#[cfg(test)]
mod repl_tests {
    use super::{apply_repl_set, parse_repl_line, Format, Options, ReplAction, DEFAULT_TIMEOUT_MS, MAX_COUNT};

    fn base_options() -> Options {
        Options {
            port: None,
            baud: None,
            timeout_ms: DEFAULT_TIMEOUT_MS,
            count: 1,
            format: Format::Auto,
            quiet: false,
            include_bt: false,
            no_fallback: false,
            system_entropy: false,
            repl: false,
            command: "probe".into(),
            args: Vec::new(),
        }
    }

    #[test]
    fn repl_parses_control_actions() {
        let state = base_options();
        assert!(matches!(parse_repl_line("exit", &state), Ok(ReplAction::Exit)));
        assert!(matches!(parse_repl_line("quit", &state), Ok(ReplAction::Exit)));
        assert!(matches!(parse_repl_line("help", &state), Ok(ReplAction::Help)));
        assert!(matches!(parse_repl_line("info", &state), Ok(ReplAction::Info)));
        assert!(matches!(parse_repl_line("discover", &state), Ok(ReplAction::Discover)));
        assert!(matches!(parse_repl_line("reconnect", &state), Ok(ReplAction::Reconnect)));
        match parse_repl_line("set count 10", &state) {
            Ok(ReplAction::Set(k, v)) => {
                assert_eq!(k, "count");
                assert_eq!(v, "10");
            }
            other => panic!("unexpected: {:?}", other),
        }
    }

    #[test]
    fn repl_parses_inline_options_and_set() {
        let mut state = base_options();
        match parse_repl_line("raw -n 5 -f json -q", &state) {
            Ok(ReplAction::Command(o)) => {
                assert_eq!(o.command, "raw");
                assert_eq!(o.count, 5);
                assert_eq!(o.format, Format::Json);
                assert!(o.quiet);
            }
            other => panic!("unexpected: {:?}", other),
        }
        assert_eq!(state.count, 1);
        apply_repl_set(&mut state, "count", "7").unwrap();
        apply_repl_set(&mut state, "format", "hex").unwrap();
        apply_repl_set(&mut state, "quiet", "on").unwrap();
        assert_eq!(state.count, 7);
        assert_eq!(state.format, Format::Hex);
        assert!(state.quiet);
        match parse_repl_line("poisson 5", &state) {
            Ok(ReplAction::Command(o)) => {
                assert_eq!(o.command, "poisson");
                assert_eq!(o.args, vec!["5"]);
                assert_eq!(o.count, 7);
            }
            other => panic!("unexpected: {:?}", other),
        }
        assert!(parse_repl_line("raw -n 0", &state).is_err());
        assert!(parse_repl_line("raw -f unknown", &state).is_err());
        assert!(apply_repl_set(&mut state, "count", &format!("{}", MAX_COUNT + 1)).is_err());
    }
}
