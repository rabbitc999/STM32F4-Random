# 硬件随机数生成器

一块 STM32F407VET6 开发板，用芯片自带的随机数电路出数，通过串口送到电脑。固件只管产数和应答，电脑端用 Rust 或 Python 取数、生成分布样本和做抽样。未检测到板子时自动回退到操作系统真随机熵源，并在输出中标明当前熵源。

![开发板实物](image/实物照片.jpg)

![开发板运行](image/运行图.jpg)

## 能做什么

- 板子直接给原始 32 位随机数，也能按指定区间和分布出数
- 固件支持均匀整数、均匀浮点、正态、指数、伯努利和字节流
- 电脑端另外提供泊松、二项、Gamma、Beta、洗牌、抽样、UUID、随机 token 等 15 种生成方式，样本都来自板子的真随机输出
- 插上 USB 跑命令会自动找端口，不用先去设备管理器查 COM 号
- 没接板子也能跑：自动回退 Windows BCryptGenRandom 或 getrandom 熵池，stderr 与 json 的 source 字段会标明熵源
- 能查设备状态和传输统计，线松了或者丢包时方便定位

## 快速开始

把 USB 转串口接到板子的 PA9 和 PA10，通电后一键构建。三个入口做同样的事，编译固件和 Rust 命令行，产物放进 `dist/`。

```bash
bash build.sh            # Git Bash / Linux / macOS
```

```powershell
.\build.ps1              # PowerShell
```

```cmd
build.cmd                # 双击或命令行
```

Keil 工程在 `Project/MDK-ARM/Project.uvprojx`，可以直接打开编译下载。实测烧录用 OpenOCD 加 CMSIS-DAP 写 `dist/firmware.elf`。

电脑端任选一套，不用装额外依赖。

```bash
cd RustCLI && cargo test --offline && cargo build --release --offline
python -m unittest
```

跑通第一条命令。不带端口参数时会自动探测。

```bash
cargo run --release --offline -- discover
cargo run --release --offline -- -p COM7 raw -n 10
python -m PythonLib -p COM7 raw -n 10
python -m PythonLib status
```

蓝牙虚拟串口在部分电脑上打开会卡住，自动探测默认跳过它。确实要走蓝牙时给 Rust 命令加 `--include-bt`。

不带板子时所有产数与派生命令都能直接跑，加 `--system-entropy` 可跳过串口探测，加 `--no-fallback` 则要求必须有板子：

```bash
cargo run --release --offline -- --system-entropy -n 10 raw -f json
python -m PythonLib --system-entropy -n 10 raw -f json
cargo run --release --offline -- --no-fallback raw
python -m PythonLib --no-fallback raw
```

`status` 与 `dma-status` 只读板级寄存器和 DMA 计数，系统熵源下会明确报错。

## 交互模式

`repl` 子命令或 `--repl` 选项进入交互模式，启动时只探测一次，后续命令复用同一会话与熵源，不用每条命令重新扫端口：

```bash
./dist/stm32-rng-cli.exe repl
python -m PythonLib repl
```

交互行支持全部产数与派生命令，行内 `-n`、`-f`、`-q` 只对本行生效。另有 `info` 查看当前熵源、`set count N`、`set format FMT`、`set quiet on|off` 修改默认设置、`discover` 重新枚举端口、`reconnect` 重新探测、`help`、`exit`（Ctrl-D 也可退出）。

```text
rng> info
rng> raw -n 5 -f json
rng> set format json
rng> poisson 5
rng> exit
```

## 文档

- [01-实测指标](doc/01-实测指标.md) 吞吐、统计检验和各项测试的实际结果
- [02-技术原理](doc/02-技术原理.md) 随机数来源、串口传输、帧格式与分布算法
- [文档索引](doc/00-索引.md) 全部文档导航
- [AGENTS.md](AGENTS.md) 改代码前要守的约定

## 目录

- [Board/](Board/) 板级驱动，随机数、串口收发与系统基础
- [Middleware/](Middleware/) 命令解析、帧处理与内存池
- [User/](User/) 主循环和周期任务
- [Project/](Project/) 固件构建脚本、链接脚本与 Keil 工程
- [RustCLI/](RustCLI/) Rust 命令行工具
- [PythonLib/](PythonLib/) Python 客户端与分布库
- [doc/](doc/) 实测指标与技术原理
- [image/](image/) 开发板实物与运行照片

## 测试

```bash
cd RustCLI && cargo test --offline
python -m unittest
```

`python test_usb_cdc_loopback.py` 按固件 CDC 参数做主机侧闭环收发；板子通过 PA11/PA12 接入并枚举出 `STM32 RNG VCP` 后加 `--port COMx` 可对真机 CDC 端口跑同一套闭环。

连上板子后跑 `test_rng_hex.py`、`test_dma_460800.py`、`test_rust_derived.py` 和 `test_pythonlib.py` 可以看完整回归结果，具体数字记在 [01-实测指标](doc/01-实测指标.md)。

## 许可证

以 MIT 许可证发布，见 [LICENSE](LICENSE)。
