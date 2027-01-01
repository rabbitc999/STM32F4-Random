# AGENTS.md

给接手仓库的 AI 和协作者。这里只放改代码前必须知道的红线，细则查 `doc/00-索引.md`。

## 真相源与口径

- 项目名称是硬件随机数生成器，STM32F407VET6，唯一物理串口 USART1，460800 8N1，另有一路 USB CDC 虚拟串口（PA11/PA12）复用同一套 HEX 命令。
- 帧协议以 `Middleware/Command/cmd_user_hex.c` 为准，Rust 侧 `RustCLI/src/protocol.rs` 与 Python 侧 `PythonLib/protocol.py` 必须对齐。改帧格式、CRC 覆盖范围、模式编号或参数编码时三处同步改，并跑真机回归。
- 实测指标写在 `doc/01-实测指标.md`，实现原理写在 `doc/02-技术原理.md`。参数或指标变化后同步 `README.md` 和这两份文档。

## 红线

1. 随机性只来自真随机熵源：板子在位时必须来自 STM32 片内硬件 RNG，SEIS/CEIS 错误在驱动里恢复重试，硬件失败返回错误帧；未检测到 STM32 时上位机允许回退到操作系统 CSPRNG（Windows BCryptGenRandom、Unix getrandom 熵池、Python os.urandom/secrets），并在 stderr 与 json 的 source 字段标明当前熵源。任何位置都不许回退确定性伪随机算法，单元测试里的确定性伪随机源只能用于测试算法边界。
2. 固件只初始化 USART1，不改 COM2/COM3/COM4 的时钟、GPIO、DMA 或中断配置；USB CDC 虚拟串口走 USB OTG FS，在命令层占逻辑端口 CMD_USB_CDC_PORT，不额外初始化物理 USART。
3. 单次请求最多 100 个 u32，最大应答帧 426 字节，必须留在 TX DMA 缓冲 512 字节以内。超过 100 个值由上位机分块，并逐块检查 seq 连续性。
4. 命令层发送不能因为 TX FIFO 剩余空间不足整帧就整帧拒收，高波特率突发会静默丢应答。分块入队并靠丢字节计数判断背压。
5. 蓝牙虚拟串口默认跳过，显式开启才探测；Windows 打开串口时清 DTR/RTS，避免拉住开发板复位。
6. 新增或改动代码补中文 API 注释和关键段落注释，写清参数、返回值、边界和设计原因。纯注释改动不夹带行为变更。
7. 注释与展示文案不用直角引号，不写刻意否定式对比和空洞套话，不用全角冒号、破折号和中文双引号。
8. 上位机两个命令行与库接口对齐，新增派生分布时 Rust 与 Python 两侧同步实现并互相比对统计结果。
9. 提交前跑 `bash build.sh`（Windows 也可用 `build.ps1` 或 `build.cmd`）完成固件编译、Rust 离线测试与构建，产物落到 `dist/`，再跑 Python 测试；连板子时跑 COM7 真机回归。烧录用 OpenOCD 加 CMSIS-DAP 写 `dist/firmware.elf`。

## 提交风格

- 提交信息只写一行短句，直接说这次改了什么，例如 `硬件随机数生成器初版`、`提示词禁止 AI 输出中文直角引号`。
- 不用标题加冒号的分段格式，不列改动清单，不写空泛总结和 AI 套话。
- 注释与展示文案的标点约束同样适用于提交信息。

## 文档导航

- `README.md` 项目介绍与快速开始
- [01-实测指标](doc/01-实测指标.md) 真机测试条件与具体数字
- [02-技术原理](doc/02-技术原理.md) 熵源、DMA、帧协议、分布算法与自动发现
- `doc/00-索引.md` 全部文档索引
- `image/实物照片.jpg` 开发板实物照片
