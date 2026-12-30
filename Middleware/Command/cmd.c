/**
  * @file    cmd.c
  * @brief   HEX 命令模块入口: 装配运行时回调、命令表并驱动前台解析
  * @note    USART1 强制 HEX 协议与严格 CRC; 不启用字符串命令与脚本引擎。
  */

#include "cmd.h"
#include "usbd_cdc_if.h"

/* HEX 帧体 TLSF 池，静态分配避免占用栈，容量由 CMD_RUNTIME_ARENA_SIZE 决定。 */
static uint64_t s_CmdArena[CMD_RUNTIME_ARENA_SIZE / sizeof(uint64_t)];
CmdRuntimeStats_T g_CMD_RuntimeStats;

/**
  * @brief  HEX 运行时回调: 把解析好的 HEX 数据包转交给命令处理层
  * @param  context 运行时上下文（本模块未使用）
  * @param  port 串口号，标识数据包来源  * @param  packet 已解析的 HEX 数据包
  * @retval 无
  * @note   packet->data 指向运行时 TLSF 池内的帧体，回调返回后即被释放，
  *         不得跨回调保存该指针。
  */
static void CMD_RuntimeHexPacket(void *context, uint8_t port, CmdHexDataPacket_T *packet)
{
    (void)context;
    CMD_HexProcess(port, packet);
}

/**
  * @brief  IDLE 运行时回调: 把串口 IDLE 中断收到的单字节送入命令解析器
  * @param  context 运行时上下文（本模块未使用）
  * @param  port 串口号
  * @param  byte 收到的字节
  * @retval 无
  */
static void CMD_RuntimeIdleByte(void *context, uint8_t port, uint8_t byte)
{
    (void)context;
    CMD_IDLE_Read((UartPort_T)port, byte);
}

/**
  * @brief  CRC 错误回调: 组一帧错误应答回给上位机，便于定位通信问题
  * @param  context 运行时上下文（本模块未使用）
  * @param  port 串口号
  * @param  command 出错的命令号
  * @param  calculated 本地计算出的 CRC
  * @param  received 报文中携带的 CRC
  * @retval 无  * @note   错误帧数据区为 0xFF + calculated(4,BE) + received(4,BE)，共 9 字节;
  *         两个 CRC 都回传，现场可直接比对是位错还是字节序错。
  */
static void CMD_RuntimeCrcError(void *context, uint8_t port, uint8_t command,
                                uint32_t calculated, uint32_t received)
{
    uint8_t data[9] = { 0 };
    CmdHexDataPacket_T packet = { 0 };

    (void)context;
    packet.commandId = command;
    packet.funcId = CMD_HEX_CALLBACK_ERROR;
    packet.data = data;
    packet.dataLength = sizeof(data);
    CMD_HexWriteInt8(&packet, 0, CMD_HEX_CHECK_ERROR_CMD);
    CMD_HexWriteInt32(&packet, 1, calculated);
    CMD_HexWriteInt32(&packet, 5, received);
    CMD_SendHexData(port, &packet);
}

/**
  * @brief  毫秒时钟回调: 向运行时提供统一时基用于超时判定
  * @param  context 运行时上下文（本模块未使用）
  * @retval 当前 HAL 系统毫秒计数
  */
static uint32_t CMD_RuntimeMilliseconds(void *context)
{
    (void)context;
    return HAL_GetTick();
}

/**
 * @brief  发送回调: 把运行时产生的字节写入对应通道的 TX FIFO
 * @param  context 运行时上下文（本模块未使用）
 * @param  port 通道号，COM1~COM4 走 USART，CMD_USB_CDC_PORT 走 USB 虚拟串口
 * @param  data 待发送字节首地址
 * @param  length 字节数
 * @retval 1 已入队; 0 端口无效或发送未使能
 * @note   不在发送前用 FIFO_GetRemain 整帧拒收: 460800 下多帧连续应答会瞬间填满
 *         TX FIFO，提前拒收会静默丢弃请求。本回调运行在 CMD_PortProcess 前台，
 *         交给 UART_SendArray 分块入队并限时等待 DMA 腾空，实现背压而非丢包。
 *         USB CDC 通道写入 CDC_SendArray()，由 CDC_Task() 按 USB 整包发出。
 */
static uint8_t CMD_RuntimeSend(void *context, uint16_t port, const uint8_t *data, uint16_t length)
{
    UartBlock_T *block;
    uint32_t before;

    (void)context;
    if (port == CMD_USB_CDC_PORT)
    {
        return CDC_SendArray(data, length);
    }

    block = UART_FindBlockByPort((UartPort_T)port);
    if ((block == NULL) || (!block->TxEnable))
    {
        return 0U;
    }

    before = block->TxDroppedBytes;
    CMD_SendArray(port, (uint8_t *)data, length);
    return (block->TxDroppedBytes == before) ? 1U : 0U;
}

/**
  * @brief  命令模块初始化: 装配运行时回调并注册 HEX 命令表
  * @param  无
  * @retval 无
    * @note   仅开启 COM1（USART1，460800）与 USB CDC 虚拟串口，两者强制 HEX 协议与严格 CRC 校验;
  *         COM2~COM4 不初始化、不参与命令解析; 运行时初始化失败时调用 Assert_Failed()。
  */
void CMD_Init(void)
{
    const CmdRuntimeHooks_T hooks = {
        .hexPacket = CMD_RuntimeHexPacket,
        .idleByte = CMD_RuntimeIdleByte,
        .crcError = CMD_RuntimeCrcError,
        .send = CMD_RuntimeSend,
        .milliseconds = CMD_RuntimeMilliseconds,
    };

    _Static_assert(CMD_USB_CDC_PORT == COM_COUNT, "USB CDC logical port must follow physical ports");
    _Static_assert(CMD_COM_COUNT == COM_COUNT + 1U, "Command/UART port count mismatch");
    if (!CMD_RuntimeInit(s_CmdArena, sizeof(s_CmdArena), &hooks))
    {
        Assert_Failed(__FILE__, __LINE__);
        return;
    }

    CMD_IO_Init(CMD_IO_UartSink);
    CMD_HexProcInit();
    g_CMD.receiveMode |= 0x01U;
    g_CMD.hexStrictMode |= 0x01U;
    (void)CMD_RuntimeSetProtocol((uint8_t)COM1, CMD_PROTOCOL_HEX);
    (void)CMD_RuntimeSetProtocol((uint8_t)CMD_USB_CDC_PORT, CMD_PROTOCOL_HEX);
    CMD_RuntimeGetStats(&g_CMD_RuntimeStats);
}

/**
  * @brief  兼容入口: 把一段接收缓冲喂给命令运行时解析
  * @param  comX 串口号
  * @param  rxData 接收数据首地址
  * @param  rxDataLength 字节数  * @param  strictMode 严格模式标志，非 0 启用严格 CRC 校验
  * @retval 1 本次馈入产生至少一帧有效 HEX; 0 其他情况
  * @note   调用后刷新 g_CMD_RuntimeStats，便于主循环读取最新统计。
  */
uint8_t CMD_ProcessDFA(uint8_t comX, uint8_t *rxData, uint16_t rxDataLength, uint8_t strictMode)
{
    uint8_t result = CMD_RuntimeFeed(comX, rxData, rxDataLength, strictMode);

    CMD_RuntimeGetStats(&g_CMD_RuntimeStats);
    return result;
}

/**
  * @brief  命令前台任务: 收包解析、超时半帧清理与统计刷新
  * @param  无
  * @retval 无  * @note   依次执行 CMD_PortProcess() 取 RxFIFO 并触发解析与回复、CDC_Task()
 *         处理 USB 虚拟串口收发、CMD_RuntimePoll() 清理超时半帧、
 *         CMD_RuntimeGetStats() 刷新统计快照。
 *         必须在主循环周期调用，不得在中断或接收回调内调用。
 */
void CMD_Task(void)
{
    CMD_PortProcess();
    CDC_Task();
    CMD_RuntimePoll();
    CMD_RuntimeGetStats(&g_CMD_RuntimeStats);
}
