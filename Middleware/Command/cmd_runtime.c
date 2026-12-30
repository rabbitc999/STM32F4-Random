/**
  * @file    cmd_runtime.c
  * @brief   HEX 命令运行时（由 C++ 版 cmd_runtime.cpp 转化而来）
  * @note    纯 C11 实现: 无 STL、异常、RTTI、全局 new 或静态构造函数。
  *          使用调用方注入的 TLSF 内存池分配帧体，所有解析与发送都在前台协作执行。
  */

#include "cmd_runtime.h"
#include "cmd_hex_parser.h"
#include "../Allocator/pool.h"

#include <string.h>

/**
  * @brief  单个端口的解析通道状态
  */
typedef struct __CmdRuntimeChannel_T
{
    CmdHexParser_T hex;   /* HEX 帧解析器 */
    CmdProtocol_T protocol; /* 当前协议 */
    uint32_t lastByteMs;  /* 最近一次喂入字节的毫秒时间戳 */
} CmdRuntimeChannel_T;

/**
  * @brief  运行时实例状态
  */
typedef struct __CmdRuntime_T
{
    MemoryPool pool;                             /* 帧体内存池 */
    CmdRuntimeHooks_T hooks;                     /* 宿主回调集合 */
    CmdRuntimeStats_T stats;                     /* 运行统计 */
    CmdRuntimeChannel_T channels[CMD_COM_COUNT]; /* 各端口解析通道 */
    uint8_t initialized;                         /* 初始化标志 */
    uint8_t feeding;                             /* 重入保护标志 */
} CmdRuntime_T;

/* 静态全局实例: 不依赖动态初始化，进入 main 前全部为零 */
static CmdRuntime_T s_Runtime;

/**
  * @brief  内存池分配回调，供命令解析器申请帧体缓冲
  * @param  context 运行时实例指针
  * @param  bytes 需分配的字节数
  * @retval 分配到的内存指针; 失败返回 NULL 并累计分配失败次数
  */
static void *RuntimeAllocate(void *context, size_t bytes)
{
    CmdRuntime_T *self = (CmdRuntime_T *)context;
    void *result = memoryPoolAllocate(&self->pool, bytes, 8U);

    if (result == NULL)
    {
        self->stats.allocationFailures++;
    }

    return result;
}

/**
  * @brief  内存池释放回调，供命令解析器归还帧体缓冲
  * @param  context 运行时实例指针
  * @param  pointer 待释放的内存指针
  * @retval 无
  */
static void RuntimeRelease(void *context, void *pointer)
{
    CmdRuntime_T *self = (CmdRuntime_T *)context;

    if (!memoryPoolRelease(&self->pool, pointer))
    {
        self->stats.invalidFrees++;
    }
}

/**
  * @brief  HEX 帧解析成功回调: 累计帧数并转发给上层钩子
  * @param  context 运行时实例指针
  * @param  port 来源端口号
  * @param  packet 解析出的 HEX 数据包
  * @retval 无
  */
static void RuntimeHexPacket(void *context, uint8_t port, CmdHexDataPacket_T *packet)
{
    CmdRuntime_T *self = (CmdRuntime_T *)context;

    self->stats.hexFrames++;
    if (self->hooks.hexPacket != NULL)
    {
        self->hooks.hexPacket(self->hooks.context, port, packet);
    }
}

/**
  * @brief  CRC 校验错误回调: 累计错误数并转发给上层钩子
  * @param  context 运行时实例指针
  * @param  port 来源端口号
  * @param  command 命令字
  * @param  expected 期望 CRC 值
  * @param  received 实际收到的 CRC 值
  * @retval 无
  */
static void RuntimeCrcError(void *context, uint8_t port, uint8_t command,
                            uint32_t expected, uint32_t received)
{
    CmdRuntime_T *self = (CmdRuntime_T *)context;

    self->stats.crcErrors++;
    if (self->hooks.crcError != NULL)
    {
        self->hooks.crcError(self->hooks.context, port, command, expected, received);
    }
}

/**
  * @brief  复位单个端口的解析状态
  * @param  self 运行时实例指针
  * @param  port 端口号
  * @retval 无
  */
/* 归还端口当前占用的帧体并回到空闲态，供超时、协议切换与初始化复用。 */
static void RuntimeReset(CmdRuntime_T *self, uint8_t port)

{
    CmdHexParser_Reset(&self->channels[port].hex);
}

/**
  * @brief  反初始化运行时，复位所有端口解析状态
  * @param  self 运行时实例指针
  * @retval 无
    * @note   仅当已初始化时才执行复位; 不清零统计。

  */
static void RuntimeDeinit(CmdRuntime_T *self)
{
    uint8_t port;

    if (self->initialized != 0U)
    {
        for (port = 0U; port < CMD_COM_COUNT; port++)
        {
            RuntimeReset(self, port);
        }
    }
    self->initialized = 0U;
}

/**
  * @brief  初始化运行时: 内存池、钩子与各端口解析器
  * @param  self 运行时实例指针
  * @param  arena 供内存池使用的内存块
  * @param  bytes 内存块字节数
  * @param  output 输出钩子集合，不可为空
  * @retval 1 初始化成功; 0 参数非法或正在馈入数据
  */
static uint8_t RuntimeInit(CmdRuntime_T *self, void *arena, size_t bytes,
                           const CmdRuntimeHooks_T *output)
{
    CmdAllocator_T allocator;
    CmdHexSink_T hexSink;
    uint8_t port;

    if (self->feeding != 0U)
    {
        return 0U;
    }

        /* 把 TLSF 池包装成 CmdAllocator_T 与 CmdHexSink_T 注入所有端口的解析器。 */
    RuntimeDeinit(self);
    (void)memset(&self->stats, 0, sizeof(self->stats));

    if ((output == NULL) || (!memoryPoolInit(&self->pool, arena, bytes)))
    {
        return 0U;
    }

    self->hooks = *output;
    allocator.context = self;
    allocator.allocate = RuntimeAllocate;
    allocator.release  = RuntimeRelease;
    hexSink.context  = self;
    hexSink.packet   = RuntimeHexPacket;
    hexSink.crcError = RuntimeCrcError;

    for (port = 0U; port < CMD_COM_COUNT; port++)
    {
        CmdRuntimeChannel_T *channel = &self->channels[port];

        CmdHexParser_Init(&channel->hex, allocator, hexSink, port);
        channel->protocol   = CMD_PROTOCOL_AUTO;
        channel->lastByteMs = 0U;
    }

    self->initialized = 1U;
    return 1U;
}

/**
  * @brief  向指定端口馈入接收字节，仅按 HEX 协议解析
  * @param  self 运行时实例指针
  * @param  port 端口号
  * @param  data 数据缓冲区
  * @param  bytes 数据字节数
  * @param  strict 是否启用严格 CRC 校验
  * @retval 1 本次馈入产生至少一帧 HEX; 0 其他情况
  * @note   支持超时复位与重入保护。
  */
static uint8_t RuntimeFeed(CmdRuntime_T *self, uint8_t port, const uint8_t *data,
                           size_t bytes, uint8_t strict)
{
    CmdRuntimeChannel_T *channel;
    uint32_t now;
    uint32_t before;
    size_t index;

    if ((self->initialized == 0U) || (port >= CMD_COM_COUNT) ||
        (data == NULL) || (bytes == 0U))
    {
        return 0U;
    }
    if (self->feeding != 0U)
    {
        self->stats.reentryRejected++;
        return 0U;
    }

    channel = &self->channels[port];
    if (channel->protocol == CMD_PROTOCOL_DISABLED)
    {
        return 0U;
    }

        /* feeding 阻止回调内再次喂入破坏解析状态机; 半帧超时先复位再处理本批字节。 */
    self->feeding = 1U;
    now = (self->hooks.milliseconds != NULL) ? self->hooks.milliseconds(self->hooks.context) : 0U;
    if ((CmdHexParser_Active(&channel->hex) != 0U) &&
        (self->hooks.milliseconds != NULL) &&
        ((uint32_t)(now - channel->lastByteMs) >= CMD_RUNTIME_TIMEOUT_MS))
    {
        RuntimeReset(self, port);
        self->stats.timeouts++;
    }

    channel->lastByteMs = now;
    before = self->stats.hexFrames;
    for (index = 0U; index < bytes; index++)
    {
        (void)CmdHexParser_Feed(&channel->hex, data[index], strict);
    }
    self->feeding = 0U;

    return (uint8_t)(self->stats.hexFrames != before);
}

/**
  * @brief  构造并发送一帧 HEX 数据包（含帧头、时间戳、CRC 与帧尾）
  * @param  self 运行时实例指针
  * @param  port 目标端口号
  * @param  packet 待发送数据包
  * @param  timestamp 时间戳（毫秒）
  * @retval 1 发送被底层接受; 0 参数非法、内存不足或被拒
  */
static uint8_t RuntimeSend(CmdRuntime_T *self, uint16_t port,
                           const CmdHexDataPacket_T *packet, uint64_t timestamp)
{
    uint16_t length;
    uint16_t bytes;
    uint8_t *frame;
    uint32_t crc;
    uint8_t accepted;
    uint8_t i;

    if ((self->initialized == 0U) || (port >= CMD_COM_COUNT) || (packet == NULL) ||
        (packet->dataLength > CMD_HEX_MAX_PAYLOAD) ||
        ((packet->dataLength != 0U) && (packet->data == NULL)) ||
        (self->hooks.send == NULL))
    {
        self->stats.transmitRejected++;
        return 0U;
    }

        /* 整帧布局 55 AA | cmd func len(2) timestamp(8) payload | CRC32(4) | FF FE，
     * 共 20 + payload 字节。CRC32 覆盖 cmd 到 payload 末尾; 帧体在 TLSF 池临时缓存，
     * send 回调同步拷贝后立即归还，避免发送期间占用池内存。 */
    length = packet->dataLength;
    bytes  = (uint16_t)(length + 20U);

    frame  = (uint8_t *)RuntimeAllocate(self, bytes);
    if (frame == NULL)
    {
        self->stats.transmitRejected++;
        return 0U;
    }

    frame[0] = CMD_HEX_HEADER_1;
    frame[1] = CMD_HEX_HEADER_2;
    frame[2] = packet->commandId;
    frame[3] = packet->funcId;
    frame[4] = (uint8_t)(length >> 8);
    frame[5] = (uint8_t)length;
    for (i = 0U; i < 8U; i++)
    {
        frame[6U + i] = (uint8_t)(timestamp >> (56U - 8U * i));
    }
    if (length != 0U)
    {
        (void)memcpy(frame + 14U, packet->data, length);
    }

    crc = CmdHexParser_Crc32(frame + 2U, (size_t)length + 12U);
    for (i = 0U; i < 4U; i++)
    {
        frame[14U + length + i] = (uint8_t)(crc >> (24U - 8U * i));
    }
    frame[18U + length] = CMD_HEX_FOOTER_1;
    frame[19U + length] = CMD_HEX_FOOTER_2;

    accepted = self->hooks.send(self->hooks.context, port, frame, bytes);
    RuntimeRelease(self, frame);
    if (!accepted)
    {
        self->stats.transmitRejected++;
    }

    return accepted;
}

/**
  * @brief  初始化命令运行时（对外 API）
  * @param  arena 供内存池使用的内存块
  * @param  bytes 内存块字节数
  * @param  hooks 输出钩子集合
  * @retval 1 成功; 0 失败
  */
uint8_t CMD_RuntimeInit(void *arena, size_t bytes, const CmdRuntimeHooks_T *hooks)
{
    return RuntimeInit(&s_Runtime, arena, bytes, hooks);
}

/**
  * @brief  反初始化命令运行时（对外 API）
  * @note   正在馈入数据时跳过，避免破坏解析状态。
    * @param  无
  * @retval 无
  */
void CMD_RuntimeDeinit(void)
{
    if (s_Runtime.feeding == 0U)
    {
        RuntimeDeinit(&s_Runtime);
    }
}

/**
    * @brief  轮询各端口，复位超时未完成的解析会话 (对外 API)
  * @param  无
  * @retval 无
  * @note   前台兜底清理未完成半帧，防止帧体缓冲被静默端口长期占用。
  */

void CMD_RuntimePoll(void)
{
    uint32_t now;
    uint8_t port;

    if ((s_Runtime.initialized == 0U) || (s_Runtime.feeding != 0U) ||
        (s_Runtime.hooks.milliseconds == NULL))
    {
        return;
    }

    now = s_Runtime.hooks.milliseconds(s_Runtime.hooks.context);
    for (port = 0U; port < CMD_COM_COUNT; port++)
    {
        CmdRuntimeChannel_T *channel = &s_Runtime.channels[port];

        if ((CmdHexParser_Active(&channel->hex) != 0U) &&
            ((uint32_t)(now - channel->lastByteMs) >= CMD_RUNTIME_TIMEOUT_MS))
        {
            RuntimeReset(&s_Runtime, port);
            s_Runtime.stats.timeouts++;
        }
    }
}

/**
  * @brief  向端口馈入接收字节（对外 API）
  * @param  port 端口号
  * @param  data 数据字节首地址
  * @param  bytes 数据字节数
  * @param  strict 是否严格解析（非 0 为真）
  * @retval 1 产生完整 HEX 帧; 0 其他
  */
uint8_t CMD_RuntimeFeed(uint8_t port, const uint8_t *data, size_t bytes, uint8_t strict)
{
    return RuntimeFeed(&s_Runtime, port, data, bytes, strict);
}

/**
  * @brief  设置端口使用的解析协议（对外 API）
  * @param  port 端口号
  * @param  protocol 协议类型
  * @retval 1 成功; 0 参数非法或正在馈入数据
  */
uint8_t CMD_RuntimeSetProtocol(uint8_t port, CmdProtocol_T protocol)
{
    if ((s_Runtime.initialized == 0U) || (s_Runtime.feeding != 0U) ||
        (port >= CMD_COM_COUNT) ||
        (protocol < CMD_PROTOCOL_AUTO) || (protocol > CMD_PROTOCOL_DISABLED))
    {
        return 0U;
    }

    RuntimeReset(&s_Runtime, port);
    s_Runtime.channels[port].protocol = protocol;
    return 1U;
}

/**
  * @brief  复位指定端口的解析状态（对外 API）
  * @param  port 端口号
  * @retval 无
  */
void CMD_RuntimeResetPort(uint8_t port)
{
    if ((s_Runtime.initialized != 0U) && (s_Runtime.feeding == 0U) &&
        (port < CMD_COM_COUNT))
    {
        RuntimeReset(&s_Runtime, port);
    }
}

/**
  * @brief  发送 HEX 数据包（对外 API）
  * @param  port 目标端口号
  * @param  packet 待发送数据包
  * @param  timestampMs 时间戳（毫秒）
  * @retval 1 成功; 0 失败
  */
uint8_t CMD_RuntimeSendHex(uint16_t port, const CmdHexDataPacket_T *packet, uint64_t timestampMs)
{
    return RuntimeSend(&s_Runtime, port, packet, timestampMs);
}

/**
    * @brief  获取 runtime 共享 TLSF 内存池
  * @param  无

  * @retval 池指针; CMD_RuntimeInit 之前返回 NULL
  */
void *CMD_RuntimeGetPool(void)
{
    return (s_Runtime.initialized != 0U) ? (void *)&s_Runtime.pool : NULL;
}

/**
  * @brief  读取运行时统计信息（对外 API）
  * @param  stats 输出统计结构
  * @retval 无
  */
void CMD_RuntimeGetStats(CmdRuntimeStats_T *stats)
{
    if (stats == NULL)
    {
        return;
    }

    *stats = s_Runtime.stats;
    stats->capacity   = (uint32_t)s_Runtime.pool.capacity;
    stats->usedBytes  = (uint32_t)s_Runtime.pool.stats.liveBytes;
    stats->peakBytes  = (uint32_t)s_Runtime.pool.stats.peakBytes;
    stats->liveBlocks = (uint32_t)s_Runtime.pool.stats.liveBlocks;
}
