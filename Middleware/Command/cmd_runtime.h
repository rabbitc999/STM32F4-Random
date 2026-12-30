#ifndef __CMD_RUNTIME_H
#define __CMD_RUNTIME_H

#include "cmd_hex.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief 端口解析协议选择: HEX / 关闭
  * @note  RuntimeFeed() 只按 HEX 解析，除 CMD_PROTOCOL_DISABLED 外其余取值行为相同;
  *         CMD_PROTOCOL_STRING 为历史枚举值，当前未启用字符串命令。
  */
typedef enum __CmdProtocol_T
{
    CMD_PROTOCOL_AUTO,
    CMD_PROTOCOL_HEX,
    CMD_PROTOCOL_STRING,
    CMD_PROTOCOL_DISABLED
} CmdProtocol_T;

/**
  * @brief 运行时回调集合: 由宿主层装配，把底层收发能力注入协议运行时
  */
typedef struct __CmdRuntimeHooks_T
{
    void *context;                                                /* 宿主上下文，回调时原样传回 */
    void (*hexPacket)(void *, uint8_t, CmdHexDataPacket_T *);     /* 完整 HEX 帧回调 */
    void (*idleByte)(void *, uint8_t, uint8_t);                   /* 单字节回调槽位，当前运行时未调用 */
    void (*crcError)(void *, uint8_t, uint8_t, uint32_t, uint32_t); /* CRC 错误回调，参数为端口、命令、期望值、实际值 */
    /* 必须同步拷贝全部字节，或者不发送任何字节直接拒绝; 返回 1 表示接受，0 表示拒绝 */
    uint8_t (*send)(void *, uint16_t, const uint8_t *, uint16_t);  /* 整帧发送回调 */
    uint32_t (*milliseconds)(void *);                             /* 毫秒时钟，用于半帧超时判定 */
} CmdRuntimeHooks_T;

/**
  * @brief 运行时统计快照: 内存池用量、帧数与各类拒绝/错误计数
  */
typedef struct __CmdRuntimeStats_T
{
    uint32_t capacity, usedBytes, peakBytes, liveBlocks; /* TLSF 池容量、当前占用、占用峰值、活动块数 */
    uint32_t allocationFailures, invalidFrees;          /* 帧体分配失败次数、非法释放次数 */
    uint32_t hexFrames, crcErrors;                      /* 有效 HEX 帧数、CRC 错误帧数 */
    uint32_t timeouts, reentryRejected, transmitRejected; /* 半帧超时、重入拒绝、发送拒绝次数 */
} CmdRuntimeStats_T;

/* 仅前台协作任务使用; 初始化与复位不得在回调中执行。 */
/**
  * @brief  用给定内存池与回调初始化协议运行时
  * @param  arena: 内存池首地址
  * @param  bytes: 池字节数
  * @param  hooks: 回调集合  * @retval 1 成功; 0 失败
  * @note   初始化会清零统计并复位所有端口解析器; arena 与 hooks 不可为空，
  *         arena 容量须满足 memoryPoolInit() 的对齐与范围要求。
  */
uint8_t CMD_RuntimeInit(void *arena, size_t bytes, const CmdRuntimeHooks_T *hooks);
/**  * @brief  反初始化协议运行时
  * @param  无
  * @retval 无
  * @note   复位各端口解析状态并归还帧体，不清零统计; 正在馈入数据时跳过。
  */
void CMD_RuntimeDeinit(void);
/**
  * @brief  轮询运行时: 清理超时半帧并刷新内部状态
  * @param  无  * @retval 无
  * @note   半帧超过 CMD_RUNTIME_TIMEOUT_MS 未收到新字节时复位该端口并累计 timeouts;
  *         正在馈入数据时跳过。
  */
void CMD_RuntimePoll(void);
/**
  * @brief  把一段接收数据喂给指定端口的协议解析器
  * @param  port: 端口号
  * @param  data: 数据首地址
  * @param  bytes: 字节数
  * @param  strict: 严格模式标志  * @retval 1 本次馈入产生至少一帧有效 HEX; 0 其他情况
  * @note   喂入前按 lastByteMs 判定半帧超时; 回调重入时拒绝并累计 reentryRejected，
  *         避免回调内再次喂入破坏解析状态机。
  */
uint8_t CMD_RuntimeFeed(uint8_t port, const uint8_t *data, size_t bytes, uint8_t strict);
/**
  * @brief  设置指定端口的解析协议
  * @param  port: 端口号
  * @param  protocol: 协议枚举  * @retval 1 成功; 0 失败
  * @note   切换前先复位该端口解析状态并归还帧体; 正在馈入数据时返回 0。
  */
uint8_t CMD_RuntimeSetProtocol(uint8_t port, CmdProtocol_T protocol);
/**
  * @brief  复位指定端口的解析状态机
  * @param  port: 端口号  * @retval 无
  * @note   归还该端口正在使用的帧体并回到空闲态; 端口越界或正在馈入数据时忽略。
  */
void CMD_RuntimeResetPort(uint8_t port);
/**
  * @brief  通过运行时发送一帧 HEX（内部统一加时间戳并同步拷贝字节）
  * @param  port: 端口号
  * @param  packet: 数据包
  * @param  timestampMs: 时间戳（毫秒）  * @retval 1 已发出; 0 端口/空间不可用
  * @note   在 TLSF 池中组装整帧，CRC32 覆盖 cmd 到 payload 末尾; send 回调同步拷贝后
  *         立即归还帧体，payload 上限 CMD_HEX_MAX_PAYLOAD，拒绝时累计 transmitRejected。
  */
uint8_t CMD_RuntimeSendHex(uint16_t port, const CmdHexDataPacket_T *packet, uint64_t timestampMs);
/**
  * @brief  读取运行时统计快照  * @param  stats: 输出统计结构
  * @retval 无
  * @note   stats 为 NULL 时直接返回; 内存池相关字段直接取自 TLSF 统计。
  */
void CMD_RuntimeGetStats(CmdRuntimeStats_T *stats);

/**
  * @brief  取得协议运行时共享的 TLSF 内存池句柄
  * @retval 池指针; CMD_RuntimeInit 之前返回 NULL
  * @note   仅限前台任务上下文调用。
  */
void *CMD_RuntimeGetPool(void);

#ifdef __cplusplus
}
#endif

#endif
