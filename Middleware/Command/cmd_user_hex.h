#ifndef __CMD_USER_HEX_H
#define __CMD_USER_HEX_H

#include "cmd_hex.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * HEX 随机数模式编号（请求帧 payload[0]）
 *
 * 请求帧: 55 AA 01 00 | len | timestamp(8) | mode(1) count(1) [params...] | CRC32 | FF FE
 * 回应帧: 55 AA 01 02 | len | timestamp(8) | seq(4) mode(1) count(1) values(4*count) | CRC32 | FF FE
 * 错误帧: 55 AA 01 01 | 0001 | timestamp(8) | errCode(1) | CRC32 | FF FE
 *
 * DMA_STATUS(0x7E) 回应 15 个 u32:seq / rxDmaEnabled / txDmaEnabled / rxDmaSize /
 * txDmaSize / rxBytes / rxHalfEvents / rxFullEvents / rxIdleEvents / rxDroppedBytes /
 * rxErrors / txBytes / txCompleteEvents / txDroppedBytes / txErrors
  * 所有数值按大端序传输; 浮点模式的输出为 IEEE754 单精度位模式 (u32)。
 * CRC32 覆盖 cmd 到 payload 末尾，多项式 0xEDB88320。
 * 请求帧 funcId 必须为 0，回应帧以 seq(4) + mode(1) + count(1) 开头。
 */
typedef enum __RngMode_T
{
    RNG_MODE_RAW          = 0x00U, /* 原始均匀 u32，无参数 */
    RNG_MODE_UNIFORM_INT  = 0x01U, /* 均匀整数 [min, max]，参数 u32 min + u32 max */
    RNG_MODE_UNIFORM_F32  = 0x02U, /* 均匀浮点 [a, b)，参数 float a + float b */
    RNG_MODE_NORMAL       = 0x03U, /* 正态分布 N(mu, sigma^2)，参数 float mu + float sigma */
    RNG_MODE_EXPONENTIAL  = 0x04U, /* 指数分布 Exp(lambda)，参数 float lambda */
    RNG_MODE_BERNOULLI    = 0x05U, /* 伯努利分布 p，参数 float p，输出 0/1 */
    RNG_MODE_BYTES        = 0x06U, /* 原始随机字节流，count 表示 u32 字数 */
    RNG_MODE_DMA_STATUS   = 0x7EU, /* DMA 吞吐与错误统计，回应 15 个 u32（诊断用） */
    RNG_MODE_STATUS       = 0x7FU  /* 硬件 RNG 状态，回应 seq / errorCount / sr */
} RngMode_T;

/* 单次请求最多生成的数值个数: 回应帧 20 + 6 + 4*100 = 426 字节，不超过 TX FIFO */
/* 回应载荷由 cmd_user_hex.c 静态分配，count 上限同时约束回应帧大小。 */
#define RNG_MAX_COUNT             100U

/**  * @brief  注册用户级 HEX 命令 (仅 0x01 随机数命令)
  * @param  无
  * @retval 无
  * @note   由 CMD_Init() 在运行时初始化之后调用，装配 g_CMDHexTable 的分发表指针与
  *         节点数; notFoundCallback 置 NULL，未知命令由 CMD_HexProcess() 回错误帧。
  */
void CMD_HexProcInit(void);

#ifdef __cplusplus
}
#endif

#endif /* __CMD_USER_HEX_H */
