/**
  * @file    cmd_user_hex.c
  * @brief   HEX 随机数命令（唯一命令 0x01）:基于 STM32 硬件 RNG 的多种分布输出
  * @note    帧格式沿用工程既有协议: 
  *           55 AA | cmd | func | len(2,BE) | timestamp(8,BE) | payload | CRC32(4,BE) | FF FE
  *           CRC32 覆盖 cmd 到 payload 末尾，多项式 0xEDB88320。
  *
  *           请求 payload: mode(1) count(1) [params...]
  *           回应 payload: seq(4) mode(1) count(1) values(4*count)
  *           所有数值与浮点均按大端序传输，浮点以 IEEE754 位模式承载于 u32。
  *
  *           STM32 硬件 RNG 只提供均匀 32 位真随机字，其余分布全部在其上做
  *           确定性变换，保证熵源唯一且可审计; 硬件故障不回退伪随机。
  */

#include <math.h>
#include <string.h>

#include "cmd.h"
#include "cmd_user_hex.h"
#include "bsp_system.h"

/* 回应帧数据区: 6 字节头 + 最多 100 个 u32，静态分配避免占用栈;
 * 最大回应帧 20 + 6 + 400 = 426 字节，不超过 TX FIFO 容量。 */

static uint8_t s_ReplyPayload[6U + 4U * RNG_MAX_COUNT];

/* HEX 命令表，由 CMD_HexProcInit() 挂到运行时 */
CmdHexTable_T g_CMDHexTable = { 0 };

/**
  * @brief  读取 [0, 1) 均匀分布浮点数
  * @param  out 输出缓冲区，不能为 NULL
  * @retval 1 成功; 0 硬件 RNG 读取失败
  */
static uint8_t Rng_UniformUnit(float *out)
{
    uint32_t value;

    if ((out == NULL) || (RNG_GetNumber(&value) == 0U))
    {
        return 0U;
    }

        /* 除以 2^32 把 u32 映射到 [0, 1)，保持 2^32 个等间隔样本。 */
    *out = (float)((double)value / 4294967296.0);

    return 1U;
}

/**
  * @brief  读取 (0, 1) 开区间均匀分布浮点数（供 logf 使用，避免 log(0)）
  * @param  out 输出缓冲区，不能为 NULL
  * @retval 1 成功; 0 硬件 RNG 读取失败
  */
static uint8_t Rng_UniformUnitOpen(float *out)
{
    uint32_t value;

    if ((out == NULL) || (RNG_GetNumber(&value) == 0U))
    {
        return 0U;
    }

        /* 加 0.5 把样本移到 (0, 1) 内，避免 logf(0) 产生无穷大。 */
    *out = (float)(((double)value + 0.5) / 4294967296.0);

    if (*out >= 1.0f)
    {
        *out = 0.99999994f;
    }
    return 1U;
}

/**
  * @brief  拒绝采样生成 [min, max] 均匀整数，避免取模偏置
  * @param  min 区间下界
  * @param  max 区间上界
  * @param  out 输出缓冲区，不能为 NULL
  * @retval 1 成功; 0 硬件 RNG 读取失败或连续被拒绝
  * @note   拒绝阈值 zone = 2^32 - (2^32 % range)，只接受落在 [0, zone) 的硬件字。
  */
static uint8_t Rng_UniformInt(uint32_t min, uint32_t max, uint32_t *out)
{
    uint64_t range = (uint64_t)max - (uint64_t)min + 1ULL;
    uint64_t zone;
    uint32_t value;
    uint8_t  retry;

    if ((out == NULL) || (min > max))
    {
        return 0U;
    }

        /* 全 32 位区间直接转发硬件字; 其余区间用拒绝采样避免取模偏置，连续 64 次
     * 落在拒绝区视为硬件异常并返回 0。 */
    if (range == 0x100000000ULL)

    {
        return RNG_GetNumber(out);
    }

    zone = 0x100000000ULL - (0x100000000ULL % range);
    for (retry = 0U; retry < 64U; retry++)
    {
        if (RNG_GetNumber(&value) == 0U)
        {
            return 0U;
        }
        if ((uint64_t)value < zone)
        {
            *out = min + (uint32_t)((uint64_t)value % range);
            return 1U;
        }
    }

    return 0U;
}

/**
  * @brief  生成均匀分布浮点 [a, b)
  * @param  a 下界
  * @param  b 上界（须大于 a）
  * @param  out 输出缓冲区（写入 IEEE754 位模式），不能为 NULL
  * @retval 1 成功; 0 失败
  */
static uint8_t Rng_UniformFloat(float a, float b, uint32_t *out)
{
    float u;
    float value;

    if ((out == NULL) || (Rng_UniformUnit(&u) == 0U))
    {
        return 0U;
    }

        /* b - a 的有限性已在 Rng_CheckParams() 校验，避免溢出污染浮点输出。 */
    value = a + (b - a) * u;

    (void)memcpy(out, &value, sizeof(value));
    return 1U;
}

/**
  * @brief  生成正态分布 N(mu, sigma^2)，采用 Box-Muller 变换
  * @param  mu 均值
  * @param  sigma 标准差（须大于 0）
  * @param  out 输出缓冲区（写入 IEEE754 位模式），不能为 NULL
  * @retval 1 成功; 0 失败
  * @note   每个输出消耗 2 个硬件随机数; 不做跨请求缓存，保证请求间无状态耦合。
  */
static uint8_t Rng_Normal(float mu, float sigma, uint32_t *out)
{
    float u1;
    float u2;
    float mag;
    float value;

    if ((out == NULL) || (Rng_UniformUnitOpen(&u1) == 0U) || (Rng_UniformUnit(&u2) == 0U))
    {
        return 0U;
    }

        /* Box-Muller 变换; u1 取开区间避免 logf(0)，u2 取 [0, 1) 覆盖整圈相位。 */
    mag   = sqrtf(-2.0f * logf(u1));

    value = mu + sigma * mag * cosf(2.0f * M_PI * u2);
    (void)memcpy(out, &value, sizeof(value));
    return 1U;
}

/**
  * @brief  生成指数分布 Exp(lambda)，采用逆变换法
  * @param  lambda 率参数（须大于 0）
  * @param  out 输出缓冲区（写入 IEEE754 位模式），不能为 NULL
  * @retval 1 成功; 0 失败
  */
static uint8_t Rng_Exponential(float lambda, uint32_t *out)
{
    float u;
    float value;

    if ((out == NULL) || (Rng_UniformUnitOpen(&u) == 0U))
    {
        return 0U;
    }

        /* 逆变换法; u 取开区间保证 logf(u) 有限。 */
    value = -logf(u) / lambda;

    (void)memcpy(out, &value, sizeof(value));
    return 1U;
}

/**
  * @brief  生成伯努利分布样本（0 或 1）
  * @param  p 取 1 的概率，范围 [0, 1]
  * @param  out 输出缓冲区，不能为 NULL
  * @retval 1 成功; 0 失败
  */
static uint8_t Rng_Bernoulli(float p, uint32_t *out)
{
    float u;

    if ((out == NULL) || (Rng_UniformUnit(&u) == 0U))
    {
        return 0U;
    }

    *out = (u < p) ? 1U : 0U;
    return 1U;
}

/**
  * @brief  校验请求帧长度与分布参数
   * @param  packet 请求数据包
 * @param  mode 模式编号
 * @param  count 数值个数
 * @param  dataLength 请求数据区字节数
 * @param  errCode 错误码输出，0 表示校验通过
 * @retval 1 参数合法; 0 参数非法
 * @note   按模式校验参数长度与数值范围，用 isfinite() 拒绝 NaN / Inf,
 *         防止后续浮点运算把非法值写进回应帧。count 限于 1..RNG_MAX_COUNT。

  */
static uint8_t Rng_CheckParams(const CmdHexDataPacket_T *packet,
                               uint8_t mode, uint8_t count, uint16_t dataLength,
                               uint8_t *errCode)
{
    float a;
    float b;

    if ((packet == NULL) || (errCode == NULL))
    {
        return 0U;
    }

    if ((count == 0U) || (count > RNG_MAX_COUNT))
    {
        *errCode = CMD_HEX_ERROR_DATA_LENGTH;
        return 0U;
    }

    switch (mode)
    {
        case RNG_MODE_RAW:
        case RNG_MODE_BYTES:
        case RNG_MODE_DMA_STATUS:
        case RNG_MODE_STATUS:
            if (dataLength != 2U)
            {
                *errCode = CMD_HEX_ERROR_DATA_LENGTH;
                return 0U;
            }
            break;

        case RNG_MODE_UNIFORM_INT:
            if (dataLength != 10U)
            {
                *errCode = CMD_HEX_ERROR_DATA_LENGTH;
                return 0U;
            }
            if (CMD_HexReadUint32(packet, 2U) > CMD_HexReadUint32(packet, 6U))
            {
                *errCode = CMD_HEX_ERROR_PARAM;
                return 0U;
            }
            break;

        case RNG_MODE_UNIFORM_F32:
            if (dataLength != 10U)
            {
                *errCode = CMD_HEX_ERROR_DATA_LENGTH;
                return 0U;
            }
            a = CMD_HexReadFloat(packet, 2U);
            b = CMD_HexReadFloat(packet, 6U);
            if ((isfinite(a) == 0) || (isfinite(b) == 0) || (b <= a) || (isfinite(b - a) == 0))
            {
                *errCode = CMD_HEX_ERROR_PARAM;
                return 0U;
            }
            break;

        case RNG_MODE_NORMAL:
            if (dataLength != 10U)
            {
                *errCode = CMD_HEX_ERROR_DATA_LENGTH;
                return 0U;
            }
            a = CMD_HexReadFloat(packet, 2U);
            b = CMD_HexReadFloat(packet, 6U);
            if ((isfinite(a) == 0) || (isfinite(b) == 0) || (b <= 0.0f))
            {
                *errCode = CMD_HEX_ERROR_PARAM;
                return 0U;
            }
            break;

        case RNG_MODE_EXPONENTIAL:
            if (dataLength != 6U)
            {
                *errCode = CMD_HEX_ERROR_DATA_LENGTH;
                return 0U;
            }
            a = CMD_HexReadFloat(packet, 2U);
            if ((isfinite(a) == 0) || (a <= 0.0f))
            {
                *errCode = CMD_HEX_ERROR_PARAM;
                return 0U;
            }
            break;

        case RNG_MODE_BERNOULLI:
            if (dataLength != 6U)
            {
                *errCode = CMD_HEX_ERROR_DATA_LENGTH;
                return 0U;
            }
            a = CMD_HexReadFloat(packet, 2U);
            if ((isfinite(a) == 0) || (a < 0.0f) || (a > 1.0f))
            {
                *errCode = CMD_HEX_ERROR_PARAM;
                return 0U;
            }
            break;

        default:
            *errCode = CMD_HEX_ERROR_UNKNOWN_CMD;
            return 0U;
    }

    *errCode = 0U;
    return 1U;
}

/**
  * @brief  按指定模式生成一个 u32 输出值
  * @param  packet 请求数据包（提供参数）
  * @param  mode 模式编号
  * @param  out 输出缓冲区，不能为 NULL
    * @retval 1 成功; 0 硬件 RNG 读取失败或拒绝采样重试耗尽
  * @note   参数已由 Rng_CheckParams() 校验; 浮点模式输出 IEEE754 位模式。
  */
static uint8_t Rng_GenerateOne(const CmdHexDataPacket_T *packet, uint8_t mode, uint32_t *out)
{
    switch (mode)
    {
        case RNG_MODE_RAW:
        case RNG_MODE_BYTES:
            return RNG_GetNumber(out);

        case RNG_MODE_UNIFORM_INT:
            return Rng_UniformInt(CMD_HexReadUint32(packet, 2U),
                                  CMD_HexReadUint32(packet, 6U), out);

        case RNG_MODE_UNIFORM_F32:
            return Rng_UniformFloat(CMD_HexReadFloat(packet, 2U),
                                    CMD_HexReadFloat(packet, 6U), out);

        case RNG_MODE_NORMAL:
            return Rng_Normal(CMD_HexReadFloat(packet, 2U),
                              CMD_HexReadFloat(packet, 6U), out);

        case RNG_MODE_EXPONENTIAL:
            return Rng_Exponential(CMD_HexReadFloat(packet, 2U), out);

        case RNG_MODE_BERNOULLI:
            return Rng_Bernoulli(CMD_HexReadFloat(packet, 2U), out);

        default:
            return 0U;
    }
}

/**
  * @brief  唯一 HEX 命令 0x01:硬件随机数生成
  * @param  comX 串口号
  * @param  packet 请求数据包
  * @retval 无
 * @note   空 payload 等价于 RAW 模式取 1 个值，供上位机自动发现串口时探测; 
 *         STATUS 模式回应 3 个 u32:累计序号、错误次数、RNG_SR; 
  *         DMA_STATUS 模式回应 15 个 u32: 序号、DMA 使能与缓冲大小、收发字节数、
 *         HT/TC/IDLE 事件数以及丢弃/错误计数，用于 460800 吞吐与丢包验证。
 *         普通模式回应头为 seq(4) + mode(1) + count(1), 随后是 count 个 u32;
 *         STATUS / DMA_STATUS 的 count 字段分别为 3 / 15。
 *         任一数值生成失败立即改回 CMD_HEX_ERROR_RNG 错误帧，不发送半帧数据。

 */
static void CMD_HexRng(uint16_t comX, CmdHexDataPacket_T *packet)
{
    CmdHexDataPacket_T reply = { 0 };
    UartDmaStats_T dmaStats = { 0 };
    uint8_t  mode;
    uint8_t  count;
    uint16_t payloadLen;
    uint8_t  errCode = 0U;
    uint8_t  i;
    uint32_t seqStart;
    uint32_t value;

    if ((packet == NULL) || (packet->funcId != 0U))
    {
        CMD_HexTransmitError(comX, (packet != NULL) ? packet->commandId : 0x01U,
                             CMD_HEX_ERROR_DATA_LENGTH);
        return;
    }

        /* 空 payload 等价于 RAW + count=1，供上位机自动发现串口时探测。 */
    if (packet->dataLength == 0U)

    {
        mode        = RNG_MODE_RAW;
        count       = 1U;
        payloadLen  = 2U; /* 空 payload 等价于 RAW + count=1，供上位机探测 */
    }
    else if (packet->dataLength >= 2U)
    {
        mode       = CMD_HexReadUint8(packet, 0U);
        count      = CMD_HexReadUint8(packet, 1U);
        payloadLen = packet->dataLength;
    }
    else
    {
        CMD_HexTransmitError(comX, packet->commandId, CMD_HEX_ERROR_DATA_LENGTH);
        return;
    }

    if (Rng_CheckParams(packet, mode, count, payloadLen, &errCode) == 0U)
    {
        CMD_HexTransmitError(comX, packet->commandId, errCode);
        return;
    }

    seqStart         = RNG_GetSequence();
    reply.commandId  = packet->commandId;
    reply.funcId     = CMD_HEX_CALLBACK_DATA;
    reply.data       = s_ReplyPayload;
    reply.dataLength = 0U;

    if (mode == RNG_MODE_STATUS)
    {
        reply.dataLength = 6U + 12U;
        CMD_HexWriteUint32(&reply, 0U, seqStart);
        CMD_HexWriteUint8(&reply, 4U, mode);
        CMD_HexWriteUint8(&reply, 5U, 3U);
        CMD_HexWriteUint32(&reply, 6U, seqStart);
        CMD_HexWriteUint32(&reply, 10U, RNG_GetErrorCount());
        CMD_HexWriteUint32(&reply, 14U, RNG_GetStatus());
        CMD_HexTransmitData(comX, &reply);
        return;
    }

    if (mode == RNG_MODE_DMA_STATUS)
    {
        uint16_t offset = 6U;

        UART_GetDmaStats((UartPort_T)comX, &dmaStats);
        reply.dataLength = (uint16_t)(6U + 15U * 4U);
        CMD_HexWriteUint32(&reply, 0U, seqStart);
        CMD_HexWriteUint8(&reply, 4U, mode);
        CMD_HexWriteUint8(&reply, 5U, 15U);

        CMD_HexWriteUint32(&reply, offset, seqStart);              offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.rxDmaEnabled); offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.txDmaEnabled); offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.rxDmaSize);    offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.txDmaSize);    offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.rxBytes);      offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.rxHalfEvents); offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.rxFullEvents); offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.rxIdleEvents); offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.rxDroppedBytes); offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.rxErrors);     offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.txBytes);      offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.txCompleteEvents); offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.txDroppedBytes); offset += 4U;
        CMD_HexWriteUint32(&reply, offset, dmaStats.txErrors);
        CMD_HexTransmitData(comX, &reply);
        return;
    }

    reply.dataLength = (uint16_t)(6U + 4U * (uint16_t)count);
    CMD_HexWriteUint32(&reply, 0U, seqStart);
    CMD_HexWriteUint8(&reply, 4U, mode);
    CMD_HexWriteUint8(&reply, 5U, count);

    for (i = 0U; i < count; i++)
    {
        if (Rng_GenerateOne(packet, mode, &value) == 0U)
        {
            CMD_HexTransmitError(comX, packet->commandId, CMD_HEX_ERROR_RNG);
            return;
        }
        CMD_HexWriteUint32(&reply, (uint16_t)(6U + 4U * (uint16_t)i), value);
    }

    CMD_HexTransmitData(comX, &reply);
}

/* HEX 命令分发表: 仅保留 0x01 随机数命令 */
static const CmdHexNode_T s_HexTable[] =
{
    { 0x01U, CMD_HexRng }
};

/**
  * @brief  注册 HEX 业务命令
  * @param  无
  * @retval 无
  * @note   由 CMD_Init() 调用，必须在命令运行时初始化之后执行。
  */
void CMD_HexProcInit(void)
{
    g_CMDHexTable.table           = s_HexTable;
    g_CMDHexTable.count           = (uint16_t)(sizeof(s_HexTable) / sizeof(s_HexTable[0]));
    g_CMDHexTable.notFoundCallback = NULL;
}
