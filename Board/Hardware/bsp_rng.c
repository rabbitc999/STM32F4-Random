/**
  * @file    bsp_rng.c
  * @brief   STM32F407 片内硬件随机数发生器（RNG）驱动
  * @note    熵源来自片内模拟噪声，输出 32 位真随机数，全程不回退伪随机序列。
  *          时钟错误（SEIS/CEIS）出现时清标志并重新使能外设，恢复失败就向上层
  *          报错，由 HEX 命令回 0x06 错误码，避免把可预测数据当成真随机数发出。
  */

#include "bsp_rng.h"

/* 静态全局变量定义 */
static RNG_HandleTypeDef s_Hrng       = { 0 };
static uint32_t          s_Sequence   = 0U;
static uint32_t          s_ErrorCount = 0U;
static uint8_t           s_Ready      = 0U;

/**
  * @brief  清除 RNG 时钟错误标志并重新启动外设
  * @param  无
  * @retval 1 恢复成功；0 恢复失败
  * @note   SEIS/CEIS 是写 0 清除的告警位，需要关掉 RNGEN 后清标志再重新使能，
  *         否则硬件会持续锁定输出。恢复失败时置 s_Ready 为 0 并累加 s_ErrorCount；
  *         这里不改用伪随机顶替，保证上层拿到的每个字都来自模拟噪声源。
  */
static uint8_t RNG_Recover(void)
{
    CLEAR_BIT(RNG->CR, RNG_CR_RNGEN);
    RNG->SR = (uint32_t)~(RNG_SR_SEIS | RNG_SR_CEIS);

    if (HAL_RNG_Init(&s_Hrng) != HAL_OK)
    {
        s_ErrorCount++;
        s_Ready = 0U;
        return 0U;
    }

    return 1U;
}

/**
  * @brief  初始化 STM32 片内硬件随机数发生器（RNG）
  * @param  无
  * @retval 1 初始化成功；0 初始化失败
  * @note   HAL_RNG_MspInit() 是弱函数且默认空实现，因此本函数直接使能 RNG 时钟
  *         （PLL48CLK 提供 48MHz）后再调 HAL_RNG_Init()。入口会清空 s_Sequence、
  *         s_ErrorCount 与 s_Ready；上电自检发现遗留 SEIS/CEIS 时走 RNG_Recover()，
  *         成功才把 s_Ready 置 1。
  */
uint8_t RNG_Init(void)
{
    s_Sequence   = 0U;
    s_ErrorCount = 0U;
    s_Ready      = 0U;

    s_Hrng.Instance = RNG;
    __HAL_RCC_RNG_CLK_ENABLE();

    if (HAL_RNG_Init(&s_Hrng) != HAL_OK)
    {
        s_ErrorCount++;
        return 0U;
    }

    /* 上电自检修掉遗留的时钟错误标志 */
    if ((RNG->SR & (RNG_SR_SEIS | RNG_SR_CEIS)) != 0U)
    {
        if (RNG_Recover() == 0U)
        {
            return 0U;
        }
    }

    s_Ready = 1U;
    return 1U;
}

/**
  * @brief  从硬件 RNG 读取一个 32 位真随机数
  * @param  number 输出缓冲区，不能为 NULL
  * @retval 1 读取成功；0 读取失败
  * @note   number 为 NULL 或 s_Ready 为 0 时直接累加 s_ErrorCount 并返回 0。
  *         每轮检测到 SEIS/CEIS 会调用 RNG_Recover() 重试，恢复失败立即返回 0，
  *         不输出伪随机数；HAL 读取按 RNG_READ_RETRY_MAX 限次重试。
  *         仅在成功写回 *number 后递增 s_Sequence，失败时累加 s_ErrorCount。
  */
uint8_t RNG_GetNumber(uint32_t *number)
{
    uint32_t randomValue = 0U;
    uint8_t  retry;

    if ((number == NULL) || (s_Ready == 0U))
    {
        s_ErrorCount++;
        return 0U;
    }

    for (retry = 0U; retry < RNG_READ_RETRY_MAX; retry++)
    {
        if ((RNG->SR & (RNG_SR_SEIS | RNG_SR_CEIS)) != 0U)
        {
            if (RNG_Recover() == 0U)
            {
                return 0U;
            }
            continue;
        }

        if (HAL_RNG_GenerateRandomNumber(&s_Hrng, &randomValue) == HAL_OK)
        {
            *number = randomValue;
            s_Sequence++;
            return 1U;
        }
    }

    s_ErrorCount++;
    return 0U;
}

/**
  * @brief  获取已成功生成的硬件随机数个数
  * @param  无
  * @retval 累计序号
  */
uint32_t RNG_GetSequence(void)
{
    return s_Sequence;
}

/**
  * @brief  获取 RNG 读取失败累计次数
  * @param  无
  * @retval 错误次数
  */
uint32_t RNG_GetErrorCount(void)
{
    return s_ErrorCount;
}

/**
  * @brief  读取 RNG 状态寄存器原始值
  * @param  无
  * @retval RNG->SR 的值
  */
uint32_t RNG_GetStatus(void)
{
    return RNG->SR;
}

/**
  * @brief  判断 RNG 外设当前是否就绪
  * @param  无
  * @retval 1 就绪；0 未就绪
  */
uint8_t RNG_IsReady(void)
{
    return s_Ready;
}
