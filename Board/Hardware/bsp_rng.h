#ifndef __BSP_RNG_H
#define __BSP_RNG_H

#include "bsp_system.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 单次硬件随机数读取的最大重试次数 */
#define RNG_READ_RETRY_MAX      4U

/**
  * @brief  初始化 STM32 片内硬件随机数发生器（RNG）
  * @param  无
  * @retval 1 初始化成功；0 初始化失败或检测到时钟错误且无法恢复
  * @note   RNG 时钟由 PLL48CLK 提供，必须在 HAL_RNG_Init() 之前使能；
  *         本模块是系统唯一的熵源，时钟错误恢复失败时向上层报错，
  *         不回退伪随机序列，以免输出被预测。
  */
uint8_t  RNG_Init(void);

/**
  * @brief  从硬件 RNG 读取一个 32 位真随机数
  * @param  number 输出缓冲区，不能为 NULL
  * @retval 1 读取成功；0 读取失败（未就绪、入参为空、超时或 SEIS/CEIS 错误）
  * @note   每成功读取一次，内部生成序号递增一次；失败时累计错误次数。
  *         恢复 SEIS/CEIS 时只清标志并重启外设，不回退伪随机输出。
  */
uint8_t  RNG_GetNumber(uint32_t *number);

/**
  * @brief  获取已成功生成的硬件随机数个数
  * @param  无
  * @retval 累计序号，供上位机检测丢帧
  */
uint32_t RNG_GetSequence(void);

/**
  * @brief  获取 RNG 读取失败累计次数
  * @param  无
  * @retval 错误次数
  */
uint32_t RNG_GetErrorCount(void);

/**
  * @brief  读取 RNG 状态寄存器原始值
  * @param  无
  * @retval RNG->SR 的值，供上位机判断 DRDY / SEIS / CEIS
  */
uint32_t RNG_GetStatus(void);

/**
  * @brief  判断 RNG 外设当前是否就绪
  * @param  无
  * @retval 1 就绪；0 未就绪
  */
uint8_t  RNG_IsReady(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_RNG_H */
