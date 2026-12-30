#ifndef __BSP_TIMER_H
#define __BSP_TIMER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  复位时间戳基准状态（微秒时基由 DWT_Init() 使能）
  * @return 无返回值
 */
void Timer_Init(void);

/* 调度节拍源，TIM7 定时器 1ms 更新中断，
   中断服务函数 TIM7_IRQHandler() 在 main.c 中实现，清 UIF 后调用 Task_Tick() */
/**
  * @brief  初始化 1 ms 调度节拍定时器 TIM7
  * @return 无返回值
 */
void Timer_TickInit(void);

/**
  * @brief  计算两个 32 位 tick 之差（含回绕处理）
  * @param  startTick 起始 tick
  * @param  endTick 结束 tick
  * @return tick 差值
  */
uint32_t Timer_GetDiffTick(uint32_t startTick, uint32_t endTick);
/**
  * @brief  计算从 startTick 至今的毫秒数
  * @param  startTick 起始 tick（ms）
  * @return 经过的毫秒数
  */
uint32_t Timer_GetDiffMs(uint32_t startTick);
/**
  * @brief  计算从 startTick 至今的微秒数（64 位）
  * @param  startTick 起始 tick（us）
  * @return 经过的微秒数
  */
uint64_t Timer_GetDiffUs(uint64_t startTick);
/**
  * @brief  获取当前微秒时基计数值
  * @return 当前微秒计数值
  */
uint64_t Timer_GetUsTicks(void);
/**
  * @brief  重置时间戳基准到当前时刻
  * @return 无返回值
  * @note   只更新内部基准，不修改 DWT CYCCNT 硬件计数器。
 */
void Timer_ClearUsTicks(void);

/**
  * @brief  获取 DWT CYCCNT 原始计数值（单位 CPU 周期）
  * @return 当前 CYCCNT 值
 */
uint64_t Timer_GetTicks(void);
/**
  * @brief  获取 64 位毫秒时间戳
  * @return 毫秒时间戳
  */
uint64_t Timer_GetTimestampMs(void);
/**
  * @brief  设置 64 位毫秒时间戳
  * @param  timestamp 新的时间戳
  * @return 无返回值
  */
void Timer_SetTimestampMs(uint64_t timestamp);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_TIMER_H */
