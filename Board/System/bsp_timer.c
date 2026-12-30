#include "bsp_timer.h"

/* DWT::CYCCNT 计的是 CPU 周期，不是微秒。
   168MHz 下一个微秒有 168 个周期，直接当微秒用会差 168 倍。 */
#define TIMER_CYCLES_PER_US     (SystemCoreClock / 1000000U)
#include "bsp_dwt.h"
#include "bsp_system.h"

/* 静态全局变量定义 */
static uint64_t s_TimeBaseMs;
static uint64_t s_TimeBaseTicks;

/* TIM7 是基本定时器，不占用引脚，适合做纯内部调度节拍。
   中断入口 TIM7_IRQHandler() 在 main.c 里直接实现，清 UIF 后调 Task_Tick()，
   不走 HAL 回调分发，节拍延迟可预期；优先级设为最高，避免被串口中断推迟。 */
static TIM_HandleTypeDef s_TickTim;

/**
  * @brief  初始化 1 ms 调度节拍定时器 TIM7
  * @param  无
  * @retval 无
  * @note   APB1 定时器时钟为 84MHz，预分频到 1MHz 后每 1000 个计数产生一次
  *         更新中断，供 Task_Tick() 累加普通任务计时并驱动硬实时任务。
  *         中断使能直接写 DIER，不用 HAL_TIM_Base_Start_IT 以减少分发层次；
  *         初始化失败会调用 Assert_Failed() 停机。
 */
void Timer_TickInit(void)
{
    uint32_t timClock = SystemCoreClock / 2U;   /* APB1 定时器时钟，F407 上为 84MHz */
    uint32_t prescaler = timClock / 1000000U;   /* 先降到 1MHz，一个计数就是 1us */

    if (prescaler == 0U)
    {
        prescaler = 1U;
    }

    __HAL_RCC_TIM7_CLK_ENABLE();

    s_TickTim.Instance = TIM7;
    s_TickTim.Init.Prescaler = prescaler - 1U;
    s_TickTim.Init.CounterMode = TIM_COUNTERMODE_UP;
    s_TickTim.Init.Period = 1000U - 1U;         /* 1MHz 下计 1000 个数 = 1ms */
    s_TickTim.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    s_TickTim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&s_TickTim) != HAL_OK)
    {
        Assert_Failed(__FILE__, __LINE__);
    }

    BSP_NVIC_Init(TIM7_IRQn, 0U, 0U);

    /* 不用 HAL_TIM_Base_Start_IT，中断函数自己清标志，
       避免多一层 HAL 回调分发 */
    (void)HAL_TIM_Base_Start(&s_TickTim);
    __HAL_TIM_ENABLE_IT(&s_TickTim, TIM_IT_UPDATE);
}

/**
  * @brief  复位时间戳基准状态
  * @param  无
  * @retval 无
  * @note   SysTick 提供 HAL 1ms 时基，DWT CYCCNT 由 DWT_Init() 使能并提供
  *         微秒时基；本函数只清 s_TimeBaseMs 与 s_TimeBaseTicks，不配置硬件定时器。
 */
void Timer_Init(void)
{
    s_TimeBaseMs = 0U;
    s_TimeBaseTicks = 0U;
}

/**
  * @brief  计算两个时刻计数值的时间差（处理溢出）
  * @param  startTick 起始计数值（HAL_GetTick() 返回值）
  * @param  endTick 结束计数值（HAL_GetTick() 返回值）
  * @retval 时间差（单位 ms）
  */
uint32_t Timer_GetDiffTick(uint32_t startTick, uint32_t endTick)
{
    if (endTick >= startTick)
    {
        return endTick - startTick;
    }

    /* 32 位 tick 回绕时拆成到溢出与溢出后两段相加，等价于无符号减法 */
    return (0xFFFFFFFFU - startTick + 1U) + endTick;
}

/**
  * @brief  计算此时刻与当前时刻计数值的时间差（处理溢出）
  * @param  startTick 起始计数值（HAL_GetTick() 返回值）
  * @retval 时间差（单位 ms），两次采样间隔超过 2^32 ms 时结果失真
 */
uint32_t Timer_GetDiffMs(uint32_t startTick)
{
    return Timer_GetDiffTick(startTick, HAL_GetTick());
}

/**
  * @brief  计算此时刻与当前时刻的微秒时间差
  * @param  startTick 起始计数值（Timer_GetUsTicks() 返回值）
  * @retval 时间差（单位 us），最大有效跨度约 25.6 秒
  * @note   微秒计数由 32 位 CYCCNT 换算而来，先做 32 位无符号减法再扩展成
  *         64 位，回绕时仍然正确。
 */
uint64_t Timer_GetDiffUs(uint64_t startTick)
{
    /* CYCCNT 是 32 位，168MHz 下约 25.6s 回绕一次。
       先用 32 位无符号减法自然处理回绕，再换算微秒，
       比把它当 64 位计数器再截断要准。 */
    uint32_t startUs = (uint32_t)startTick;
    uint32_t endUs   = (uint32_t)Timer_GetUsTicks();

    return (uint64_t)(endUs - startUs);
}

/**
  * @brief  获取微秒计数器当前值
  * @retval 微秒计数值（基于 DWT CYCCNT）
  */
uint64_t Timer_GetUsTicks(void)
{
    return (uint64_t)(DWT_GetTick() / TIMER_CYCLES_PER_US);
}

/**
  * @brief  重置时间戳基准到当前时刻
  * @param  无
  * @retval 无
  * @note   会同时记录微秒时基与 HAL 毫秒计数，后续 Timer_GetTimestampMs()
  *         以这两个值为起点累加，不修改 DWT CYCCNT 硬件寄存器。
 */
void Timer_ClearUsTicks(void)
{
    s_TimeBaseTicks = Timer_GetUsTicks();
    s_TimeBaseMs = HAL_GetTick();
}

/**
  * @brief  获取 DWT CYCCNT 原始计数值（32 位 CPU 周期）
  * @param  无
  * @retval 当前 CYCCNT 值，以 64 位无符号数返回
  */
uint64_t Timer_GetTicks(void)
{
    return (uint64_t)DWT_GetTick();
}

/**
  * @brief  获取系统时间戳（毫秒）
  * @param  无
  * @retval 当前时间戳（ms），由基准毫秒值加微秒时基差值换算
 */
uint64_t Timer_GetTimestampMs(void)
{
    uint64_t elapsedUs = Timer_GetDiffUs(s_TimeBaseTicks);

    return s_TimeBaseMs + elapsedUs / 1000ULL;
}

/**
  * @brief  设置系统时间戳
  * @param  timestamp 时间戳（ms）
  * @retval 无
  * @note   把当前微秒时基作为新起点，此后时间戳从 timestamp 继续累加。
 */
void Timer_SetTimestampMs(uint64_t timestamp)
{
    s_TimeBaseTicks = Timer_GetUsTicks();
    s_TimeBaseMs = timestamp;
}
