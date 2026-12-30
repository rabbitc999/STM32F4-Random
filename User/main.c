/**
  * @file    main.c
  * @brief   STM32F407VET6 硬件随机数发生器入口，simple_task 调度 + TIM7 硬实时节拍
  * @note    代码组织
  *
  *          Board_Init()         时钟、USART1(460800)、硬件 RNG、命令中间件
  *          ProgramTask_Init()   建立 HEX 命令任务表
  *          Timer_TickInit()     启动 TIM7 的 1ms 更新中断
  *          while(1) Task_Loop() 主循环只跑命令任务
  */

#include "bsp_system.h"
#include "simple_task.h"
#include "run_tasks.h"

/**
  * @brief  调度节拍中断，TIM7 更新事件，周期 1ms
  * @param  无
  * @retval 无
  * @note   UIF 是 rc_w0 位，写 0 清除，所以往 SR 写 ~UIF。中断直接清标志后
  *         调 Task_Tick()，不走 HAL_TIM_IRQHandler 回调链，减少节拍抖动；
  *         TIM7 抢占优先级为 0，串口与 DMA 中断不能推迟任务计时。
  *         命令任务在 Task_Tick() 累计到 10ms 后才入队，由主循环执行。
 */
void TIM7_IRQHandler(void)
{
    if ((TIM7->SR & TIM_SR_UIF) != 0U)
    {
        TIM7->SR = (uint32_t)(~TIM_SR_UIF);

        Task_Tick();
    }
}

/**
  * @brief  程序入口
  * @param  无
  * @retval 无
  * @note   Board_Init() 先把 USART1、硬件 RNG 与命令中间件就绪，
  *         ProgramTask_Init() 再登记命令任务，随后 Timer_TickInit() 启动 TIM7
  *         节拍，确保第一节拍到来时任务表已完整。全部业务都在任务里，
  *         主循环只负责调度。
 */
int main(void)
{
    Board_Init();
    ProgramTask_Init();
    Timer_TickInit();

    while (1)
    {
        (void)Task_Loop();
    }
}
