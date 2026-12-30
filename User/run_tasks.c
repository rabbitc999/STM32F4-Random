/**
  * @file    run_tasks.c
  * @brief   任务表，仅保留 HEX 命令前台任务，由 TIM7 1ms 节拍驱动
  * @note    CMD_Task() 负责从 USART1 的 RX FIFO 取帧、解析 HEX 命令并回帧；
  *          命令解析与回复都在主循环执行，不在 DMA/IDLE 中断里做串口输出，
  *          避免中断里长时间占用总线和阻塞更高优先级的节拍。
  */

#include "run_tasks.h"
#include "simple_task.h"
#include "bsp_system.h"
#include "cmd.h"

/* 命令任务周期 10ms。460800 8N1 下每字节约 21.7us，10ms 可一次排空多帧突发
   请求；该周期也把主循环轮询与发送开销控制在可接受范围，响应延迟上限约 10ms。 */
#define CMD_TASK_PERIOD_MS      10U

/* ---------------- 任务句柄 ---------------- */
static Task_T *s_TaskCmd = NULL;

/**
  * @brief  命令前台任务，每 10ms 执行一次
  * @param  param 任务参数（未使用）
  * @retval 下次调用延迟，由 Task_Delay(CMD_TASK_PERIOD_MS) 构造
  * @note   通过 Task_Delay() 返回周期后，Task_RunTask() 把 realPeriod 更新为
  *         10ms 并清空 tickCount，下一次由 TIM7 累计到 10ms 再入队。
 */
static TaskRet_T Cmd_Task(TaskParam_T *param)
{
    (void)param;

    CMD_Task();
    return Task_Delay(CMD_TASK_PERIOD_MS);
}

/**
  * @brief  建立任务表
  * @param  无
  * @retval 无
  * @note   此时 TIM7 节拍尚未启动，任务不会提前执行；Task_Add() 返回的控制块
  *         指针保存在 s_TaskCmd，后续周期由 Cmd_Task() 的返回值设置。
 */
void ProgramTask_Init(void)
{
    s_TaskCmd = Task_Add(Cmd_Task, "Cmd");
    (void)s_TaskCmd;
}
