#ifndef __RUN_TASKS_H
#define __RUN_TASKS_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  建立任务表
  * @param  无
  * @retval 无
  * @note   须在 Timer_TickInit() 之前调用，先把命令任务登记到任务池，
  *         节拍启动后按 Cmd_Task() 返回的 10ms 周期调度，避免第一节拍空跑。
 */
void ProgramTask_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __RUN_TASKS_H */
