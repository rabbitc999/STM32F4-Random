#ifndef __CMD_H
#define __CMD_H

#include "cmd_port.h"
#include "cmd_hex.h"
#include "cmd_user_hex.h"

#include "cmd_config.h"
#include "cmd_runtime.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  命令模块初始化: 装配运行时回调并初始化 HEX 命令表
  * @param  无
  * @retval 无
  * @note   依赖 UART_Init() 先完成; 初始化失败调用 Assert_Failed()。
  *         仅开启 COM1 的 HEX 协议与严格 CRC 校验，并刷新 g_CMD_RuntimeStats。
  */
void CMD_Init(void);
/**
  * @brief  命令前台任务: 收包解析、超时清理与统计刷新
  * @param  无
  * @retval 无  * @note   依次执行 CMD_PortProcess() 取 RxFIFO、CMD_RuntimePoll() 清理超时半帧、
  *         CMD_RuntimeGetStats() 刷新统计快照。不得在中断或接收回调内调用。
  */
void CMD_Task(void);
/**
  * @brief  兼容入口: 把接收缓冲喂给命令运行时解析
  * @param  comX 串口号
  * @param  rxData 接收数据首地址
  * @param  rxDataLength 字节数
  * @param  strictMode 严格模式标志  * @retval 1 本次馈入产生至少一帧有效 HEX; 0 其他情况
  * @note   strictMode 非 0 启用严格 CRC 校验; 调用后会刷新 g_CMD_RuntimeStats。
  */
uint8_t CMD_ProcessDFA(uint8_t comX, uint8_t *rxData, uint16_t rxDataLength, uint8_t strictMode);

/** @brief 运行时统计快照，由 CMD_ProcessDFA() 与 CMD_Task() 刷新。 */
extern CmdRuntimeStats_T g_CMD_RuntimeStats;

#ifdef __cplusplus
}
#endif

#endif /* __CMD_H */
