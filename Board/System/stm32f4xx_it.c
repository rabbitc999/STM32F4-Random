/**
  * @file    stm32f4xx_it.c
  * @brief   中断服务程序，SysTick 1ms 时基与 USART1 收发 DMA 中断
  * @note    TIM7 调度节拍的中断入口在 main.c 中直接实现，避免多一层分发。
  */

#include "bsp_system.h"
#include "stm32f4xx_it.h"

extern PCD_HandleTypeDef hpcd_USB_OTG_FS;

/**
  * @brief  SysTick 中断服务程序（HAL 1ms 时基）
  * @param  无
  * @retval 无
  */
void SysTick_Handler(void)
{
    HAL_IncTick();
}

/**
  * @brief  USART1 中断服务程序
  * @param  无
  * @retval 无
  * @note   UART_IdleProcess() 只在 UART_RX_USE_DMA 为 0 时处理 IDLE 并重启接收；
  *         DMA 模式下循环 DMA 与 IDLE 由 HAL 的 RxEventCallback 统一处理，
  *         这里仅把中断交给 HAL_UART_IRQHandler()。
 */
void USART1_IRQHandler(void)
{
    UART_IdleProcess(COM1);
    HAL_UART_IRQHandler(UART_GetHandle(COM1));
}

/**
  * @brief  DMA2 Stream2 中断服务程序（USART1 RX）
  * @param  无
  * @retval 无
  */
void DMA2_Stream2_IRQHandler(void)
{
    UART_DMA_IRQHandler(DMA2_Stream2);
}

/**
  * @brief  DMA2 Stream7 中断服务程序（USART1 TX）
  * @param  无
  * @retval 无
  */
void DMA2_Stream7_IRQHandler(void)
{
    UART_DMA_IRQHandler(DMA2_Stream7);
}

/**
  * @brief  USB OTG FS 中断服务程序
  * @param  无
  * @retval 无
  * @note   PA11/PA12 的 USB 虚拟串口（CDC）收发由此进入 HAL PCD，
  *         再做 USB 协议与 CDC 类分发，最终由 CDC_Receive_FS 写入接收 FIFO。
  */
void OTG_FS_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&hpcd_USB_OTG_FS);
}
