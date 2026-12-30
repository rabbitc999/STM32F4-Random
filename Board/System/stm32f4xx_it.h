#ifndef __STM32F4XX_IT_H
#define __STM32F4XX_IT_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  SysTick 系统节拍中断服务例程
  * @return 无返回值
  */
void SysTick_Handler(void);
/**
  * @brief  USART1（COM1）中断服务例程
  * @return 无返回值
  * @note   循环 DMA 模式下仅转交 HAL_UART_IRQHandler()，IDLE 与 HT/TC 事件
  *         由 RxEventCallback 按实时 DMA 游标发布到 RX FIFO。
 */
void USART1_IRQHandler(void);
/**
  * @brief  DMA2 Stream2 中断服务例程（USART1 RX）
  * @return 无返回值
  */
void DMA2_Stream2_IRQHandler(void);
/**
  * @brief  DMA2 Stream7 中断服务例程（USART1 TX）
  * @return 无返回值
  */
void DMA2_Stream7_IRQHandler(void);
/**
  * @brief  USB OTG FS 中断服务例程
  * @return 无返回值
  * @note   USB 虚拟串口的数据包与枚举事件全部在此中断内交给 HAL PCD 处理。
  */
void OTG_FS_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __STM32F4XX_IT_H */
