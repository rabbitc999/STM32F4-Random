/**
  * @file    usbd_cdc_if.h
  * @brief   USB CDC 虚拟串口接口层
  * @note    PA11/PA12 上的 USB OTG FS 虚拟串口复用现有 HEX 命令解析器，
  *          在命令层占用逻辑端口 CMD_USB_CDC_PORT，不初始化额外物理 USART。
  */
#ifndef __USBD_CDC_IF_H__
#define __USBD_CDC_IF_H__

#include "usbd_cdc.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* USB 虚拟串口收发 FIFO 容量，按多帧在途与突发请求配置 */
#define APP_RX_DATA_SIZE  2048
#define APP_TX_DATA_SIZE  2048

/** USB CDC 类回调集合，由 MX_USB_DEVICE_Init() 注册到协议栈 */
extern USBD_CDC_ItfTypeDef USBD_Interface_fops_FS;

/**
  * @brief  向 USB IN 端点提交一包数据
  * @param  buf 待发送数据首地址，传输完成前调用方不得覆盖该缓冲
  * @param  len 字节数
  * @retval USBD_OK 已提交，USBD_BUSY 端点忙，USBD_FAIL 设备未配置
  * @note   直接对应 ST CDC 类的发送接口，由 CDC_Task() 在端点空闲时调用。
  */
uint8_t CDC_Transmit_FS(uint8_t *buf, uint16_t len);

/**
  * @brief  把命令层生成的字节写入 USB CDC 发送 FIFO
  * @param  data 待发送字节首地址
  * @param  length 字节数
  * @retval 1 全部入队，0 设备未配置或 FIFO 空间不足
  * @note   由 CMD_RuntimeSend() 在前台调用，不阻塞；真正发往 USB 由 CDC_Task() 完成。
  */
uint8_t CDC_SendArray(const uint8_t *data, uint16_t length);

/**
  * @brief  虚拟串口前台任务，由 CMD_Task() 每 10ms 调用一次
  * @param  无
  * @retval 无
  * @note   先从接收 FIFO 取数据送入命令运行时解析，再把发送 FIFO 中的应答
  *         按 USB 整包长度提交到 IN 端点。不得在中断上下文中调用。
  */
void CDC_Task(void);

#ifdef __cplusplus
}
#endif

#endif /* __USBD_CDC_IF_H__ */
