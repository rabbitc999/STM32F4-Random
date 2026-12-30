/**
  * @file    usbd_cdc_if.c
  * @brief   USB CDC 虚拟串口收发与命令层桥接
  * @note    USB OUT 中断只把数据写入接收 FIFO，USBD_CDC_ReceivePacket() 立即重新布防；
  *          HEX 帧解析与应答生成全部放在 CDC_Task() 前台执行，避免在 USB 中断里
  *          长时间占用总线。应答先入发送 FIFO，再按 USB 整包长度提交 IN 端点。
  */

#include "usbd_cdc_if.h"
#include "bsp_fifo.h"
#include "cmd.h"

#include <string.h>

/* USB IN 端点全速 bulk 最大包长为 64 字节，单次提交按整包长度发送 */
#define CDC_IN_PACKET_SIZE       64U
#define CDC_PARSE_STAGE_SIZE     512U
#define CDC_LINE_CODING_BAUD     460800U

/* USB OUT 端点接收缓冲，由 CDC_Init_FS() 交给 CDC 类 */
static uint8_t s_UsbRxBuffer[APP_RX_DATA_SIZE];

/* 接收与发送软件 FIFO，存储区多留 1 字节哨兵以区分空和满 */
static uint8_t s_RxFifoBuffer[APP_RX_DATA_SIZE + 1U];
static uint8_t s_TxFifoBuffer[APP_TX_DATA_SIZE + 1U];
static FIFO_T s_RxFifo;
static FIFO_T s_TxFifo;

/* 前台解析暂存区与 USB IN 提交缓冲。IN 传输期间 USB 外设会持续从
 * s_TxPacket 读取，因此只有端点空闲时才能改写这块缓冲。 */
static uint8_t s_ParseStage[CDC_PARSE_STAGE_SIZE];
static uint8_t s_TxPacket[CDC_IN_PACKET_SIZE];

static volatile uint32_t s_RxBytes;
static volatile uint32_t s_TxBytes;
static volatile uint32_t s_RxDroppedBytes;
static volatile uint32_t s_TxDroppedBytes;

extern USBD_HandleTypeDef hUsbDeviceFS;

static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t *pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t *pbuf, uint32_t *len);
static int8_t CDC_TransmitCplt_FS(uint8_t *pbuf, uint32_t *len, uint8_t epnum);

/** USB CDC 类回调集合，由 MX_USB_DEVICE_Init() 注册到协议栈 */
USBD_CDC_ItfTypeDef USBD_Interface_fops_FS =
{
    CDC_Init_FS,
    CDC_DeInit_FS,
    CDC_Control_FS,
    CDC_Receive_FS,
    CDC_TransmitCplt_FS
};

/**
  * @brief  初始化 CDC 接口层并绑定 USB OUT 缓冲
  * @param  无
  * @retval USBD_OK
  * @note   设备每次被主机配置时都会调用，此处清空两个 FIFO，避免上一次
  *         插拔残留的半帧影响新连接。
  */
static int8_t CDC_Init_FS(void)
{
    FIFO_Init(&s_RxFifo, s_RxFifoBuffer, 1U, APP_RX_DATA_SIZE);
    FIFO_Init(&s_TxFifo, s_TxFifoBuffer, 1U, APP_TX_DATA_SIZE);

    (void)USBD_CDC_SetTxBuffer(&hUsbDeviceFS, s_TxPacket, 0U);
    (void)USBD_CDC_SetRxBuffer(&hUsbDeviceFS, s_UsbRxBuffer);
    return (USBD_OK);
}

/**
  * @brief  反初始化 CDC 接口层
  * @param  无
  * @retval USBD_OK
  */
static int8_t CDC_DeInit_FS(void)
{
    FIFO_Clear(&s_RxFifo);
    FIFO_Clear(&s_TxFifo);
    return (USBD_OK);
}

/**
  * @brief  处理 CDC 类控制请求
  * @param  cmd 类请求码
  * @param  pbuf 请求数据缓冲，GET_LINE_CODING 时用于回传线路编码
  * @param  length 请求数据长度
  * @retval USBD_OK
  * @note   虚拟串口没有真实波特率，GET_LINE_CODING 固定回 460800 8N1，
  *         让上位机看到与 USART1 一致的描述，实际吞吐由 USB 全速链路决定。
  */
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
    uint32_t baud = CDC_LINE_CODING_BAUD;

    switch (cmd)
    {
        case CDC_SET_LINE_CODING:
            break;

        case CDC_GET_LINE_CODING:
            if ((pbuf != NULL) && (length >= 7U))
            {
                pbuf[0] = (uint8_t)(baud & 0xFFU);
                pbuf[1] = (uint8_t)((baud >> 8) & 0xFFU);
                pbuf[2] = (uint8_t)((baud >> 16) & 0xFFU);
                pbuf[3] = (uint8_t)((baud >> 24) & 0xFFU);
                pbuf[4] = 0U; /* 1 停止位 */
                pbuf[5] = 0U; /* 无校验 */
                pbuf[6] = 8U; /* 8 数据位 */
            }
            break;

        case CDC_SET_CONTROL_LINE_STATE:
            break;

        case CDC_SEND_ENCAPSULATED_COMMAND:
        case CDC_GET_ENCAPSULATED_RESPONSE:
        case CDC_SET_COMM_FEATURE:
        case CDC_GET_COMM_FEATURE:
        case CDC_CLEAR_COMM_FEATURE:
        case CDC_SEND_BREAK:
        default:
            break;
    }

    return (USBD_OK);
}

/**
  * @brief  USB OUT 端点接收回调
  * @param  pbuf 收到的数据首地址
  * @param  len 数据长度指针
  * @retval USBD_OK
  * @note   运行在 OTG_FS_IRQHandler 上下文中，只做入队与重新布防。
  *         队列满时累计丢弃字节数，不在这里解析帧或回复数据。
  */
static int8_t CDC_Receive_FS(uint8_t *pbuf, uint32_t *len)
{
    if ((pbuf != NULL) && (len != NULL) && (*len > 0U))
    {
        if (FIFO_WriteBuffer(&s_RxFifo, pbuf, *len) == FIFO_OK)
        {
            s_RxBytes += *len;
        }
        else
        {
            s_RxDroppedBytes += *len;
        }
    }

    (void)USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &pbuf[0]);
    (void)USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    return (USBD_OK);
}

/**
  * @brief  向 USB IN 端点提交一包数据
  * @param  buf 待发送数据首地址，传输完成前不得覆盖
  * @param  len 字节数
  * @retval USBD_OK 已提交，USBD_BUSY 端点忙，USBD_FAIL 设备未配置
  */
uint8_t CDC_Transmit_FS(uint8_t *buf, uint16_t len)
{
    USBD_CDC_HandleTypeDef *hcdc;

    if ((hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) || (buf == NULL))
    {
        return (uint8_t)USBD_FAIL;
    }

    hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if ((hcdc == NULL) || (hcdc->TxState != 0U))
    {
        return (uint8_t)USBD_BUSY;
    }

    (void)USBD_CDC_SetTxBuffer(&hUsbDeviceFS, buf, len);
    return USBD_CDC_TransmitPacket(&hUsbDeviceFS);
}

/**
  * @brief  USB IN 传输完成回调
  * @param  pbuf 已完成发送的缓冲
  * @param  len 已发送长度
  * @param  epnum 端点号
  * @retval USBD_OK
  * @note   CDC 类此时已把 TxState 清零，下一次 CDC_Task() 可以复用 s_TxPacket。
  */
static int8_t CDC_TransmitCplt_FS(uint8_t *pbuf, uint32_t *len, uint8_t epnum)
{
    UNUSED(pbuf);
    UNUSED(len);
    UNUSED(epnum);
    return (USBD_OK);
}

/**
  * @brief  把命令层应答写入 USB CDC 发送 FIFO
  * @param  data 待发送字节首地址
  * @param  length 字节数
  * @retval 1 全部入队，0 设备未配置或空间不足
  * @note   与 USART1 的 CMD_RuntimeSend() 一样不做阻塞等待，空间不足时
  *         直接拒绝整帧，由运行时统计 transmitRejected。
  */
uint8_t CDC_SendArray(const uint8_t *data, uint16_t length)
{
    if ((hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) ||
        (data == NULL) || (length == 0U))
    {
        return 0U;
    }

    if (FIFO_WriteBuffer(&s_TxFifo, (void *)data, length) != FIFO_OK)
    {
        s_TxDroppedBytes += length;
        return 0U;
    }

    return 1U;
}

/**
  * @brief  虚拟串口前台任务
  * @param  无
  * @retval 无
  * @note   先分批处理接收 FIFO，再提交一包发送 FIFO。回应帧最大 426 字节，
  *         按 64 字节分包，约 7 个 10ms 周期发完，期间不会覆盖在途缓冲。
  */
void CDC_Task(void)
{
    uint32_t length;
    uint16_t chunk;
    USBD_CDC_HandleTypeDef *hcdc;

    length = FIFO_ReadBuffer(&s_RxFifo, s_ParseStage, sizeof(s_ParseStage));
    while (length > 0U)
    {
        (void)CMD_ProcessDFA((uint8_t)CMD_USB_CDC_PORT, s_ParseStage,
                             (uint16_t)length, 1U);
        length = FIFO_ReadBuffer(&s_RxFifo, s_ParseStage, sizeof(s_ParseStage));
    }

    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)
    {
        return;
    }

    hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if ((hcdc == NULL) || (hcdc->TxState != 0U))
    {
        return;
    }

    chunk = (uint16_t)FIFO_ReadBuffer(&s_TxFifo, s_TxPacket, sizeof(s_TxPacket));
    if (chunk > 0U)
    {
        if (CDC_Transmit_FS(s_TxPacket, chunk) == (uint8_t)USBD_OK)
        {
            s_TxBytes += chunk;
        }
    }
}
