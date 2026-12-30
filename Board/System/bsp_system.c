#include "bsp_system.h"
#include "cmd.h"
#include "usb_device.h"

/**
  * @brief  系统时钟配置函数（优先 HSE 8MHz 经 PLL 到 168MHz，失败时回退 HSI 16MHz）
  * @param  无
  * @retval 无
  * @note   HSE 8MHz 来自参考工程；若板子未焊接晶振或 HSE 未起振，自动回退到
  *         内部 HSI 16MHz，仍通过 PLL 得到 168MHz 与 PLL48CLK 48MHz，后者是
  *         硬件 RNG 的时钟来源。两次配置都失败会调用 Assert_Failed() 停机。
  *         总线分频为 AHB=/1、APB1=/4、APB2=/2，末尾更新 SystemCoreClock。
 */
void System_ClockConfig(void)
{
    RCC_OscInitTypeDef rccOscInitStruct = { 0 };
    RCC_ClkInitTypeDef rccClkInitStruct = { 0 };

    /* 优先配置 HSE 与 PLL，8MHz / 8 * 336 / 2 = 168MHz，USB/RNG 时钟 336 / 7 = 48MHz */
    rccOscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    rccOscInitStruct.HSEState = RCC_HSE_ON;
    rccOscInitStruct.PLL.PLLState = RCC_PLL_ON;
    rccOscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    rccOscInitStruct.PLL.PLLM = 8;
    rccOscInitStruct.PLL.PLLN = 336;
    rccOscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    rccOscInitStruct.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&rccOscInitStruct) != HAL_OK)
    {
        /* HSE 未起振时回退 HSI，16MHz / 16 * 336 / 2 = 168MHz */
        rccOscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
        rccOscInitStruct.HSEState = RCC_HSE_OFF;
        rccOscInitStruct.HSIState = RCC_HSI_ON;
        rccOscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        rccOscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
        rccOscInitStruct.PLL.PLLM = 16;
        if (HAL_RCC_OscConfig(&rccOscInitStruct) != HAL_OK)
        {
            Assert_Failed(__FILE__, __LINE__);
        }
    }

    /* 配置系统时钟与总线分频 */
    rccClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                 | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    rccClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    rccClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    rccClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    rccClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&rccClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
    {
        Assert_Failed(__FILE__, __LINE__);
    }

    /* 更新 SystemCoreClock 全局变量 */
    SystemCoreClockUpdate();
}

/* 断言失败现场记录，便于通过调试器读取定位 */
static volatile uint32_t s_AssertLine = 0U;
static volatile const char *s_AssertFile = NULL;

/**
  * @brief  断言失败处理函数，记录现场后原地停机
  * @param  file 发生断言失败的文件名，以字符串形式传入
  * @param  line 发生断言失败的代码行号，无符号32位整数
  * @retval 无（不返回）
  * @note   不使用 printf，避免裸机无 semihosting 时卡在 C 库 _sys_open；
  *         失败现场保存在 s_AssertFile / s_AssertLine，可通过调试器读取。
  *         停机后只有复位或调试器介入才能恢复。
 */
void Assert_Failed(char *file, uint32_t line)
{
    s_AssertFile = file;
    s_AssertLine = line;
    while (1)
    {
    }
}

/**
 * @brief  板级初始化（依次完成时钟、时基、串口、硬件 RNG、命令中间件与 USB 虚拟串口）
 * @param  无
 * @retval 无
 * @note   本工程只保留硬件随机数发生器、USART1 与 USB OTG FS 虚拟串口三条链路，
 *         其余板载外设一律不初始化、不占时钟。调用顺序有依赖，UART_Init() 必须先于
 *         CMD_Init() 和 CMD_PortInit()，让命令层注册回调时串口 DMA 与 RX FIFO 已可用；
 *         MX_USB_DEVICE_Init() 放在命令层就绪之后，确保主机枚举完成时 CDC 回调可直接使用；
 *         RNG_Init() 失败会直接停机，避免继续提供无熵源的服务。
 */
void Board_Init(void)
{
    HAL_Init();           /* 初始化 HAL 库，SysTick 1ms */
    System_ClockConfig(); /* 配置系统时钟 168MHz，PLL48CLK 48MHz */

    Timer_Init();    /* 复位时间戳状态 */
    DWT_Init();      /* Cycle counter 时基，供 HEX 帧时间戳使用 */
    UART_Init();     /* 仅初始化 USART1，PA9/PA10，460800 8N1 */
    if (RNG_Init() == 0U)
    {
        Assert_Failed(__FILE__, __LINE__);
    }

    /* 命令中间件，必须在 UART_Init() 之后。先初始化运行时（决定哪些串口开启命令接收），
       再按 receiveMode 注册串口接收回调，最后在主循环里周期调用 CMD_Task()。 */
    CMD_Init();       /* 初始化命令运行时与 HEX 命令表 */
    CMD_PortInit();   /* 为开启命令接收的串口注册接收回调 */
    MX_USB_DEVICE_Init(); /* 启动 USB OTG FS CDC 虚拟串口，PA11/PA12 */
}

/**
  * @brief  内存拷贝函数（优化，4字节对齐访问，处理重叠）
  * @param  dst  目标内存区域，不能为 NULL（size 为 0 除外）
  * @param  src  源内存区域，不能为 NULL（size 为 0 除外）
  * @param  size 拷贝大小（字节数）
  * @retval 无
  * @note   dst 落在 src 与 src + size 之间时反向逐字节拷贝，防止覆盖尚未读取的源；
  *         其余情况先把 dst 对齐到 4 字节，再在 src 也对齐时按 32 位字搬运。
  *         不检查空指针，size 为 0 时直接返回。
 */
void Memory_Copy(void *dst, const void *src, size_t size)
{
    uint8_t  *pDst = (uint8_t *)dst;
    const uint8_t *pSrc = (const uint8_t *)src;

    if (size == 0) return;

    /* ---- 处理重叠，从后往前拷贝 ---- */
    if (pDst > pSrc && pDst < pSrc + size) {
        pDst += size;
        pSrc += size;
        while (size--) {
            *--pDst = *--pSrc;
        }
        return;
    }

    /* ---- 非重叠或正向拷贝，尝试 4 字节对齐 ---- */
    while (size && ((uintptr_t)pDst & 3)) {
        *pDst++ = *pSrc++;
        size--;
    }

    if (size >= 4 && ((uintptr_t)pSrc & 3) == 0) {
        uint32_t *pDst32 = (uint32_t *)pDst;
        const uint32_t *pSrc32 = (const uint32_t *)pSrc;
        size_t count = size / 4;
        while (count--) {
            *pDst32++ = *pSrc32++;
        }
        pDst = (uint8_t *)pDst32;
        pSrc = (const uint8_t *)pSrc32;
        size %= 4;
    } else {
        while (size--) {
            *pDst++ = *pSrc++;
        }
        return;
    }

    while (size--) {
        *pDst++ = *pSrc++;
    }
}

/**
  * @brief  内存设置函数（优化，4字节对齐写入）
  * @param  dst   目标内存区域，不能为 NULL（size 为 0 除外）
  * @param  value 8位设置数值（低字节有效）
  * @param  size  设置大小（字节数）
  * @retval 无
  * @note   先把 dst 对齐到 4 字节，再用 value 复制 4 份拼成 32 位字批量写入，
  *         尾部不足 4 字节逐字节补齐；size 为 0 时直接返回。
 */
void Memory_Set(void *dst, uint8_t value, size_t size)
{
    uint8_t  *pDst = (uint8_t *)dst;

    if (size == 0) return;

    while (size && ((uintptr_t)pDst & 3)) {
        *pDst++ = value;
        size--;
    }

    if (size >= 4) {
        uint32_t pattern = value | (value << 8) | (value << 16) | (value << 24);
        uint32_t *pDst32 = (uint32_t *)pDst;
        size_t count = size / 4;
        while (count--) {
            *pDst32++ = pattern;
        }
        pDst = (uint8_t *)pDst32;
        size %= 4;
    }

    while (size--) {
        *pDst++ = value;
    }
}

/**
  * @brief  比较两个字符串的大小，不区分大小写
  * @param  str1 第一个字符串，允许为 NULL
  * @param  str2 第二个字符串，允许为 NULL
  * @param  maxLen 最大比较长度
  * @retval 负数表示 str1 小于 str2，0 表示相等，正数表示 str1 大于 str2
  * @note   两者均为 NULL 时返回 0，仅一方为 NULL 时 NULL 视为更小；
  *         字符比较用内联的大写转小写，避免依赖 ctype 的 locale 行为；
  *         达到 maxLen 仍未分出大小时按相等处理。
 */
int32_t String_CompareWithoutCase(const char *str1, const char *str2, uint32_t maxLen)
{
    uint32_t i = 0U;
    char c1;
    char c2;

    if ((str1 == NULL) && (str2 == NULL))
    {
        return 0;
    }
    if (str1 == NULL)
    {
        return -1;
    }
    if (str2 == NULL)
    {
        return 1;
    }

    while ((i < maxLen) && (str1[i] != '\0') && (str2[i] != '\0'))
    {
        c1 = str1[i];
        c2 = str2[i];

        if ((c1 >= 'A') && (c1 <= 'Z'))
        {
            c1 = (char)(c1 + ('a' - 'A'));
        }
        if ((c2 >= 'A') && (c2 <= 'Z'))
        {
            c2 = (char)(c2 + ('a' - 'A'));
        }

        if (c1 != c2)
        {
            return (int32_t)c1 - (int32_t)c2;
        }

        i++;
    }

    if (i >= maxLen)
    {
        return 0;
    }

    return (int32_t)(unsigned char)str1[i] - (int32_t)(unsigned char)str2[i];
}
