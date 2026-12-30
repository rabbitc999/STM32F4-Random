#ifndef __BSP_SYSTEM_H
#define __BSP_SYSTEM_H

#include "stm32f4xx_hal.h"

#include <math.h>
#include <string.h>
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdarg.h>

#define SYSTEM_CLOCK_MHZ  168 /* 系统时钟频率(MHz)，HSE 8MHz -> PLL 168MHz */
#define SYSTEM_DEBUG_MODE 0   /* 系统调试标志 */
#define STSTEM_USE_RTOS   0   /* 是否使用RTOS（沿用 H743 工程命名） */

#ifndef __STATIC_INLINE
#define __STATIC_INLINE static inline
#endif

/* 角度弧度转换 */
#ifndef M_PI
#define M_PI       3.14159265358979323846f
#endif
#define DEG2RAD(x) ((x) * M_PI / 180.0f)
#define RAD2DEG(x) ((x) * 180.0f / M_PI)

/* 调试错误宏 */
#ifdef assert
#undef assert
#endif
#define assert(x)                                                                                    \
    do                                                                                               \
    {                                                                                                \
        uint32_t code = (x);                                                                         \
        if (code == 0) { DEBUG_PRINTF("断言错误 " __FILE__ "(%d), 错误码=%d\r\n", __LINE__, code); } \
    } while (0)

/* 开关全局中断的宏 */
#define BSP_ENABLE_INT()  __set_PRIMASK(0) /* 使能全局中断 */
#define BSP_DISABLE_INT() __set_PRIMASK(1) /* 禁止全局中断 */

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  布尔类型枚举（兼容旧代码）
  */
typedef enum tagBoolean_T
{
    TRUE = 1,
    FALSE = 0
} Boolean_T;

/* 函数定义 */
/**
  * @brief  配置系统时钟到 168 MHz（HSE 失败时回退 HSI）
  * @return 无返回值
  * @note   两种路径均保证 PLL48CLK 为 48MHz，供硬件 RNG 使用。
 */
void System_ClockConfig(void);
/**
  * @brief  按依赖顺序初始化所有板级外设与中间件
  * @return 无返回值
  */
void Board_Init(void);
/**
  * @brief  断言失败处理，保存出错文件与行号后原地停机
  * @param  file 源文件名
  * @param  line 行号
  * @return 无返回值，不返回调用点
  * @note   现场保存在 s_AssertFile / s_AssertLine，通过调试器读取，不走 printf。
 */
void Assert_Failed(char *file, uint32_t line);

/**
  * @brief  内存拷贝（等价 memcpy）
  * @param  dst 目标地址
  * @param  src 源地址
  * @param  size 字节数
  * @return 无返回值
  */
void Memory_Copy(void *dst, const void *src, size_t size);
/**
  * @brief  内存填充（等价 memset）
  * @param  dst 目标地址
  * @param  value 填充字节值
  * @param  size 字节数
  * @return 无返回值
  */
void Memory_Set(void *dst, uint8_t value, size_t size);
/**
  * @brief  忽略大小写比较字符串前 maxLen 个字符
  * @param  str1 字符串1
  * @param  str2 字符串2
  * @param  maxLen 最多比较字符数
 * @return 负数=str1 小于 str2，0=相等，正数=str1 大于 str2
 * @note   NULL 视为小于非空字符串，比较到 maxLen 字符仍未分出大小时返回 0。
 */
int32_t String_CompareWithoutCase(const char *str1, const char *str2, uint32_t maxLen);

#ifdef __cplusplus
}
#endif

/* 板级 BSP 头文件统一汇总，应用层只需包含 bsp_system.h */
#include "bsp_periph.h"
#include "bsp_timer.h"
#include "bsp_dwt.h"
#include "bsp_fifo.h"
#include "bsp_uart.h"
#include "bsp_rng.h"

#endif /* __BSP_SYSTEM_H */
