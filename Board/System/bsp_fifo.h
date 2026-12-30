#ifndef __BSP_FIFO_H
#define __BSP_FIFO_H

#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>

/* FIFO操作状态码 */
#define FIFO_OK             0  /* 操作成功 */
#define FIFO_ERROR_FULL     1  /* FIFO已满错误 */
#define FIFO_ERROR_EMPTY    2  /* FIFO为空错误 */
#define FIFO_ERROR_SIZE     3  /* 大小错误（批量操作时空间不足） */
#define FIFO_ERROR_OTHER    3  /* 其他错误 */

/* FIFO查找状态码 */
#define FIFO_FIND           1  /* 找到 */
#define FIFO_NOT_FIND       0  /* 未找到 */

/* FIFO_IsContains 支持的最大模式串长度(决定内部KMP前缀表大小) */
#define FIFO_CONTAINS_MAX_PATTERN 64

/* 是否支持原子操作头文件 */
#define FIFO_ATOMIC_SUPPORT 1

/* 如果不支持原子操作，提供基本实现 */
#if defined(FIFO_ATOMIC_SUPPORT) && FIFO_ATOMIC_SUPPORT
#include <stdatomic.h>
#else
#define _Atomic                volatile
#define atomic_store(ptr, val) (*(ptr) = (val))
#define atomic_load(ptr)       (*(ptr))
#define atomic_compare_exchange_weak(ptr, expected, desired) \
    (*(ptr) == *(expected) ? (*(ptr) = (desired), 1) : (*(expected) = *(ptr), 0))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief FIFO结构体定义
 * @note  使用循环缓冲区实现，支持单生产者单消费者并发访问
 */
typedef struct __FIFO_T {
    _Atomic uint32_t start;   /* 起始位置指针（原子操作） */
    _Atomic uint32_t end;     /* 结束位置指针（原子操作） */
    volatile uint32_t size;   /* 缓冲区总大小（字节数，额外多1字节用于区分空/满） */
    volatile uint32_t count;  /* 元素数量 */
    volatile uint32_t esize;  /* 每个元素的大小（字节） */
    volatile uint8_t *buffer; /* 数据缓冲区指针 */
} FIFO_T;

/**
  * @brief  初始化 FIFO，绑定缓冲区与元素尺寸/容量
  * @param  fifo FIFO 句柄
  * @param  buffer 存储缓冲区
  * @param  elementSize 单个元素字节数
  * @param  elementCount 逻辑容量
  * @return 无返回值
  */
void FIFO_Init(FIFO_T *fifo, uint8_t *buffer, uint32_t elementSize, uint32_t elementCount);
/**
  * @brief  获取 FIFO 逻辑容量
  * @param  fifo FIFO 句柄
  * @return 容量（元素个数）
  */
uint32_t FIFO_GetCapacity(FIFO_T *fifo);
/**
  * @brief  获取 FIFO 当前元素数量
  * @param  fifo FIFO 句柄
  * @return 当前元素数
  */
uint32_t FIFO_GetLength(FIFO_T *fifo);
/**
  * @brief  判断 FIFO 是否为空
  * @param  fifo FIFO 句柄
  * @return 1=空，0=非空
  */
uint32_t FIFO_IsEmpty(FIFO_T *fifo);
/**
  * @brief  获取 FIFO 剩余可写空间（元素数）
  * @param  fifo FIFO 句柄
  * @return 剩余空间
  */
uint32_t FIFO_GetRemain(FIFO_T *fifo);
/**
  * @brief  判断 FIFO 是否已满
  * @param  fifo FIFO 句柄
  * @return 1=满，0=未满
  */
uint32_t FIFO_IsFull(FIFO_T *fifo);
/**
  * @brief  向 FIFO 写入 count 个元素
  * @param  fifo FIFO 句柄
  * @param  element 源数据
  * @param  count 元素个数，为 0 时直接返回 FIFO_OK
  * @return FIFO_OK(0)=成功，FIFO_ERROR_SIZE(3)=空间不足
  * @note   用原子比较交换预留写区间后再拷贝数据，空间不足时整批拒绝，
  *         不阻塞调用方；写指针越过哨兵位即回绕。
 */
uint8_t FIFO_WriteBuffer(FIFO_T *fifo, void *element, uint32_t count);
/**
  * @brief  从 FIFO 读出 count 个元素并移动读指针
  * @param  fifo FIFO 句柄
  * @param  element 输出缓冲区
  * @param  count 元素个数
  * @return 实际读出的元素数
  */
uint32_t FIFO_ReadBuffer(FIFO_T *fifo, void *element, uint32_t count);
/**
  * @brief  从 FIFO 指定偏移读取元素但不移动读指针
  * @param  fifo FIFO 句柄
  * @param  element 输出缓冲区
  * @param  index 起始偏移
  * @param  count 元素个数
  * @return 实际读出的元素数
  */
uint32_t FIFO_GetBuffer(FIFO_T *fifo, void *element, uint32_t index, uint32_t count);
/**
  * @brief  滑动窗口操作，读出 count 个旧元素并把新数据追加到尾部
  * @param  fifo FIFO 句柄
  * @param  element 新数据缓冲区，传 NULL 表示只丢弃旧元素
  * @param  count 元素个数
  * @return 实际移动的元素数，现有元素不足 count 时返回 0
 */
uint32_t FIFO_MoveBuffer(FIFO_T *fifo, void *element, uint32_t count);
/**
  * @brief  空间足够时写入，空间不足时丢弃最旧元素再写入
  * @param  fifo FIFO 句柄
  * @param  element 源数据
  * @param  count 元素个数
  * @return 实际写入的元素数，count 超过当前元素总数时按现有元素数截断
 */
uint32_t FIFO_WriteOrMove(FIFO_T *fifo, void *element, uint32_t count);
/**
  * @brief  用 KMP 判断 FIFO 中是否包含指定字节模式
  * @param  fifo FIFO 句柄
  * @param  pattern 待匹配模式
  * @param  patternSize 模式字节数，须不大于 FIFO_CONTAINS_MAX_PATTERN
  * @return FIFO_FIND(1)=包含，FIFO_NOT_FIND(0)=不包含或入参非法
  * @note   以原子读写指针快照做只读搜索，不修改 FIFO 状态；搜索期间并发
  *         读写可能改变缓冲区内容，结果只对快照时刻有效。
 */
uint32_t FIFO_IsContains(FIFO_T *fifo, const void *pattern, uint32_t patternSize);
/**
  * @brief  清空 FIFO（复位读写指针）
  * @param  fifo FIFO 句柄
  * @return 无返回值
  */
void FIFO_Clear(FIFO_T *fifo);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_FIFO_H */
