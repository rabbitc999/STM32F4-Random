#ifndef __CMD_ALLOCATOR_H
#define __CMD_ALLOCATOR_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  调用方提供的内存分配器（解析器不调用 malloc 或全局 new） * @note   由 cmd_runtime.c 注入 TLSF 内存池实现，解析过程只使用该回调表。
 *         帧头收齐时申请帧体，帧结束、超时或复位时立即归还，回调不应阻塞。
 */
typedef struct __CmdAllocator_T
{
    void *context;                                        /* 分配器上下文，回调时原样传回 */
    void *(*allocate)(void *context, size_t bytes);       /* 分配 bytes 字节，失败返回 NULL */
    void (*release)(void *context, void *pointer);        /* 归还 allocate 返回的地址 */
} CmdAllocator_T;

#ifdef __cplusplus
}
#endif

#endif /* __CMD_ALLOCATOR_H */
