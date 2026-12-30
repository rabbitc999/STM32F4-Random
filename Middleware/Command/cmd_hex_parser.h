#ifndef __CMD_HEX_PARSER_H
#define __CMD_HEX_PARSER_H

#include "cmd_allocator.h"
#include "cmd_hex.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  HEX 帧解析输出回调集合  * @note   由 cmd_runtime.c 注入，用于回传完整帧或 CRC 校验错误。
  *         packet->data 指向帧体分配器给出的缓冲，回调返回后立即归还，不得跨回调保存指针。
  */
typedef struct __CmdHexSink_T
{
    void *context; /* 回调上下文 */
    void (*packet)(void *context, uint8_t port, CmdHexDataPacket_T *packet);            /* 完整帧回调 */
    void (*crcError)(void *context, uint8_t port, uint8_t command,                      /* CRC 错误回调 */
                     uint32_t expected, uint32_t received);
} CmdHexSink_T;

/**
  * @brief  HEX 帧解析器状态: 55 AA | cmd func len(2) timestamp(8) payload | CRC32(4) | FF FE
  * @note   逐字节喂入，帧体内存由调用方提供的分配器申请，解析结束立即归还。
  */
typedef struct __CmdHexParser_T
{
    CmdAllocator_T allocator; /* 帧体分配器 */
    CmdHexSink_T sink;        /* 解析结果回调 */
        uint8_t channel;          /* 端口号 */
    uint8_t state;            /* 0 空闲 / 1 等 0xAA / 2 收 4 字节帧头 / 3 收帧体 / 4 收 CRC32 / 5 等 0xFF / 6 等 0xFE */
    uint8_t header[4];        /* cmd / func / len 高低字节 */
    uint8_t *body;            /* 帧体缓冲: cmd..timestamp+payload */
    uint16_t index;           /* 当前写入位置 */
    uint16_t bodyLength;      /* 帧体总长度 = payload + 12 */
    uint32_t receivedCrc;     /* 收到的 CRC32 */
} CmdHexParser_T;

/**
  * @brief  初始化解析器状态
  * @param  parser 解析器指针
  * @param  memory 帧体分配器
  * @param  output 解析结果回调  * @param  port 端口号
  * @retval 无
  * @note   只重置状态字段，不释放 parser->body; 复用已解析过帧的解析器前先调用
  *         CmdHexParser_Reset()。
  */
void CmdHexParser_Init(CmdHexParser_T *parser, CmdAllocator_T memory,
                       CmdHexSink_T output, uint8_t port);

/**
  * @brief  复位解析器并归还帧体缓冲  * @param  parser 解析器指针
  * @retval 无
  * @note   若 body 非空且 allocator.release 有效则归还帧体，随后回到空闲态; 可重复调用。
  */
void CmdHexParser_Reset(CmdHexParser_T *parser);

/**
  * @brief  向解析器喂入一个字节
  * @param  parser 解析器指针
  * @param  byte 输入字节
  * @param  strict 严格 CRC 校验标志（非 0 为严格）  * @retval 1 本字节完成了一帧有效 HEX; 0 其他情况
  * @note   帧体分配失败时仍消费完整帧并丢弃该帧，避免残余字节污染后续解析。
  *         非严格模式跳过 CRC 校验 (命令 0x12 除外); CRC 校验失败时通过
  *         sink.crcError 回传期望值与实际值，然后复位解析器。
  */
uint8_t CmdHexParser_Feed(CmdHexParser_T *parser, uint8_t byte, uint8_t strict);

/**
  * @brief  判断解析器是否处于半帧状态
  * @param  parser 解析器指针
  * @retval 1 正在解析; 0 空闲
  */
uint8_t CmdHexParser_Active(const CmdHexParser_T *parser);

/**
  * @brief  判断解析器是否正等待帧头第二字节
  * @param  parser 解析器指针
  * @retval 1 等待 0xAA; 0 其他
  */
uint8_t CmdHexParser_AwaitingHeader(const CmdHexParser_T *parser);

/**
  * @brief  计算 CRC32（多项式 0xEDB88320，初值 0xFFFFFFFF，末异或）
  * @param  data 数据首地址
  * @param  bytes 数据字节数  * @retval CRC32 结果
  * @note   逐位反射实现，与 cmd_hex.c 的查表 CRC32 结果一致; 覆盖 cmd 到 payload 末尾。
  */
uint32_t CmdHexParser_Crc32(const uint8_t *data, size_t bytes);

#ifdef __cplusplus
}
#endif

#endif /* __CMD_HEX_PARSER_H */
