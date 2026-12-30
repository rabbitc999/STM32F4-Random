/**
  * @file    cmd_hex_parser.c
  * @brief   HEX 帧逐字节解析器（由 C++ 版 cmd_hex_parser.cpp 转化而来）
  * @note    帧格式: 55 AA | cmd | func | len(2,BE) | timestamp(8,BE) | payload | CRC32(4,BE) | FF FE
  *          CRC32 覆盖 cmd 到 payload 末尾。帧体内存由调用方分配的回调提供，
    *          不调用 malloc / new; 即使内存不足也完整消费该帧，避免残余字节污染后续解析。
  *          帧体长度 bodyLength = payload + 12 (cmd 1 + func 1 + len 2 + timestamp 8)。

  */

#include "cmd_hex_parser.h"

#include <string.h>

/**
  * @brief  初始化解析器状态
  * @param  parser 解析器指针
  * @param  memory 帧体分配器
  * @param  output 解析结果回调
  * @param  port 端口号
  * @retval 无
  */
void CmdHexParser_Init(CmdHexParser_T *parser, CmdAllocator_T memory,
                       CmdHexSink_T output, uint8_t port)
{
    if (parser == NULL)
    {
        return;
    }

    parser->allocator = memory;
    parser->sink      = output;
    parser->channel   = port;
    parser->body      = NULL;
    parser->state     = 0U;
    parser->index     = 0U;
    parser->bodyLength = 0U;
    parser->receivedCrc = 0U;
}

/**
  * @brief  复位解析器并归还帧体缓冲
  * @param  parser 解析器指针
  * @retval 无
  */
void CmdHexParser_Reset(CmdHexParser_T *parser)
{
    if (parser == NULL)
    {
        return;
    }

    if ((parser->body != NULL) && (parser->allocator.release != NULL))
    {
        parser->allocator.release(parser->allocator.context, parser->body);
    }

    parser->body        = NULL;
    parser->state       = 0U;
    parser->index       = 0U;
    parser->bodyLength  = 0U;
    parser->receivedCrc = 0U;
}

/**
  * @brief  判断解析器是否处于半帧状态
  * @param  parser 解析器指针
  * @retval 1 正在解析; 0 空闲
  */
uint8_t CmdHexParser_Active(const CmdHexParser_T *parser)
{
    return (parser != NULL) ? (uint8_t)(parser->state != 0U) : 0U;
}

/**
  * @brief  判断解析器是否正等待帧头第二字节
  * @param  parser 解析器指针
  * @retval 1 等待 0xAA; 0 其他
  */
uint8_t CmdHexParser_AwaitingHeader(const CmdHexParser_T *parser)
{
    return (parser != NULL) ? (uint8_t)(parser->state == 1U) : 0U;
}

/**
  * @brief  向解析器喂入一个字节
  * @param  parser 解析器指针
  * @param  byte 输入字节
  * @param  strict 严格 CRC 校验标志（非 0 为严格）
  * @retval 1 本字节完成了一帧有效 HEX; 0 其他情况
  * @note   命令 0x12（文件操作）无论是否严格模式都要求 CRC 正确。
  */
uint8_t CmdHexParser_Feed(CmdHexParser_T *parser, uint8_t byte, uint8_t strict)
{
    uint8_t complete = 0U;

    if (parser == NULL)
    {
        return 0U;
    }

    switch (parser->state)
    {
        case 0U:
            if (byte == 0x55U)
            {
                parser->state = 1U;
            }
            break;

        case 1U:
            if (byte == 0xAAU)
            {
                parser->state = 2U;
                parser->index = 0U;
            }
            else if (byte != 0x55U)
            {
                CmdHexParser_Reset(parser);
            }
            break;

        case 2U:
            parser->header[parser->index++] = byte;
            if (parser->index == sizeof(parser->header))
            {
                                /* 先限制 payload 长度，避免 bodyLength 溢出并约束 TLSF 池单帧占用。 */
                uint16_t length = (uint16_t)(((uint16_t)parser->header[2] << 8) | parser->header[3]);


                if (length > CMD_HEX_MAX_PAYLOAD)
                {
                    CmdHexParser_Reset(parser);
                    break;
                }

                parser->bodyLength = (uint16_t)(length + 12U);
                if (parser->allocator.allocate != NULL)
                {
                    parser->body = (uint8_t *)parser->allocator.allocate(
                        parser->allocator.context, parser->bodyLength);
                }
                if (parser->body != NULL)
                {
                    (void)memcpy(parser->body, parser->header, sizeof(parser->header));
                }
                                /* OOM 时也消费完整帧并走状态机收尾，不把帧体残余字节交给后续解析。 */

                parser->index = (uint16_t)sizeof(parser->header);
                parser->state = 3U;
            }
            break;

        case 3U:
            if (parser->body != NULL)
            {
                parser->body[parser->index] = byte;
            }
            if (++parser->index == parser->bodyLength)
            {
                parser->receivedCrc = 0U;
                parser->index       = 0U;
                parser->state       = 4U;
            }
            break;

        case 4U:
            parser->receivedCrc = (parser->receivedCrc << 8) | byte;
            if (++parser->index == 4U)
            {
                parser->state = 5U;
            }
            break;

        case 5U:
            if (byte == 0xFFU)
            {
                parser->state = 6U;
            }
            else
            {
                CmdHexParser_Reset(parser);
            }
            break;

        case 6U:
                        /* CRC 覆盖 body 起始的 cmd 到 payload 末尾; 严格模式或命令 0x12 要求校验通过，
             * 否则经 crcError 上报期望值与实际值并丢弃该帧。 */
            if ((byte == 0xFEU) && (parser->body != NULL))

            {
                uint32_t calculated = CmdHexParser_Crc32(parser->body, parser->bodyLength);
                if (((strict == 0U) && (parser->header[0] != 0x12U)) ||
                    (calculated == parser->receivedCrc))
                {
                    CmdHexDataPacket_T packet = { 0 };

                    packet.commandId  = parser->body[0];
                    packet.funcId     = parser->body[1];
                    packet.dataLength = (uint16_t)(parser->bodyLength - 12U);
                    for (uint8_t i = 0U; i < 8U; i++)
                    {
                        packet.timestampMs = (packet.timestampMs << 8) | parser->body[4U + i];
                    }
                    packet.data = parser->body + 12U;

                    if (parser->sink.packet != NULL)
                    {
                        parser->sink.packet(parser->sink.context, parser->channel, &packet);
                    }
                    complete = 1U;
                }
                else if (parser->sink.crcError != NULL)
                {
                    parser->sink.crcError(parser->sink.context, parser->channel,
                                          parser->header[0], calculated, parser->receivedCrc);
                }
            }
            CmdHexParser_Reset(parser);
            return complete;

        default:
            CmdHexParser_Reset(parser);
            break;
    }

    return 0U;
}

/**
  * @brief  计算 CRC32（多项式 0xEDB88320，初值 0xFFFFFFFF，末异或）
  * @param  data 数据首地址
  * @param  bytes 数据字节数
   * @retval CRC32 结果
 * @note   逐位反射实现，免查表; 与 cmd_hex.c 的 CRC32_Table 查表结果一致。
 */
uint32_t CmdHexParser_Crc32(const uint8_t *data, size_t bytes)
{
    uint32_t crc = 0xFFFFFFFFU;

    while (bytes-- != 0U)
    {
        crc ^= *data++;
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }

    return ~crc;
}
