/**
 * @file    uart_link_protocol.c
 * @brief   LoRa V1 回复帧校验
 * @author  控制盒项目组
 * @version 1.0
 * @date    2025-10-10
 *
 * @details 校验 BOX 发回的 6 字节 CONTROL 回复：A5 41 SEQ 01 STATUS CRC8。
 */

#include "../inc/uart_link_protocol.h"
#include "../inc/uart_protocol.h"

#include <stddef.h>

_Static_assert(sizeof(UartLinkFrame) == UART_LINK_FRAME_LEN, "UartLinkFrame must be 6 bytes");

/**
 * @brief  校验一帧完整的 CONTROL 回复
 * @param  frame 已收齐 6 字节的回复帧
 * @return 帧头、VRC、长度、状态取值及 CRC8 全部合法时返回 true。
 * @note   从 VRC 到 STATUS 共 4 字节参与 CRC；SEQ 的请求匹配由调用方完成。
 */
bool Uart_Link_Validate_Frame(const UartLinkFrame *frame)
{
    if (frame == NULL || frame->data_length != 1U || frame->status == INT8_MIN)
    {
        return false;
    }
    if (frame->frame_header != UART_LINK_FRAME_HEADER0 ||
        frame->vrc != UART_LINK_FRAME_HEADER1)
    {
        return false;
    }

    const uint8_t crc_calc = Uart_Protocol_Calculate_CRC8((const uint8_t *)frame + 1, 4U);
    return crc_calc == frame->crc8;
}
