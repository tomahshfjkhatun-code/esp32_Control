#ifndef USERLIB_INC_UART_LINK_PROTOCOL_H_
#define USERLIB_INC_UART_LINK_PROTOCOL_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UART_LINK_FRAME_HEADER0   0xA5U  /**< 回复帧头 */
#define UART_LINK_FRAME_HEADER1   0x41U  /**< VRC：V1 CONTROL 回复 */
#define UART_LINK_FRAME_LEN       6

// 下列枚举保留旧链路类型编号；V1 回复使用 vrc。
typedef enum
{
    UART_LINK_FRAME_TYPE_INQUIRY = 0x01,
    UART_LINK_FRAME_TYPE_ACK = 0x02,
    UART_LINK_FRAME_TYPE_HEARTBEAT = 0x03,
} UartLinkFrameType;

#pragma pack(push, 1)
typedef struct
{
    uint8_t frame_header;  // 字节 0，固定为 0xA5
    uint8_t vrc;           // 字节 1，CONTROL 回复为 0x41
    uint8_t sequence;      // 字节 2，回显遥控器请求里的序号
    uint8_t data_length;   // 字节 3，回复载荷长度固定为 1
    int8_t status;         // 字节 4，BOX 返回的状态值
    uint8_t crc8;          // 字节 5，校验字节 1～4
} UartLinkFrame;
#pragma pack(pop)

bool Uart_Link_Validate_Frame(const UartLinkFrame *frame);

static inline uint8_t Uart_Link_Get_Frame_Sequence(const UartLinkFrame *frame)
{
    return frame->sequence;
}

#ifdef __cplusplus
}
#endif

#endif /* USERLIB_INC_UART_LINK_PROTOCOL_H_ */
