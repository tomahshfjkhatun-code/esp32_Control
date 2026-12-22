/**
 * @file    uart_protocol.h
 * @brief   手柄端 LoRa V1 控制帧定义
 * @author  控制盒项目组
 * @version 1.0
 * @date    2025-10-10
 *
 * @details LoRa 串口发送 HEAD | VRC | SEQ | DataNum | DATA[3] | CRC8。
 *          三个通道依次为转向、行驶和升降。
 */

#ifndef _UART_PROTOCOL_H_
#define _UART_PROTOCOL_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== 协议帧格式定义 ==================== */

/**
 * @brief 协议帧头定义
 */
#define UART_PROTO_FRAME_HEADER         0xA5  /**< 固定帧头 0xA5 */


#define UART_PROTO_VRC_CONTROL          0x40U  // CONTROL 不请求回复
#define UART_PROTO_VRC_CONTROL_REPLY    0x42U  // CONTROL 请求回复

/**
 * @brief 协议载荷数据长度定义
 */
#define UART_PROTO_PAYLOAD_SIZE_CONTROLLER  3U      /**< 控制器载荷数据长度：3字节 */



/**
 * @brief 协议完整帧长度定义
 */
#define UART_PROTO_HEADER_SIZE          4U  /**< HEAD、VRC、SEQ、DataNum 各占 1 字节 */
#define UART_PROTO_CRC_SIZE             1U       /**< CRC校验长度：1字节 */
#define UART_PROTO_FRAME_SIZE_CONTROLLER  (UART_PROTO_HEADER_SIZE + UART_PROTO_PAYLOAD_SIZE_CONTROLLER + UART_PROTO_CRC_SIZE)  /**< 完整控制帧共 8 字节 */

/**
 * @brief  CONTROL 载荷，按声明顺序发送三个有符号通道
 * @note   每个通道占 1 字节，有效范围 -127～127；0x80 保留。
 */
#pragma pack(push, 1)  // 1字节对齐
typedef struct {
    /* 摇杆数据  */
    int8_t rocker2_y;  // 转向
    int8_t rocker2_x;  // 行驶
    int8_t rocker1_x;  // 升降
} UartProtocolPayload;  // 总计3字节
#pragma pack(pop)


/**
 * @brief 串口协议完整帧结构
 * @note  用于封装完整的协议数据帧
 */
#pragma pack(push, 1)
typedef struct {
    uint8_t frame_header;               /**< 帧头：0xA5 */
    uint8_t vrc;                        /**< 0x40 普通控制，0x42 请求回复 */
    uint8_t packet_seq;                 /**< 包序号：0~255循环递增 */
    uint8_t data_length;                /**< 数据段长度：载荷数据长度 */
    UartProtocolPayload payload;        /**< 载荷数据：3字节 */
    uint8_t crc8;  /**< 从 vrc 到 rocker1_x 共 6 字节的 CRC-8/SMBUS */
} UartProtocolFrame;// 总计8字节
#pragma pack(pop)



/* ==================== 函数接口声明 ==================== */

/**
 * @brief  计算 CRC-8/SMBUS 校验值
 * @param  data 参与校验的连续字节；为 NULL 时返回 0
 * @param  length 字节数
 * @return 8 位 CRC，多项式 0x07，初值与输出异或值均为 0，无反射。
 */
uint8_t Uart_Protocol_Calculate_CRC8(const uint8_t *data, uint16_t length);

/**
 * @brief  将摇杆采样值量化为 V1 有符号通道值
 * @param  internal_value 内部值，限幅到 -10000～10000
 * @return -127～127，中位为 0，整数除法向零取整。
 */
int8_t Uart_Protocol_Convert_Internal_To_Protocol(int16_t internal_value);

/**
 * @brief  从当前摇杆采样构建 8 字节 CONTROL 帧
 * @param  frame 输出帧
 * @param  packet_seq 手柄分配的序号
 * @param  reply 0 选用 VRC 0x40，非零选用 0x42 请求回复
 * @return 0 成功，-1 表示输出指针为空。
 */
int Uart_Protocol_Build_Frame(UartProtocolFrame *frame, uint8_t packet_seq, uint8_t reply);

/**
 * @brief  校验串口协议数据帧
 * @param  frame 协议帧指针
 * @return 0:校验通过 -1:空指针或帧头错误 -2:数据长度错误 -3:CRC校验失败 -4:VRC错误 -5:通道值非法(-128)
 * @note   用于接收数据时的完整性校验
 */
int Uart_Protocol_Validate_Frame(const UartProtocolFrame *frame);

/**
 * @brief  保留的控制帧解析接口
 * @param  frame 控制帧指针，当前实现未读取
 * @return 当前实现直接返回 0。BOX 回复由心跳接收任务解析。
 */
int Uart_Protocol_Parse_Frame(const UartProtocolFrame *frame);

#ifdef __cplusplus
}
#endif

#endif
