/**
 * @file    uart_protocol.c
 * @brief   手柄端 LoRa V1 控制帧组帧与校验
 * @author  控制盒项目组
 * @version 1.0
 * @date    2025-10-10
 *
 * @details LoRa 串口发送 HEAD | VRC | SEQ | DataNum | DATA[3] | CRC8。
 *          三个通道依次为转向、行驶和升降。
 */

#include "../inc/uart_protocol.h"
#include "../inc/controller_comm.h"

#include <esp_log.h>
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(UartProtocolPayload) == UART_PROTO_PAYLOAD_SIZE_CONTROLLER, "UartProtocolPayload must be 3 bytes");
_Static_assert(sizeof(UartProtocolFrame) == UART_PROTO_FRAME_SIZE_CONTROLLER, "UartProtocolFrame must be 8 bytes");

static const char *TAG = "uart_proto";

/* ==================== 私有函数声明 ==================== */

/**
 * @brief  填充协议载荷数据
 * @param  payload 载荷数据结构指针
 * @note   从控制器数据结构读取数据并转换填充到载荷结构
 */
static void fill_payload_from_controller_data(UartProtocolPayload *payload);

/* ==================== 公共函数实现 ==================== */

/**
 * @brief  计算 CRC-8/SMBUS 校验值
 * @param  data 参与校验的连续字节
 * @param  length 字节数
 * @return 8 位 CRC，多项式 0x07，初值与输出异或值均为 0，无反射。
 */
uint8_t Uart_Protocol_Calculate_CRC8(const uint8_t *data, uint16_t length)
{
    if (data == NULL)
    {
        return 0U;
    }
    uint8_t crc = 0U; // CRC-8/SMBUS 初始值
    uint16_t i, j;

    for (i = 0; i < length; i++)
    {
        crc ^= data[i]; // 将数据字节与CRC异或

        for (j = 0; j < 8; j++)
        {
            if (crc & 0x80U)
            {
                crc = (uint8_t)((crc << 1) ^ 0x07U);
            }
            else
            {
                crc = (uint8_t)(crc << 1);
            }
        }
    }

    return crc;
}

/**
 * @brief  将摇杆采样值量化为 V1 有符号通道值
 * @param  internal_value 内部值，限幅到 -10000～10000
 * @return -127～127，中位为 0，整数除法向零取整。
 */
int8_t Uart_Protocol_Convert_Internal_To_Protocol(int16_t internal_value)
{
    // 限制输入范围
    if (internal_value < -10000)
        internal_value = -10000;
    if (internal_value > 10000)
        internal_value = 10000;

    // 限幅后按 internal_value * 127 / 10000 换算。
    return (int8_t)(((int32_t)internal_value * 127) / 10000);
}

/**
 * @brief  从当前摇杆采样构建 8 字节 CONTROL 帧
 * @param  frame 输出帧
 * @param  packet_seq 手柄分配的序号
 * @param  reply 0 选用 VRC 0x40，非零选用 0x42 请求回复
 * @return 0 成功，-1 表示输出指针为空。
 */
int Uart_Protocol_Build_Frame(UartProtocolFrame *frame, uint8_t packet_seq, uint8_t reply)
{
    if (frame == NULL)
    {
        ESP_LOGE(TAG, "Build frame failed: frame is NULL");
        return -1;
    }

    // 填充协议头
    frame->frame_header = UART_PROTO_FRAME_HEADER;
    frame->vrc = reply ? UART_PROTO_VRC_CONTROL_REPLY : UART_PROTO_VRC_CONTROL;
    frame->packet_seq = packet_seq;
    frame->data_length = UART_PROTO_PAYLOAD_SIZE_CONTROLLER;

    // 填充载荷数据
    fill_payload_from_controller_data(&frame->payload);

    // 跳过 HEAD，对 VRC 至最后一个通道值计算 CRC8。
    uint8_t crc = Uart_Protocol_Calculate_CRC8(
        (uint8_t *)frame + 1,6U);
    frame->crc8 = crc;

    return 0;
}

/**
 * @brief  校验串口协议数据帧
 * @param  frame 协议帧指针
 * @return 0:校验通过 -1:空指针或帧头错误 -2:数据长度错误 -3:CRC校验失败 -4:VRC错误 -5:通道值非法(-128)
 */
int Uart_Protocol_Validate_Frame(const UartProtocolFrame *frame)
{
    if (frame == NULL)
    {
        return -1;
    }

    // 校验帧头
    if (frame->frame_header != UART_PROTO_FRAME_HEADER)
    {
        ESP_LOGW(TAG, "Frame header error: 0x%02X", (unsigned)frame->frame_header);
        return -1;
    }

    if (frame->vrc != UART_PROTO_VRC_CONTROL && frame->vrc != UART_PROTO_VRC_CONTROL_REPLY)
    {
        ESP_LOGW(TAG, "VRC error: 0x%02X", (unsigned)frame->vrc);
        return -4;
    }

    // 校验数据长度
    if (frame->data_length != UART_PROTO_PAYLOAD_SIZE_CONTROLLER)
    {
        ESP_LOGW(TAG, "Data length error: %d", frame->data_length);
        return -2;
    }

    if (frame->payload.rocker2_y == INT8_MIN || frame->payload.rocker2_x == INT8_MIN ||
        frame->payload.rocker1_x == INT8_MIN)
    {
        ESP_LOGW(TAG, "Reserved CONTROL channel value (-128)");
        return -5;
    }

    // 按组帧时相同的 6 字节范围复算 CRC8。
    uint8_t crc_calc = Uart_Protocol_Calculate_CRC8(
        (const uint8_t *)frame + 1,6U);

    // 比较CRC值
    if (crc_calc != frame->crc8)
    {
        ESP_LOGW(TAG, "CRC check failed: calc=0x%02X, recv=0x%02X", (unsigned)crc_calc, (unsigned)frame->crc8);
        return -3;
    }

    return 0;
}

/**
 * @brief  保留的控制帧解析接口
 * @param  frame 控制帧指针，当前实现未读取
 * @return 当前实现直接返回 0。BOX 回复由心跳接收任务解析。
 */
int Uart_Protocol_Parse_Frame(const UartProtocolFrame *frame)
{
    // 此接口保留给旧调用方。
    (void)frame;
    return 0;
}

/* ==================== 私有函数实现 ==================== */

/**
 * @brief  填充协议载荷数据
 * @param  payload 载荷数据结构指针
 */
static void fill_payload_from_controller_data(UartProtocolPayload *payload)
{
    if (payload == NULL)
    {
        return;
    }

    // 清空载荷数据
    memset(payload, 0, sizeof(UartProtocolPayload));

    // 获取控制器数据
    const ControllerData *ctrl_data = get_controller_data();
    if (ctrl_data == NULL)
    {
        ESP_LOGE(TAG, "Fill payload failed: controller data is NULL");
        return;
    }

    // 按各轴的采样值独立换算；线上顺序由 UartProtocolPayload 的字段声明决定。
    payload->rocker1_x = Uart_Protocol_Convert_Internal_To_Protocol((int16_t)ctrl_data->rocker[0].x_axis);

    payload->rocker2_x = Uart_Protocol_Convert_Internal_To_Protocol((int16_t)ctrl_data->rocker[1].x_axis);
    payload->rocker2_y = Uart_Protocol_Convert_Internal_To_Protocol((int16_t)ctrl_data->rocker[1].y_axis);

    ESP_LOGD(TAG, "Payload: steer=%d drive=%d lift=%d", payload->rocker2_y, payload->rocker2_x,
    payload->rocker1_x);
}
