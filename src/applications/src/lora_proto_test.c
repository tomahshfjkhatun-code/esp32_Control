#include "../inc/app_main.h"
#include "../../shell/shell.h"
#include "../../tasks/inc/heartbeat_monitor_task.h"
#include "../../userlib/inc/controller_comm.h"
#include "../../userlib/inc/lora_link_common.h"
#include "../../userlib/inc/uart_protocol.h"
#include "../../userlib/inc/uart_link_protocol.h"
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct
{
    unsigned passed;
    unsigned total;
} LoraProtoChecks;

static bool CheckCase(LoraProtoChecks *checks, const char *name, bool ok)
{
    checks->total++;
    if (ok)
    {
        checks->passed++;
    }
    else
    {
        printf("lora_proto: FAIL: %s\n", name);
    }
    return ok;
}

static void CheckValue(LoraProtoChecks *checks, const char *name, int32_t actual, int32_t expected)
{
    if (!CheckCase(checks, name, actual == expected))
    {
        printf("  expected=%" PRId32 ", actual=%" PRId32 "\n", expected, actual);
    }
}

static void TestCrcAndScaling(LoraProtoChecks *checks)
{
    CheckValue(checks, "CRC null input", Uart_Protocol_Calculate_CRC8(NULL, 6U), 0);
    static const uint8_t crc_input[] = "123456789";
    CheckValue(checks, "CRC-8/SMBUS check vector",
               Uart_Protocol_Calculate_CRC8(crc_input, sizeof(crc_input) - 1U), 0xF4);

    static const struct
    {
        int16_t input;
        int8_t expected;
    } samples[] = {
        {0, 0}, {10000, 127}, {15000, 127}, {-10000, -127}, {-15000, -127},
    };
    for (size_t i = 0; i < sizeof(samples) / sizeof(samples[0]); ++i)
    {
        const int actual = Uart_Protocol_Convert_Internal_To_Protocol(samples[i].input);
        if (!CheckCase(checks, "CONTROL scale and clamp", actual == samples[i].expected))
        {
            printf("  input=%d, expected=%d, actual=%d\n", samples[i].input, samples[i].expected, actual);
        }
    }
}

static void CheckInvalidControl(LoraProtoChecks *checks, const char *name, UartProtocolFrame frame, int expected)
{
    frame.crc8 = Uart_Protocol_Calculate_CRC8((const uint8_t *)&frame + 1, sizeof(frame) - 2U);
    CheckValue(checks, name, Uart_Protocol_Validate_Frame(&frame), expected);
}

static void TestControlFrames(LoraProtoChecks *checks)
{
    // LoRa V1 报文示例：转向 +10、行驶 -20、升降 +127。
    static const uint8_t requesting_bytes[] = {0xA5, 0x42, 0x2A, 0x03, 0x0A, 0xEC, 0x7F, 0xE5};
    static const uint8_t ordinary_bytes[] = {0xA5, 0x40, 0x2A, 0x03, 0x0A, 0xEC, 0x7F, 0xB7};
    UartProtocolFrame requesting = {0};
    UartProtocolFrame ordinary = {0};

    const ControllerData saved = *get_controller_data();
    volatile ControllerData *controller = set_controller_data();
    controller->rocker[1].y_axis = 800.0f;
    controller->rocker[1].x_axis = -1600.0f;
    controller->rocker[0].x_axis = 10000.0f;
    const int requesting_result = Uart_Protocol_Build_Frame(&requesting, 0x2A, 1U);
    const int ordinary_result = Uart_Protocol_Build_Frame(&ordinary, 0x2A, 0U);
    *controller = saved;

    CheckValue(checks, "build CONTROL requesting reply", requesting_result, 0);
    CheckCase(checks, "CONTROL request matches V1 wire bytes",
              memcmp(&requesting, requesting_bytes, sizeof(requesting_bytes)) == 0);
    CheckValue(checks, "validate CONTROL requesting reply", Uart_Protocol_Validate_Frame(&requesting), 0);
    CheckValue(checks, "build ordinary CONTROL", ordinary_result, 0);
    CheckCase(checks, "ordinary CONTROL matches V1 wire bytes",
              memcmp(&ordinary, ordinary_bytes, sizeof(ordinary_bytes)) == 0);
    CheckValue(checks, "validate ordinary CONTROL", Uart_Protocol_Validate_Frame(&ordinary), 0);

    CheckValue(checks, "reject null CONTROL", Uart_Protocol_Validate_Frame(NULL), -1);
    UartProtocolFrame invalid = ordinary;
    const uint8_t bad_vrc[] = {0x41, 0x43, 0x00};
    for (size_t i = 0; i < sizeof(bad_vrc); ++i) {
        invalid.vrc = bad_vrc[i];
        CheckInvalidControl(checks, "reject CONTROL VRC", invalid, -4);
    }
    invalid = ordinary;
    invalid.payload.rocker2_y = INT8_MIN;
    CheckInvalidControl(checks, "reject steer -128", invalid, -5);
    invalid = ordinary;
    invalid.payload.rocker2_x = INT8_MIN;
    CheckInvalidControl(checks, "reject drive -128", invalid, -5);
    invalid = ordinary;
    invalid.payload.rocker1_x = INT8_MIN;
    CheckInvalidControl(checks, "reject lift -128", invalid, -5);
    invalid = ordinary;
    invalid.frame_header ^= 1U;
    CheckValue(checks, "reject CONTROL with bad header", Uart_Protocol_Validate_Frame(&invalid), -1);
    invalid = ordinary;
    invalid.data_length = 2U;
    CheckValue(checks, "reject CONTROL with bad length", Uart_Protocol_Validate_Frame(&invalid), -2);
    invalid = ordinary;
    invalid.crc8 ^= 1U;
    CheckValue(checks, "reject CONTROL with bad CRC", Uart_Protocol_Validate_Frame(&invalid), -3);
}

static void CheckInvalidAck(LoraProtoChecks *checks, const char *name, UartLinkFrame invalid)
{
    // 让 CRC 正确，确保失败原因是被篡改的字段而非 CRC。
    invalid.crc8 = Uart_Protocol_Calculate_CRC8((const uint8_t *)&invalid + 1, 4U);
    CheckCase(checks, name, !Uart_Link_Validate_Frame(&invalid));
}

static void TestReplyFrames(LoraProtoChecks *checks)
{
    static const uint8_t ack_bytes[UART_LINK_FRAME_LEN] = {0xA5, 0x41, 0x2A, 0x01, 0x01, 0x5B};
    UartLinkFrame ack;
    memcpy(&ack, ack_bytes, sizeof(ack));
    CheckCase(checks, "validate V1 reply vector", Uart_Link_Validate_Frame(&ack));
    CheckValue(checks, "reply sequence", Uart_Link_Get_Frame_Sequence(&ack), 0x2A);
    CheckCase(checks, "reject null reply", !Uart_Link_Validate_Frame(NULL));

    UartLinkFrame invalid = ack;
    invalid.frame_header ^= 1U;
    CheckInvalidAck(checks, "reject reply with bad header", invalid);
    invalid = ack;
    invalid.vrc = 0x42U;
    CheckInvalidAck(checks, "reject reply with bad VRC", invalid);
    invalid = ack;
    invalid.data_length = 2U;
    CheckInvalidAck(checks, "reject reply with bad length", invalid);
    invalid = ack;
    invalid.status = INT8_MIN;
    CheckInvalidAck(checks, "reject reply with reserved status -128", invalid);
    invalid = ack;
    invalid.crc8 ^= 1U;
    CheckCase(checks, "reject reply with bad CRC", !Uart_Link_Validate_Frame(&invalid));
}

static void TestLinkRuntime(LoraProtoChecks *checks)
{
    Lora_Link_Runtime_Init();
    Lora_Link_ResetStats();

    const int lock_result = Lora_Link_Lock(10);
    CheckValue(checks, "take link mutex", lock_result, LORA_LINK_OK);
    if (lock_result == LORA_LINK_OK)
    {
        Lora_Link_Unlock();
    }

    CheckValue(checks, "closed RX window has no signal", Lora_Link_TakeHeartbeatRxWindow(0), LORA_LINK_TIMEOUT);
    Lora_Link_OpenHeartbeatRxWindow();
    CheckValue(checks, "open RX window signals once", Lora_Link_TakeHeartbeatRxWindow(10), LORA_LINK_OK);
    Lora_Link_OpenHeartbeatRxWindow();
    CheckValue(checks, "active RX window does not signal again", Lora_Link_TakeHeartbeatRxWindow(0), LORA_LINK_TIMEOUT);
    Lora_Link_CloseHeartbeatRxWindow();
    Lora_Link_OpenHeartbeatRxWindow();
    CheckValue(checks, "reopened RX window signals", Lora_Link_TakeHeartbeatRxWindow(10), LORA_LINK_OK);
    Lora_Link_CloseHeartbeatRxWindow();

    Lora_Link_RecordTxFrame(0x2A);
    CheckCase(checks, "request records pending seq 0x2A and one TX",
              Lora_Link_HasPendingSeq() == 1 && Lora_Link_GetPendingSeq() == 0x2A && Lora_Link_GetWindowTotal() == 1U);
    Lora_Link_RecordAckOk(0x2A);
    uint8_t last_seq = 0U;
    CheckCase(checks, "matching ACK clears pending and records seq 0x2A without error",
              Lora_Link_HasPendingSeq() == 0 && Lora_Link_GetLastHeartbeatSeq(&last_seq) == 0 &&
              last_seq == 0x2A && Lora_Link_GetWindowError() == 0U);

    Lora_Link_RecordTxFrame(0x00);
    Lora_Link_RecordAckOk(0xFF);
    CheckCase(checks, "late ACK across wraparound leaves current request pending without error",
              Lora_Link_HasPendingSeq() == 1 && Lora_Link_GetWindowError() == 0U);
    Lora_Link_RecordAckOk(0x00);
    CheckCase(checks, "matching ACK after wraparound clears pending without error",
              Lora_Link_HasPendingSeq() == 0 && Lora_Link_GetWindowError() == 0U);

    Lora_Link_RecordTxFrame(0x10);
    Lora_Link_RecordAckOk(0x05);
    CheckCase(checks, "wrong ACK clears pending and counts one error",
              Lora_Link_HasPendingSeq() == 0 && Lora_Link_GetWindowError() == 1U);
    Lora_Link_RecordTxFrame(0x11);
    Lora_Link_RecordAckError("timeout");
    CheckCase(checks, "ACK timeout clears pending and adds one error",
              Lora_Link_HasPendingSeq() == 0 && Lora_Link_GetWindowError() == 2U);
    Lora_Link_RecordAckError("no pending");
    CheckValue(checks, "ACK error without pending does not count twice", (int32_t)Lora_Link_GetWindowError(), 2);
    Lora_Link_ResetStats();
}

static int cmd_lora_proto(int argc, char **argv)
{
    (void)argv;
    if (!App_Is_Startup_Finished()) { puts("LoRa startup in progress"); return 1; }
    if (argc != 1 || Lora_Link_Lock(500) != LORA_LINK_OK) return 1;
    bool active = get_controller_data()->on_off[4] != 0;
    Lora_Link_Unlock();
    if (active) { puts("Run 'rc off' before lora_proto"); return 1; }
    bool hb_started;
    App_Get_Task_State(NULL, &hb_started);
    if (hb_started && !Heartbeat_Monitor_Set_Paused(true)) { puts("Monitor busy"); return 1; }
    (void)Lora_Link_TakeHeartbeatRxWindow(0);
    Lora_Link_CloseHeartbeatRxWindow();

    // 离线自测：只操作内存和 FreeRTOS 同步对象，不启动 UART 或射频收发。
    LoraProtoChecks checks = {0};
    TestCrcAndScaling(&checks);
    if (Lora_Link_Lock(500) != LORA_LINK_OK) {
        Heartbeat_Monitor_Set_Paused(false);
        return 1;
    }
    TestControlFrames(&checks);
    Lora_Link_Unlock();
    TestReplyFrames(&checks);
    TestLinkRuntime(&checks);
    Heartbeat_Monitor_Set_Paused(false);

    const bool ok = checks.passed == checks.total;
    printf("lora_proto: %s (%u/%u)\n", ok ? "PASS" : "FAIL", checks.passed, checks.total);
    return ok ? 0 : 1;
}

IND_SHELL_CMD_EXPORT_ALIAS(cmd_lora_proto, lora_proto,
                           "Run LoRa V1 protocol and link self-test", NULL);
