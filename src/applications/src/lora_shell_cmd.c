#include "../inc/app_main.h"
#include "../../shell/shell.h"
#include "../../tasks/inc/heartbeat_monitor_task.h"
#include "../../userlib/inc/controller_comm.h"
#include "../../userlib/inc/lora_link_common.h"
#include "../../userlib/inc/uart_protocol.h"
#include "../../hardware/inc/lora_uart.h"
#include "../../tasks/inc/uart_protocol_task.h"
#include "../../userlib/inc/lora_at.h"
#include "../../tasks/inc/adc_task.h"
#include <stdlib.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static bool command_ready(void)
{
    if (App_Is_Startup_Finished()) return true;
    puts("LoRa startup in progress");
    return false;
}

static int cmd_lora(int argc, char **argv)
{
    bool boot = argc == 2 && strcmp(argv[1], "boot") == 0;
    if (argc != 1 && !boot) { puts("Usage: lora [boot]"); return 1; }
    if (!command_ready() || Lora_Link_Lock(500) != LORA_LINK_OK) return 1;
    // AT mode interrupts transparent transmission. Never switch modes while driving.
    if (Uart_Protocol_Is_TxEnabled() || Lora_Link_HasPendingSeq()) {
        Lora_Link_Unlock();
        puts("Run 'rc off' and wait for the ACK window to close first");
        return 1;
    }
    Lora_config cfg;
    int err;
    if (boot) {
        err = App_Retry_Lora_Boot();
    } else {
        err = Uart1_GetBaudRate() ? Lora_At_Query(&cfg) : UART_ERROR;
    }
    Lora_Link_Unlock();
    if (err != UART_OK) { printf("lora: error %d\n", err); return 1; }
    if (!boot) {
        printf("RFCH=%u PWR=%u RFBR=%s PID=%u UART=%" PRIu32 ",%u,%u LPWR=%u match=%s\n",
               cfg.rfch, cfg.pwr, cfg.rfbr, cfg.pid, cfg.baud, cfg.stop, cfg.check, cfg.lpwr,
               Lora_At_Match(&cfg) == 1 ? "YES" : "NO");
    }
    bool tx_started, hb_started;
    App_Get_Task_State(&tx_started, &hb_started);
    printf("lora: OK baud=%" PRIu32 " tx_task=%d hb_task=%d\n", Uart1_GetBaudRate(), tx_started, hb_started);
    return 0;
}
IND_SHELL_CMD_EXPORT_ALIAS(cmd_lora, lora, "Query LoRa configuration or retry startup", "[boot]");

static bool parse_axis(const char *text, int16_t *out)
{
    const char *digit = text + (*text == '+' || *text == '-');
    if (*digit < '0' || *digit > '9') return false;
    char *end;
    long value = strtol(text, &end, 10);
    if (*end || value < -10000 || value > 10000) return false;
    *out = (int16_t)value;
    return true;
}

static void print_axes(const int16_t axes[3])
{
    printf("steer/drive/lift: raw=%d,%d,%d V1=%d,%d,%d\n", axes[0], axes[1], axes[2],
           Uart_Protocol_Convert_Internal_To_Protocol(axes[0]),
           Uart_Protocol_Convert_Internal_To_Protocol(axes[1]),
           Uart_Protocol_Convert_Internal_To_Protocol(axes[2]));
}

static void print_rc_status(void)
{
    bool tx_started, hb_started;
    App_Get_Task_State(&tx_started, &hb_started);
    UartProtocolTaskStats tx;
    HeartbeatMonitorStats hb;
    uint8_t seq;
    int last_seq = Lora_Link_GetLastHeartbeatSeq(&seq) == 0 ? (int)seq : -1;
    Uart_Protocol_Get_Stats(&tx);
    Heartbeat_Monitor_Get_Stats(&hb);
    printf("baud=%" PRIu32 " tx_task=%d hb_task=%d TX ok=%" PRIu32 " fail=%" PRIu32
           " build_fail=%" PRIu32 " busy=%" PRIu32 "\n", Uart1_GetBaudRate(), tx_started,
           hb_started, tx.send_count, tx.send_fail_count, tx.build_fail_count, tx.mutex_fail_count);
    printf("ACK ok=%" PRIu32 " timeout=%" PRIu32 " invalid=%" PRIu32 " bytes=%" PRIu32
           " last_seq=%d age_ms=%" PRIu32, hb.receive_count, hb.timeout_count, hb.frame_error_count,
           hb.raw_rx_count, last_seq, Heartbeat_Monitor_Get_Timeout());
    if (hb.last_status_valid) printf(" status=%d", hb.last_status);
    printf("\nlink total=%" PRIu32 " err=%" PRIu32 " rate=%" PRIu32 "%% fault=%u\n",
           Lora_Link_GetWindowTotal(), Lora_Link_GetWindowError(), Lora_Link_GetWindowErrorRate(), Lora_Link_IsLinkFault());
}

static int cmd_rc(int argc, char **argv)
{
    bool on = argc == 2 && !strcmp(argv[1], "on");
    bool off = argc == 2 && !strcmp(argv[1], "off");
    bool status = argc == 2 && !strcmp(argv[1], "status");
    bool set = argc == 5 && !strcmp(argv[1], "set");
    int16_t axes[3];
    if ((!on && !off && !status && !set) || (set && (!parse_axis(argv[2], &axes[0]) ||
            !parse_axis(argv[3], &axes[1]) || !parse_axis(argv[4], &axes[2])))) {
        puts("Usage: rc on|off|status|set <steer> <drive> <lift> (-10000..10000)");
        return 1;
    }
    if (!command_ready() || Lora_Link_Lock(500) != LORA_LINK_OK) return 1;
    bool tx_started, hb_started;
    App_Get_Task_State(&tx_started, &hb_started);
    if (on && (!App_Is_Radio_Ready() || !tx_started || !hb_started)) {
        Lora_Link_Unlock();
        puts("TX disabled: run 'lora boot' first");
        return 1;
    }
    volatile ControllerData *ctrl = set_controller_data();
    if (on || off) Uart_Protocol_Set_TxEnabled(on);
    if (set) {
        Adc_Task_Set_Override(true);
        ctrl->rocker[1].y_axis = axes[0];
        ctrl->rocker[1].x_axis = axes[1];
        ctrl->rocker[0].x_axis = axes[2];
    } else if (status) {
        axes[0] = (int16_t)ctrl->rocker[1].y_axis;
        axes[1] = (int16_t)ctrl->rocker[1].x_axis;
        axes[2] = (int16_t)ctrl->rocker[0].x_axis;
    }
    bool enabled = Uart_Protocol_Is_TxEnabled();
    Lora_Link_Unlock();
    printf("TX %s\n", enabled ? "on" : "off");
    if (set || status) print_axes(axes);
    if (status) print_rc_status();
    return 0;
}
IND_SHELL_CMD_EXPORT_ALIAS(cmd_rc, rc, "Simulate RC inputs and show link statistics", "on|off|set <steer> <drive> <lift>|status");
