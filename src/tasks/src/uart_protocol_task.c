#include "../inc/uart_protocol_task.h"
#include "../inc/heartbeat_monitor_task.h"
#include "../../hardware/inc/lora_uart.h"
#include "../../userlib/inc/controller_comm.h"
#include "../../userlib/inc/lora_link_common.h"
#include "../../userlib/inc/uart_protocol.h"
#include <esp_log.h>

static portMUX_TYPE stats_lock = portMUX_INITIALIZER_UNLOCKED;
static UartProtocolTaskStats stats;

void Uart_Protocol_Get_Stats(UartProtocolTaskStats *out)
{
    if (!out) return;
    taskENTER_CRITICAL(&stats_lock);
    *out = stats;
    taskEXIT_CRITICAL(&stats_lock);
}

static void count(uint32_t *counter)
{
    taskENTER_CRITICAL(&stats_lock);
    ++*counter;
    taskEXIT_CRITICAL(&stats_lock);
}

void Uart_Protocol_Thread_Entry(void *param)
{
    (void)param;
    uint8_t seq = 0, ordinary = 0;
    int last_enabled = -1;
    for (;;)
    {
        // The same mutex covers rc updates, frame construction and half-duplex I/O.
        if (Lora_Link_Lock(5) == LORA_LINK_OK)
        {
            int enabled = get_controller_data()->on_off[4] == 10000.0f;
            if (enabled != last_enabled) {
                ESP_LOGI("uart_tx", "LED_TX -> %s", enabled ? "GREEN" : "RED");
                last_enabled = enabled;
            }
            if (enabled && !Lora_Link_HasPendingSeq()) {
                UartProtocolFrame frame;
                const bool reply = ordinary == 9U;
                if (Uart_Protocol_Build_Frame(&frame, seq, reply) != 0) {
                    count(&stats.build_fail_count);
                } else if ((!reply || Lora_Uart1_FlushRx() == UART_OK) &&
                           Lora_Uart1_Send((const uint8_t *)&frame, sizeof(frame), 40U) == UART_OK) {
                    ++seq;
                    count(&stats.send_count);
                    if (reply) {
                        ordinary = 0;
                        Lora_Link_RecordTxFrame(frame.packet_seq);
                        Heartbeat_Monitor_OpenWindow();
                    } else {
                        ++ordinary;
                    }
                } else {
                    count(&stats.send_fail_count);
                }
            }
            Lora_Link_Unlock();
        } else {
            count(&stats.mutex_fail_count);
        }
        vTaskDelay(pdMS_TO_TICKS(1000U / 15U));
    }
}
