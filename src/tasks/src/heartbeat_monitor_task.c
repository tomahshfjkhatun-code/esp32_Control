#include "../inc/heartbeat_monitor_task.h"
#include "../../hardware/inc/lora_uart.h"
#include "../../userlib/inc/lora_link_common.h"
#include "../../userlib/inc/uart_link_protocol.h"
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <string.h>

#define ACK_WAIT_MS 80U
#define HEARTBEAT_TIMEOUT_MS 1000U
static int64_t deadline_us; // published/consumed under the link mutex
static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static HeartbeatMonitorStats stats;
static int64_t last_ack_us;
static bool pause_requested, pause_ack;

void Heartbeat_Monitor_OpenWindow(void)
{
    deadline_us = esp_timer_get_time() + ACK_WAIT_MS * 1000LL;
    Lora_Link_OpenHeartbeatRxWindow();
}

uint32_t Heartbeat_Monitor_Get_Timeout(void)
{
    taskENTER_CRITICAL(&state_lock);
    int64_t last = last_ack_us;
    taskEXIT_CRITICAL(&state_lock);
    if (!last) return HEARTBEAT_TIMEOUT_MS;
    int64_t age = (esp_timer_get_time() - last) / 1000;
    return age > UINT32_MAX ? UINT32_MAX : (uint32_t)age;
}

void Heartbeat_Monitor_Get_Stats(HeartbeatMonitorStats *out)
{
    if (!out) return;
    taskENTER_CRITICAL(&state_lock);
    *out = stats;
    taskEXIT_CRITICAL(&state_lock);
}

bool Heartbeat_Monitor_Set_Paused(bool paused)
{
    taskENTER_CRITICAL(&state_lock);
    pause_requested = paused;
    taskEXIT_CRITICAL(&state_lock);
    if (!paused) return true;
    int64_t until = esp_timer_get_time() + 300000;
    do {
        taskENTER_CRITICAL(&state_lock);
        bool ready = pause_ack;
        taskEXIT_CRITICAL(&state_lock);
        if (ready) return true;
        vTaskDelay(1);
    } while (esp_timer_get_time() < until);
    Heartbeat_Monitor_Set_Paused(false);
    return false;
}

// A rejected six-byte window advances by just one byte. This preserves all
// overlapping headers, even if its final byte is the next frame's lone A5.
static void receive_ack(uint8_t expected)
{
    uint8_t window[UART_LINK_FRAME_LEN];
    size_t used = 0;
    uint32_t bytes = 0;
    const char *error = "ack timeout";
    UartLinkFrame ack;
    for (;;) {
        int64_t left = deadline_us - esp_timer_get_time();
        if (left <= 0) break;
        uint8_t byte;
        int n = Lora_Uart1_Read(&byte, 1U, (uint32_t)((left + 999) / 1000));
        if (n < 0) { error = "UART read failed"; break; }
        if (esp_timer_get_time() >= deadline_us) break;
        if (!n) continue;
        ++bytes;
        window[used++] = byte;
        if (used != sizeof(window)) continue;
        memcpy(&ack, window, sizeof(ack));
        if (ack.frame_header == UART_LINK_FRAME_HEADER0) {
            if (Uart_Link_Validate_Frame(&ack) && ack.sequence == expected) {
                error = NULL;
                break;
            }
            error = "invalid or stale ACK";
        }
        memmove(window, window + 1, --used);
    }
    taskENTER_CRITICAL(&state_lock);
    stats.raw_rx_count += bytes;
    if (!error) {
        last_ack_us = esp_timer_get_time();
        ++stats.receive_count;
        stats.last_status = ack.status;
        stats.last_status_valid = true;
    } else if (bytes < sizeof(window) && esp_timer_get_time() >= deadline_us) {
        ++stats.timeout_count;
    } else {
        ++stats.frame_error_count;
    }
    taskEXIT_CRITICAL(&state_lock);
    if (!error) Lora_Link_RecordAckOk(expected);
    else Lora_Link_RecordAckError(error);
}

void Heartbeat_Monitor_Thread_Entry(void *param)
{
    (void)param;
    int last_led = -1;
    for (;;) {
        taskENTER_CRITICAL(&state_lock);
        bool paused = pause_ack = pause_requested;
        taskEXIT_CRITICAL(&state_lock);
        if (paused) { vTaskDelay(1); continue; }
        if (Lora_Link_TakeHeartbeatRxWindow(5) == LORA_LINK_OK) {
            // TX and maintenance commands release this mutex before waiting
            // for the monitor; lock latency is part of the same 80 ms budget.
            if (Lora_Link_Lock(-1) == LORA_LINK_OK) {
                if (Lora_Link_HasPendingSeq()) receive_ack(Lora_Link_GetPendingSeq());
                Lora_Link_CloseHeartbeatRxWindow();
                Lora_Link_Unlock();
            }
        }
        int healthy = !Lora_Link_IsLinkFault() && Heartbeat_Monitor_Get_Timeout() < HEARTBEAT_TIMEOUT_MS;
        if (healthy != last_led) {
            ESP_LOGI("heartbeat", "LED_HB -> %s", healthy ? "GREEN" : "RED");
            last_led = healthy;
        }
    }
}
