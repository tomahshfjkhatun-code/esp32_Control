#include "../inc/led_task.h"
#include "../inc/heartbeat_monitor_task.h"
#include "../../applications/inc/app_main.h"
#include "../../hardware/inc/led.h"
#include "../../userlib/inc/controller_comm.h"
#include "../../userlib/inc/lora_link_common.h"

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdbool.h>

#define LED_TASK_PERIOD_MS       50U
#define HB_HEALTHY_TIMEOUT_MS    1000U

#define BAT_LOW_THRESHOLD        20U   // <20%: 慢闪 (半周期 500ms, 1Hz)
#define BAT_CRITICAL_THRESHOLD   10U   // <=10%: 中闪 (半周期 250ms, 2Hz)
#define BAT_EXTREME_THRESHOLD    5U    // <=5%: 快闪 (半周期 125ms, 4Hz)

void Led_Task_Thread_Entry(void *param)
{
    (void)param;
    TickType_t last_wake = xTaskGetTickCount();

    int64_t bat_toggle_ms = 0;
    bool bat_blink_red = false;

    for (;;) {
        const int64_t now_ms = esp_timer_get_time() / 1000LL;
        const bool radio_ready = App_Is_Radio_Ready();

        // 1. LoRa 配置状态灯 (GPIO7)：配置完成 -> 绿，未完成 -> 红
        Led_LoraCfg_Set(radio_ready ? LED_COLOR_GREEN : LED_COLOR_RED);

        // 2. 通信状态灯 (GPIO8)：LoRa 就绪、无误码故障且 1s 内有 ACK -> 绿，否则红
        const bool hb_ok = radio_ready && !Lora_Link_IsLinkFault() &&
                           (Heartbeat_Monitor_Get_Timeout() < HB_HEALTHY_TIMEOUT_MS);
        Led_Hb_Set(hb_ok ? LED_COLOR_GREEN : LED_COLOR_RED);

        // 3. 电量状态灯 (GPIO9)：>=20% 绿常亮，低电按三档红绿交替闪烁
        uint8_t bat_soc = 100U;
        if (Lora_Link_Lock(5) == LORA_LINK_OK) {
            bat_soc = get_controller_data()->battery.battery_soc;
            Lora_Link_Unlock();
        }

        uint32_t bat_half_ms = 0U;
        if (bat_soc <= BAT_EXTREME_THRESHOLD) {
            bat_half_ms = 125U;
        } else if (bat_soc <= BAT_CRITICAL_THRESHOLD) {
            bat_half_ms = 250U;
        } else if (bat_soc < BAT_LOW_THRESHOLD) {
            bat_half_ms = 500U;
        }

        if (bat_half_ms == 0U) {
            bat_blink_red = false;
            Led_Bat_Set(LED_COLOR_GREEN);
        } else {
            if ((now_ms - bat_toggle_ms) >= (int64_t)bat_half_ms) {
                bat_toggle_ms = now_ms;
                bat_blink_red = !bat_blink_red;
            }
            Led_Bat_Set(bat_blink_red ? LED_COLOR_RED : LED_COLOR_GREEN);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(LED_TASK_PERIOD_MS));
    }
}