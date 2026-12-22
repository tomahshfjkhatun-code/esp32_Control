#include "inc/app_main.h"
#include "../hardware/inc/adc.h"
#include "../hardware/inc/board_pins.h"
#include "../hardware/inc/led.h"
#include "../hardware/inc/lora_uart.h"
#include "../tasks/inc/adc_task.h"
#include "../tasks/inc/heartbeat_monitor_task.h"
#include "../tasks/inc/led_task.h"
#include "../tasks/inc/uart_protocol_task.h"
#include "../userlib/inc/controller_comm.h"
#include "../userlib/inc/lora_at.h"
#include "../userlib/inc/lora_link_common.h"
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdatomic.h>

static atomic_bool startup_finished, radio_ready;
static TaskHandle_t tx_task, hb_task, adc_task, led_task;

static int Devices_Init(void)
{
    controller_data_init();
    Lora_Link_Runtime_Init();
    if (Led_All_Init() != 0) {
        ESP_LOGE("app", "LED init failed");
    }
    if (Adc_Init() != 0) {
        ESP_LOGE("app", "ADC init failed");
    }
    return Uart1_Init(LORA_DEFAULT_BAUD);
}

static void Start_Local_Tasks(void)
{
    if (!led_task && xTaskCreate(Led_Task_Thread_Entry, "led_task", LED_TASK_STACK_SIZE,
                                 NULL, LED_TASK_PRIORITY, &led_task) != pdPASS) {
        ESP_LOGE("app", "Cannot create LED task");
    }
    if (!adc_task && xTaskCreate(Adc_Thread_Entry, "adc_task", ADC_TASK_STACK_SIZE,
                                 NULL, ADC_TASK_PRIORITY, &adc_task) != pdPASS) {
        ESP_LOGE("app", "Cannot create ADC task");
    }
}

static bool Start_Lora_Tasks(void)
{
    if (!hb_task && xTaskCreate(Heartbeat_Monitor_Thread_Entry, "hb_monitor", HEARTBEAT_MONITOR_TASK_STACK_SIZE,
                                NULL, HEARTBEAT_MONITOR_TASK_PRIORITY, &hb_task) != pdPASS) {
        ESP_LOGE("app", "Cannot create heartbeat task");
        return false;
    }
    if (!tx_task && xTaskCreate(Uart_Protocol_Thread_Entry, "uart_proto", UART_PROTOCOL_TASK_STACK_SIZE,
                                NULL, UART_PROTOCOL_TASK_PRIORITY, &tx_task) != pdPASS) {
        ESP_LOGE("app", "Cannot create TX task");
        return false;
    }
    return true;
}

void App_Main(void)
{
    int err = Devices_Init();
    Start_Local_Tasks();

    if (err == UART_OK) {
        for (unsigned attempt = 1; attempt <= 3; ++attempt) {
            if (Lora_At_Boot() == UART_OK) break;
            // ESP_LOGW("app", "LoRa boot %u/3 failed: %d", attempt, err);
            if (attempt < 3) vTaskDelay(pdMS_TO_TICKS(500));
        }
    }
    atomic_store(&radio_ready, err == UART_OK);
    if (err == UART_OK) {
        (void)Start_Lora_Tasks();
    } else {
        ESP_LOGE("app", "LoRa unavailable (%d); retry with 'lora boot'", err);
    }
    atomic_store(&startup_finished, true);
}

bool App_Is_Startup_Finished(void) { return atomic_load(&startup_finished); }
bool App_Is_Radio_Ready(void) { return atomic_load(&radio_ready); }

int App_Retry_Lora_Boot(void)
{
    int err = Uart1_Init(LORA_DEFAULT_BAUD);
    if (err == UART_OK) err = Lora_At_Boot();
    atomic_store(&radio_ready, err == UART_OK);
    if (err == UART_OK && !Start_Lora_Tasks()) return UART_ERROR;
    return err;
}

void App_Get_Task_State(bool *tx_started, bool *hb_started)
{
    if (tx_started) *tx_started = tx_task != NULL;
    if (hb_started) *hb_started = hb_task != NULL;
}