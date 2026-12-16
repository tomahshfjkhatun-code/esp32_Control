#include <Arduino.h>
#include <WiFi.h>
#include <esp32-hal-bt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "src/applications/inc/app_main.h"
#include "src/log/log.h"
#include "src/shell/shell.h"

namespace {
constexpr char log_tag[] = "APP";
} // namespace

void setup() {
    if (!btStop()) {
        ESP_LOGE(log_tag, "Failed to disable Bluetooth");
    }
    if (!WiFi.mode(WIFI_OFF)) {
        ESP_LOGE(log_tag, "Failed to disable Wi-Fi");
    }
    if (!::ind::log::Initialize()) {
        return;
    }

    ESP_LOGI(log_tag, "ESP32-S3 control start");
    if (!::ind::shell::Initialize() || !::ind::shell::Start()) {
        ESP_LOGE(log_tag, "Shell initialization failed");
    }

    App_Main();
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
