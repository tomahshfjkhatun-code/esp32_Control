#include "../inc/adc_task.h"
#include "../../hardware/inc/adc.h"
#include "../../userlib/inc/controller_comm.h"
#include "../../userlib/inc/ctrl_math.h"
#include "../../userlib/inc/lora_link_common.h"
#include "../../userlib/inc/battery_filter.h"

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <string.h>

#define ADC_TASK_PERIOD_MS     10U
#define ADC_TARGET_RANGE       10000
#define ADC_BAT_VOLT_SCALE     11.0f  // 电池分压比，后续按万用表实测微调

typedef struct {
    uint16_t min_mv;
    uint16_t mid_mv;
    uint16_t max_mv;
    int16_t  deadzone_mv;
    int8_t   sign;       // +1 或 -1，按实物摇杆方向微调
} AxisCalibMv;

// 右摇杆 SMC35A (0~5V) 经摇杆板 1K/1K 分压后为 0~2500mV，中位 1250mV；
// 左摇杆到货后同样按 `adc` 实测 mV 更新此处标定值。
static const AxisCalibMv axis_calib[3] = {
    [ADC_CH_LIFT]  = { 50U, 1250U, 2450U, 60,  1 }, // GPIO1  左摇杆 X -> 升降
    [ADC_CH_DRIVE] = { 50U, 1250U, 2450U, 60,  1 }, // GPIO12 右摇杆 X -> 行驶
    [ADC_CH_STEER] = { 50U, 1250U, 2450U, 60, -1 }, // GPIO14 右摇杆 Y -> 转向
};

static portMUX_TYPE adc_state_lock = portMUX_INITIALIZER_UNLOCKED;
static AdcTaskSnapshot latest_snapshot;
static bool manual_override_flag = false;

static uint16_t clamp_mv_u16(int mv)
{
    if (mv <= 0) {
        return 0U;
    }
    if (mv >= 65535) {
        return 65535U;
    }
    return (uint16_t)mv;
}

static int16_t map_axis_mv(int ch_idx, int mv)
{
    const AxisCalibMv *c = &axis_calib[ch_idx];
    const int16_t mapped = Map_Adc_Raw_Data_To_Signed_Range(
        clamp_mv_u16(mv), c->min_mv, c->mid_mv, c->max_mv, ADC_TARGET_RANGE, c->deadzone_mv);
    return (int16_t)(mapped * c->sign);
}

void Adc_Task_Set_Override(bool manual_override)
{
    taskENTER_CRITICAL(&adc_state_lock);
    manual_override_flag = manual_override;
    latest_snapshot.override_on = manual_override;
    taskEXIT_CRITICAL(&adc_state_lock);
}

bool Adc_Task_Is_Override(void)
{
    taskENTER_CRITICAL(&adc_state_lock);
    const bool value = manual_override_flag;
    taskEXIT_CRITICAL(&adc_state_lock);
    return value;
}

void Adc_Task_Get_Snapshot(AdcTaskSnapshot *out)
{
    if (!out) {
        return;
    }
    taskENTER_CRITICAL(&adc_state_lock);
    *out = latest_snapshot;
    taskEXIT_CRITICAL(&adc_state_lock);
}

void Adc_Thread_Entry(void *param)
{
    (void)param;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        AdcFilteredData sample;
        if (Adc_Sample(&sample) == 0) {
            const int16_t lift  = map_axis_mv(ADC_CH_LIFT,  sample.mv[ADC_CH_LIFT]);
            const int16_t drive = map_axis_mv(ADC_CH_DRIVE, sample.mv[ADC_CH_DRIVE]);
            const int16_t steer = map_axis_mv(ADC_CH_STEER, sample.mv[ADC_CH_STEER]);
            const float bat_v   = ((float)sample.mv[ADC_CH_BAT] / 1000.0f) * ADC_BAT_VOLT_SCALE;

            taskENTER_CRITICAL(&adc_state_lock);
            latest_snapshot.sample      = sample;
            latest_snapshot.steer       = steer;
            latest_snapshot.drive       = drive;
            latest_snapshot.lift        = lift;
            latest_snapshot.bat_volt    = bat_v;
            latest_snapshot.valid       = true;
            latest_snapshot.override_on = manual_override_flag;
            const bool is_override      = manual_override_flag;
            taskEXIT_CRITICAL(&adc_state_lock);

            // 未处于 shell 模拟覆盖模式时，持锁整体刷新共享数据
            if (!is_override && Lora_Link_Lock(5) == LORA_LINK_OK) {
                volatile ControllerData *ctrl = set_controller_data();
                ctrl->rocker[0].x_axis     = (float)lift;
                ctrl->rocker[1].x_axis     = (float)drive;
                ctrl->rocker[1].y_axis     = (float)steer;
                ctrl->battery.battery_volt = bat_v;
                ctrl->battery.battery_soc  = Battery_Filter_Update(bat_v);
                Lora_Link_Unlock();
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ADC_TASK_PERIOD_MS));
    }
}