#pragma once

#include "../../hardware/inc/adc.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ADC_TASK_STACK_SIZE 4096U
#define ADC_TASK_PRIORITY   5U

typedef struct {
    AdcFilteredData sample;
    int16_t steer;       // -10000 ~ +10000 -> rocker[1].y_axis -> V1 DATA[0]
    int16_t drive;       // -10000 ~ +10000 -> rocker[1].x_axis -> V1 DATA[1]
    int16_t lift;        // -10000 ~ +10000 -> rocker[0].x_axis -> V1 DATA[2]
    float   bat_volt;    // 换算后的电池电压 (V)
    bool    valid;
    bool    override_on; // true=当前由 rc set 模拟覆盖，false=真实 ADC 控制
} AdcTaskSnapshot;

void Adc_Thread_Entry(void *param);
void Adc_Task_Get_Snapshot(AdcTaskSnapshot *out);
void Adc_Task_Set_Override(bool manual_override);
bool Adc_Task_Is_Override(void);

#ifdef __cplusplus
}
#endif