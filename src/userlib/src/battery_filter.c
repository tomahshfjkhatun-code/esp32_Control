#include "../inc/battery_filter.h"

#include <math.h>
#include <stdbool.h>

#define VOLT_CALIBRATE_FACTOR 0.9983f
#define VOLT_HYSTERESIS       0.10f

// 沿用旧工程 12V 锂电池电压-SOC 对应表 (100% -> 0%)
static const float soc_table[] = {
    12.45f, 12.23f, 12.02f, 11.80f, 11.58f,
    11.37f, 11.16f, 10.94f, 10.73f, 10.52f, 10.50f
};

static bool  inited = false;
static float filtered_volt = 0.0f;
static float filtered_soc = 0.0f;
static float last_soc = 0.0f;
static float last_volt = 0.0f;

static float voltage_to_soc(float v, bool force_update)
{
    if (!force_update && fabsf(v - last_volt) < VOLT_HYSTERESIS) {
        return last_soc;
    }

    const float vc = v * VOLT_CALIBRATE_FACTOR;
    const int n = (int)(sizeof(soc_table) / sizeof(soc_table[0]));
    const float step = 100.0f / (float)(n - 1);

    last_volt = v;
    if (vc >= soc_table[0]) {
        last_soc = 100.0f;
        return last_soc;
    }
    if (vc <= soc_table[n - 1]) {
        last_soc = 0.0f;
        return last_soc;
    }

    for (int i = 0; i < n - 1; ++i) {
        if (vc <= soc_table[i] && vc > soc_table[i + 1]) {
            const float ratio = (vc - soc_table[i + 1]) / (soc_table[i] - soc_table[i + 1]);
            last_soc = (100.0f - (float)(i + 1) * step) + ratio * step;
            return last_soc;
        }
    }
    last_soc = 0.0f;
    return last_soc;
}

void Battery_Filter_Reset(void)
{
    inited = false;
    filtered_volt = 0.0f;
    filtered_soc = 0.0f;
    last_soc = 0.0f;
    last_volt = 0.0f;
}

uint8_t Battery_Filter_Update(float voltage_raw)
{
    if (!inited) {
        filtered_volt = voltage_raw;
        filtered_soc = voltage_to_soc(filtered_volt, true);
        inited = true;
    } else {
        filtered_volt = filtered_volt * 0.90f + voltage_raw * 0.10f;
        const float cur_soc = voltage_to_soc(filtered_volt, false);
        if (cur_soc >= 99.99f) {
            filtered_soc = 100.0f;
        } else {
            filtered_soc = filtered_soc * 0.95f + cur_soc * 0.05f;
        }
    }

    if (filtered_soc <= 0.0f) return 0U;
    if (filtered_soc >= 100.0f) return 100U;
    return (uint8_t)(filtered_soc + 0.5f);
}