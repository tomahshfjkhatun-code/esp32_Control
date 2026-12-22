#include "../inc/adc.h"
#include "../inc/board_pins.h"

#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_log.h>
#include <stdbool.h>

static const char *TAG = "adc";
static const int ch_gpios[ADC_CH_COUNT] = {
    PIN_ADC_LIFT, PIN_ADC_DRIVE, PIN_ADC_STEER, PIN_ADC_BAT
};

static adc_oneshot_unit_handle_t unit_handles[2]; // [0]=ADC1, [1]=ADC2
static adc_cali_handle_t cali_handles[2];
static adc_unit_t ch_units[ADC_CH_COUNT];
static adc_channel_t ch_nums[ADC_CH_COUNT];

static uint16_t filt[ADC_CH_COUNT];
static bool filt_primed = false;
static bool adc_inited = false;

static void try_init_cali(adc_unit_t unit, adc_cali_handle_t *out)
{
    adc_cali_curve_fitting_config_t cfg = {
        .unit_id = unit,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cfg, out) != ESP_OK) {
        *out = NULL;
        ESP_LOGW(TAG, "ADC%d cali unavailable, using linear fallback", (int)unit + 1);
    }
}

// 每路连采 8 次，去最大和最小后取中间 6 次均值，滤掉尖峰毛刺
static int read_trimmed_avg(int ch_idx, uint16_t *out_raw)
{
    uint32_t sum = 0;
    uint16_t vmin = 4095, vmax = 0;
    for (int k = 0; k < 8; ++k) {
        int raw = 0;
        if (adc_oneshot_read(unit_handles[ch_units[ch_idx]], ch_nums[ch_idx], &raw) != ESP_OK) {
            return -1;
        }
        uint16_t v = (uint16_t)(raw < 0 ? 0 : (raw > 4095 ? 4095 : raw));
        sum += v;
        if (v < vmin) vmin = v;
        if (v > vmax) vmax = v;
    }
    *out_raw = (uint16_t)((sum - vmin - vmax) / 6U);
    return 0;
}

int Adc_Init(void)
{
    if (adc_inited) return 0;

    for (int u = 0; u < 2; ++u) {
        adc_oneshot_unit_init_cfg_t ucfg = { .unit_id = (adc_unit_t)u };
        if (adc_oneshot_new_unit(&ucfg, &unit_handles[u]) != ESP_OK) {
            return -1;
        }
        try_init_cali((adc_unit_t)u, &cali_handles[u]);
    }

    adc_oneshot_chan_cfg_t ccfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    for (int i = 0; i < ADC_CH_COUNT; ++i) {
        if (adc_oneshot_io_to_channel(ch_gpios[i], &ch_units[i], &ch_nums[i]) != ESP_OK ||
            adc_oneshot_config_channel(unit_handles[ch_units[i]], ch_nums[i], &ccfg) != ESP_OK) {
            return -1;
        }
    }

    filt_primed = false;
    adc_inited = true;
    return 0;
}

int Adc_Sample(AdcFilteredData *out)
{
    if (!adc_inited || !out) return -1;

    for (int i = 0; i < ADC_CH_COUNT; ++i) {
        uint16_t avg = 0;
        if (read_trimmed_avg(i, &avg) != 0) return -1;

        // 首帧直接赋值避免爬坡；3 路摇杆一阶平滑，电池直接给 avg（交给 battery_filter 慢滤波）
        if (!filt_primed || i == ADC_CH_BAT) {
            filt[i] = avg;
        } else {
            filt[i] = (uint16_t)(((uint32_t)filt[i] * 3U + avg) / 4U);
        }
        out->raw[i] = filt[i];

        int mv = 0;
        adc_cali_handle_t cali = cali_handles[ch_units[i]];
        if (cali && adc_cali_raw_to_voltage(cali, filt[i], &mv) == ESP_OK) {
            out->mv[i] = mv;
        } else {
            out->mv[i] = (int)((uint32_t)filt[i] * 3300U / 4095U);
        }
    }
    filt_primed = true;
    return 0;
}