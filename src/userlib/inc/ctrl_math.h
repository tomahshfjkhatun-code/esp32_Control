#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  将摇杆采样值（mV 或原始码值）按 5 段死区曲线映射到 [-target_range, +target_range]
 * @param  data          当前采样值（建议传校准后的 mV）
 * @param  min           负满偏标定值
 * @param  mid           静止中位标定值
 * @param  max           正满偏标定值
 * @param  target_range  目标满量程（如 10000）
 * @param  inert_zone    死区半宽参数（中心死区为 mid ± 2*inert_zone，两端预留 inert_zone）
 * @return 映射后的有符号值，范围 [-target_range, +target_range]
 */
int16_t Map_Adc_Raw_Data_To_Signed_Range(uint16_t data,
                                         uint16_t min,
                                         uint16_t mid,
                                         uint16_t max,
                                         int16_t target_range,
                                         int16_t inert_zone);

#ifdef __cplusplus
}
#endif