#include "../inc/ctrl_math.h"

int16_t Map_Adc_Raw_Data_To_Signed_Range(uint16_t data,
                                         uint16_t min,
                                         uint16_t mid,
                                         uint16_t max,
                                         int16_t target_range,
                                         int16_t inert_zone)
{
    if (target_range <= 0) {
        return 0;
    }
    if (inert_zone < 0) {
        inert_zone = 0;
    }

    const int32_t d = (int32_t)data;
    const int32_t lo = (int32_t)min + (int32_t)inert_zone;
    const int32_t mid_lo = (int32_t)mid - (int32_t)inert_zone * 2;
    const int32_t mid_hi = (int32_t)mid + (int32_t)inert_zone * 2;
    const int32_t hi = (int32_t)max - (int32_t)inert_zone;

    if (d <= lo) {
        return (int16_t)(-target_range);
    }
    if (d < mid_lo) {
        const int32_t span = mid_lo - lo;
        return span > 0 ? (int16_t)(((d - mid_lo) * (int32_t)target_range) / span) : 0;
    }
    if (d <= mid_hi) {
        return 0;
    }
    if (d < hi) {
        const int32_t span = hi - mid_hi;
        return span > 0 ? (int16_t)(((d - mid_hi) * (int32_t)target_range) / span) : 0;
    }
    return target_range;
}