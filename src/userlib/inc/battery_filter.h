#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 输入经分压还原后的电池电压 (V)，返回平滑后的电量百分比 0~100
uint8_t Battery_Filter_Update(float voltage_raw);
void    Battery_Filter_Reset(void);

#ifdef __cplusplus
}
#endif