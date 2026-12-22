#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef enum{
     ADC_CH_LIFT  = 0,  // GPIO1  (ADC1) 左摇杆 X -> DATA[2]
    ADC_CH_DRIVE,       // GPIO12 (ADC2) 右摇杆 X -> DATA[1]
    ADC_CH_STEER,       // GPIO14 (ADC2) 右摇杆 Y -> DATA[0]
    ADC_CH_BAT,         // GPIO4  (ADC1) 电池分压
    ADC_CH_COUNT
}AdcChannelIdx;
typedef struct {
    uint16_t raw[ADC_CH_COUNT];  // 8 点均值滤波后的原始码值 (0~4095)
    int      mv[ADC_CH_COUNT];   // 校准后的毫伏值 (mV)
} AdcFilteredData;

int Adc_Init(void);
int Adc_Sample(AdcFilteredData *out);

#ifdef __cplusplus
}
#endif