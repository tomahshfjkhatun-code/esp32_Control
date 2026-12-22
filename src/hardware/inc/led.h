#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 双色灯单 IO 极性（实板点亮后如红绿相反直接改这里 0/1）
#define LED_LORA_CFG_LEVEL_RED    1
#define LED_LORA_CFG_LEVEL_GREEN  0

#define LED_HB_LEVEL_RED          0
#define LED_HB_LEVEL_GREEN        1

#define LED_BAT_LEVEL_RED         1
#define LED_BAT_LEVEL_GREEN       0

typedef enum {
    LED_COLOR_RED = 0,
    LED_COLOR_GREEN = 1,
} LedColor;

int  Led_All_Init(void);
void Led_LoraCfg_Set(LedColor color); // GPIO7: LoRa 配置状态灯
void Led_Hb_Set(LedColor color);      // GPIO8: 通信状态灯
void Led_Bat_Set(LedColor color);     // GPIO9: 电量状态灯

#ifdef __cplusplus
}
#endif