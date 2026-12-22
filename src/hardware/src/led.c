#include "../inc/led.h"
#include "../inc/board_pins.h"

#include <driver/gpio.h>
#include <stdbool.h>

static bool led_inited = false;

static int init_output_pin(int pin, int initial_level)
{
    if (gpio_reset_pin((gpio_num_t)pin) != ESP_OK ||
        gpio_set_level((gpio_num_t)pin, (uint32_t)initial_level) != ESP_OK ||
        gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT) != ESP_OK) {
        return -1;
    }
    return 0;
}

int Led_All_Init(void)
{
    if (led_inited) {
        return 0;
    }
    if (init_output_pin(PIN_LED_TX_STATE,  LED_LORA_CFG_LEVEL_RED) != 0 ||
        init_output_pin(PIN_LED_HB_STATE,  LED_HB_LEVEL_RED) != 0 ||
        init_output_pin(PIN_LED_BAT_STATE, LED_BAT_LEVEL_GREEN) != 0) {
        return -1;
    }
    led_inited = true;
    return 0;
}

void Led_LoraCfg_Set(LedColor color)
{
    if (!led_inited) return;
    gpio_set_level((gpio_num_t)PIN_LED_TX_STATE,
                   (uint32_t)(color == LED_COLOR_GREEN ? LED_LORA_CFG_LEVEL_GREEN : LED_LORA_CFG_LEVEL_RED));
}

void Led_Hb_Set(LedColor color)
{
    if (!led_inited) return;
    gpio_set_level((gpio_num_t)PIN_LED_HB_STATE,
                   (uint32_t)(color == LED_COLOR_GREEN ? LED_HB_LEVEL_GREEN : LED_HB_LEVEL_RED));
}

void Led_Bat_Set(LedColor color)
{
    if (!led_inited) return;
    gpio_set_level((gpio_num_t)PIN_LED_BAT_STATE,
                   (uint32_t)(color == LED_COLOR_GREEN ? LED_BAT_LEVEL_GREEN : LED_BAT_LEVEL_RED));
}