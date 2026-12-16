#ifndef BOARD_PINS_H
#define BOARD_PINS_H

// 摇杆板：板载 LoRa 串口。
#define LORA_UART_PORT          (1)
#define PIN_LORA_TX             (17)      // ESP32 TX -> LoRa RXD
#define PIN_LORA_RX             (18)      // ESP32 RX <- LoRa TXD
/** @defgroup LoraCe LoRa 唤醒控制
 * @{
 */
#define PIN_LORA_CE             (36)      // 下降沿唤醒，低电平保持工作
/** @} */
#define LORA_DEFAULT_BAUD       (115200U)
#define LORA_FACTORY_BAUD       (9600U)

// 摇杆与电池采样。
#define PIN_ADC_LIFT            (1)       // ADC1_X+：左摇杆 X -> DATA[2]
#define PIN_ADC_DRIVE           (12)      // ADC2_X+：右摇杆 X -> DATA[1]
#define PIN_ADC_STEER           (14)      // ADC2_Y+：右摇杆 Y -> DATA[0]
#define PIN_ADC_BAT             (4)       // 闲置左摇杆 Y+；电池须经分压，勿直连

// JP4 数字 IO，经 TXB0106PWR 电平转换。
#define PIN_SW_TX_ENABLE        (6)       // 单 IO 两档使能开关，上拉输入
#define PIN_LED_TX_STATE        (7)       // 发送状态双色灯
#define PIN_LED_HB_STATE        (8)       // 通信状态双色灯
#define PIN_LED_BAT_STATE       (9)       // 电量报警双色灯
#define PIN_BUZZER              (10)      // 蜂鸣器控制
#define PIN_LED_SYS             (11)      // 系统与 LoRa 配置状态灯

#endif // BOARD_PINS_H
