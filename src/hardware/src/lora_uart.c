#include "../inc/lora_uart.h"
#include "../inc/board_pins.h"
#include <driver/gpio.h>
#include <driver/uart.h>
#include <stdio.h>
#include <string.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#if defined(LORA_TEST) && LORA_TEST
QueueHandle_t loraEvents = NULL;
#endif

static int uart1_inited = 0;
static uint32_t current_baudrate = 0;

#define Lora_Uart_RX_Buffer_Size 512

/**
 * @brief 将 LoRa CE 置低以保持工作状态，然后初始化串口。
 * @param Buad 串口波特率。
 * @return 成功返回 UART_OK，参数无效返回 UART_INVALID，初始化失败返回 UART_ERROR。
 */
int Uart1_Init(uint32_t Buad){
    if(Buad == 0){
        return UART_INVALID;
    }
    if(uart1_inited == 1){
        return UART_OK;
    }
    // // 先预置低电平再开启输出，使 CE 保持在工作电平。
    // if(gpio_reset_pin(PIN_LORA_CE) != ESP_OK ||
    //    gpio_set_level(PIN_LORA_CE, 0) != ESP_OK ||
    //    gpio_set_direction(PIN_LORA_CE, GPIO_MODE_OUTPUT) != ESP_OK){
    // //     return UART_ERROR;
    // }
    // vTaskDelay(pdMS_TO_TICKS(10U) + 1U);

    uart_config_t uart_config ={
        .baud_rate = Buad,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if(uart_param_config(LORA_UART_PORT, &uart_config) != ESP_OK){
        return UART_ERROR;
    }
    if(uart_set_pin(LORA_UART_PORT, PIN_LORA_TX, PIN_LORA_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK){
        return UART_ERROR;
    }
#if defined(LORA_TEST) && LORA_TEST
    if(uart_driver_install(LORA_UART_PORT, Lora_Uart_RX_Buffer_Size, 0, 16, &loraEvents, 0) != ESP_OK){
#else
    if(uart_driver_install(LORA_UART_PORT, Lora_Uart_RX_Buffer_Size, 0, 0, NULL, 0) != ESP_OK){//装驱动、开中断并申请 RX 缓冲；
#endif
        return UART_ERROR;
    }
    if(uart_flush(LORA_UART_PORT) != ESP_OK){//顺手清空 RX 缓冲，丢掉上电瞬间引脚抖动产生的脏字节。
        return UART_ERROR;
    }   
    uart1_inited = 1;
    current_baudrate = Buad;
    return UART_OK;
}
int Uart1_setBaudRate(uint32_t Buad){
    if(!uart1_inited){
        return UART_ERROR;
    }
    if(Buad == 0){
        return UART_INVALID;
    }
    esp_err_t err = uart_wait_tx_done(LORA_UART_PORT, pdMS_TO_TICKS(1000U));
    if (err != ESP_OK) {
        return err == ESP_ERR_TIMEOUT ? UART_TIMEOUT : UART_ERROR;
    }
    if(uart_set_baudrate(LORA_UART_PORT, Buad) != ESP_OK){
        return UART_ERROR;
    }
    current_baudrate = Buad;
    return Lora_Uart1_FlushRx();
}
int Lora_Uart1_FlushRx(void){
    if(!uart1_inited){
        return UART_ERROR;
    }
    return uart_flush_input(LORA_UART_PORT) == ESP_OK ? UART_OK : UART_ERROR;
}
uint32_t Uart1_GetBaudRate(void){
    if(!uart1_inited){
        return 0;
    }
    return current_baudrate;
}
int Lora_Uart1_Send(const uint8_t *buf, uint16_t len, uint32_t timeout_ms){
    if(!uart1_inited){
        return UART_ERROR;
    }
    if(buf == NULL || len == 0){
        return UART_INVALID;
    }
    esp_err_t err;
    TickType_t wait_ticks;
    int written = uart_write_bytes(LORA_UART_PORT,buf,len);
    if(written !=  len){
        return UART_ERROR;
    }
    //防止 timeout_ms > 0 但小于一个tick时整数除法归零
    wait_ticks = pdMS_TO_TICKS(timeout_ms);
    if(wait_ticks == 0 && timeout_ms > 0){
        wait_ticks = 1;
    }
    err = uart_wait_tx_done(LORA_UART_PORT, wait_ticks);
    if (err != ESP_OK) {
        return UART_TIMEOUT;
    }
    return UART_OK;
}
int Lora_Uart1_Read(uint8_t *buf,uint16_t max_len,uint32_t timeout_ms){
    if(!uart1_inited){
        return UART_ERROR;
    }
    if(buf==NULL || max_len == 0){
        return UART_INVALID;
    }
    TickType_t wait_ticks = pdMS_TO_TICKS(timeout_ms);
    if (wait_ticks == 0 && timeout_ms > 0) {
        wait_ticks = 1;
    }
    int read = uart_read_bytes(LORA_UART_PORT, buf, max_len, wait_ticks);
    if(read < 0){
        return UART_ERROR;
    }
    return read;
}
static void print_at_timeout(const char *cmd, const uint8_t *rx, int pos){
    printf("[AT_TO] baud=%lu cmd=%.*s pos=%d hex:", (unsigned long)current_baudrate,
           (int)strcspn(cmd, "\r\n"), cmd, pos);
    for(int i = 0; i < pos; i++){
        printf(" %02X", (unsigned)rx[i]);
    }
    printf("\n");
}

int Lora_atExchange(const char* cmd,uint8_t *rx,uint16_t rx_size,uint8_t expect_lines,uint32_t timeout_ms){
    if(!uart1_inited){
        return UART_ERROR;
    }
    if(cmd == NULL || rx == NULL || rx_size == 0U || expect_lines == 0U){
        return UART_INVALID;
    }
    int pos = 0U;
    uint8_t lines = 0U;
    size_t cmd_len = strlen(cmd);
    if(cmd_len == 0U || cmd_len > 0xFFFF){
        return UART_INVALID;
    }
    if(uart_flush_input(LORA_UART_PORT) != ESP_OK){
        return UART_ERROR;
    }
    int ret = Lora_Uart1_Send((const uint8_t *)cmd, (uint16_t)cmd_len, timeout_ms);
    if(ret != UART_OK){
        return ret;
    }
    int64_t deadline_us = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    while(lines < expect_lines){
        int64_t remind_us = deadline_us - esp_timer_get_time();
        uint32_t remind_ms;
        uint8_t ch = 0U;
        int n;
        if(remind_us <= 0LL){
            print_at_timeout(cmd, rx, pos);
            return UART_TIMEOUT;
        }
        // 向上取整剩余毫秒数，按 1 字节读：有字节立刻醒，收齐预期行数马上返回，不傻等总超时
        remind_ms = (uint32_t)((remind_us + 999LL) / 1000LL);
        n = Lora_Uart1_Read(&ch, 1U, remind_ms);
        if(n < 0){
            return n;
        }
        if(n == 0){
            print_at_timeout(cmd, rx, pos);
            return UART_TIMEOUT;
        }
        if(pos >= rx_size){
            return UART_ERROR;
        }
        rx[pos++] = ch;
        if(pos >= 2U && rx[pos-2U] == '\r'&& rx[pos-1U] == '\n'){
            lines++;
        }
    }
    return (int)pos;
}