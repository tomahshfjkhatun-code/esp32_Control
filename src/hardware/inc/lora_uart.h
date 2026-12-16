#ifndef LORA_UART_H
#define LORA_UART_H
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UART_OK 0
#define UART_INVALID -1
#define UART_TIMEOUT -2
#define UART_ERROR -3


int Uart1_Init(uint32_t Buad);
int Uart1_setBaudRate(uint32_t Buad);
uint32_t Uart1_GetBaudRate(void);
int Lora_Uart1_Send(const uint8_t *buf, uint16_t len,uint32_t timeout_ms);
int Lora_Uart1_Read(uint8_t *buf,uint16_t max_len,uint32_t timeout_ms);

int Lora_Uart1_FlushRx(void);
int Lora_atExchange(const char* cmd,uint8_t *rx,uint16_t rx_size,uint8_t expect_lines,uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
#endif