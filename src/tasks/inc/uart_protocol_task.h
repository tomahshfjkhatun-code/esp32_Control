#pragma once
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#ifdef __cplusplus
extern "C" {
#endif
#define UART_PROTOCOL_TASK_STACK_SIZE 4096U
#define UART_PROTOCOL_TASK_PRIORITY 5U

typedef struct {
    uint32_t send_count, send_fail_count, build_fail_count, mutex_fail_count;
} UartProtocolTaskStats;

void Uart_Protocol_Thread_Entry(void *param);
void Uart_Protocol_Get_Stats(UartProtocolTaskStats *out);
void Uart_Protocol_Set_TxEnabled(bool enabled);
bool Uart_Protocol_Is_TxEnabled(void);
#ifdef __cplusplus
}
#endif
