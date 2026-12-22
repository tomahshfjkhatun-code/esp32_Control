#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LED_TASK_STACK_SIZE 2048U
#define LED_TASK_PRIORITY   3U

void Led_Task_Thread_Entry(void *param);

#ifdef __cplusplus
}
#endif