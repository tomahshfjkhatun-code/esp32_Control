#ifndef APP_MAIN_H
#define APP_MAIN_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// 纯 C 应用入口，由 Arduino 的 setup() 调用。
void App_Main(void);
bool App_Is_Startup_Finished(void);
bool App_Is_Radio_Ready(void);
// 启动已结束、TX 关闭且无待确认帧时，由持有 LoRa 链路锁的调用方重试。
int App_Retry_Lora_Boot(void);
// 不需要查询的输出参数可以传 NULL。
void App_Get_Task_State(bool *tx_started, bool *hb_started);

#ifdef __cplusplus
}
#endif

#endif // APP_MAIN_H
