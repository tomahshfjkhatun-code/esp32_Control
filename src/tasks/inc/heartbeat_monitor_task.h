#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
#define HEARTBEAT_MONITOR_TASK_STACK_SIZE 4096U
#define HEARTBEAT_MONITOR_TASK_PRIORITY 6U

typedef struct {
    uint32_t receive_count, timeout_count, frame_error_count, raw_rx_count;
    int8_t last_status;
    bool last_status_valid;
} HeartbeatMonitorStats;

void Heartbeat_Monitor_Thread_Entry(void *param);
// Called by TX with the link mutex held, after a successful request.
void Heartbeat_Monitor_OpenWindow(void);
void Heartbeat_Monitor_Get_Stats(HeartbeatMonitorStats *out);
uint32_t Heartbeat_Monitor_Get_Timeout(void);
// Call only when monitor exists and TX is off. False means pause timed out.
bool Heartbeat_Monitor_Set_Paused(bool paused);
#ifdef __cplusplus
}
#endif
