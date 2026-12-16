#ifndef USERLIB_INC_LORA_LINK_COMMON_H_
#define USERLIB_INC_LORA_LINK_COMMON_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LORA_LINK_OK        (0)
#define LORA_LINK_ERR       (-1)
#define LORA_LINK_TIMEOUT   (-2)

/* LoRa 半双工互斥（仅从任务上下文调用）。
 * 等待参数：负数无限等待，0 不阻塞，正数为毫秒。 */
void Lora_Link_Runtime_Init(void);
int Lora_Link_Lock(int32_t timeout_ms);
void Lora_Link_Unlock(void);

/* 发送任务打开心跳接收窗口，接收任务等待该窗口并在处理后关闭。 */
void Lora_Link_OpenHeartbeatRxWindow(void);
void Lora_Link_CloseHeartbeatRxWindow(void);
int Lora_Link_TakeHeartbeatRxWindow(int32_t timeout_ms);

/* 兼容旧接口：当前保存的是最近一次有效 ACK/心跳序号。 */
void Lora_Link_SetLastHeartbeatSeq(uint8_t seq);
int Lora_Link_GetLastHeartbeatSeq(uint8_t *seq);

/* 统计请求回复的控制帧数；BOX 在回复中回显请求序号。 */
void Lora_Link_RecordTxFrame(uint8_t seq);
void Lora_Link_RecordAckOk(uint8_t ack_seq);
void Lora_Link_RecordAckError(const char *reason);
/* 清除统计、待确认帧和最后 ACK；不改变互斥锁和接收窗口。 */
void Lora_Link_ResetStats(void);
uint8_t Lora_Link_IsLinkFault(void);
uint32_t Lora_Link_GetWindowTotal(void);
uint32_t Lora_Link_GetWindowError(void);
uint32_t Lora_Link_GetWindowErrorRate(void);
uint8_t Lora_Link_GetPendingSeq(void);
uint8_t Lora_Link_HasPendingSeq(void);

#ifdef __cplusplus
}
#endif

#endif /* USERLIB_INC_LORA_LINK_COMMON_H_ */
