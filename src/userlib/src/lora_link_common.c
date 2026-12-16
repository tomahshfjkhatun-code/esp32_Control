#include "../inc/lora_link_common.h"

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <inttypes.h>
#include <stddef.h>

#define LORA_LINK_STAT_WINDOW_MS      5000U
#define LORA_LINK_FAULT_RATE_PERCENT  20U
#define LORA_LINK_MIN_TOTAL_FOR_JUDGE 5U
/* 保留旧统计接口的迟到容差；V1 接收端仍须严格匹配本次请求的 SEQ。 */
#define LORA_LINK_ACCEPT_LATE_ACK_MAX 1U

static const char *TAG = "lora_link";

static portMUX_TYPE lora_link_spinlock = portMUX_INITIALIZER_UNLOCKED;
static StaticSemaphore_t lora_link_mutex_buf;
static StaticSemaphore_t hb_rx_sem_buf;
static SemaphoreHandle_t lora_link_mutex = NULL;
static SemaphoreHandle_t hb_rx_sem = NULL;
static enum
{
    LINK_UNINITIALIZED,
    LINK_INITIALIZING,
    LINK_READY,
} init_state = LINK_UNINITIALIZED;

/* 所有共享状态都由 lora_link_spinlock 保护，不能只屏蔽当前核的中断。 */
static uint8_t hb_rx_window_active;
static uint8_t last_heartbeat_seq;
static uint8_t last_heartbeat_valid;
static uint8_t pending_seq;
static uint8_t pending_valid;
static uint32_t window_total_count;
static uint32_t window_error_count;
static uint32_t last_window_total;
static uint32_t last_window_error;
static uint32_t last_window_error_rate;
static uint8_t link_fault;
static TickType_t window_start_tick;

typedef struct
{
    uint8_t triggered;
    uint8_t fault;
    uint32_t total;
    uint32_t error;
    uint32_t rate;
} LoraLinkWindowEvent;

static TickType_t lora_link_ms_to_ticks(int32_t timeout_ms)
{
    if (timeout_ms < 0)
    {
        return portMAX_DELAY;
    }
    const TickType_t ticks = pdMS_TO_TICKS((uint32_t)timeout_ms);
    return ticks == 0 && timeout_ms > 0 ? 1U : ticks;
}

static uint32_t Lora_Link_CalcRateNoLock(uint32_t error, uint32_t total)
{
    if (total == 0U)
    {
        return 0U;
    }
    const uint32_t rate = (error * 100U) / total;
    return rate > 100U ? 100U : rate;
}

static void Lora_Link_ResetStatsNoLock(void)
{
    last_heartbeat_seq = 0U;
    last_heartbeat_valid = 0U;
    pending_seq = 0U;
    pending_valid = 0U;
    window_total_count = 0U;
    window_error_count = 0U;
    last_window_total = 0U;
    last_window_error = 0U;
    last_window_error_rate = 0U;
    link_fault = 0U;
    window_start_tick = xTaskGetTickCount();
}

/* 调用时已持有自旋锁；只记录快照，退出临界区后再输出日志。 */
static LoraLinkWindowEvent Lora_Link_CheckWindowNoLock(void)
{
    LoraLinkWindowEvent event = {0};
    const TickType_t now = xTaskGetTickCount();
    if ((TickType_t)(now - window_start_tick) < pdMS_TO_TICKS(LORA_LINK_STAT_WINDOW_MS))
    {
        return event;
    }

    last_window_total = window_total_count;
    last_window_error = window_error_count;
    last_window_error_rate = Lora_Link_CalcRateNoLock(window_error_count, window_total_count);
    link_fault = window_total_count >= LORA_LINK_MIN_TOTAL_FOR_JUDGE &&
                 last_window_error_rate > LORA_LINK_FAULT_RATE_PERCENT;
    event = (LoraLinkWindowEvent){
        .triggered = 1U,
        .fault = link_fault,
        .total = last_window_total,
        .error = last_window_error,
        .rate = last_window_error_rate,
    };

    window_total_count = 0U;
    window_error_count = 0U;
    window_start_tick = now;
    return event;
}

static void Lora_Link_LogWindowEvent(const LoraLinkWindowEvent *event)
{
    if (!event->triggered)
    {
        return;
    }
    if (event->fault)
    {
        ESP_LOGW(TAG, "[LINK_RATE_FAULT] total=%" PRIu32 ", err=%" PRIu32 ", rate=%" PRIu32 "%% > %u%%",
                 event->total, event->error, event->rate, LORA_LINK_FAULT_RATE_PERCENT);
    }
    else
    {
        ESP_LOGI(TAG, "[LINK_RATE_OK] total=%" PRIu32 ", err=%" PRIu32 ", rate=%" PRIu32 "%%",
                 event->total, event->error, event->rate);
    }
}

void Lora_Link_Runtime_Init(void)
{
    for (;;)
    {
        taskENTER_CRITICAL(&lora_link_spinlock);
        if (init_state == LINK_READY)
        {
            taskEXIT_CRITICAL(&lora_link_spinlock);
            return;
        }
        if (init_state == LINK_UNINITIALIZED)
        {
            init_state = LINK_INITIALIZING;
            taskEXIT_CRITICAL(&lora_link_spinlock);
            break;
        }
        taskEXIT_CRITICAL(&lora_link_spinlock);
        // 短暂阻塞，给同核的低优先级初始化任务执行机会。
        vTaskDelay(1U);
    }

    SemaphoreHandle_t mutex = xSemaphoreCreateMutexStatic(&lora_link_mutex_buf);
    SemaphoreHandle_t rx_sem = xSemaphoreCreateBinaryStatic(&hb_rx_sem_buf);
    if (mutex == NULL || rx_sem == NULL)
    {
        if (mutex != NULL)
        {
            vSemaphoreDelete(mutex);
        }
        if (rx_sem != NULL)
        {
            vSemaphoreDelete(rx_sem);
        }
        taskENTER_CRITICAL(&lora_link_spinlock);
        init_state = LINK_UNINITIALIZED;
        taskEXIT_CRITICAL(&lora_link_spinlock);
        ESP_LOGE(TAG, "LoRa link initialization failed");
        return;
    }

    taskENTER_CRITICAL(&lora_link_spinlock);
    Lora_Link_ResetStatsNoLock();
    hb_rx_window_active = 0U;
    lora_link_mutex = mutex;
    hb_rx_sem = rx_sem;
    init_state = LINK_READY;
    taskEXIT_CRITICAL(&lora_link_spinlock);
    ESP_LOGI(TAG, "lora link init ok");
}

void Lora_Link_ResetStats(void)
{
    Lora_Link_Runtime_Init();
    taskENTER_CRITICAL(&lora_link_spinlock);
    Lora_Link_ResetStatsNoLock();
    taskEXIT_CRITICAL(&lora_link_spinlock);
}

static SemaphoreHandle_t Lora_Link_GetMutex(void)
{
    taskENTER_CRITICAL(&lora_link_spinlock);
    const SemaphoreHandle_t mutex = lora_link_mutex;
    taskEXIT_CRITICAL(&lora_link_spinlock);
    return mutex;
}

int Lora_Link_Lock(int32_t timeout_ms)
{
    Lora_Link_Runtime_Init();
    const SemaphoreHandle_t mutex = Lora_Link_GetMutex();
    if (mutex == NULL)
    {
        return LORA_LINK_ERR;
    }
    return xSemaphoreTake(mutex, lora_link_ms_to_ticks(timeout_ms)) == pdTRUE ?
           LORA_LINK_OK : LORA_LINK_TIMEOUT;
}

void Lora_Link_Unlock(void)
{
    const SemaphoreHandle_t mutex = Lora_Link_GetMutex();
    if (mutex != NULL)
    {
        (void)xSemaphoreGive(mutex);
    }
}

void Lora_Link_OpenHeartbeatRxWindow(void)
{
    Lora_Link_Runtime_Init();
    SemaphoreHandle_t signal = NULL;
    taskENTER_CRITICAL(&lora_link_spinlock);
    if (hb_rx_sem != NULL && !hb_rx_window_active)
    {
        hb_rx_window_active = 1U;
        signal = hb_rx_sem;
    }
    taskEXIT_CRITICAL(&lora_link_spinlock);
    if (signal != NULL)
    {
        (void)xSemaphoreGive(signal);
    }
}

void Lora_Link_CloseHeartbeatRxWindow(void)
{
    taskENTER_CRITICAL(&lora_link_spinlock);
    hb_rx_window_active = 0U;
    taskEXIT_CRITICAL(&lora_link_spinlock);
}

int Lora_Link_TakeHeartbeatRxWindow(int32_t timeout_ms)
{
    Lora_Link_Runtime_Init();
    taskENTER_CRITICAL(&lora_link_spinlock);
    const SemaphoreHandle_t rx_sem = hb_rx_sem;
    taskEXIT_CRITICAL(&lora_link_spinlock);
    if (rx_sem == NULL)
    {
        return LORA_LINK_ERR;
    }
    return xSemaphoreTake(rx_sem, lora_link_ms_to_ticks(timeout_ms)) == pdTRUE ?
           LORA_LINK_OK : LORA_LINK_TIMEOUT;
}

void Lora_Link_SetLastHeartbeatSeq(uint8_t seq)
{
    taskENTER_CRITICAL(&lora_link_spinlock);
    last_heartbeat_seq = seq;
    last_heartbeat_valid = 1U;
    taskEXIT_CRITICAL(&lora_link_spinlock);
}

int Lora_Link_GetLastHeartbeatSeq(uint8_t *seq)
{
    if (seq == NULL)
    {
        return -1;
    }
    taskENTER_CRITICAL(&lora_link_spinlock);
    const uint8_t valid_snapshot = last_heartbeat_valid;
    const uint8_t seq_snapshot = last_heartbeat_seq;
    taskEXIT_CRITICAL(&lora_link_spinlock);
    if (!valid_snapshot)
    {
        return -2;
    }
    *seq = seq_snapshot;
    return 0;
}

/* 成功发送请求回复帧后登记待匹配序号。 */
void Lora_Link_RecordTxFrame(uint8_t seq)
{
    Lora_Link_Runtime_Init();
    taskENTER_CRITICAL(&lora_link_spinlock);
    pending_seq = seq;
    pending_valid = 1U;
    window_total_count++;
    const LoraLinkWindowEvent event = Lora_Link_CheckWindowNoLock();
    taskEXIT_CRITICAL(&lora_link_spinlock);
    Lora_Link_LogWindowEvent(&event);
}

void Lora_Link_RecordAckOk(uint8_t ack_seq)
{
    enum { ACK_CURRENT, ACK_OLD, ACK_LATE, ACK_WRONG_SEQ } result;
    uint8_t lag = 0U;

    Lora_Link_Runtime_Init();
    taskENTER_CRITICAL(&lora_link_spinlock);
    last_heartbeat_seq = ack_seq;
    last_heartbeat_valid = 1U;
    const uint8_t pending_snapshot = pending_seq;
    if (!pending_valid)
    {
        result = ACK_OLD;
    }
    else if (ack_seq == pending_seq)
    {
        pending_valid = 0U;
        result = ACK_CURRENT;
    }
    else
    {
        // 转为 uint8_t 后支持 255 -> 0 回绕，迟到一帧时保留当前 pending。
        lag = (uint8_t)(pending_seq - ack_seq);
        if (lag > 0U && lag <= LORA_LINK_ACCEPT_LATE_ACK_MAX)
        {
            result = ACK_LATE;
        }
        else
        {
            window_error_count++;
            pending_valid = 0U;
            result = ACK_WRONG_SEQ;
        }
    }
    const LoraLinkWindowEvent event = Lora_Link_CheckWindowNoLock();
    taskEXIT_CRITICAL(&lora_link_spinlock);

    switch (result)
    {
        case ACK_OLD:
            ESP_LOGW(TAG, "[ACK_OLD] ack_seq=%u, no pending frame", (unsigned)ack_seq);
            break;
        case ACK_LATE:
            ESP_LOGW(TAG, "[ACK_LATE] ack_seq=%u, pending_seq=%u, lag=%u, accepted",
                     (unsigned)ack_seq, (unsigned)pending_snapshot, (unsigned)lag);
            break;
        case ACK_WRONG_SEQ:
            ESP_LOGW(TAG, "[ACK_SEQ_ERR] ack_seq=%u, pending_seq=%u",
                     (unsigned)ack_seq, (unsigned)pending_snapshot);
            break;
        case ACK_CURRENT:
            ESP_LOGD(TAG, "[ACK_OK] ack_seq=%u", (unsigned)ack_seq);
            break;
    }
    Lora_Link_LogWindowEvent(&event);
}

/* ACK 超时或校验失败时调用，没有待确认的请求则不重复计错。 */
void Lora_Link_RecordAckError(const char *reason)
{
    uint8_t seq_snapshot = 0U;
    uint32_t err_snapshot = 0U;
    uint32_t total_snapshot = 0U;

    Lora_Link_Runtime_Init();
    taskENTER_CRITICAL(&lora_link_spinlock);
    const uint8_t had_pending = pending_valid;
    if (had_pending)
    {
        window_error_count++;
        seq_snapshot = pending_seq;
        err_snapshot = window_error_count;
        total_snapshot = window_total_count;
        pending_valid = 0U;
    }
    const LoraLinkWindowEvent event = Lora_Link_CheckWindowNoLock();
    taskEXIT_CRITICAL(&lora_link_spinlock);

    if (had_pending)
    {
        ESP_LOGW(TAG, "[ACK_ERROR] seq=%u, reason=%s, err=%" PRIu32 ", total=%" PRIu32,
                 (unsigned)seq_snapshot, reason ? reason : "unknown", err_snapshot, total_snapshot);
    }
    else
    {
        ESP_LOGW(TAG, "[ACK_ERROR_NO_PENDING] reason=%s", reason ? reason : "unknown");
    }
    Lora_Link_LogWindowEvent(&event);
}

uint8_t Lora_Link_IsLinkFault(void)
{
    taskENTER_CRITICAL(&lora_link_spinlock);
    const uint8_t value = link_fault;
    taskEXIT_CRITICAL(&lora_link_spinlock);
    return value;
}

uint32_t Lora_Link_GetWindowTotal(void)
{
    taskENTER_CRITICAL(&lora_link_spinlock);
    const uint32_t value = window_total_count;
    taskEXIT_CRITICAL(&lora_link_spinlock);
    return value;
}

uint32_t Lora_Link_GetWindowError(void)
{
    taskENTER_CRITICAL(&lora_link_spinlock);
    const uint32_t value = window_error_count;
    taskEXIT_CRITICAL(&lora_link_spinlock);
    return value;
}

uint32_t Lora_Link_GetWindowErrorRate(void)
{
    taskENTER_CRITICAL(&lora_link_spinlock);
    const uint32_t value = window_total_count == 0U ? last_window_error_rate :
                           Lora_Link_CalcRateNoLock(window_error_count, window_total_count);
    taskEXIT_CRITICAL(&lora_link_spinlock);
    return value;
}

uint8_t Lora_Link_GetPendingSeq(void)
{
    taskENTER_CRITICAL(&lora_link_spinlock);
    const uint8_t value = pending_seq;
    taskEXIT_CRITICAL(&lora_link_spinlock);
    return value;
}

uint8_t Lora_Link_HasPendingSeq(void)
{
    taskENTER_CRITICAL(&lora_link_spinlock);
    const uint8_t value = pending_valid;
    taskEXIT_CRITICAL(&lora_link_spinlock);
    return value;
}
