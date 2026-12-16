#include "../inc/lora_at.h"
#include "../../hardware/inc/lora_uart.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
static const Lora_config target_config = {
    .rfch = 3U,
    .pwr = 3U,
    .rfbr = "18.23K",
    .pid = 255U,
    .baud = 115200U,
    .stop = 0U,
    .check = 0U,
    .lpwr = 0U
};
const Lora_config *Lora_AT_Target(void){
    return &target_config;
}
static int ParseRfbr(const char* line,Lora_config *config){
    static const char* const rates[] ={
        "0.81K",
        "1.46K",
        "2.6K",
        "4.56K",
        "9.11K",
        "18.23K"
    };
    const char *value;
    size_t i;

    if(strncmp(line,"AT+RFBR=",8)!=0){
        return 0;
    }

    value = line + 8;
    if(strlen(value) >= sizeof(config->rfbr)){
        return -1;
    }
    for (i = 0; i < sizeof(rates) / sizeof(rates[0]); i++)
    {
        if (strcmp(value, rates[i]) == 0)
        {
            strcpy(config->rfbr, value);
            return 1;
        }
    }
    return -1;
    }
static int ParseUart(const char *line, Lora_config *config)
{
    const char *value;
    char *end;
    unsigned long baud;
    unsigned long stop;
    unsigned long check;

    if (strncmp(line, "AT+UART=", 8) != 0)
    {
        return 0;
    }

    value = line + 8;
    if (*value < '0' || *value > '9') return -1;
    baud = strtoul(value, &end, 10);
    if (*end != ',') return -1;

    value = end + 1;
    if (*value < '0' || *value > '9') return -1;
    stop = strtoul(value, &end, 10);
    if (*end != ',') return -1;

    value = end + 1;
    if (*value < '0' || *value > '9') return -1;
    check = strtoul(value, &end, 10);
    if (*end != '\0') return -1;

    if (baud != 9600U && baud != 19200U && baud != 38400U &&
        baud != 57600U && baud != 115200U)
    {
        return -1;
    }
    if (stop > 1U || check > 2U)
    {
        return -1;
    }

    config->baud = (uint32_t)baud;
    config->stop = (uint8_t)stop;
    config->check = (uint8_t)check;
    return 1;
}
static int ParseNum(const char *line, const char *key, unsigned long max, uint8_t *out)
{
    size_t key_len = strlen(key);
    const char *value;
    char *end;
    unsigned long number;

    if (strncmp(line, key, key_len) != 0)
    {
        return 0;
    }

    value = line + key_len;
    if (*value < '0' || *value > '9')
    {
        return -1;
    }

    number = strtoul(value, &end, 10);
    if (*end != '\0' || number > max)
    {
        return -1;
    }

    *out = (uint8_t)number;
    return 1;
}
int LoraParseLine(const char *line, Lora_config *config){//所有格式的回文校验函数
    int result;

    if(line == NULL|| config == NULL){
        return -1;
    }
        result = ParseNum(line, "AT+RFCH=", 31U, &config->rfch);
    if (result != 0) return result;

    result = ParseNum(line, "AT+PWR=", 3U, &config->pwr);
    if (result != 0) return result;

    result = ParseNum(line, "AT+PID=", 255U, &config->pid);
    if (result != 0) return result;

    result = ParseNum(line, "AT+LPWR=", 1U, &config->lpwr);
    if (result != 0) return result;
    
    result = ParseRfbr(line, config);
    if (result != 0) return result;

    result = ParseUart(line, config);
    if (result != 0) return result;
    return 0;
}
int LoraParseAll(const char *const lines[], uint8_t count, Lora_config *config){
    static const char *const keys[6] = {
        "AT+RFCH=", "AT+PWR=", "AT+RFBR=",
        "AT+PID=", "AT+UART=", "AT+LPWR="
    };
    Lora_config parsed = {0};
    uint8_t seen = 0U;
    uint8_t i,j,bit;
    int found;
    if(lines == NULL || config == NULL || count !=6U){
        return -1;
    }
    for(i = 0U;i<count;i++){
        if(lines[i] == NULL){
            return -1;
        }
        found = -1;
        for(j=0U;j<6U;j++){
            if(strncmp(lines[i],keys[j],strlen(keys[j]))==0){
                found = (int)j;
                break;
            }
        }
        if(found<0){
            return -1;
        }
        bit = (uint8_t)(1U << found);
        if((seen & bit)!= 0U){
            return -1;
        }
        if (LoraParseLine(lines[i], &parsed) != 1)
        {
            return -1;
        }
         seen = (uint8_t)(seen | bit);
        }
        if (seen != 0x3FU){//0011 1111
        return -1;
        }
        *config = parsed;
        return 0;
}
int LoraParseReply(const uint8_t *buf, uint16_t len, Lora_config *config)//切割AT+ALL回文
{
    char lines[6][32];
    const char *refs[6];
    uint8_t count = 0U;
    uint8_t pos = 0U;
    uint16_t i;

    if (buf == NULL || config == NULL || len == 0U)
    {
        return -1;
    }

    for (i = 0U; i < len; i++)
    {
        if (buf[i] == '\r')
        {
            if (i + 1U >= len || buf[i + 1U] != '\n' ||
                count >= 6U || pos == 0U)
            {
                return -1;
            }

            lines[count][pos] = '\0';
            refs[count] = lines[count];
            count++;
            pos = 0U;
            i++;
            continue;
        }

        if (count >= 6U || pos >= 31U ||
            buf[i] < 0x20U || buf[i] > 0x7EU)
        {
            return -1;
        }

        lines[count][pos++] = (char)buf[i];
    }

    if (count != 6U || pos != 0U)
    {
        return -1;
    }

    return LoraParseAll(refs, count, config);
}
int Lora_At_Query(Lora_config *config)
{
    uint8_t rx[192];
    Lora_config current;
    int n;
    int query_result;

    if (config == NULL)
    {
        return UART_INVALID;
    }

    n = Lora_atExchange("AT+MODE=0\r\n", rx, sizeof(rx), 1U, 500U);
    if (n < 0) return n;
    if (n != 4 || memcmp(rx, "OK\r\n", 4U) != 0) return UART_ERROR;

    n = Lora_atExchange("AT+ALL\r\n", rx, sizeof(rx), 6U, 500U);
    query_result = n < 0 ? n : LoraParseReply(rx, (uint16_t)n, &current);

    // 已进入 AT 模式，查询失败时也尝试退出。
    n = Lora_atExchange("AT+MODE=1\r\n", rx, sizeof(rx), 1U, 500U);
    if (n < 0) return n;
    if (n != 4 || memcmp(rx, "OK\r\n", 4U) != 0) return UART_ERROR;

    if (query_result != 0) return query_result;

    *config = current;
    return 0;
}

int Lora_At_Match(const Lora_config *actual)
{
    const Lora_config *target = Lora_AT_Target();

    if (actual == NULL)
    {
        return -1;
    }

    if (actual->rfch != target->rfch ||
        actual->pwr != target->pwr ||
        strcmp(actual->rfbr, target->rfbr) != 0 ||
        actual->pid != target->pid ||
        actual->baud != target->baud ||
        actual->stop != target->stop ||
        actual->check != target->check ||
        actual->lpwr != target->lpwr)
    {
        return 0;
    }

    return 1;
}
static int Lora_At_Ok(const char *cmd)
{
    uint8_t rx[16];
    int n;

    n = Lora_atExchange(cmd, rx, sizeof(rx), 1U, 500U);
    if (n < 0)
    {
        return n;
    }

    if (n != 4 || memcmp(rx, "OK\r\n", 4U) != 0)
    {
        return UART_ERROR
        ;
    }

    return 0;
}
int Lora_At_Reset(void)
{
    int result;

    result = Lora_At_Ok("AT+MODE=0\r\n");
    if (result != 0)
    {
        return result;
    }

    result = Lora_At_Ok("AT+DEFT\r\n");
    if (result != 0)
    {
        return result;
    }

    // DEFT 会让模块复位并恢复出厂串口 9600。
    return Uart1_setBaudRate(9600U);
}
static int At_SetNum(const char *key, uint32_t value)
{
    char cmd[40];
    int n;

    n = snprintf(cmd, sizeof(cmd), "AT+%s=%lu\r\n", key, (unsigned long)value);
    if (n < 0 || (size_t)n >= sizeof(cmd))
    {
        return UART_INVALID;
    }

    return Lora_At_Ok(cmd);
}

static int At_SetText(const char *key, const char *value)
{
    char cmd[40];
    int n;

    n = snprintf(cmd, sizeof(cmd), "AT+%s=%s\r\n", key, value);
    if (n < 0 || (size_t)n >= sizeof(cmd))
    {
        return UART_INVALID;
    }

    return Lora_At_Ok(cmd);
}
int Lora_At_Config(void)
{
    const Lora_config *target = Lora_AT_Target();
    char cmd[48];
    int result;
    int n;
    uint8_t attempt;

    // DEFT 后模块会重启；每次尝试都有界，不能无限等待。
    result = UART_TIMEOUT
    ;
    for (attempt = 0U; attempt < 10U; attempt++)
    {
        vTaskDelay(pdMS_TO_TICKS(100U));
        result = Lora_At_Ok("AT+MODE=0\r\n");
        if (result == 0)
        {
            break;
        }
    }
    if (result != 0)
    {
        return result;
    }

    result = At_SetNum("RFCH", target->rfch);
    if (result != 0) goto fail;

    result = At_SetNum("PWR", target->pwr);
    if (result != 0) goto fail;

    result = At_SetText("RFBR", target->rfbr);
    if (result != 0) goto fail;

    result = At_SetNum("PID", target->pid);
    if (result != 0) goto fail;

    result = At_SetNum("LPWR", target->lpwr);
    if (result != 0) goto fail;

    // 手册说明 UART 参数在退出 AT 模式时生效，因此放在最后。
    n = snprintf(cmd, sizeof(cmd), "AT+UART=%lu,%u,%u\r\n",
                 (unsigned long)target->baud,
                 (unsigned int)target->stop,
                 (unsigned int)target->check);
    if (n < 0 || (size_t)n >= sizeof(cmd))
    {
        result = UART_INVALID;
        goto fail;
    }

    result = Lora_At_Ok(cmd);
    if (result != 0) goto fail;

    result = Lora_At_Ok("AT+MODE=1\r\n");
    if (result != 0) return result;

    return Uart1_setBaudRate(target->baud);

fail:
    // 配置失败时尝试退出 AT 模式；上层仍必须禁止业务启动。
    (void)Lora_At_Ok("AT+MODE=1\r\n");
    return result;
}
int Lora_At_Boot(void)
{
    Lora_config actual;
    int result;

    result = Uart1_setBaudRate(115200U);
    if (result != 0) return result;

    result = Lora_At_Query(&actual);
    if (result != 0)
    {
        result = Uart1_setBaudRate(9600U);
        if (result != 0) return result;

        result = Lora_At_Query(&actual);
        if (result != 0) return result;
    }

    result = Lora_At_Match(&actual);
    if (result < 0) return UART_ERROR;

    if (result == 0)
    {
        // 只有查询到有效配置但参数不符，才恢复出厂。
        result = Lora_At_Reset();
        if (result != 0) return result;

        // DEFT 后模块和 STM32 均为 9600。
        result = Lora_At_Config();
        if (result != 0) return result;

        // 配置完成后在 115200 下重新读取并逐项验证。
        result = Lora_At_Query(&actual);
        if (result != 0) return result;
        if (Lora_At_Match(&actual) != 1) return UART_ERROR;
    }

    if (Uart1_GetBaudRate() != 115200U)
    {
        result = Uart1_setBaudRate(115200U);
        if (result != 0) return result;

        result = Lora_At_Query(&actual);
        if (result != 0) return result;
        if (Lora_At_Match(&actual) != 1) return UART_ERROR;
    }

    return 0;
}
