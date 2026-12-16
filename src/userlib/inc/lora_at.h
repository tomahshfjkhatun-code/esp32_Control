#ifndef LORA_AT_H
#define LORA_AT_H
#include <stdint.h>
typedef struct{
    uint32_t baud;//波特率
    uint8_t stop;
    uint8_t check;
    uint8_t pwr;//模块发射功率等级 0-3
    char rfbr[8];//空中波特率 0.81K 1.46K 2.6K 4.56K 9.11K 18.23K 
    uint8_t rfch;//工作信道0-31
    uint8_t pid;//模块网络id 0-255
    uint8_t lpwr;//低功耗模式 0 1
}Lora_config;
const Lora_config *Lora_AT_Target(void);
int LoraParseLine(const char *line, Lora_config *config);
int LoraParseAll(const char *const lines[], uint8_t count, Lora_config *config);
int LoraParseReply(const uint8_t *buf, uint16_t len, Lora_config *config);
int Lora_At_Query(Lora_config *config);
int Lora_At_Match(const Lora_config *actual);
int Lora_At_Reset(void);
int Lora_At_Config(void);
int Lora_At_Boot(void);
#endif