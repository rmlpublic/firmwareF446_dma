#ifndef _RS485_H
#define _RS485_H
#include "sys.h"
#include "stdio.h"
#include "usart.h"
#include "timer.h"
#include "time64.h"
#include "w25qxx.h"
#include "exti.h"
#include "main.h"
#include "ads1256.h"
#include "cd4051.h"

#define MAX_TOKENS 10
#define MAX_TOKEN_LEN 50

extern volatile u8 nowid;
extern volatile u8 fpw;

void uart4_init(u32 bound);
void Uart4send(uint8_t *data, int len);
void Q_CmdParser_Init(void);
void Uart4SendString(const char *str);
void MX_UART4_Init(void);
void printTimeBy485(void);
void corrected_loop(int times, int32_t sp, Time64_Struct *initial_time2);
uint8_t splitStringBySpace(uint8_t *buf, uint8_t *tokens[MAX_TOKENS]);
int rs485_received(uint8_t **tokens, u16 len);
void printFormattedTime(Time64_Struct *time, char *buf);
void main_call_rs485_rx_handle(void);
void queryAll(void);
void queryAfter(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount);
int64_t findborder(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount, uint8_t idx1, uint8_t idx2);
void queryInterval(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount);
const uint8_t *combineTimeTokenAndPrint(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount,
                                        uint8_t idx1, uint8_t idx2);
void changeadstate(void);
void RS485_Printf(const char *format, ...); // printf 格式的串口输出

#endif
