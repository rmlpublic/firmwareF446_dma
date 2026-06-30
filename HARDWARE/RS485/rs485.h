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
extern u8 nowid;
extern int nowgear_idx;
extern UART_HandleTypeDef huart4;
extern u8  USART4_RX_BUF[USART_REC_LEN]; 
extern u16 USART4_RX_STA; 
void uart4_init(u32 bound);
void Uart4send(uint8_t* data,int len);
void Q_CmdParser_Init(void);
void Uart4SendString(const char* str);
void MX_UART4_Init(void);
extern u16 f485;
void printTimeBy485(void);
void corrected_loop(int times, int32_t sp, Time64_Struct *initial_time2);
extern u8 fpw;
#define MAX_TOKENS 10
#define MAX_TOKEN_LEN 50
void printTokensLineByLine(uint8_t *tokens[MAX_TOKENS], uint8_t count);
uint8_t splitStringBySpace(uint8_t *buf, uint8_t *tokens[MAX_TOKENS]);
int rs485_received(uint8_t **tokens,u16 len);
void clearTokens(uint8_t **tokens);
void  printFormattedTime(Time64_Struct *time,char* buf);
void queryAll(void);
//void queryAfter(uint8_t *date,uint8_t *time);
//void queryInterval(uint8_t *date1,uint8_t *time1,uint8_t *date2,uint8_t *time2);
extern u8 fquery;
void queryAfter(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount);
int64_t findborder(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount,uint8_t idx1, uint8_t idx2);
void queryInterval(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount);
const uint8_t* combineTimeTokenAndPrint(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount,
                                        uint8_t idx1, uint8_t idx2);
void changeadstate(void);
extern int nowshowadmode;
extern int nowgain;
#endif
