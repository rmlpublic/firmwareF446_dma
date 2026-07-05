#ifndef _USART_H
#define _USART_H
#include "sys.h"
#include "stdio.h"
//////////////////////////////////////////////////////////////////////////////////
// 本程序只供学习使用，未经作者许可，不得用于其它任何用途
// ALIENTEK STM32F429开发板
// 串口1初始化
// 正点原子@ALIENTEK
// 技术论坛:www.openedv.csom
// 修改日期:2015/6/23
// 版本：V1.0
// 版权所有，盗版必究。
// Copyright(C) 正点原子 2009-2019
// All rights reserved
//********************************************************************************
// V1.0修改说明
//////////////////////////////////////////////////////////////////////////////////
#define USART_REC_LEN 500 // 定义最大接收字节数 200
#define EN_USART1_RX 1    // 使能（1）/禁止（0）串口1接收
#define EN_USART3_RX 1
#define EN_USART2_RX 1
#define USART_MAX_SEND_LEN 600
extern u8 USART_RX_BUF[USART_REC_LEN]; // 接收缓冲,最大USART_REC_LEN个字节.末字节为换行符
extern u16 USART_RX_STA;               // 接收状态标记

/////串口功能分配：
/// UART1: 用于连接串口屏幕
/// UART2：用于 ATK-MO1218 4G模块通信  ATKD43
/// UART3: 未用
/// UART4: 用于 RS485 通信，连接上位机，在rs485.c里面使用中断接收数据
/// UART5: 未用
/// UART6: 用于GPS模块, ???暂未处理
extern UART_HandleTypeDef UART1_Handler;   // UART1句柄 用于连接串口屏幕
extern UART_HandleTypeDef UART2_Handler;   // UART2句柄 用于连接4G模块
extern UART_HandleTypeDef huart4;          /// @brief UART4 句柄，用于 RS485 通信，连接上位机
extern UART_HandleTypeDef gps_uart_handle; /// @brief GPS UART6 句柄
extern UART_HandleTypeDef UART3_Handler;   /// @brief UART3 句柄，未使用

#define RXBUFFERSIZE 1             // 缓存大小
extern u8 aRxBuffer[RXBUFFERSIZE]; // HAL库USART接收Buffer
// 如果想串口中断接收，请不要注释以下宏定义
void uart_init(u32 bound);
void uart2_init(u32 bound);

void SendChar(u8 t);

void double_to_bytes_ptr(double value, u8 *byte_array);

extern u8 fgetu3;

#endif
