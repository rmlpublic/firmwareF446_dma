/// 串口初始化

#include "usart.h"
#include "delay.h"
#include "atk_mo1218.h"
#include "cmd_queue.h"
#include "hmi_driver.h"
#include "usb_device.h"
#include "timer.h"
#include "math.h"
#include "stm32f4xx_hal_uart.h"
#include <stdio.h>
#include <stdlib.h> // 用于 strtod
#include <string.h> // 用于 strchr
#include "w25qxx.h"
#include "screen.h"
//////////////////////////////////////////////////////////////////////////////////
// 如果使用os,则包括下面的头文件即可.
#if SYSTEM_SUPPORT_OS
#include "includes.h" //os 使用
#endif
//////////////////////////////////////////////////////////////////////////////////
// 本程序只供学习使用，未经作者许可，不得用于其它任何用途
// ALIENTEK STM32F429开发板
// 串口初始化
// 正点原子@ALIENTEK
// 技术论坛:www.openedv.com
// 修改日期:2015/9/7
// 版本：V1.5
// 版权所有，盗版必究。
// Copyright(C) 广州市星翼电子科技有限公司 2009-2019
// All rights reserved
//********************************************************************************
// V1.0修改说明
//////////////////////////////////////////////////////////////////////////////////
// 加入以下代码,支持printf函数,而不需要选择use MicroLIB
// #define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#if 1
#pragma import(__use_no_semihosting)
// 标准库需要的支持函数
struct __FILE
{
    int handle;
};

FILE __stdout;
// 定义_sys_exit()以避免使用半主机模式
void _sys_exit(int x)
{
    x = x;
}
// 重定义fputc函数
int fputc(int ch, FILE *f)
{
    while ((USART2->SR & 0X40) == 0)
        ; // 循环发送,直到发送完毕
    USART2->DR = (u8)ch;
    // CDC_Transmit_FS(ch,1);
    return ch;
}
#endif

#if EN_USART1_RX // 如果使能了接收
// 串口1 接收缓冲区：用于存储来自 USART2/USART1 的帧数据
// 注意,读取USARTx->SR能避免莫名其妙的错误
u8 USART_RX_BUF[500]; // 接收缓冲,最大USART_REC_LEN个字节.
u8 USART_RX_BUF2[500];
// 接收状态标志位定义：
// bit15：接收完成标志
// bit14：接收到 0x0d
// bit13~0：接收到的有效字节数目
u16 USART_RX_STA = 0; // 接收状态标记

/////串口功能分配：
/// UART1: 用于连接串口屏幕
/// UART2：用于 ATK-MO1218 4G模块通信  ATKD43
/// UART3: 未用
/// UART4: 用于 RS485 通信，连接上位机，在rs485.c里面使用中断接收数据
/// UART5: 未用
/// UART6: 用于GPS模块, ???暂未处理

// HAL 库串口接收缓冲区与句柄
u8 aRxBuffer[RXBUFFERSIZE];       // HAL 库使用的串口接收缓冲
UART_HandleTypeDef UART1_Handler; /// @brief 串口1句柄，连接到串口屏幕
UART_HandleTypeDef UART2_Handler; /// @brief UART2 句柄，连接到 ATK-MO1218 4G模块

// 初始化串口1
// @param bound 波特率
void uart_init(u32 bound)
{
    // UART 初始化设置
    UART1_Handler.Instance = USART1;                    // USART1
    UART1_Handler.Init.BaudRate = bound;                // 波特率
    UART1_Handler.Init.WordLength = UART_WORDLENGTH_8B; // 字长为8位数据格式
    UART1_Handler.Init.StopBits = UART_STOPBITS_1;      // 一个停止位
    UART1_Handler.Init.Parity = UART_PARITY_NONE;       // 无奇偶校验位
    UART1_Handler.Init.HwFlowCtl = UART_HWCONTROL_NONE; // 无硬件流控
    UART1_Handler.Init.Mode = UART_MODE_TX_RX;          // 收发模式
    HAL_UART_Init(&UART1_Handler);                      // HAL_UART_Init()会使能UART1

    HAL_UART_Receive_IT(&UART1_Handler, (u8 *)aRxBuffer, RXBUFFERSIZE); // 该函数会开启接收中断：标志位UART_IT_RXNE，并且设置接收缓冲以及接收缓冲接收最大数据量
}
// 初始化串口2
// @param bound 波特率
void uart2_init(u32 bound)
{
    // UART 初始化设置
    UART2_Handler.Instance = USART2;                    // USART2
    UART2_Handler.Init.BaudRate = bound;                // 波特率
    UART2_Handler.Init.WordLength = UART_WORDLENGTH_8B; // 字长为8位数据格式
    UART2_Handler.Init.StopBits = UART_STOPBITS_1;      // 一个停止位
    UART2_Handler.Init.Parity = UART_PARITY_NONE;       // 无奇偶校验位
    UART2_Handler.Init.HwFlowCtl = UART_HWCONTROL_NONE; // 无硬件流控
    UART2_Handler.Init.Mode = UART_MODE_TX_RX;          // 收发模式

    HAL_UART_Init(&UART2_Handler); // HAL_UART_Init()会使能UART2

    // HAL_UART_Receive_IT(&UART1_Handler, (u8 *)aRxBuffer, RXBUFFERSIZE);//该函数会开启接收中断：标志位UART_IT_RXNE，并且设置接收缓冲以及接收缓冲接收最大数据量
}
// UART底层初始化，时钟使能，引脚配置，中断配置
// 此函数会被HAL_UART_Init()调用
// huart:串口句柄

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    // GPIO端口设置
    GPIO_InitTypeDef GPIO_Initure;
    GPIO_InitTypeDef gpio_init_struct;
    if (huart->Instance == USART1) // 如果是串口1，进行串口1 MSP初始化
    {
        __HAL_RCC_GPIOA_CLK_ENABLE();  // 使能GPIOA时钟
        __HAL_RCC_USART1_CLK_ENABLE(); // 使能USART1时钟

        GPIO_Initure.Pin = GPIO_PIN_9;            // PA9
        GPIO_Initure.Mode = GPIO_MODE_AF_PP;      // 复用推挽输出
        GPIO_Initure.Pull = GPIO_PULLUP;          // 上拉
        GPIO_Initure.Speed = GPIO_SPEED_FAST;     // 高速
        GPIO_Initure.Alternate = GPIO_AF7_USART1; // 复用为USART1
        HAL_GPIO_Init(GPIOA, &GPIO_Initure);      // 初始化PA9

        GPIO_Initure.Pin = GPIO_PIN_10;      // PA10
        HAL_GPIO_Init(GPIOA, &GPIO_Initure); // 初始化PA10
        __HAL_UART_DISABLE_IT(huart, UART_IT_TC);

        __HAL_UART_ENABLE_IT(huart, UART_IT_RXNE); // 开启接收中断
        HAL_NVIC_EnableIRQ(USART1_IRQn);           // 使能USART1中断通道
        HAL_NVIC_SetPriority(USART1_IRQn, 1, 2);   // 抢占优先级3，子优先级3
        HAL_UART_Receive_IT(&UART1_Handler, (u8 *)aRxBuffer, 1);
    }
    else if (huart->Instance == ATK_MO1218_UART_INTERFACE) /* 如果是ATK-MO1218 UART */
    {
        ATK_MO1218_UART_TX_GPIO_CLK_ENABLE(); /* 使能UART TX引脚时钟 */
        ATK_MO1218_UART_RX_GPIO_CLK_ENABLE(); /* 使能UART RX引脚时钟 */
        ATK_MO1218_UART_CLK_ENABLE();         /* 使能UART时钟 */

        gpio_init_struct.Pin = ATK_MO1218_UART_TX_GPIO_PIN;             /* UART TX引脚 */
        gpio_init_struct.Mode = GPIO_MODE_AF_PP;                        /* 复用推挽输出 */
        gpio_init_struct.Pull = GPIO_NOPULL;                            /* 无上下拉 */
        gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;                  /* 高速 */
        gpio_init_struct.Alternate = ATK_MO1218_UART_TX_GPIO_AF;        /* 复用为USART3 */
        HAL_GPIO_Init(ATK_MO1218_UART_TX_GPIO_PORT, &gpio_init_struct); /* 初始化UART TX引脚 */

        gpio_init_struct.Pin = ATK_MO1218_UART_RX_GPIO_PIN;             /* UART RX引脚 */
        gpio_init_struct.Mode = GPIO_MODE_AF_PP;                        /* 复用推挽输出 */
        gpio_init_struct.Pull = GPIO_NOPULL;                            /* 无上下拉 */
        gpio_init_struct.Speed = GPIO_SPEED_FREQ_HIGH;                  /* 高速 */
        gpio_init_struct.Alternate = ATK_MO1218_UART_RX_GPIO_AF;        /* 复用为USART3 */
        HAL_GPIO_Init(ATK_MO1218_UART_RX_GPIO_PORT, &gpio_init_struct); /* 初始化UART RX引脚 */

        HAL_NVIC_SetPriority(ATK_MO1218_UART_IRQn, 0, 0); /* 抢占优先级0，子优先级0 */
        HAL_NVIC_EnableIRQ(ATK_MO1218_UART_IRQn);         /* 使能UART中断通道 */

        __HAL_UART_ENABLE_IT(huart, UART_IT_RXNE); /* 使能UART接收中断 */
        __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE); /* 使能UART总线空闲中断 */
    }
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if (huart->Instance == UART4) // 如果是串口1，进行串口1 MSP初始化
    {
        __HAL_RCC_UART4_CLK_ENABLE();

        __HAL_RCC_GPIOA_CLK_ENABLE();

        GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF8_UART4;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
        __HAL_UART_DISABLE_IT(huart, UART_IT_TC);

        __HAL_UART_ENABLE_IT(huart, UART_IT_RXNE); // 开启接收中断
        HAL_NVIC_EnableIRQ(UART4_IRQn);            // 使能USART1中断通道
        HAL_NVIC_SetPriority(UART4_IRQn, 0, 3);    // 抢占优先级3，子优先级3
    }
    if (huart->Instance == USART2) // 如果是串口1，进行串口1 MSP初始化
    {
        __HAL_RCC_GPIOA_CLK_ENABLE();  // 使能GPIOA时钟
        __HAL_RCC_USART2_CLK_ENABLE(); // 使能USART1时钟

        GPIO_Initure.Pin = GPIO_PIN_2;            // PA9
        GPIO_Initure.Mode = GPIO_MODE_AF_PP;      // 复用推挽输出
        GPIO_Initure.Pull = GPIO_PULLUP;          // 上拉
        GPIO_Initure.Speed = GPIO_SPEED_FAST;     // 高速
        GPIO_Initure.Alternate = GPIO_AF7_USART2; // 复用为USART1
        HAL_GPIO_Init(GPIOA, &GPIO_Initure);      // 初始化PA9

        GPIO_Initure.Pin = GPIO_PIN_3;       // PA10
        HAL_GPIO_Init(GPIOA, &GPIO_Initure); // 初始化PA10
        __HAL_UART_DISABLE_IT(huart, UART_IT_TC);

        __HAL_UART_ENABLE_IT(huart, UART_IT_RXNE); // 开启接收中断
        HAL_NVIC_EnableIRQ(USART2_IRQn);           // 使能USART1中断通道
        HAL_NVIC_SetPriority(USART2_IRQn, 3, 3);   // 抢占优先级3，子优先级3
    }
}

////串口1中断服务程序
// void USART1_IRQHandler(void)
//{
//	static u8 Res2;
//		if((__HAL_UART_GET_FLAG(&UART1_Handler,UART_FLAG_RXNE)!=RESET))  //接收中断(接收到的数据必须是0x0d 0x0a结尾)
//	{
//

//        HAL_UART_Receive(&UART1_Handler,&Res2,1,1000);
//				queue_push(Res2);

//					u16 size = queue_find_cmd(cmd_buffer,CMD_MAX_SIZE);                              //从缓冲区中获取一条指令

//        if(size>0&&cmd_buffer[1]!=0x07)                                              //接收到指令 ，及判断是否为开机提示
//        {
//						//printf("size:%d\r\n",size);
//						//HAL_NVIC_DisableIRQ(USART1_IRQn);
//            ProcessMessageUart1(cmd_buffer, size);                             //指令处理
//						//HAL_NVIC_EnableIRQ(USART1_IRQn);
//						//HAL_UART_Transmit(&UART2_Handler,(uint8_t*)cmd_buffer,size,1000);	//发送接收到的数据
//						//while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
//        }
//
//	}
//	HAL_UART_IRQHandler(&UART1_Handler);
////	u32 timeout=0;
////	u32 maxDelay=0x1FFFF;
////#if SYSTEM_SUPPORT_OS	 	//使用OS
////	OSIntEnter();
////#endif
////
////	HAL_UART_IRQHandler(&UART1_Handler);	//调用HAL库中断处理公用函数
////
////	timeout=0;
////    while (HAL_UART_GetState(&UART1_Handler) != HAL_UART_STATE_READY)//等待就绪
////	{
////	 timeout++;////超时处理
////     if(timeout>maxDelay) break;
////	}
////
////	timeout=0;
////	while(HAL_UART_Receive_IT(&UART1_Handler, (u8 *)aRxBuffer, RXBUFFERSIZE) != HAL_OK)//一次处理完成之后，重新开启中断并设置RxXferCount为1
////	{
////	 timeout++; //超时处理
////	 if(timeout>maxDelay) break;
////	}
////#if SYSTEM_SUPPORT_OS	 	//使用OS
////	OSIntExit();
////#endif
//}
// 全局变量定义
uint8_t uart1_rx_byte;
uint32_t uart1_error_count = 0;

// USART1 中断处理函数：检查错误标志并交由 HAL 处理 RX 完成事件
void USART1_IRQHandler(void)
{
    // 1. 优先处理所有错误标志（必须放在最前面）
    if (__HAL_UART_GET_FLAG(&UART1_Handler, UART_FLAG_ORE) ||
        __HAL_UART_GET_FLAG(&UART1_Handler, UART_FLAG_FE) ||
        __HAL_UART_GET_FLAG(&UART1_Handler, UART_FLAG_PE) ||
        __HAL_UART_GET_FLAG(&UART1_Handler, UART_FLAG_NE))
    {
        // 清除所有错误标志
        __HAL_UART_CLEAR_OREFLAG(&UART1_Handler);
        __HAL_UART_CLEAR_FEFLAG(&UART1_Handler);
        __HAL_UART_CLEAR_PEFLAG(&UART1_Handler);
        __HAL_UART_CLEAR_NEFLAG(&UART1_Handler);

        // 记录错误次数
        uart1_error_count++;

        // 重新启动接收
        HAL_UART_Receive_IT(&UART1_Handler, &uart1_rx_byte, 1);

        // 错误处理完成，直接返回
        return;
    }

    // 2. 调用HAL库中断处理函数（会自动清除RXNE标志）
    HAL_UART_IRQHandler(&UART1_Handler);
}

// 串口接收完成回调函数
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &UART1_Handler)
    {
        __HAL_UART_DISABLE_IT(&UART1_Handler, UART_IT_RXNE);
        // 只做一件事：将接收到的字节存入队列
        queue_push(uart1_rx_byte);
        u16 size = queue_find_cmd(cmd_buffer, CMD_MAX_SIZE);

        if (size > 0 && cmd_buffer[1] != 0x07)
        {
            ProcessMessageUart1(cmd_buffer, size);
        }
        // 立即重新启动下一次接收（关键！）
        HAL_UART_Receive_IT(&UART1_Handler, &uart1_rx_byte, 1);
    }
}

// USART 命令解析状态机及接收数据相关状态变量
// state: 串口帧解析状态机当前状态
u16 state = 0;
// lencount: 当前已接收入缓冲区的字节数
static u16 lencount = 0;
// freceive: 当一个完整帧已接收完成后由中断置位
u8 freceive = 0;
// _data_len/_data_cnt: 当前帧的有效数据长度和已接收计数
u16 _data_len = 0;
u16 _data_cnt = 0;

// 共享系数数组，外部代码可能会读写该值
extern double coe[5];

// 发送缓冲区：系数包、AD 数据包、密码校验应答包
static u8 sendcoe[100];
static u8 sendAD[405];
//static u8 sendpw[7] = {0xfd, 0x15, 0x00, 0x02, 0x00, 0x00, 0xff};

// 将浮点数转换为科学计数法字符串表示
// @param number 要转换的浮点值
// @param buffer 输出字符串缓冲区
// @param bufferSize 缓冲区大小，防止写溢出
void convertToScientificNotation(float number, char *buffer, int bufferSize)
{
    // 使用 "%e" 格式符转换为科学计数法
    snprintf(buffer, bufferSize, "%.15e", number); // 保留15位有效数字
}

// 将科学记数法字符串拆分为尾数和指数部分
// sciStr 形如 1.234500e+06
// mantissa 返回尾数，exponent 返回指数值
void splitScientificNotation(const char *sciStr, float *mantissa, int *exponent)
{
    char *endPtr;
    *mantissa = (float)strtod(sciStr, &endPtr); // 解析尾数

    // 检查剩余部分是否为指数
    if (*endPtr == 'e' || *endPtr == 'E')
    {
        *exponent = (int)strtol(endPtr + 1, NULL, 10); // 解析指数
    }
    else
    {
        *exponent = 0; // 无指数部分
    }
}
// 将带有指数形式的字符串拆分为基数和指数，支持形如 1.23e+04
// @param input 输入字符串
// @param base 输出基数部分
// @param exponent 输出指数值
// @return 0 成功，-1 失败
int splitAndConvertExponential(const char *input, double *base, int *exponent)
{
    if (input == NULL || base == NULL || exponent == NULL)
    {
        return -1; // 输入参数无效
    }

    // 查找 'e' 的位置
    const char *ePos = strchr(input, 'e');
    if (ePos == NULL)
    {
        // 没有 'e'，整个字符串作为基数，指数为0
        *base = atof(input);
        *exponent = 0;
        return 0;
    }

    // 拆分基数部分（e之前）
    char baseStr[50];
    size_t baseLen = ePos - input;
    if (baseLen >= sizeof(baseStr))
    {
        return -1; // 基数部分过长
    }
    strncpy(baseStr, input, baseLen);
    baseStr[baseLen] = '\0'; // 添加结束符

    // 拆分指数部分（e之后）
    char expStr[20];
    strncpy(expStr, ePos + 1, sizeof(expStr) - 1);
    expStr[sizeof(expStr) - 1] = '\0'; // 确保结束符

    // 转换为对应的类型
    *base = atof(baseStr);    // 字符串转double
    *exponent = atoi(expStr); // 字符串转int

    return 0; // 成功
}
// 将 32 位整数拆分为 4 字节数组，网络字节序（大端）
// @param num 待拆分的32位数
// @param bytes 输出4字节数组，按高字节到低字节存储
void splitToBytesBitwise(uint32_t num, uint8_t bytes[4])
{
    bytes[0] = (num >> 24) & 0xFF;
    bytes[1] = (num >> 16) & 0xFF;
    bytes[2] = (num >> 8) & 0xFF;
    bytes[3] = (num >> 0) & 0xFF;
}

// 将 double 按内存字节顺序复制到字节数组
// @param value 待转换的 double 值
// @param byte_array 输出字节数组，需至少8字节长度
void double_to_bytes_ptr(double value, u8 *byte_array)
{
    // 将double指针转换为uint8_t指针，然后逐个复制字节
    uint8_t *ptr = (u8 *)&value;
    for (int i = 0; i < 8; i++)
    {
        byte_array[i] = ptr[i];
    }
}

// 构造并发送系数数据包，同时读取 Flash 中保存的 AD 数据\n// @param coe1 4 个 double 型系数数组\n
void sendcoedef(double *coe1)
{
    sendcoe[0] = 0xfd;
    sendcoe[1] = 0x11;
    sendcoe[2] = 0x00;
    sendcoe[3] = 0x20;
    for (int i = 0; i < 4; i++)
    {
        // sendcoe[4+i*8]=coe[i];
        double_to_bytes_ptr(coe[i], sendcoe + 4 + i * 8);
    }

    sendcoe[0x20 + 4] = 0xff;
    //	HAL_UART_Transmit(&UART2_Handler,(uint8_t*)sendcoe,0x20+5,1000);	//发送接收到的数据
    //	while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
    delay_ms(100);

    W25QXX_Read(sendAD, 1000, 405);
    sendAD[0] = 0xfd;
    //	HAL_UART_Transmit(&UART2_Handler,(uint8_t*)sendAD,405,1000);	//发送接收到的数据
    //	while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
    delay_ms(100);
    //	CDC_Transmit_FS((uint8_t*)sendcoe,0x1c+5);
}
// 将 8 字节数组直接解释为 double 值（按本机字节顺序）
// 注意：该实现依赖于本机的字节序，与网络字节序不一致
double bytes_to_double_ptr(uint8_t *bytes)
{
    return *(double *)bytes;
}

// 用于多项式拟合的数据点缓存
// xvalue/yvalue 存储输入输出坐标点
double xvalue[25] = {0};
double yvalue[25] = {0};
extern int ftimer;
//static u8 sendsuccess[7] = {0xfd, 0x0a, 0x00, 0x02, 0x00, 0xff, 0xff};

u16 testcount = 0;
extern u8 flagpw;
extern int nowdr;

// 处理已接收完整协议帧的数据，分发不同功能码
// 本函数依赖全局变量 USART_RX_BUF 与 freceive
void process(void)
{
    if (freceive)
    {
        // 注意：USART_RX_BUF 已由 USART2_IRQHandler 按字节组装
        // 帧结构假定为: 0xfc + cmd + len_hi + len_lo + data... + checksum

        // 功能码位于第二个字节
        u8 cmd = USART_RX_BUF[1];

        if (cmd == 0x11)
        {
            // 请求发送当前系数与 Flash 中保存的 AD 数据
            sendcoedef(coe);
        }
        else if (cmd == 0x12)
        {
            // 接收 11 组 (x, y) 数据点并进行三次多项式拟合
            for (int i = 0; i < 11; i++)
            {
                double x = (USART_RX_BUF[4 + 8 * i] << 24) + (USART_RX_BUF[5 + 8 * i] << 16) + (USART_RX_BUF[6 + 8 * i] << 8) + (USART_RX_BUF[7 + 8 * i] << 0);
                double y = (USART_RX_BUF[8 + 8 * i] << 24) + (USART_RX_BUF[9 + 8 * i] << 16) + (USART_RX_BUF[10 + 8 * i] << 8) + (USART_RX_BUF[11 + 8 * i] << 0);
                xvalue[i] = x;
                yvalue[i] = y;
                //				USB_Printf("%d %f %f\r\n",i,x,y);
                //				delay_ms(100);
            }

            int n = sizeof(xvalue) / sizeof(xvalue[0]);
            //			USB_Printf("%d\r\n",n);
            //			delay_ms(100);
            int *output_indices;
            int output_size = get_non_zero_indices((double *)xvalue, n, &output_indices);
            if (output_size < 3)
            {
                // 有效采样点不足，无法拟合
                return;
            }

            double xvalue2[output_size];
            double yvalue2[output_size];
            for (int i = 0; i < output_size; i++)
            {
                // printf("nonzero:%d\r\n",output_indices[i]);
                xvalue2[i] = xvalue[output_indices[i]];
                yvalue2[i] = yvalue[output_indices[i]];
                //				USB_Printf("%d %f %f\r\n",i,xvalue2[i],yvalue2[i]);
                //				delay_ms(100);
            }

            int degree = 3;              // 拟合多项式阶数
            double coeffs[10 + 1] = {0}; // 存储拟合系数

            /*
            for(int i=0;i<output_size;i++){
                printf("x%d:%f,y%d:%f\r\n",i,xvalue2[i],i,yvalue2[i]);
            }
            */
            polynomialFit(output_size, xvalue2, yvalue2, degree, coeffs);
            sendcoedef(coeffs);
        }
        else if (cmd == 0x13)
        {
            //                    for (int i = 0; i < 4; i++) {
            //                        int exp=0;
            //                        if(USART_RX_BUF[10+i*7]==1){
            //                            exp = USART_RX_BUF[9+i*7]-5;
            //                        }else{
            //                            exp = -USART_RX_BUF[9+i*7]-5;
            //                        }
            //						//USB_Printf("%d\r\n",exp);
            //						delay_ms(100);
            //                        int i1 = (USART_RX_BUF[4 + i * 7] << 24) + (USART_RX_BUF[5 + i * 7] << 16) + (USART_RX_BUF[6 + i * 7] << 8) + (USART_RX_BUF[7 + i * 7]);
            //
            //                        double coe1=0;
            //                        if(USART_RX_BUF[8+i*7]==1) {
            //                            coe1 = i1 ;
            //                        }else{
            //                            coe1 = -i1 ;
            //                        }
            //						//USB_Printf("%.10f\r\n",coe1);
            //                        coe[i]=coe1*pow(10,exp);
            //						//USB_Printf("%.20f\r\n",coe[i]);
            //						//delay_ms(100);
            //                    }

            // 接收 4 个 double 系数并保存到当前系数、屏幕和 Flash ???哪里来的信息???
            for (int i = 0; i < 4; i++)
            {
                coe[i] = bytes_to_double_ptr(USART_RX_BUF + 8 * i + 4);
            }
            // CDC_Transmit_FS((uint8_t*)USART_RX_BUF,37);
            // delay_ms(100);

            SetTextFloat(10, 29, coe[0], 5, 1);
            SetTextFloat(10, 30, coe[1], 5, 1);
            SetTextFloat(10, 31, coe[2], 5, 1);
            SetTextFloat(10, 32, coe[3], 5, 1);

            // pscreencount=0;
            PCout(0) = 1;
            W25QXX_Write((u8 *)coe, 0, 40);
            // W25QXX_Write((u8*)USART_RX_BUF+4,0,32);
            // HAL_UART_Transmit(&UART2_Handler,(uint8_t*)sendsuccess,7,1000);	//发送接收到的数据
            // while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
            // delay_ms(100);
            // HAL_UART_Transmit(&UART2_Handler,(uint8_t*)sendsuccess,7,1000);	//发送接收到的数据
            // while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
            // WriteUserFlash(0,40,(unsigned char *) coe);
            // CDC_Transmit_FS((uint8_t*)coe,40);
            // delay_ms(100);
            // ReadUserFlash(0,40);
        }
        else if (cmd == 0x14)
        {
            // 将整个数据帧写入 Flash，并通过 USB 发送回 PC
            W25QXX_Write((u8 *)USART_RX_BUF, 1000, 405);
            CDC_Transmit_FS((uint8_t *)USART_RX_BUF, 405);
            delay_ms(100);
        }
        else if (cmd == 0x15)
        {
            // 口令验证：提取 32 位数值并与当前密码进行比较
            int num = USART_RX_BUF[4] * 256 * 256 * 256 + USART_RX_BUF[5] * 256 * 256 + USART_RX_BUF[6] * 256 + USART_RX_BUF[7];
            if (num == nowdr && flagpw == 1)
            {
                //sendpw[5] = 1;
            }
            else
            {
                //sendpw[5] = 0;
            }
        }

        freceive = 0;
        ftimer = 1;
        startTimer();
    }
}

// 解析串口协议帧的字节流状态机，将数据组装到 USART_RX_BUF2
void DT_Commad_Receive_Prepare(u8 data)
{
    /* 接收状态 */
    static u8 state = 0;

    /* 帧头1：接收第一个字节并判断是否为 0xFC */
    if (state == 0 && data == 0xfc)
    {
        state = 1;
        USART_RX_BUF2[0] = data;
    }
    /* 功能字 */
    else if (state == 1 && data < 0xFF)
    {
        state = 2;
        USART_RX_BUF2[1] = data;
    }
    /* 长度1 */
    else if (state == 2 && data < 0xFF)
    {
        state = 3;
        USART_RX_BUF2[2] = data;
        _data_len = (u16)data << 8;
    }
    /* 长度2 */
    else if (state == 3 && data < 0xFF)
    {
        state = 4;
        USART_RX_BUF2[3] = data;
        _data_len = _data_len | (u16)(data);
        _data_cnt = 0;
    }
    /* 接收数据组*/
    else if (state == 4 && _data_len > 0)
    {
        _data_len--;
        USART_RX_BUF2[4 + _data_cnt++] = data;
        if (_data_len == 0)
            state = 5;
    }
    /* 校验累加和 */
    else if (state == 5)
    {
        state = 0;
        USART_RX_BUF2[4 + _data_cnt] = data;
        freceive = 1;
    }
    /* 若有错误重新等待接收帧头 */
    else
        state = 0;
}
// UART2 应答数据包模板，用于确认已经接收到并处理完数据帧
static u8 sendsuccess2[7] = {0xfd, 0x0a, 0x00, 0x02, 0x00, 0xff, 0xff};

// USART2 中断服务程序：按字节解析串口帧并在帧完整后调用 process()
void USART2_IRQHandler(void)
{
    static u8 res;

    if (__HAL_UART_GET_FLAG(&UART2_Handler, UART_FLAG_RXNE) != RESET)
    {
        HAL_UART_Receive(&UART2_Handler, &res, 1, 1000);

        if (res == 0xfc)
        {
            state = 1;
            lencount = 0;
        }
        else if (state == 1)
        {
            state = 2;
            //					if(res==0x11)
            //					{
            //						state=2;
            //					}
            //					if(res==0x12)
            //					{
            //						state=2;
            //					}
            //					if(res==0x13)
            //					{
            //						state=2;
            //					}
        }
        else if (state == 2)
        {

            _data_len = res * 256;
            state = 3;
        }
        else if (state == 3)
        {

            _data_len += res;
            state = 4;
        }
        USART_RX_BUF[lencount++] = res;
        if (lencount >= _data_len + 5)
        {
            freceive = 1;
            // HAL_NVIC_DisableIRQ(USART1_IRQn);
            process();
            // HAL_NVIC_EnableIRQ(USART1_IRQn);
            lencount = 0;
            state = 0;
            HAL_UART_Transmit(&UART2_Handler, (uint8_t *)sendsuccess2, 7, 1000); // 发送接收到的数据
            while (__HAL_UART_GET_FLAG(&UART2_Handler, UART_FLAG_TC) != SET)
                ;
        }
    }
    HAL_UART_IRQHandler(&UART2_Handler);
}

// 串口1中断服务程序
// void USART2_IRQHandler(void)
//{
//
//		if((__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_RXNE)!=RESET))  //接收中断(接收到的数据必须是0x0d 0x0a结尾)
//	{
//         HAL_UART_Receive(&UART2_Handler,&res,1,1000);
//		//DT_Commad_Receive_Prepare(res);
//  		 		if((USART_RX_STA&0x8000)==0)//接收未完成
//		{
//			if(USART_RX_STA&0x4000)//接收到了0x0d
//			{
//				if(res!=0x0a)USART_RX_STA=0;//接收错误,重新开始
//				else USART_RX_STA|=0x8000;	//接收完成了
//			}
//			else //还没收到0X0D
//			{
//				if(res==0x0d)USART_RX_STA|=0x4000;
//				else
//				{
//					USART_RX_BUF[USART_RX_STA&0X3FFF]=res ;
//					USART_RX_STA++;
//					if(USART_RX_STA>(USART_REC_LEN-1))USART_RX_STA=0;//接收数据错误,重新开始接收
//				}
//			}
//		}
//	}
//	HAL_UART_IRQHandler(&UART2_Handler);
// }

#endif

void SendChar(u8 t)
{
    HAL_UART_Transmit(&UART1_Handler, &t, 1, 1000); // 发送接收到的数据
    while (__HAL_UART_GET_FLAG(&UART1_Handler, UART_FLAG_TC) != SET)
        ;
    //	HAL_UART_Transmit_DMA(&UART1_Handler,&t,1);
}
/*下面代码我们直接把中断控制逻辑写在中断服务函数内部。
 说明：采用HAL库处理逻辑，效率不高。*/
/*


//串口1中断服务程序
void USART1_IRQHandler(void)
{
    u8 Res;
#if SYSTEM_SUPPORT_OS	 	//使用OS
    OSIntEnter();
#endif
    if((__HAL_UART_GET_FLAG(&UART1_Handler,UART_FLAG_RXNE)!=RESET))  //接收中断(接收到的数据必须是0x0d 0x0a结尾)
    {
        HAL_UART_Receive(&UART1_Handler,&Res,1,1000);
        if((USART_RX_STA&0x8000)==0)//接收未完成
        {
            if(USART_RX_STA&0x4000)//接收到了0x0d
            {
                if(Res!=0x0a)USART_RX_STA=0;//接收错误,重新开始
                else USART_RX_STA|=0x8000;	//接收完成了
            }
            else //还没收到0X0D
            {
                if(Res==0x0d)USART_RX_STA|=0x4000;
                else
                {
                    USART_RX_BUF[USART_RX_STA&0X3FFF]=Res ;
                    USART_RX_STA++;
                    if(USART_RX_STA>(USART_REC_LEN-1))USART_RX_STA=0;//接收数据错误,重新开始接收
                }
            }
        }
    }
    HAL_UART_IRQHandler(&UART1_Handler);
#if SYSTEM_SUPPORT_OS	 	//使用OS
    OSIntExit();
#endif
}
#endif
*/
