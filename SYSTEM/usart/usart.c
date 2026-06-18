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
//如果使用os,则包括下面的头文件即可.
#if SYSTEM_SUPPORT_OS
#include "includes.h"					//os 使用	  
#endif
//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK STM32F429开发板
//串口1初始化		   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//修改日期:2015/9/7
//版本：V1.5
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2009-2019
//All rights reserved
//********************************************************************************
//V1.0修改说明 
////////////////////////////////////////////////////////////////////////////////// 	  
//加入以下代码,支持printf函数,而不需要选择use MicroLIB	  
//#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)	
#if 1
#pragma import(__use_no_semihosting)             
//标准库需要的支持函数                 
struct __FILE 
{ 
	int handle; 
}; 

FILE __stdout;       
//定义_sys_exit()以避免使用半主机模式    
void _sys_exit(int x) 
{ 
	x = x; 
} 
//重定义fputc函数 
int fputc(int ch, FILE *f)
{ 	
	while((USART2->SR&0X40)==0);//循环发送,直到发送完毕   
	USART2->DR = (u8) ch;    
//CDC_Transmit_FS(ch,1);  
	return ch;
}
#endif


#if EN_USART1_RX   //如果使能了接收
//串口1中断服务程序
//注意,读取USARTx->SR能避免莫名其妙的错误   	
u8 USART_RX_BUF[500];     //接收缓冲,最大USART_REC_LEN个字节.
u8 USART_RX_BUF2[500];
//接收状态
//bit15，	接收完成标志
//bit14，	接收到0x0d
//bit13~0，	接收到的有效字节数目
u16 USART_RX_STA=0;       //接收状态标记	

u8 aRxBuffer[RXBUFFERSIZE];//HAL库使用的串口接收缓冲
UART_HandleTypeDef UART1_Handler; //UART句柄
UART_HandleTypeDef UART2_Handler; //UART句柄


//初始化IO 串口1 
//bound:波特率
void uart_init(u32 bound)
{	
	//UART 初始化设置
	UART1_Handler.Instance=USART1;					    //USART1
	UART1_Handler.Init.BaudRate=bound;				    //波特率
	UART1_Handler.Init.WordLength=UART_WORDLENGTH_8B;   //字长为8位数据格式
	UART1_Handler.Init.StopBits=UART_STOPBITS_1;	    //一个停止位
	UART1_Handler.Init.Parity=UART_PARITY_NONE;		    //无奇偶校验位
	UART1_Handler.Init.HwFlowCtl=UART_HWCONTROL_NONE;   //无硬件流控
	UART1_Handler.Init.Mode=UART_MODE_TX_RX;		    //收发模式
	HAL_UART_Init(&UART1_Handler);					    //HAL_UART_Init()会使能UART1
	
	HAL_UART_Receive_IT(&UART1_Handler, (u8 *)aRxBuffer, RXBUFFERSIZE);//该函数会开启接收中断：标志位UART_IT_RXNE，并且设置接收缓冲以及接收缓冲接收最大数据量
  
}
void uart2_init(u32 bound)
{	
	//UART 初始化设置
	UART2_Handler.Instance=USART2;					    //USART1
	UART2_Handler.Init.BaudRate=bound;				    //波特率
	UART2_Handler.Init.WordLength=UART_WORDLENGTH_8B;   //字长为8位数据格式
	UART2_Handler.Init.StopBits=UART_STOPBITS_1;	    //一个停止位
	UART2_Handler.Init.Parity=UART_PARITY_NONE;		    //无奇偶校验位
	UART2_Handler.Init.HwFlowCtl=UART_HWCONTROL_NONE;   //无硬件流控
	UART2_Handler.Init.Mode=UART_MODE_TX_RX;		    //收发模式

	HAL_UART_Init(&UART2_Handler);					    //HAL_UART_Init()会使能UART1
	
	//HAL_UART_Receive_IT(&UART1_Handler, (u8 *)aRxBuffer, RXBUFFERSIZE);//该函数会开启接收中断：标志位UART_IT_RXNE，并且设置接收缓冲以及接收缓冲接收最大数据量
  
}
//UART底层初始化，时钟使能，引脚配置，中断配置
//此函数会被HAL_UART_Init()调用
//huart:串口句柄

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    //GPIO端口设置
	GPIO_InitTypeDef GPIO_Initure;
	GPIO_InitTypeDef gpio_init_struct;
	if(huart->Instance==USART1)//如果是串口1，进行串口1 MSP初始化
	{
		__HAL_RCC_GPIOA_CLK_ENABLE();			//使能GPIOA时钟
		__HAL_RCC_USART1_CLK_ENABLE();			//使能USART1时钟
	
		GPIO_Initure.Pin=GPIO_PIN_9;			//PA9
		GPIO_Initure.Mode=GPIO_MODE_AF_PP;		//复用推挽输出
		GPIO_Initure.Pull=GPIO_PULLUP;			//上拉
		GPIO_Initure.Speed=GPIO_SPEED_FAST;		//高速
		GPIO_Initure.Alternate=GPIO_AF7_USART1;	//复用为USART1
		HAL_GPIO_Init(GPIOA,&GPIO_Initure);	   	//初始化PA9

		GPIO_Initure.Pin=GPIO_PIN_10;			//PA10
		HAL_GPIO_Init(GPIOA,&GPIO_Initure);	   	//初始化PA10
		__HAL_UART_DISABLE_IT(huart,UART_IT_TC);

		__HAL_UART_ENABLE_IT(huart,UART_IT_RXNE);		//开启接收中断
		HAL_NVIC_EnableIRQ(USART1_IRQn);		//使能USART1中断通道
		HAL_NVIC_SetPriority(USART1_IRQn,1,2);	//抢占优先级3，子优先级3
		HAL_UART_Receive_IT(&UART1_Handler, (u8 *)aRxBuffer, 1);

	}
    else if (huart->Instance == ATK_MO1218_UART_INTERFACE)                  /* 如果是ATK-MO1218 UART */
    {
        ATK_MO1218_UART_TX_GPIO_CLK_ENABLE();                               /* 使能UART TX引脚时钟 */
        ATK_MO1218_UART_RX_GPIO_CLK_ENABLE();                               /* 使能UART RX引脚时钟 */
        ATK_MO1218_UART_CLK_ENABLE();                                       /* 使能UART时钟 */
        
        gpio_init_struct.Pin        = ATK_MO1218_UART_TX_GPIO_PIN;          /* UART TX引脚 */
        gpio_init_struct.Mode       = GPIO_MODE_AF_PP;                      /* 复用推挽输出 */
        gpio_init_struct.Pull       = GPIO_NOPULL;                          /* 无上下拉 */
        gpio_init_struct.Speed      = GPIO_SPEED_FREQ_HIGH;                 /* 高速 */
        gpio_init_struct.Alternate  = ATK_MO1218_UART_TX_GPIO_AF;           /* 复用为USART3 */
        HAL_GPIO_Init(ATK_MO1218_UART_TX_GPIO_PORT, &gpio_init_struct);     /* 初始化UART TX引脚 */
        
        gpio_init_struct.Pin        = ATK_MO1218_UART_RX_GPIO_PIN;          /* UART RX引脚 */
        gpio_init_struct.Mode       = GPIO_MODE_AF_PP;                      /* 复用推挽输出 */
        gpio_init_struct.Pull       = GPIO_NOPULL;                          /* 无上下拉 */
        gpio_init_struct.Speed      = GPIO_SPEED_FREQ_HIGH;                 /* 高速 */
        gpio_init_struct.Alternate  = ATK_MO1218_UART_RX_GPIO_AF;           /* 复用为USART3 */
        HAL_GPIO_Init(ATK_MO1218_UART_RX_GPIO_PORT, &gpio_init_struct);     /* 初始化UART RX引脚 */
        
        HAL_NVIC_SetPriority(ATK_MO1218_UART_IRQn, 0, 0);                   /* 抢占优先级0，子优先级0 */
        HAL_NVIC_EnableIRQ(ATK_MO1218_UART_IRQn);                           /* 使能UART中断通道 */
        
        __HAL_UART_ENABLE_IT(huart, UART_IT_RXNE);                          /* 使能UART接收中断 */
        __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);                          /* 使能UART总线空闲中断 */
    }
			GPIO_InitTypeDef GPIO_InitStruct = {0};
		if(huart->Instance==UART4)//如果是串口1，进行串口1 MSP初始化
	{
    __HAL_RCC_UART4_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
	
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
				__HAL_UART_DISABLE_IT(huart,UART_IT_TC);

		__HAL_UART_ENABLE_IT(huart,UART_IT_RXNE);		//开启接收中断
		HAL_NVIC_EnableIRQ(UART4_IRQn);				//使能USART1中断通道
		HAL_NVIC_SetPriority(UART4_IRQn,0,3);			//抢占优先级3，子优先级3
	
	}
		if(huart->Instance==USART2)//如果是串口1，进行串口1 MSP初始化
	{
		__HAL_RCC_GPIOA_CLK_ENABLE();			//使能GPIOA时钟
		__HAL_RCC_USART2_CLK_ENABLE();			//使能USART1时钟
	
		GPIO_Initure.Pin=GPIO_PIN_2;			//PA9
		GPIO_Initure.Mode=GPIO_MODE_AF_PP;		//复用推挽输出
		GPIO_Initure.Pull=GPIO_PULLUP;			//上拉
		GPIO_Initure.Speed=GPIO_SPEED_FAST;		//高速
		GPIO_Initure.Alternate=GPIO_AF7_USART2;	//复用为USART1
		HAL_GPIO_Init(GPIOA,&GPIO_Initure);	   	//初始化PA9

		GPIO_Initure.Pin=GPIO_PIN_3;			//PA10
		HAL_GPIO_Init(GPIOA,&GPIO_Initure);	   	//初始化PA10
		__HAL_UART_DISABLE_IT(huart,UART_IT_TC);

		__HAL_UART_ENABLE_IT(huart,UART_IT_RXNE);		//开启接收中断
		HAL_NVIC_EnableIRQ(USART2_IRQn);		//使能USART1中断通道
		HAL_NVIC_SetPriority(USART2_IRQn,3,3);	//抢占优先级3，子优先级3

	}
}


 
////串口1中断服务程序
//void USART1_IRQHandler(void)                	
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
//            ProcessMessage2(cmd_buffer, size);                             //指令处理  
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

// 串口1中断服务程序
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
            ProcessMessage2(cmd_buffer, size);
        }
        // 立即重新启动下一次接收（关键！）
        HAL_UART_Receive_IT(&UART1_Handler, &uart1_rx_byte, 1);
    }
}
u16 state=0;
static u16 lencount=0;
u8 freceive=0;
u16 _data_len = 0;
u16 _data_cnt = 0;
extern double coe[5];
static u8 sendcoe[100];
static u8 sendAD[405];
static u8 sendpw[7]={0xfd,0x15,0x00,0x02,0x00,0x00,0xff};
void convertToScientificNotation(float number, char* buffer, int bufferSize) {
    // 使用 "%e" 格式符转换为科学计数法
    snprintf(buffer, bufferSize, "%.15e", number); // 保留6位小数
}

void splitScientificNotation(const char* sciStr, float* mantissa, int* exponent) {
    char* endPtr;
    *mantissa = (float)strtod(sciStr, &endPtr); // 解析尾数

    // 检查剩余部分是否为指数
    if (*endPtr == 'e' || *endPtr == 'E') {
        *exponent = (int)strtol(endPtr + 1, NULL, 10); // 解析指数
    } else {
        *exponent = 0; // 无指数部分
    }
}
int splitAndConvertExponential(const char* input, double* base, int* exponent) {
    if (input == NULL || base == NULL || exponent == NULL) {
        return -1;  // 输入参数无效
    }
    
    // 查找'e'的位置
    const char* ePos = strchr(input, 'e');
    if (ePos == NULL) {
        // 没有'e'，整个字符串作为基数，指数为0
        *base = atof(input);
        *exponent = 0;
        return 0;
    }
    
    // 拆分基数部分（e之前）
    char baseStr[50];
    size_t baseLen = ePos - input;
    if (baseLen >= sizeof(baseStr)) {
        return -1;  // 基数部分过长
    }
    strncpy(baseStr, input, baseLen);
    baseStr[baseLen] = '\0';  // 添加结束符
    
    // 拆分指数部分（e之后）
    char expStr[20];
    strncpy(expStr, ePos + 1, sizeof(expStr) - 1);
    expStr[sizeof(expStr) - 1] = '\0';  // 确保结束符
    
    // 转换为对应的类型
    *base = atof(baseStr);       // 字符串转double
    *exponent = atoi(expStr);    // 字符串转int
    
    return 0;  // 成功
}
void splitToBytesBitwise(uint32_t num, uint8_t bytes[4]) {
    bytes[0] = (num >> 24)  & 0xFF;  
    bytes[1] = (num >> 16)  & 0xFF;
    bytes[2] = (num >> 8) & 0xFF;
    bytes[3] = (num >> 0) & 0xFF;  
}
void double_to_bytes_ptr(double value, u8 *byte_array) {
    // 将double指针转换为uint8_t指针，然后逐个复制字节
    uint8_t *ptr = (u8*)&value;
    for(int i = 0; i < 8; i++) {
        byte_array[i] = ptr[i];
    }
}

void sendcoedef(double *coe1)
{
		sendcoe[0]=0xfd;
		sendcoe[1]=0x11;
		sendcoe[2]=0x00;
		sendcoe[3]=0x20;
					for(int i=0;i<4;i++){
						//sendcoe[4+i*8]=coe[i];
						double_to_bytes_ptr(coe[i], sendcoe+4+i*8);
					}

					sendcoe[0x20+4]=0xff;
//					HAL_UART_Transmit(&UART2_Handler,(uint8_t*)sendcoe,0x20+5,1000);	//发送接收到的数据
//					while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
					delay_ms(100);
					
					W25QXX_Read(sendAD,1000,405);
					sendAD[0]=0xfd;
//					HAL_UART_Transmit(&UART2_Handler,(uint8_t*)sendAD,405,1000);	//发送接收到的数据
//					while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
					delay_ms(100);
//					CDC_Transmit_FS((uint8_t*)sendcoe,0x1c+5);
					
					
}
double bytes_to_double_ptr(uint8_t *bytes) {
    // 确保输入是8字节数组
    return *(double*)bytes;
}
double xvalue[25]={0};
double yvalue[25]={0};
extern int ftimer;
static u8 sendsuccess[7]={0xfd,0x0a,0x00,0x02,0x00,0xff,0xff};
	u16 testcount=0;
extern u8 flagpw;
extern int nowdr;
void process(void)
{
		if(freceive)
			{

				if(USART_RX_BUF[1]==0x11)
				{
						sendcoedef(coe);
						
				}
				else if(USART_RX_BUF[1]==0x12)
				{
					for(int i=0;i<11;i++)
					{
						double x = (USART_RX_BUF[4+8*i]<<24)+(USART_RX_BUF[5+8*i]<<16)+(USART_RX_BUF[6+8*i]<<8)+(USART_RX_BUF[7+8*i]<<0);
						double y = (USART_RX_BUF[8+8*i]<<24)+(USART_RX_BUF[9+8*i]<<16)+(USART_RX_BUF[10+8*i]<<8)+(USART_RX_BUF[11+8*i]<<0);
						xvalue[i]=x;
						yvalue[i]=y;
//						USB_Printf("%d %f %f\r\n",i,x,y);
//						delay_ms(100);
					}
					int n = sizeof(xvalue) / sizeof(xvalue[0]); 
//					USB_Printf("%d\r\n",n);
//						delay_ms(100);
					int *output_indices;
							int output_size;
					output_size = get_non_zero_indices((double *)xvalue, n, &output_indices);
								if(output_size<3){
									return;
								}
							double xvalue2[output_size];
							double yvalue2[output_size];
								for(int i=0;i<output_size;i++)
								{
									//printf("nonzero:%d\r\n",output_indices[i]);
									xvalue2[i]=xvalue[output_indices[i]];
									yvalue2[i]=yvalue[output_indices[i]];
//									USB_Printf("%d %f %f\r\n",i,xvalue2[i],yvalue2[i]);
//									delay_ms(100);
								}
								
							int degree = 3; // 拟合多项式的阶数
							double coeffs[10 + 1] = {0}; // 存储拟合系数的数组
							
							for(int i=0;i<output_size;i++){
								//printf("x%d:%f,y%d:%f\r\n",i,xvalue2[i],i,yvalue2[i]);
							}
							
							// 进行多项式拟合
							polynomialFit(output_size, xvalue2,yvalue2, degree, coeffs);
							//USB_Printf("%f %f %f %f\r\n",coeffs[0],coeffs[1],coeffs[2],coeffs[3]);
							sendcoedef(coeffs);
				}
				else if(USART_RX_BUF[1]==0x13)
				{
					
//                    for (int i = 0; i < 4; i++) {
//                        int exp=0;
//                        if(USART_RX_BUF[10+i*7]==1){
//                            exp = USART_RX_BUF[9+i*7]-5;
//                        }else{
//                            exp = -USART_RX_BUF[9+i*7]-5;
//                        }
//												//USB_Printf("%d\r\n",exp);
//												delay_ms(100);
//                        int i1 = (USART_RX_BUF[4 + i * 7] << 24) + (USART_RX_BUF[5 + i * 7] << 16) + (USART_RX_BUF[6 + i * 7] << 8) + (USART_RX_BUF[7 + i * 7]);
//												
//                        double coe1=0;
//                        if(USART_RX_BUF[8+i*7]==1) {
//                            coe1 = i1 ;
//                        }else{
//                            coe1 = -i1 ;
//                        }
//												//USB_Printf("%.10f\r\n",coe1);
//                        coe[i]=coe1*pow(10,exp);
//												//USB_Printf("%.20f\r\n",coe[i]);
//												//delay_ms(100);
//                    }

										for (int i = 0; i < 4; i++) {
											coe[i]=bytes_to_double_ptr(USART_RX_BUF+8*i+4);
										}
//										CDC_Transmit_FS((uint8_t*)USART_RX_BUF,37);
//										delay_ms(100);
										SetTextFloat(10,29,coe[0],5,1);
										SetTextFloat(10,30,coe[1],5,1);
										SetTextFloat(10,31,coe[2],5,1);
										SetTextFloat(10,32,coe[3],5,1);
										
//										screencount=0;
										PCout(0)=1;
									
										W25QXX_Write((u8*)coe,0,40);
										//W25QXX_Write((u8*)USART_RX_BUF+4,0,32);
										
//										HAL_UART_Transmit(&UART2_Handler,(uint8_t*)sendsuccess,7,1000);	//发送接收到的数据
//										while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
//										delay_ms(100);
//										HAL_UART_Transmit(&UART2_Handler,(uint8_t*)sendsuccess,7,1000);	//发送接收到的数据
//										while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
                    //WriteUserFlash(0,40,(unsigned char *) coe);
										//CDC_Transmit_FS((uint8_t*)coe,40);
										//delay_ms(100);
										//ReadUserFlash(0,40);
					
				}
				else if(USART_RX_BUF[1]==0x14)
				{
						W25QXX_Write((u8*)USART_RX_BUF,1000,405);
						CDC_Transmit_FS((uint8_t*)USART_RX_BUF,405);
						delay_ms(100);
				}
				else if(USART_RX_BUF[1]==0x15)
				{
					int num = USART_RX_BUF[4]*256*256*256+USART_RX_BUF[5]*256*256+USART_RX_BUF[6]*256+USART_RX_BUF[7];
					
					if(num == nowdr&&flagpw==1){
						sendpw[5]=1;
//						HAL_UART_Transmit(&UART2_Handler,(uint8_t*)sendpw,7,1000);	//发送接收到的数据
//						while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
					}else{
						sendpw[5]=0;
//						HAL_UART_Transmit(&UART2_Handler,(uint8_t*)sendpw,7,1000);	//发送接收到的数据
//						while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
					}
				}
			freceive=0;
				ftimer=1;
			startTimer();
			}
}
void DT_Commad_Receive_Prepare(u8 data)
{
	
    /* 数据长度 *//* 数据数组下标 */
    
		
    /* 接收状态 */
    static u8 state = 0;

    /* 帧头1  一个数据帧中第一个数据并且判断是否与宏定义帧头1相等*/        
    if(state==0&&data==0xfc)
    {
        state=1;
        USART_RX_BUF2[0]=data;
    }
    /* 功能字 */
    else if(state==1&&data<0xFF)
    {
        state=2;
        USART_RX_BUF2[1]=data;	
    }
    /* 长度1 */
    else if(state==2&&data<0xFF)
    {
        state = 3;
        USART_RX_BUF2[2]=data;
		_data_len=(u16)data << 8;
    }
	/* 长度2 */
    else if(state==3&&data<0xFF)
    {
        state = 4;
        USART_RX_BUF2[3]=data;
        _data_len = _data_len|(u16)(data);
        _data_cnt = 0;
    }
    /* 接收数据组*/
    else if(state==4&&_data_len>0)
    {
        _data_len--;
        USART_RX_BUF2[4+_data_cnt++]=data;
        if(_data_len==0)
        state = 5;
    }
    /* 校验累加和 */
    else if(state==5)
    {
        state = 0;
        USART_RX_BUF2[4+_data_cnt]=data;
        freceive=1;
    }
    /* 若有错误重新等待接收帧头 */
    else
        state = 0;
}
static u8 sendsuccess2[7]={0xfd,0x0a,0x00,0x02,0x00,0xff,0xff};

void USART2_IRQHandler(void)
{
    static u8 res;
    
    if(__HAL_UART_GET_FLAG(&UART2_Handler, UART_FLAG_RXNE) != RESET)
    {
        HAL_UART_Receive(&UART2_Handler, &res, 1, 1000);
			

        if(res==0xfc)
				{
					state=1;
					lencount=0;
				}
				else if(state==1)
				{
					state=2;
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
				else if(state==2)
				{
					
					_data_len=res*256;
					state=3;
				}
				else if(state==3)
				{
					
					_data_len+=res;
					state=4;
				}
				USART_RX_BUF[lencount++]=res;
				if(lencount>=_data_len+5)
				{
					freceive=1;
					//HAL_NVIC_DisableIRQ(USART1_IRQn);
					process();
					//HAL_NVIC_EnableIRQ(USART1_IRQn);
					lencount=0;
					state=0;
					HAL_UART_Transmit(&UART2_Handler,(uint8_t*)sendsuccess2,7,1000);	//发送接收到的数据
					while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
					
			
				}
				
    }
    HAL_UART_IRQHandler(&UART2_Handler);
}

//串口1中断服务程序
//void USART2_IRQHandler(void)                	
//{ 
//	
//		if((__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_RXNE)!=RESET))  //接收中断(接收到的数据必须是0x0d 0x0a结尾)
//	{
//        HAL_UART_Receive(&UART2_Handler,&res,1,1000);
//		//DT_Commad_Receive_Prepare(res);
// 		 		if((USART_RX_STA&0x8000)==0)//接收未完成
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
//}


#endif



void  SendChar(u8 t)
{
					HAL_UART_Transmit(&UART1_Handler,&t,1,1000);	//发送接收到的数据
				while(__HAL_UART_GET_FLAG(&UART1_Handler,UART_FLAG_TC)!=SET);	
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



