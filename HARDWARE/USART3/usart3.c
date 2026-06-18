#include "delay.h"
#include "usart3.h"
#include "stdarg.h"	 	 
#include "stdio.h"	 	 
#include "string.h"	 
#include "usart.h"
#include "stm32f4xx_hal_tim.h"
//本程序只供学习使用
//ALIENTEK STM32F103ZET6开发板	
//串口接收缓存区 	
u8 USART3_RX_BUF[USART3_MAX_RECV_LEN]; 				//接收缓冲,最大USART3_MAX_RECV_LEN个字节.
u8  USART3_TX_BUF[USART3_MAX_SEND_LEN]; 			//发送缓冲,最大USART3_MAX_SEND_LEN字节

//通过判断接收连续2个字符之间的时间差不大于10ms来决定是不是一次连续的数据.
//如果2个字符接收间隔超过10ms,则认为不是1次连续数据.也就是超过10ms没有接收到
//任何数据,则表示此次接收完毕.
//接收到的数据状态
//[15]:0,没有接收到数据;1,接收到了一批数据.
//[14:0]:接收到的数据长度
u16 USART3_RX_STA=0;   	

UART_HandleTypeDef UART3_Handler;
extern u8 fgetu3;

void USART3_IRQHandler(void)                	
{ 
	u8 Res;

     
	if((__HAL_UART_GET_FLAG(&UART3_Handler,UART_FLAG_RXNE)!=RESET))//接收到数据
	{	 
		HAL_UART_Receive(&UART3_Handler,&Res,1,1000); 

		if(fgetu3==0)
		{
			if(Res==0x55){
				fgetu3=1;
				USART3_RX_STA=0;
				USART3_RX_BUF[USART3_RX_STA++]=Res;
			}
			
		}
		else if(fgetu3==1)
		{
			if(Res==0x50){
				fgetu3=2;
				USART3_RX_BUF[USART3_RX_STA++]=Res;
			}
			
		}
		else if(fgetu3==2)
		{
			USART3_RX_BUF[USART3_RX_STA++]=Res;
			if(USART3_RX_STA>=88){
				fgetu3=3;
			}
		}
		
		
		
		

	}  				 											 
} 


//初始化IO 串口3
//pclk1:PCLK1时钟频率(Mhz)
//bound:波特率	  
void usart3_init(u32 bound)
{  

	//UART 初始化设置
	UART3_Handler.Instance=USART3;					    //USART1
	UART3_Handler.Init.BaudRate=bound;				    //波特率
	UART3_Handler.Init.WordLength=UART_WORDLENGTH_8B;   //字长为8位数据格式
	UART3_Handler.Init.StopBits=UART_STOPBITS_1;	    //一个停止位
	UART3_Handler.Init.Parity=UART_PARITY_NONE;		    //无奇偶校验位
	UART3_Handler.Init.HwFlowCtl=UART_HWCONTROL_NONE;   //无硬件流控
	UART3_Handler.Init.Mode=UART_MODE_TX_RX;		    //收发模式
	HAL_UART_Init(&UART3_Handler);					    //HAL_UART_Init()会使能UART1
	
//HAL_UART_Receive_IT(&UART3_Handler, (u8 *)USART3_RX_BUF, USART3_MAX_RECV_LEN);
}

//串口3,printf 函数
//确保一次发送数据不超过USART3_MAX_SEND_LEN字节
void u3_printf(char* fmt,...)  
{  
//	u16 i,j; 
//	va_list ap; 
//	va_start(ap,fmt);
//	vsprintf((char*)USART3_TX_BUF,fmt,ap);
//	va_end(ap);
//	i=strlen((const char*)USART3_TX_BUF);		//此次发送数据的长度
//	for(j=0;j<i;j++)							//循环发送数据
//	{
//	  while(USART_GetFlagStatus(USART3,USART_FLAG_TC)==RESET); //循环发送,直到发送完毕   
//		USART_SendData(USART3,USART3_TX_BUF[j]); 
//	} 

}





















