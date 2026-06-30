/// 外部中断处理

#include "exti.h"
#include "delay.h"
#include "ads1256.h"
#include "rtc.h"
#include "hmi_driver.h"
#include "timer.h"


//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK STM32F429开发板
//外部中断驱动代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//创建日期:2016/1/5
//版本：V1.0
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2014-2024
//All rights reserved									  
////////////////////////////////////////////////////////////////////////////////// 	

//外部中断初始化
void EXTI_Init(void)
{
    GPIO_InitTypeDef GPIO_Initure;
    

    __HAL_RCC_GPIOB_CLK_ENABLE();               //开启GPIOH时钟
		__HAL_RCC_GPIOC_CLK_ENABLE();
		__HAL_RCC_GPIOA_CLK_ENABLE();
	
	
    GPIO_Initure.Mode=GPIO_MODE_IT_FALLING;      
    GPIO_Initure.Pull=GPIO_PULLUP;

    GPIO_Initure.Pin=GPIO_PIN_3;     //PH2,3
    HAL_GPIO_Init(GPIOB,&GPIO_Initure);
		GPIO_Initure.Pin=GPIO_PIN_2;
    GPIO_Initure.Mode=GPIO_MODE_INPUT; 
		HAL_GPIO_Init(GPIOC,&GPIO_Initure);
    
    //中断线13-PC13
    HAL_NVIC_SetPriority(EXTI3_IRQn,2,3);   //抢占优先级为2，子优先级为3
    HAL_NVIC_EnableIRQ(EXTI3_IRQn);         //使能中断线13  
	
	GPIO_Initure.Mode=GPIO_MODE_OUTPUT_PP;
	GPIO_Initure.Pull=GPIO_PULLDOWN;
	GPIO_Initure.Pin=GPIO_PIN_5;
	HAL_GPIO_Init(GPIOA,&GPIO_Initure);
	GPIO_Initure.Pin=GPIO_PIN_7;
	HAL_GPIO_Init(GPIOB,&GPIO_Initure);
	
	GPIO_GAIN_30=0;
	GPIO_GAIN_1000=0;
}


extern u16 screencount;
void EXTI3_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_3);//调用中断处理公用函数
}

//	static u8 aaa[]={"pb3click\r\n"};
//	static u8 ccc[]={" \r\n"};
int sendcount=0;
//中断服务程序中需要做的事情
//在HAL库中所有的外部中断服务函数都会调用此函数
//GPIO_Pin:中断引脚号
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if(GPIO_Pin==GPIO_PIN_3){
		ADS1256_ISR();
		
	}

}
