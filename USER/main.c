#include "sys.h"
#include "delay.h"
#include "usb_device.h"
#include "usart.h"
#include "stdlib.h"
#include "ads1256.h"
#include "exti.h"
#include "cmd_queue.h"
#include "math.h"
#include "timer.h"
#include "ath30.h"
#include "w25qxx.h"
#include "atk_mo1218.h"
#include "CD4051.h"
#include <stdarg.h>
#include "adc.h"
#include "rtc.h"
#include "wwdg.h"
#include "iwdg.h"
#include "led.h"
#include <stdio.h>
#include <stdlib.h> // 用于 strtod
#include <string.h> // 用于 strchr
#include "rs485.h"
#include "dma.h"
#include "value.h"
#include "screen.h"
extern uint8_t ch_num;
extern int32_t adc[8];
extern int32_t volt[8];
extern double nowad;
extern u8 timerinit;
extern u16 screencount;
extern u8 cd4051now ;
extern u8 g4now;
extern u8 screennow;
extern u8 freceive;
extern u16 _data_len;
extern double coe[5];



double nowadsum;
extern uint32_t current_addr;
int nowsc=6;
int sccount=0;
u8 flagad=0;
extern int ftimer;
extern int flagclick;
extern u8 flagwake;
// -------------------------- 新增：DMA 句柄全局定义 --------------------------
extern DMA_HandleTypeDef hdma_usart2_tx;  // USART2 TX DMA 句柄（全局定义）
extern DMA_HandleTypeDef hdma_usart2_rx;  // USART2 RX DMA 句柄（全局定义）

extern u16 adcx;
extern double vv;
uint8_t tokens[MAX_TOKENS][MAX_TOKEN_LEN];
uint8_t tokens3[MAX_TOKENS][MAX_TOKEN_LEN];

// 计算数组波动特征的函数
void calc_data_fluctuation(double ads[], uint32_t len, 
                           double *mean,       // 均值
                           double *variance,   // 方差
                           double *std_dev,    // 标准差
                           double *min_val,    // 最小值
                           double *max_val,    // 最大值
                           double *fluct_range)// 波动范围（最大值-最小值）
{
    // 1. 校验输入
    if (ads == NULL || len == 0 || mean == NULL || variance == NULL || 
        std_dev == NULL || min_val == NULL || max_val == NULL || fluct_range == NULL)
    {
        uint8_t err_buf[64];
        sprintf((char*)err_buf, "参数错误！\r\n");
        Uart4send(err_buf, strlen((char*)err_buf));
        return;
    }

    // 2. 初始化变量
    *mean = 0.0;
    *variance = 0.0;
    *std_dev = 0.0;
    *min_val = ads[0];
    *max_val = ads[0];
    uint32_t i;

    // 3. 计算均值 + 最值
    for (i = 0; i < len; i++)
    {
        // 累加计算均值
        *mean += ads[i];
        // 更新最小值
        if (ads[i] < *min_val)
        {
            *min_val = ads[i];
        }
        // 更新最大值
        if (ads[i] > *max_val)
        {
            *max_val = ads[i];
        }
    }
    *mean /= len; // 均值 = 总和 / 数量

    // 4. 计算方差（总体方差，除以n）
    for (i = 0; i < len; i++)
    {
        *variance += pow(ads[i] - *mean, 2);
    }
    *variance /= len;

    // 5. 计算标准差（方差的平方根）
    *std_dev = sqrt(*variance);

    // 6. 计算波动范围
    *fluct_range = *max_val - *min_val;
}
float ads1256_to_voltage(double adc, int pga, float cd_gain)
{
    return adc * 5.0f / (pga * 8388608.0f) / cd_gain;
}
double ads[1000]={0};
double ads1[1000]={0};
double bmean=0;
double muls[3]={0.246885,1,15.99};
extern int fsavegear;
extern double mnormol;
extern double mpulse;
extern volatile int g_display_ad1, g_display_ad2;
extern volatile double g_display_r1, g_display_r2;
extern volatile uint8_t g_display_update_flag;
extern volatile int fflash;
int main(void)
{ 		
	
	HAL_Init();                     	//初始化HAL库   
	Stm32_Clock_Init(336,25,2,7);   	//设置时钟,168Mhz  
	delay_init(168);                	//初始化延时函数
	uart_init(9600);              	//初始化USART 9600
	uart2_init(115200); 
	g4switch_init();
	RTC_Init();
	LED_Init();
	RTC_Set_WakeUp(RTC_WAKEUPCLOCK_CK_SPRE_16BITS,0);
	MX_UART4_Init();

	AHT30_Init();
//	MX_USB_DEVICE_Init();				//初始化USB
//	TIM3_Init(10000-1,8400-1);
//	TIM4_Init(10000-1,8400-1);
//	TIM2_Init(1000-1,840-1);
	W25QXX_Init();
	ads1256_Init();
	 delay_ms(10);
 	{
		uint8_t id;

		id = ADS1256_ReadChipID();

		if (id != 3)
		{

		}
		else
		{

		}
	}

 ADS1256_CfgADC(ADS1256_GAIN_1, ADS1256_100SPS);
	
//	g_tADS1256.ScanMode = 0;
//	/* 开始扫描前, 清零结果缓冲区 */
//	{
//		uint8_t i;

//		g_tADS1256.Channel = 0;

//		for (i = 0; i < 8; i++)
//		{
//			g_tADS1256.AdcNow[i] = 0;
//		}
//	}
	EXTI_Init();
MY_ADC_Init();
 qsize  size = 0;
    uint16_t len;	
	u16 times=0; 
	atk_mo1218_init(38400);//38400
	hmienble();
	//hmienble2();
	
	cd4051_init();

	delay_ms(1600);
	
	u8 tbuf[40];
	u8 t=0;
	PBout(4)=1;
	
	//PAout(5)=1; 
	initrtc();
	

				readConfig();
				
		SetScreen(6);
		for(int i=0;i<150;i++)
		{
			SetSliderValue(6,1,i*100/150);
			delay_ms(100);
		}
				
				IWDG_Init(IWDG_PRESCALER_64,2500);
				
				

			TIM3_Init(10000-1,8400-1);
				TIM4_Init(10000-1,8400-1);
				TIM2_Init(1000-1,8400-1);
				TIM1_Init(200-1,1680-1);

	DMAInit();
	SetTextInt32(0,17,1000,1,1);

		SetScreen(0);
datacount_init();
nowdr=generate6DigitRandom();
char buf[100] = {0};
uint8_t count;
		//GPIO1=1;
	//GPIO2=1;
SetTextValue(12,7,"μGy");
SetTextValue(12,8,"μGy");
SetTextValue(12,9,"μGy");
SetTextValue(12,10,"参考峰值");

delay_ms(160);
		Gear_Data_All_Init_From_W25QXX(0);
		int r1=Gear_Data_Preprocess(0);
		int r2=Gear_Data_Preprocess(1);
		int r3=Gear_Data_Preprocess(2);
		int r4=Gear_Data_Preprocess(3);
delay_ms(500);
Gear_Data_Sort_All_By_AD();


		GPIO1=0;
	GPIO2=0;
		//sprintf(buf, "#R 1 Gear_Data_Preprocess %d %d %d %d\r\n", r1,r2,r3,r4);
		//Uart4send((uint8_t *)buf, strlen((char *)buf));
		
		
//		current_gain = GAIN_LEVEL_2;
//                change_gain(current_gain);
	while(1)
	{	
		//cd4051_change_channal(1);
//		delay_ms(1000);
//		//double ad  = ADS1256_GetAdc(0);
//		for(int i =0;i<100;i++)
//		{
//			delay_ms(20);
//			ads1[i]  = ADS1256_GetAdc(0);

//		}
//		double mean1, variance1, std_dev1, min_val1, max_val1, fluct_range1;

//    // 3. 计算波动特征
//    calc_data_fluctuation(ads1, 100, &mean1, &variance1, &std_dev1, &min_val1, &max_val1, &fluct_range1);
////		//double ad_volt = ADS1256_ConvertToVoltage(ad);, %fad_volt
//		sprintf(buf, "nowad 1:%f\r\n", mean1 );
//    Uart4send((uint8_t *)buf, strlen(buf));

		

//		cd4051_change_channal(2);
		
		
//    double mean, variance, std_dev, min_val, max_val, fluct_range;
		
//		for(int i =0;i<100;i++)
//		{
//			delay_ms(20);
//			ads[i]  = ADS1256_GetAdc(0);

//		}
//		for(int i =0;i<100;i++)
//		{
//			 sprintf((char*)buf, "延时：%dms,数值：%.6f\r\n",(i+1)*20, ads[i]);
//				Uart4send((uint8_t *)buf, strlen((char*)buf));
//		}
//		 // 2. 定义存储波动分析结果的变量


//    // 3. 计算波动特征
//    calc_data_fluctuation(ads, 100, &mean, &variance, &std_dev, &min_val, &max_val, &fluct_range);

//    // 4. 用sprintf+Uart4send输出波动分析结果（适配串口）
//    sprintf((char*)buf, "===== 数据波动分析结果 =====\r\n");
//    Uart4send((uint8_t *)buf, strlen((char*)buf));
//    
//    sprintf((char*)buf, "1. 均值：%.6f\r\n", mean);
//    Uart4send((uint8_t *)buf, strlen((char*)buf));
//    
//    sprintf((char*)buf, "2. 最小值：%.6f\r\n", min_val);
//    Uart4send((uint8_t *)buf, strlen((char*)buf));
//    
//    sprintf((char*)buf, "3. 最大值：%.6f\r\n", max_val);
//    Uart4send((uint8_t *)buf, strlen((char*)buf));
//    
//    sprintf((char*)buf, "4. 波动范围：%.6f\r\n", fluct_range);
//    Uart4send((uint8_t *)buf, strlen((char*)buf));
//    
//    sprintf((char*)buf, "5. 方差：%.6f\r\n", variance);
//    Uart4send((uint8_t *)buf, strlen((char*)buf));
//    
//    sprintf((char*)buf, "6. 标准差：%.6f\r\n", std_dev);
//    Uart4send((uint8_t *)buf, strlen((char*)buf));

//    // 额外：波动系数（相对波动）
//    double cv = (std_dev / mean) * 100;
//    sprintf((char*)buf, "7. 波动系数（CV）：%.2f%%\r\n", cv);
//    Uart4send((uint8_t *)buf, strlen((char*)buf));

//		double mul =ads1256_to_voltage(mean/muls[nowgain],1,1);
//		sprintf((char*)buf, "8. 倍数 ：%.6fv %.6f\r\n", mul,bmean/mean);
//    Uart4send((uint8_t *)buf, strlen((char*)buf));
		//continue;
		
		    // 循环读取4个档位的数据
		
// 1. 处理串口指令（在主循环中执行，不阻塞中断）
				
			for (int i=0;i<60;i++){

				
				if(USART4_RX_STA&0x8000)
				{
					u16 len=USART4_RX_STA&0x3fff;
					//Gear_Data_Parse_Uart_Cmd(USART4_RX_BUF);
					//Uart4send(USART4_RX_BUF,len);
								//Uart4send(USART4_RX_BUF,len);
					count = splitStringBySpace(USART4_RX_BUF, (uint8_t **)tokens);
					//printTokensLineByLine((uint8_t **)tokens,count);
					
					for(int i=0;i<count;i++){
						strncpy((char*)tokens3[i], (char*)tokens[i], MAX_TOKEN_LEN - 1);
					}
					//bmean=mean;
					int r =receive485_2((uint8_t **)tokens,count);
					
					if (r<0)
					{
						Uart4send(USART4_RX_BUF,len);
					}
//				Uart4send(USART4_RX_BUF,len);
//					if(fquery==0)
//						{
//							clearTokens((uint8_t **)tokens);
//						}
					USART4_RX_STA=0;
				}
				if(fquery==1)
				{
					fquery=0;
					queryAll();
				}
				else if(fquery==2)
				{
					fquery=0;
					//combineTimeTokenAndPrint(tokens[3], tokens[4]);
//					int start = findborder((uint8_t **)tokens,count,3,4);
//					sprintf(buf, "start:%d\r\n",start);
//					Uart4send((uint8_t *)buf, strlen((char *)buf));
					queryAfter((uint8_t **)tokens,count);

				}
				else if(fquery==3)
				{
					fquery=0;
					queryInterval((uint8_t **)tokens,count);
				}
				else if(fquery==4)
				{
					fquery=0;
					//Uart4SendString("queryInterval\r\n");
					queryInterval((uint8_t **)tokens,count);
				}
				clearTokens((uint8_t **)tokens);
				delay_ms(10);
				if(fsavegear>0)
				{
					__HAL_UART_DISABLE_IT(&UART1_Handler, UART_IT_RXNE);
					int err = Gear_Data_Cycle_Write_All_To_W25QXX(nowgaintx-1);
					if (err == 0)
							SetTextValue(13,23,"保存成功");
					else
							SetTextValue(13,23,"保存失败");
					
					Gear_Data_All_Init_From_W25QXX(1);
					SetTextValue(13,23," ");
					fsavegear=0;
					readpage(nowpage,nowgaintx);
					W25QXX_Write((u8*)&mnormol,ADDR_MN,8);
					W25QXX_Write((u8*)&mpulse,ADDR_MP,8);
					W25QXX_Write((u8*)coe,0,40);
					__HAL_UART_ENABLE_IT(&UART1_Handler, UART_IT_RXNE);
				}
			}




//			Time64_Struct t1;
//			uint8_t result_buf[100];
//			uint8_t buf2[100];
//				HAL_RTC_GetTime(&RTC_Handler,&RTC_TimeStruct,RTC_FORMAT_BIN);
//				HAL_RTC_GetDate(&RTC_Handler,&RTC_DateStruct,RTC_FORMAT_BIN);
//			sprintf((char*)result_buf,"%04d/%02d/%02d %02d:%02d:%02d",RTC_DateStruct.Year+2000,RTC_DateStruct.Month,RTC_DateStruct.Date,RTC_TimeStruct.Hours,RTC_TimeStruct.Minutes,RTC_TimeStruct.Seconds); 
//			uint8_t tt1 = Time64_ParseString(result_buf,&t1);
//			uint64_t time641 = Time64_StructToUint64(&t1);
//			write_data(vv,time641);
//			DATACOUNT_TYPE g = datacount_update();
//			sprintf(buf, "g_datacount:%d\r\n",g);
//			Uart4send((uint8_t *)buf, strlen((char *)buf));
	}  
   
	
}
