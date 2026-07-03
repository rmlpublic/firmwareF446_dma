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
// extern double nowad;
extern u8 timerinit;
extern u16 screencount;
extern u8 cd4051now;
extern u8 g4now;
extern u8 screennow;
extern u8 freceive;
extern u16 _data_len;

double nowadsum;
extern uint32_t current_addr;
int nowsc = 6;
int sccount = 0;
u8 flagad = 0;
extern int ftimer;
extern int flagclick;
extern u8 flagwake;
// -------------------------- 新增：DMA 句柄全局定义 --------------------------
extern DMA_HandleTypeDef hdma_usart2_tx; // USART2 TX DMA 句柄（全局定义）
extern DMA_HandleTypeDef hdma_usart2_rx; // USART2 RX DMA 句柄（全局定义）

extern u16 adcx;
uint8_t tokens[MAX_TOKENS][MAX_TOKEN_LEN];
PwdCheckState_e g_pwdCheckState = PWD_CHECK_IDLE;
uint64_t g_inputPwd = 0;

int main(void)
{

	HAL_Init();						 // 初始化HAL库
	Stm32_Clock_Init(336, 25, 2, 7); // 设置时钟,168Mhz
	delay_init(168);				 // 初始化延时函数
	uart_init(9600);				 // 初始化USART 9600
	uart2_init(115200);
	g4switch_init();
	RTC_Init();
	LED_Init();
	RTC_Set_WakeUp(RTC_WAKEUPCLOCK_CK_SPRE_16BITS, 0);
	MX_UART4_Init();
	AHT30_Init();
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

	EXTI_Init();
	MY_ADC_Init();
	atk_mo1218_init(38400); // 38400
	hmienble();
	cd4051_init();

	delay_ms(1600); // 等待初始化完成

	// u8 tbuf[40];
	// u8 t = 0;
	PBout(4) = 1;
	GPIO_BUZZ = 0; // buzzer off

	// PAout(5)=1;
	initrtc();

	readConfig(); // 旧配置函数，可能无用，暂保留。
	LoadConfigParams();

	// gConfigParams.password = 888888;
	// SaveConfigParams();

	SetScreen(6);
	for (int i = 0; i < 150; i++)
	{
		SetSliderValue(6, 1, i * 100 / 150);
		delay_ms(100);
	}

	IWDG_Init(IWDG_PRESCALER_64, 2500);

	DMAInit();
	SetTextInt32(0, 17, 1000, 1, 1);

	SetScreen(0);
	datacount_init();
	nowdr = generate6DigitRandom();
	// char buf[100] = {0};
	uint8_t count;

	SetTextValue(12, 7, "μGy");
	SetTextValue(12, 8, "μGy");
	SetTextValue(12, 9, "μGy");
	SetTextValue(12, 10, "参考峰值");

	delay_ms(160);

	/// 定时器初始化，放在主循环前面，所有初始化后面。rml
	TIM3_Init(10000 - 1, 8400 - 1);
	TIM4_Init(10000 - 1, 8400 - 1);
	TIM2_Init(1000 - 1, 8400 - 1);
	TIM1_Init(200 - 1, 1680 - 1);

	// 外部增益关闭
	GPIO_GAIN_30 = 0;
	GPIO_GAIN_500 = 0;

	///密码处理
	uint32_t g_pwdTick = 0;

	while (1)
	{
		for (int i = 0; i < 60; i++)
		{
			// 1. 处理串口指令（在主循环中执行，不阻塞中断）
			if (USART4_RX_STA & 0x8000) // 检测到接收完成标志
			{
				u16 len = USART4_RX_STA & 0x3fff;

				count = splitStringBySpace(USART4_RX_BUF, (uint8_t **)tokens);
				// printTokensLineByLine((uint8_t **)tokens,count);

				int r = rs485_received((uint8_t **)tokens, count);

				if (r < 0)
				{
					Uart4send(USART4_RX_BUF, len);
				}

				USART4_RX_STA = 0;
			}

			////处理密码检查
			if (g_pwdCheckState != PWD_CHECK_IDLE)
			{
				if (g_pwdTick == 0)
				{
					g_pwdTick = HAL_GetTick();
					if (g_pwdCheckState == PWD_CHECK_RIGHT)
					{
						SetTextValue(9, 4, "密码正确");
					}
					else if (g_pwdCheckState == PWD_CHECK_WRONG)
					{
						SetTextValue(9, 4, "密码错误");
						// 清空密码输入框控件，避免残留数字
						SetTextValue(9, 2, "***");
					}
				}
				// 等待500ms
				if (HAL_GetTick() - g_pwdTick >= 500)
				{
					SetTextValue(9, 4, ""); // 清空提示文字
					if (g_pwdCheckState == PWD_CHECK_RIGHT)
					{
						SetScreen(1); // 密码正确跳转主页
					}
					else
					{
						//SetScreen(9); // 错误刷新登录页
					}
					// 状态复位
					g_pwdCheckState = PWD_CHECK_IDLE;
					g_pwdTick = 0;
				}
			}

			////处理查询指令
			if (fquery == 1)
			{
				fquery = 0;
				queryAll();
			}
			else if (fquery == 2)
			{
				fquery = 0;

				queryAfter((uint8_t **)tokens, count);
			}
			else if (fquery == 3)
			{
				fquery = 0;
				queryInterval((uint8_t **)tokens, count);
			}
			else if (fquery == 4)
			{
				fquery = 0;
				// Uart4SendString("queryInterval\r\n");
				queryInterval((uint8_t **)tokens, count);
			}
			clearTokens((uint8_t **)tokens);
			delay_ms(10);
			if (fsavegear > 0)
			{

				SetTextValue(13, 23, "保存成功");
				fsavegear = 0;
			}
		}
	}
}
