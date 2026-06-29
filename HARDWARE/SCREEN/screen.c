/// 串口屏驱动代码

#include "screen.h"
#include "hmi_driver.h"
#include "exti.h"
#include <stdio.h>
#include <stdlib.h>
#include <float.h>
#include "timer.h"
#include "delay.h"
#include "value.h"
double coe[5] = {0, 0.0001, 0, 0, 65535};///coe[4]：告警阈值
double coe2[4] = {0, 0.0001, 0, 0};
double coe3[4] = {0, 0.0001, 0, 0};
double coe4[4] = {0, 0.0001, 0, 0};
double coe5[4] = {0, 0.0001, 0, 0};
double rstart1, rend1 = 0;
double rstart2, rend2 = 0;
double rstart3, rend3 = 0;
double rstart4, rend4 = 0;
double mnormol = 1.0;
double mpulse = 1.0;
double pa5multi[2] = {10, 0xfffff};
double pa5multi2[2] = {10, 0xfffff};
int count = 0;
int ftimer = 1;

int fpulse = 0; /// 脉冲模式标志
volatile int fflash = 1;
int nowscreen = 0;

int txid[4] = {6, 9, 12, 15};
int txs1[4] = {1, 7, 10, 13};
int txs2[4] = {2, 8, 11, 14};
int nowpage = 0;
int nowgaintx = 1;
int nowpulsegain = 1;
extern u8 flagpw;
extern u8 initstate;

enum CtrlType
{
	kCtrlUnknown = 0x0,
	kCtrlButton = 0x10, // 按钮
	kCtrlText,			// 文本
	kCtrlProgress,		// 进度条
	kCtrlSlider,		// 滑动条
	kCtrlMeter,			// 仪表
	kCtrlDropList,		// 下拉列表
	kCtrlAnimation,		// 动画
	kCtrlRTC,			// 时间显示
	kCtrlGraph,			// 曲线图控件
	kCtrlTable,			// 表格控件
	kCtrlMenu,			// 菜单控件
	kCtrlSelector,		// 选择控件
	kCtrlQRCode,		// 二维码
};
/// @brief 生成一个6位随机数，用于验证码或其他用途
/// @note 该函数使用当前定时器计数值作为随机种子，确保每次调用时种子不同，从而生成不同的随机数
/// @return 返回一个6位随机数，范围在100000到999999之间
int generate6DigitRandom()
{

	srand(__HAL_TIM_GET_COUNTER(&TIM2_Handler));
	return 100000 + rand() % 900000;
}
void readpage(int page, int gain)
{

	SetTextValue(13, 23, " ");
	// Gear_Data_Sort_All_By_AD();
	// Gear_Data_Read_From_W25QXX(gain-1);
	Gear_Data *current_gear = &four_gears[gain - 1];
	for (int i = 0; i < 4; i++)
	{
		SetTextInt32(13, txid[i], page * 4 + i, 0, 1);
		SetTextInt32(13, txs1[i], current_gear->pair[i + page * 4].ad_value, 0, 1);
		SetTextFloat(13, txs2[i], current_gear->pair[i + page * 4].radiation_value, 3, 0);
		char buf[100];
		uint8_t gear_idx = gain - 1;
		uint8_t pair_idx = i + page * 4;
		double ad_val = current_gear->pair[i + page * 4].ad_value;
		double rad_val = current_gear->pair[i + page * 4].radiation_value;
		sprintf(buf, "#G 0 %d %d %.6f %.6f\r\n", gear_idx, pair_idx, ad_val, rad_val);
		// Uart4send((uint8_t *)buf, strlen((char *)buf));
	}
	SetTextValue(13, 23, "读取成功");
	delay_ms(500);
	SetTextValue(13, 23, " ");
}
int fsavegear = 0;
void savegear()
{
	// Gear_Data_Write_To_W25QXX(gear_idx,pair_idx,ad,radiation_value);
	SetTextValue(13, 23, " ");
	Gear_Data_Sort_All_By_AD();
	fsavegear = 1;
	//	Gear_Data_Cycle_Write_All_To_W25QXX();
	//	SetTextValue(13,23,"保存成功");
	//	delay_ms(500);
	//	SetTextValue(13,23," ");
}
void cleargain()
{

	for (uint8_t pair_idx = 0; pair_idx < PAIR_TOTAL_NUM - 1; pair_idx++)
	{
		// 读取当前组的缓存数据
		four_gears[nowgaintx - 1].pair[pair_idx].ad_value = 0;
		four_gears[nowgaintx - 1].pair[pair_idx].radiation_value = 0;
	}
	fsavegear = 1;
}
void uppage()
{
	nowpage++;
	if (nowpage > 5)
	{
		nowpage = 0;
	}
	readpage(nowpage, nowgaintx);
}
void downpage()
{
	nowpage--;
	if (nowpage < 0)
	{
		nowpage = 5;
	}
	readpage(nowpage, nowgaintx);
}
extern u32 nowadpulse;
/*
0	主界面.tft
1	设置.tft
2	AD放大.tft
3	4G设置.tft
4	时间设置.tft
5	随机码.tft
6	启动界面.tft 
7	蜂鸣设置.tft 
8	运放.tft
9	Screen9.tft
10	档位设置.tft 
11	Screen11.tft 
12	Screen12.tft 
13	Screen13.tft 
14	Screen14.tft 
15	Screen15.tft 
16	Screen16.tft
*/

/// @brief 处理按钮弹起事件，根据屏幕ID和控件ID执行相应的操作
/// @param scid 屏幕ID，用于区分不同的屏幕界面
/// @param cid 控件ID，用于区分不同的按钮或控件
void pbclicked(int scid, int cid)
{
	if (scid == 0)// 主界面
	{
		ftimer = 0;
		if (cid == 1)//脉冲模式
		{
			change_gain(GAIN_LEVEL_1);
			SetScreen(12);

			GPIO1 = 0;
			GPIO2 = 0;
			if (current_pga == PGA_GAIN_16)
			{

				nowadpulse /= 16;
			}
			SetTextValue(12, 7, "V");
			SetTextValue(12, 8, "V");
			SetTextValue(12, 9, "V");

			current_gain = GAIN_LEVEL_1;
			current_pga = PGA_GAIN_1;
			change_pga(current_pga);
			delay_ms(20);
			fpulse = 1;
			fflash = 1;
		}
		else if (cid == 13)//设置界面
		{
			fflash = 4;
			SetScreen(9);
		}
		
	}
	else if (scid == 1)// 设置界面
	{
		if (cid == 2)//返回主界面
		{
			ftimer = 1;
			startTimer();
			SetScreen(0);
		}
		else
		{
			ftimer = 0;
		}

		if (cid == 1)
		{
			fflash = 3;
			SetScreen(14);
		}

		else if (cid == 3)
		{
			// Gear_Data_All_Init_From_W25QXX(1);
			fflash = 4;
			readpage(nowpage, nowgaintx);
			SetScreen(13);
		}
		else if (cid == 4)
		{

			SetScreen(3);
		}
		else if (cid == 5)
		{

			SetScreen(4);
		}
		else if (cid == 6)
		{
			int dr = generate6DigitRandom();
			nowdr = dr;
			flagpw = 1;
			SetTextInt32(5, 3, dr, 1, 1);
			SetScreen(5);
		}
		else if (cid == 7)
		{

			SetScreen(7);
		}
		else if (cid == 8)
		{
			SetScreen(16);
		}
	}
	else if (scid == 2)// AD放大界面
	{
		if (cid == 33)
		{
			ftimer = 1;
			startTimer();
			SetScreen(0);
		}
		else
		{
			ftimer = 0;
		}
		if (cid == 13)
		{
			fflash = 2;
			SetScreen(1);
		}
	}
	else if (scid == 3)// 4G设置界面
	{
		if (cid == 33)
		{
			ftimer = 1;
			startTimer();
			SetScreen(0);
		}
		else
		{
			ftimer = 0;
		}
		if (cid == 13)
		{
			fflash = 2;
			SetScreen(1);
		}
	}
	else if (scid == 4)// 时间设置界面
	{
		if (cid == 33)
		{
			ftimer = 1;
			startTimer();
			SetScreen(0);
		}
		else
		{
			ftimer = 0;
		}

		if (cid == 3)
		{
			ReadRTC();
		}
		if (cid == 13)
		{
			fflash = 2;
			SetScreen(1);
		}
	}
	else if (scid == 5)// 随机码界面
	{
		if (cid == 33)
		{
			ftimer = 1;
			startTimer();
			SetScreen(0);
		}
		else if (cid == 13)
		{
			fflash = 2;
			SetScreen(1);
		}
		else
		{
			ftimer = 0;
		}
	}
	else if (scid == 7)// 蜂鸣设置界面
	{
		if (cid == 33)
		{
			ftimer = 1;
			startTimer();
			SetScreen(0);
		}
		else
		{
			ftimer = 0;
		}
		if (cid == 3)
		{
			W25QXX_Write((u8 *)coe, 0, 40);
			SetTextInt32(7, 2, coe[4], 0, 0);
			SetTextInt32(9, 6, coe[4], 0, 0);
			SetTextValue(7, 4, "设置成功");
			delay_ms(500);
			SetTextValue(7, 4, " ");
			// WriteUserFlash(0,40,(unsigned char *) coe);
		}
		if (cid == 13)
		{
			fflash = 2;
			SetScreen(1);
		}
	}
	else if (scid == 8)// 运放界面
	{
		if (cid == 33)
		{
			ftimer = 1;
			startTimer();
			SetScreen(0);
		}
		else
		{
			ftimer = 0;
		}
	}
	else if (scid == 9)// Screen9界面
	{
		if (cid == 33)
		{
			ftimer = 1;
			startTimer();
			SetScreen(0);
		}
		else
		{
			ftimer = 0;
		}
		if (cid == 3)
		{
			GetControlValue(9, 2);
		}
		//		if(cid==7){
		//		W25QXX_Write((u8*)coe,0,40);
		//			SetTextInt32(7,2,coe[4],0,0);
		//			SetTextInt32(9,6,coe[4],0,0);
		//			SetTextValue(9,4,"保存成功");
		//				delay_ms(500);
		//			SetTextValue(9,4," ");
		//		}
	}
	else if (scid == 10)// 档位设置界面
	{
		if (cid == 4)
		{
			ftimer = 1;
			startTimer();
			SetScreen(0);
		}
		else
		{
			ftimer = 0;
		}

		if (cid == 1)
		{
			u8 index = 1;
			W25QXX_Read(&index, COE_INDEX, 8);//？？？？越界？bug？
			for (int i = 0; i < 4; i++)
			{
				if (index == 1)
				{
					coe[i] = coe2[i];
				}
				else if (index == 2)
				{
					coe3[i] = coe2[i];
				}
				else if (index == 3)
				{
					coe4[i] = coe2[i];
				}
				else if (index == 4)
				{
					coe5[i] = coe2[i];
				}
			}

			if (index == 1)
			{
				W25QXX_Write((u8 *)coe, ADDR_COE, 40);
			}
			else if (index == 2)
			{
				// W25QXX_Write((u8*)coe3,ADDR_COE2_START,32);
			}
			else if (index == 3)
			{
				W25QXX_Write((u8 *)coe4, ADDR_COE3_START, 32);
			}
			else if (index == 4)
			{
				W25QXX_Write((u8 *)coe5, ADDR_COE4_START, 32);
			}
			char buf[100];
			sprintf(buf, "#S %d %f %f %f %f\r\n", index, coe2[0], coe2[1], coe2[2], coe2[3]);
			Uart4send((uint8_t *)buf, strlen((char *)buf));

			// WriteUserFlash(0,40,(unsigned char *) coe);
		}
		if (cid == 8)
		{
			SetTextFloat(10, 29, coe[0], 10, 1);
			SetTextFloat(10, 30, coe[1], 10, 1);
			SetTextFloat(10, 31, coe[2], 10, 1);
			SetTextFloat(10, 32, coe[3], 10, 1);
			for (int i = 0; i < 4; i++)
			{
				coe2[i] = coe[i];
			}
			u8 index = 1;
			W25QXX_Write((u8 *)&index, COE_INDEX, 8);
			GPIO1 = 0;
			GPIO2 = 0;
		}
		else if (cid == 2)
		{
			SetTextFloat(10, 29, coe3[0], 10, 1);
			SetTextFloat(10, 30, coe3[1], 10, 1);
			SetTextFloat(10, 31, coe3[2], 10, 1);
			SetTextFloat(10, 32, coe3[3], 10, 1);
			for (int i = 0; i < 4; i++)
			{
				coe2[i] = coe3[i];
			}

			u8 index = 2;
			W25QXX_Write((u8 *)&index, COE_INDEX, 8);
			GPIO1 = 0;
			GPIO2 = 1;
		}
		else if (cid == 3)
		{
			SetTextFloat(10, 29, coe4[0], 10, 1);
			SetTextFloat(10, 30, coe4[1], 10, 1);
			SetTextFloat(10, 31, coe4[2], 10, 1);
			SetTextFloat(10, 32, coe4[3], 10, 1);
			for (int i = 0; i < 4; i++)
			{
				coe2[i] = coe4[i];
			}
			u8 index = 3;
			W25QXX_Write((u8 *)&index, COE_INDEX, 8);
			GPIO1 = 1;
			GPIO2 = 0;
		}
		else if (cid == 5)
		{
			SetTextFloat(10, 29, coe5[0], 10, 1);
			SetTextFloat(10, 30, coe5[1], 10, 1);
			SetTextFloat(10, 31, coe5[2], 10, 1);
			SetTextFloat(10, 32, coe5[3], 10, 1);
			for (int i = 0; i < 4; i++)
			{
				coe2[i] = coe5[i];
			}
			u8 index = 4;
			W25QXX_Write((u8 *)&index, COE_INDEX, 8);
			GPIO1 = 1;
			GPIO2 = 1;
		}
	}
	else if (scid == 11)// Screen11界面
	{
		if (cid == 33)
		{
			ftimer = 1;
			startTimer();
			SetScreen(0);
		}
		else
		{
			ftimer = 0;
		}
		if (cid == 8)
		{
			for (int i = 0; i < 2; i++)
			{
				pa5multi[i] = pa5multi2[i];
			}
			W25QXX_Write((u8 *)pa5multi, ADDR_PA5_2, 16);
			// WriteUserFlash(0,40,(unsigned char *) coe);
		}
	}
	else if (scid == 12)// Screen12界面
	{

		clar_ad_max_three();
		if (cid == 1)
		{
			SetScreen(0);

			fpulse = 0;
			clar_ad_max_three();
			nowpulsegain = 1;
			current_pga = PGA_GAIN_1;
			change_pga(current_pga);

			//			if(nowgear_idx==0){
			//				GPIO1=0;
			//				GPIO2=0;
			//			}
			//			else if(nowgear_idx==1){
			//				GPIO1=1;
			//				GPIO2=0;
			//			}
			//			else if(nowgear_idx==2){
			//				GPIO1=1;
			//				GPIO2=1;
			//			}
		}
		else if (cid == 14)
		{
			change_gain(GAIN_LEVEL_1);
			nowpulsegain = 1;
			SetTextValue(12, 17, "档1");
		}
		else if (cid == 15)
		{
			change_gain(GAIN_LEVEL_2);
			nowpulsegain = 2;
			SetTextValue(12, 17, "档2");
		}
		else if (cid == 16)
		{
			change_gain(GAIN_LEVEL_3);
			nowpulsegain = 3;
			SetTextValue(12, 17, "档3");
		}
	}
	else if (scid == 13)// Screen13界面
	{
		if (cid == 21)
		{
			Gear_Data_All_Init_From_W25QXX(0);
			readpage(nowpage, nowgaintx);
		}
		else if (cid == 22)
		{
			savegear();
			datacount_clear();
			datacount_update();
			g_datacount = 0;
		}
		else if (cid == 16)
		{
			downpage();
		}
		else if (cid == 17)
		{
			uppage();
		}
		else if (cid == 18)
		{
			fflash = 2;
			SetScreen(1);
		}
		else if (cid == 19)
		{
			SetScreen(15);
		}
		else if (cid == 24)
		{
			cleargain();
		}
	}
	else if (scid == 14)// Screen14界面
	{
		if (cid == 5)
		{
			fflash = 1;
			SetScreen(1);
		}
	}
	else if (scid == 15)// Screen15界面
	{
		if (cid == 5)
		{
			SetScreen(13);
			readpage(nowpage, nowgaintx);
		}
		else if (cid == 1)
		{
			nowgaintx = 1;
			SetTextValue(15, 6, "1");
			SetTextValue(13, 20, "1");
		}
		else if (cid == 2)
		{
			nowgaintx = 2;
			SetTextValue(15, 6, "2");
			SetTextValue(13, 20, "2");
		}
		else if (cid == 3)
		{
			nowgaintx = 3;
			SetTextValue(15, 6, "3");
			SetTextValue(13, 20, "3");
		}
	}
	else if (scid == 16)// Screen16界面
	{
		if (cid == 5)
		{
			SetScreen(1);
		}
		else if (cid == 6)
		{
			W25QXX_Read((u8 *)&mnormol, ADDR_MN, 8);
			W25QXX_Read((u8 *)&mpulse, ADDR_MP, 8);
			if (mnormol == 0xFFFFFFFFFFFFFFFF)
			{
				// 空数据，未写入过
				mnormol = 1; // 设置默认值
			}
			if (mpulse == 0xFFFFFFFFFFFFFFFF)
			{
				// 空数据，未写入过
				mpulse = 1; // 设置默认值
			}
			SetTextFloat(16, 3, mnormol, 3, 0);
			SetTextFloat(16, 4, mpulse, 3, 0);
			SetTextValue(16, 8, "读取成功");
			delay_ms(100);
			SetTextValue(16, 8, " ");
		}
		else if (cid == 7)
		{
			W25QXX_Write((u8 *)&mnormol, ADDR_MN, 8);
			W25QXX_Write((u8 *)&mpulse, ADDR_MP, 8);
			SetTextValue(16, 8, "保存成功");
			delay_ms(100);
			SetTextValue(16, 8, " ");
		}
	}
}

void getnowtxid(int cid, double value)
{
	char buf[100];
	for (int i = 0; i < 4; i++)
	{
		if (cid == txs1[i])
		{
			four_gears[nowgaintx - 1].pair[i + nowpage * 4].ad_value = value;
			sprintf(buf, "getnowtxid ad_value:%d ,%f,%d,%d\r\n", cid, value, nowgaintx, i + nowpage * 4);
			Uart4send((uint8_t *)buf, strlen(buf));
			SetTextFloat(13, 23, value, 3, 0);
			delay_ms(500);
			SetTextValue(13, 23, " ");
		}
		else if (cid == txs2[i])
		{
			four_gears[nowgaintx - 1].pair[i + nowpage * 4].radiation_value = value;
			sprintf(buf, "getnowtxid radiation_value:%d ,%f,%d,%d\r\n", cid, value, nowgaintx, i + nowpage * 4);
			Uart4send((uint8_t *)buf, strlen(buf));
			SetTextFloat(13, 23, value, 3, 0);
			delay_ms(500);
			SetTextValue(13, 23, " ");
		}
	}
}
void textChanged(int scid, int cid, double value)
{

	if (scid == 7)
	{
		if (cid == 2)
		{
			coe[4] = value;
		}
	}
	for (int i = 0; i < 8; i++)
	{
		// printf("xvalue[%d]:%f,yvalue[%d]:%f\r\n",i,xvalue[i],i,yvalue[i]);
	}
	if (scid == 9)
	{
		if (cid == 2)
		{

			if (value == 135246)
			{
				SetTextValue(9, 4, "密码正确");

				delay_ms(500);
				SetTextValue(9, 4, "  ");
				fflash = 2;
				SetScreen(1);
			}
			else
			{
				SetTextValue(9, 4, "密码错误");
				delay_ms(500);
				SetTextInt32(9, 4, value, 0, 0);
				delay_ms(500);
				SetTextValue(9, 4, "  ");
			}
		}
	}
	if (scid == 10)
	{
		if (cid == 29)
		{
			coe2[0] = value;
		}
		else if (cid == 30)
		{
			coe2[1] = value;
		}
		else if (cid == 31)
		{
			coe2[2] = value;
		}
		else if (cid == 32)
		{
			coe2[3] = value;
		}
		printf("coe:%d, %f\r\n", cid, value);
		// printf("scid:%d,cid:%d,%f\r\n",scid,cid,value);
	}
	if (scid == 11)
	{
		if (cid == 3)
		{
			pa5multi2[0] = value;
		}
		else if (cid == 4)
		{
			pa5multi2[1] = value;
		}
		//	printf("scid:%d,cid:%d,%f\r\n",scid,cid,value);
	}
	if (scid == 13)
	{
		getnowtxid(cid, value);
	}
	if (scid == 16)
	{
		if (cid == 3)
		{
			mnormol = value;
			SetTextValue(16, 8, " ");
			SetTextFloat(16, 8, value, 3, 0);
			delay_ms(500);
			SetTextValue(16, 8, " ");
		}
		else if (cid == 4)
		{
			mpulse = value;
			SetTextValue(16, 8, " ");
			SetTextFloat(16, 8, value, 3, 0);
			delay_ms(500);
			SetTextValue(16, 8, " ");
		}
	}
}

void NotifyReadFlash(uint8 status, uint8 *_data, uint16 length)
{
	//		CDC_Transmit_FS((uint8_t*)_data,40);

	//		for (int i = 0; i < 5; i++) {
	//        // 计算每个double对应的起始索引（i*8）
	//        coe[i] = bytesToDouble(&_data[i * 8]);
	//    }
	// TODO: 添加用户代码
	memcpy(coe, _data, length);
	SetTextFloat(10, 29, coe2[0], 5, 1);
	SetTextFloat(10, 30, coe2[1], 5, 1);
	SetTextFloat(10, 31, coe2[2], 5, 1);
	SetTextFloat(10, 32, coe2[3], 5, 1);
	SetTextInt32(7, 2, coe[4], 0, 0);

	initstate = 1;
}
void startTimer()
{
	fpulse = 0;
	fflash = 1;
}
void stopTimer()
{
	StopTimer(0, 1);
}
extern u32 sleepcount;
extern u32 sleepmax;
extern u32 wakemax;
extern u32 wakecount;
extern int f4g;
void set4g(int v)
{
	if (v == 0)
	{
		// HAL_TIM_Base_Stop(&TIM3_Handler);
		f4g = 0;
		PBout(4) = 1;
		sleepcount = 0;
		wakecount = 0;
		// HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_SET);
	}
	else if (v == 1)
	{
		// HAL_TIM_Base_Stop(&TIM3_Handler);
		f4g = 0;
		PBout(4) = 0;
		sleepcount = 0;
		wakecount = 0;
		// HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_RESET);
	}
	else if (v == 2)
	{

		PBout(4) = 0;
		// HAL_TIM_Base_Start_IT(&TIM3_Handler);
		f4g = 1;
		sleepmax = 60 - 15;
		sleepcount = 0;
		wakecount = 0;
		// HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_RESET);
	}
	else if (v == 3)
	{
		PBout(4) = 0;
		// HAL_TIM_Base_Start_IT(&TIM3_Handler);
		f4g = 1;
		sleepmax = 60 * 5 - 15;
		sleepcount = 0;
		wakecount = 0;
		// HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_RESET);
	}
	else if (v == 4)
	{
		PBout(4) = 0;
		// HAL_TIM_Base_Start_IT(&TIM3_Handler);
		f4g = 1;
		sleepmax = 60 * 10 - 15;
		sleepcount = 0;
		wakecount = 0;
		/// HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_RESET);
	}
}
extern u8 cd4051now;
extern u8 screennow;
extern u16 screencount;
extern int screenmax;
extern u8 pa5;
void selectorChanged(u16 screen_id, u16 control_id, u8 v)
{

	// printf("selector %d %d:%d\r\n",screen_id,control_id,v);
	if (screen_id == 2 && control_id == 1)
	{
		cd4051_change_channal(v);
		cd4051now = v;
		char buf[100];
		sprintf(buf, "cd4051now %d\r\n", cd4051now);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		W25QXX_Write(&v, ADDR_CD4051, 1);
	}
	else if (screen_id == 3 && control_id == 1)
	{
		g4now = v;
		char buf[100];
		sprintf(buf, "设置成功 %d\r\n", g4now);
		// Uart4send((uint8_t *)buf, strlen((char *)buf));
		W25QXX_Write(&v, ADDR_4G, 8);
		set4g(v);
		SetTextValue(3, 3, (unsigned char *)buf);
		delay_ms(500);
		SetTextValue(3, 3, (unsigned char *)" ");
		// cd4051_change_channal(v);
	}
	else if (screen_id == 5 && control_id == 1)
	{
		screennow = v;
		W25QXX_Write(&screennow, ADDR_SCREEN, 1);
		screencount = 0;
		if (v == 0)
		{
			screenmax = 60;
		}
		else if (v == 1)
		{
			screenmax = 60 * 5;
		}
		else if (v == 2)
		{
			screenmax = 60 * 10;
		}
		else if (v == 3)
		{
			screenmax = -1;
		}
	}
	else if (screen_id == 8 && control_id == 2)
	{
		pa5 = v;
		PAout(5) = v;
		W25QXX_Write(&pa5, ADDR_PA5, 1);
	}
}
u8 timerinit = 0;
/// @brief 处理UART1 串口屏幕接收到的消息，根据消息内容执行相应的操作
void ProcessMessageUart1(uint8 *cmd, int size)
{

	if (cmd[1] == 0xb1)
	{
		// 0x43 时间定时到期
		if (cmd[2] == 0x43)
		{
			if (ftimer)
			{
				// Uart4SendString("时间定时到期\r\n");
				timerinit = 1;
				sendalldatatomain();
				startTimer();
			}
		}
		// 0x11控件
		else if (cmd[2] == 0x11)
		{

			screencount = 0;
			u16 screen_id = cmd[3] * 256 + cmd[4];
			u16 control_id = cmd[5] * 256 + cmd[6];

			// 0x10 按钮
			if (cmd[7] == 0x10)
			{
				// 0x00 弹起，0x01按下
				if (cmd[9] == 0x00)
				{
					pbclicked(screen_id, control_id);
				}
			}
			// 0x11 文本
			else if (cmd[7] == 0x11)
			{
				// 文本长度为size-13
				char str[size - 13];
				for (int j = 0; j < size - 13; j++)
				{
					str[j] = cmd[j + 8];
				}
				// printf("\r\n");
				// print_char_array_as_hex(str, size-13, 1, 1);
				// double vv = strtod(str,str[size-14]);
				double v = string_to_double(str, size - 13);
				//int length = sizeof(str) / sizeof(str[0]);
				// printf("screen_id:%d,control_id:%d,v:%f,size:%d",screen_id,control_id,v,length);
				// printf("\r\n");
				// print_char_array_as_hex(cmd, size, 1, 1);
				textChanged(screen_id, control_id, v);
			}
			// 0x1b 滑动选择控件
			else if (cmd[7] == 0x1b)
			{
				u8 v = cmd[8];
				selectorChanged(screen_id, control_id, v);
			}
		}
	}
	// 0xf7 rtc
	else if (cmd[1] == 0xf7)
	{

		//		HAL_UART_Transmit(&UART2_Handler,(uint8_t*)cmd,size,1000);	//发送接收到的数据
		//		while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
		//u8 tbuf[40];
		__HAL_RTC_WRITEPROTECTION_DISABLE(&RTC_Handler);
		// sprintf((char*)tbuf,"Time:%02d:%02d:%02d",cmd[6],cmd[7],cmd[8]);
		// HAL_UART_Transmit(&UART2_Handler,(uint8_t*)tbuf,40,1000);	//发送接收到的数据
		// while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
		// SetTextValue(0,21,tbuf);
		// sprintf((char*)tbuf,"Date:20%02d-%02d-%02d   %02d",cmd[2],cmd[3],cmd[5],cmd[4]);
		// SetTextValue(0,23,tbuf);

		// HAL_UART_Transmit(&UART2_Handler,(uint8_t*)tbuf,40,1000);	//发送接收到的数据
		// while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
		u8 hour;
		u8 min;
		u8 sec;
		u8 year;
		u8 month;
		u8 date;
		u8 week;
		hour = ((cmd[6] & 0xf0) >> 4) * 10 + (cmd[6] & 0x0f);
		min = ((cmd[7] & 0xf0) >> 4) * 10 + (cmd[7] & 0x0f);
		sec = ((cmd[8] & 0xf0) >> 4) * 10 + (cmd[8] & 0x0f);
		year = ((cmd[2] & 0xf0) >> 4) * 10 + (cmd[2] & 0x0f);
		month = ((cmd[3] & 0xf0) >> 4) * 10 + (cmd[3] & 0x0f);
		date = ((cmd[5] & 0xf0) >> 4) * 10 + (cmd[5] & 0x0f);
		week = ((cmd[4] & 0xf0) >> 4) * 10 + (cmd[4] & 0x0f);

		RTC_Set_Time(hour, min, sec, RTC_HOURFORMAT_24);

		RTC_Set_Date(year, month, date, week);

		//		RTC_DateTypeDef sDate;
		//		RTC_TimeTypeDef sTime;
		//		sDate.Year=cmd[2];
		//		sDate.Month=cmd[3];
		//		sDate.WeekDay=cmd[4];
		//		sDate.Date=cmd[5];
		//		sTime.Hours=cmd[6];
		//		sTime.Minutes=cmd[7];
		//		sTime.Seconds=cmd[8];
		//		sTime.TimeFormat = RTC_HOURFORMAT_24;  // 24小时制
		//		sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
		//		sTime.StoreOperation = RTC_STOREOPERATION_RESET;
		//
		//		HAL_RTC_SetDate(&RTC_Handler, &sDate, RTC_FORMAT_BIN);
		//		HAL_RTC_SetTime(&RTC_Handler, &sTime, RTC_FORMAT_BIN);

		__HAL_RTC_WRITEPROTECTION_ENABLE(&RTC_Handler);
	}
	else if (cmd[1] == 0x0b)
	{
		NotifyReadFlash(1, cmd_buffer + 2, size - 6);
	}
}
