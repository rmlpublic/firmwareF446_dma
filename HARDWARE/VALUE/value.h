#ifndef _VALUE_H
#define _VALUE_H
#include "stdint.h"
#include "string.h"
// 新增：添加打印所需头文件（根据你的平台修改，裸机用串口打印如usart.h，仿真用stdio.h）
#include "stdio.h"  
#include "rs485.h"
#include <stdlib.h> 
#include <math.h>


// 在你宏定义处添加
#define VALID_FLAG_ADDR   0x00000F00   // 标志位存放地址（独立扇区）
#define VALID_MAGIC       0xAA55AA55   // 有效数据标志
void Flash_Set_Valid_Flag(void); //???干啥用的？

double Get_Rad_By_Linear_Interp(uint8_t gear_idx, double nopga_adc);
#endif
