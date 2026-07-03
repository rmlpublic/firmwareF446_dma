#ifndef _VALUE_H
#define _VALUE_H
#include "stdint.h"
#include "string.h"
// 新增：添加打印所需头文件（根据你的平台修改，裸机用串口打印如usart.h，仿真用stdio.h）
#include "stdio.h"  
#include "rs485.h"
#include <stdlib.h> 
#include <math.h>

double Get_Rad_By_Linear_Interp(uint8_t gear_idx, double nopga_adc);
void FloatTo4DigitStr(double value, char *buffer, int bufferSize);
#endif
