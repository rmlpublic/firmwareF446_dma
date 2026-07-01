#ifndef _VALUE_H
#define _VALUE_H
#include "stdint.h"
#include "string.h"
// 新增：添加打印所需头文件（根据你的平台修改，裸机用串口打印如usart.h，仿真用stdio.h）
#include "stdio.h"  
#include "rs485.h"
#include <stdlib.h> 
#include <math.h>

/// @brief 所有课配置参数
typedef struct {
    int64_t buzzThreshold;  //蜂鸣器开启门限，单位nGy/h
    double adjustRate[6];   //各分段的调整系数，默认1，共5点分成6段
    int64_t password;      //密码为8位十进制数字，转换为数值存储
} __attribute__((aligned(8))) ConfigParams; // 强制8字节对齐的结构体（解决内存错位核心）

extern ConfigParams gConfigParams; //可配置参数的当前值

double Get_Rad_By_Linear_Interp(uint8_t gear_idx, double nopga_adc);
void LoadConfigParams(void);
void SaveConfigParams(void);
#endif
