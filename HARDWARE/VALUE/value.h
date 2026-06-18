#ifndef _VALUE_H
#define _VALUE_H
#include "stdint.h"
#include "string.h"
// 新增：添加打印所需头文件（根据你的平台修改，裸机用串口打印如usart.h，仿真用stdio.h）
#include "stdio.h"  
#include "rs485.h"
#include <stdlib.h> 
#include <math.h>


// 核心宏定义（确保数值准确）
#define GEAR_TOTAL_NUM     4
#define PAIR_TOTAL_NUM     25
#define DOUBLE_BYTE_LEN 8 
#define GEAR_PAIR_BYTE_LEN (2 * DOUBLE_BYTE_LEN)  // 每组2个double=16字节
#define GEAR_TOTAL_BYTE_LEN (PAIR_TOTAL_NUM * GEAR_PAIR_BYTE_LEN)  // 单档位总字节数=400
// 在你宏定义处添加
#define VALID_FLAG_ADDR   0x00000F00   // 标志位存放地址（独立扇区）
#define VALID_MAGIC       0xAA55AA55   // 有效数据标志
//typedef struct {
//    double ad_value;         // double类型，占用8字节
//    double radiation_value;  // double类型，占用8字节
//} AD_Radiation_Pair;

//// 定义每档的数据结构（25组数据，包含AD最值）
//typedef struct {
//    AD_Radiation_Pair pair[25];// 每档25组数据
//    uint16_t ad_min;           // 该档AD最小值（预处理后更新）
//    uint16_t ad_max;           // 该档AD最大值（预处理后更新）
//} Gear_Data;
// 强制8字节对齐的结构体（解决内存错位核心）
typedef struct {
    double ad_value;          // 8字节
    double radiation_value;   // 8字节
} __attribute__((aligned(8))) Gear_Pair;  // 每组16字节，强制8字节对齐

typedef struct {
	 double ad_min;           // 该档AD最小值（预处理后更新）
    double ad_max;           // 该档AD最大值（预处理后更新）
    Gear_Pair pair[PAIR_TOTAL_NUM];       // 25组×16=400字节
	  
} __attribute__((aligned(8))) Gear_Data;

extern Gear_Data four_gears[4];

void Gear_Data_Sort_All_By_AD(void);
uint8_t Gear_Data_Write_To_W25QXX(uint8_t gear_idx, uint8_t pair_idx, double ad_val, double rad_val);
uint8_t Gear_Data_All_Init_From_W25QXX(uint8_t is_print);
void Gear_Data_Print_One_Pair(uint8_t gear_idx, uint8_t pair_idx, double ad_val, double rad_val);
uint8_t Gear_Data_Preprocess(uint8_t gear_idx);
double Gear_Data_Get_Rad_By_Linear_Interp(uint8_t gear_idx, double target_ad);
uint8_t Gear_Data_Cycle_Write_All_To_W25QXX(int gear_idx);
double Gear_Data_Get_Rad_pulse(int gain ,double target_ad);
uint8_t Gear_Data_Save_Safe(uint8_t gear_idx);
void Flash_Set_Valid_Flag(void);
void Gear_Data_Sort_Pair_By_AD(Gear_Data* gear_data);
#endif
