#ifndef __W25QXX_H
#define __W25QXX_H
#include "sys.h"
//////////////////////////////////////////////////////////////////////////////////
// 本程序只供学习使用，未经作者许可，不得用于其它任何用途
// ALIENTEK STM32F429开发板
// W25QXX驱动代码
// 正点原子@ALIENTEK
// 技术论坛:www.openedv.com
// 创建日期:2016/1/16
// 版本：V1.0
// 版权所有，盗版必究。
// Copyright(C) 广州市星翼电子科技有限公司 2014-2024
// All rights reserved
//////////////////////////////////////////////////////////////////////////////////

// W25X系列/Q系列芯片列表
// W25Q80  ID  0XEF13
// W25Q16  ID  0XEF14
// W25Q32  ID  0XEF15
// W25Q64  ID  0XEF16
// W25Q128 ID  0XEF17
// W25Q256 ID  0XEF18
#define W25Q80 0XEF13
#define W25Q16 0XEF14
#define W25Q32 0XEF15
#define W25Q64 0XEF16
#define W25Q128 0XEF17
#define W25Q256 0XEF18

extern u16 W25QXX_TYPE; // 定义W25QXX芯片型号

#define W25QXX_CS PBout(12) // W25QXX的片选信号,0选中,1不选中

//////////////////////////////////////////////////////////////////////////////////
// 指令表
#define W25X_WriteEnable 0x06
#define W25X_WriteDisable 0x04
#define W25X_ReadStatusReg1 0x05
#define W25X_ReadStatusReg2 0x35
#define W25X_ReadStatusReg3 0x15
#define W25X_WriteStatusReg1 0x01
#define W25X_WriteStatusReg2 0x31
#define W25X_WriteStatusReg3 0x11
#define W25X_ReadData 0x03
#define W25X_FastReadData 0x0B
#define W25X_FastReadDual 0x3B
#define W25X_PageProgram 0x02
#define W25X_BlockErase 0xD8
#define W25X_SectorErase 0x20
#define W25X_ChipErase 0xC7
#define W25X_PowerDown 0xB9
#define W25X_ReleasePowerDown 0xAB
#define W25X_DeviceID 0xAB
#define W25X_ManufactDeviceID 0x90
#define W25X_JedecDeviceID 0x9F
#define W25X_Enable4ByteAddr 0xB7
#define W25X_Exit4ByteAddr 0xE9

/// Flash相关基础宏定义，尽量放前
#define DOUBLE_SIZE sizeof(double) // double类型大小（默认8字节）
#define SECTOR_SIZE 4096           // 4KB sector size (fixed)
#define PAGE_SIZE 256              // 256B page size (fixed)

// FLASH数据存储结构：
#define ADDR_COE 0
#define ADDR_PA5 40
#define ADDR_4G 48
#define ADDR_SCREEN 56
#define ADDR_PA5_2 100
#define ADDR_CD4051 64

#define COE_INDEX 108
#define ADDR_COE_START 150
#define ADDR_COE_END 158
// #define ADDR_COE2 200
// #define ADDR_COE2_START 232

#define ADDR_MN 200
#define ADDR_MP 208

#define ADDR_COE2_END 240
#define ADDR_COE3 250
#define ADDR_COE3_START 282
#define ADDR_COE3_END 290
#define ADDR_COE4 300
#define ADDR_COE4_START 332
#define ADDR_COE4_END 340

// 留空by rml，避免误写
#define ADDR_CONFIG 400 // 可配置数据结构开始位置，长度sizeof(ConfigParams)

#define ADDR_START_TIME 1000 // 十进制
#define ADDR_COUNT 1008

#define ADDR_COMPENSATION 1016 // 挡位数据调整系数，共5档，每档8字节(double)

#define FLASH_START_ADDR 0x00002000
#define FLASH_TOTAL_SIZE 0x1000000
#define USED_SIZE_LIMIT 0xA00008

// 1. datacount存储扇区配置（0x1000~0x2000，4KB扇区，仅存datacount）
#define COUNT_SECTOR_START 0x2000UL                                   // 计数存储起始地址（扇区起始）
#define COUNT_SECTOR_END 0x2FFFUL                                     // 计数存储结束地址（4KB：0x1000~0x1FFF）
#define COUNT_SECTOR_SIZE (COUNT_SECTOR_END - COUNT_SECTOR_START + 1) // 4096字节
#define FLASH_DATA_START 0x3000UL                                     // 数据存储起始地址（避开计数扇区）
#define DATA_BLOCK_SIZE (2 * DOUBLE_SIZE)                             // 单个数据块：data(8) + time(8) = 16字节
#define MAX_DATA_COUNT 1048320UL                                      // Fast test: 2 sectors × 256 data（适配W25Q128容量，留冗余）
#define DATA_PER_SECTOR 256                                           // Data per 4KB sector (fixed)

// 2. datacount核心配置（改为uint64_t，8字节）
#define DATACOUNT_TYPE uint64_t               // 计数类型：uint64_t（支持0~18446744073709551615）
#define DATACOUNT_SIZE sizeof(DATACOUNT_TYPE) // 存储大小：8字节
#define COUNT_ADDR_STEP DATACOUNT_SIZE        // 地址步长：每次+8字节（避免覆盖）

// 3. 扇区可存储的最大datacount记录数（4096字节 ÷ 8字节 = 512条）
#define MAX_COUNT_RECORDS (COUNT_SECTOR_SIZE / DATACOUNT_SIZE) // 512条（关键修改）

// 4. 数据存储配置（与原有write_data逻辑适配）
#define VALID_FLAG_ADDR 0x00000F00 // 标志位存放地址（独立扇区）
#define VALID_MAGIC 0xAA55AA55     // 有效数据标志

#define MAX_COUNT MAX_DATA_COUNT // 436906

//////// 前段早期无用数据待后删除，先确认新代码可以运行。

////// 可配置数据相关数据与函数
/// @brief 所有可配置参数
typedef struct
{
    int64_t buzzThreshold;                  // 蜂鸣器开启门限，单位nGy/h
    double adjustRate[6];                   // 各分段的调整系数，默认1，共5点分成6段
    int64_t password;                       // 密码为8位十进制数字，转换为数值存储，未用
    int32_t deviceAddr;                     // 设备地址，用于485多设备通信
    int32_t validFlag;                      // 有效数据标志
} __attribute__((aligned(8))) ConfigParams; // 强制8字节对齐的结构体（解决内存错位核心）
extern ConfigParams gConfigParams;          // 可配置参数的当前值
void LoadConfigParams(void);
void SaveConfigParams(void);

//////W25QXX驱动相关函数声明
void W25QXX_Init(void);
u16 W25QXX_ReadID(void);               // 读取FLASH ID
u8 W25QXX_ReadSR(u8 regno);            // 读取状态寄存器
void W25QXX_4ByteAddr_Enable(void);    // 使能4字节地址模式
void W25QXX_Write_SR(u8 regno, u8 sr); // 写状态寄存器
void W25QXX_Write_Enable(void);        // 写使能
void W25QXX_Write_Disable(void);       // 写保护
void W25QXX_Write_NoCheck(u8 *pBuffer, u32 WriteAddr, u16 NumByteToWrite);
void W25QXX_Read(u8 *pBuffer, u32 ReadAddr, u16 NumByteToRead);    // 读取flash
void W25QXX_Write(u8 *pBuffer, u32 WriteAddr, u16 NumByteToWrite); // 写入flash
void W25QXX_Erase_Chip(void);                                      // 整片擦除
void W25QXX_Erase_Sector(u32 Dst_Sector);                          // 扇区擦除
void W25QXX_Wait_Busy(void);                                       // 等待空闲
void W25QXX_PowerDown(void);                                       // 进入掉电模式
void W25QXX_WAKEUP(void);                                          // 唤醒
double Flash_readaddr(void);
double read_double(u32 addr);
void write_double(double data);
uint8_t write_data(double data, uint64_t time);
void read_data(uint64_t count, double *data, int64_t *time);
uint8_t write_data_count(double data, uint64_t time, uint64_t count);
void W25QXX_Write_NoCopy(u8 *pBuffer, u32 WriteAddr, u16 NumByteToWrite);

//////// 测试数据存储相关变量
extern uint64_t datacount;
extern DATACOUNT_TYPE g_datacount;                         // 当前计数（RAM缓存，掉电前写入Flash）
static uint32_t g_current_count_addr = COUNT_SECTOR_START; // 下一个计数写入地址
DATACOUNT_TYPE datacount_update(void);
DATACOUNT_TYPE datacount_init(void);
static uint8_t check_addr_has_data(uint32_t check_addr, uint16_t check_len);
void datacount_clear(void);
uint8_t datacount_reset(DATACOUNT_TYPE init_value);
uint8_t write_data_cycle(double data1, double data2, uint64_t time);
int64_t readEarliestWrittenTime(void);
void Flash_Set_Valid_Flag(void); //???干啥用的？

#endif
