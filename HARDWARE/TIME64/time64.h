#ifndef __TIME64_H
#define __TIME64_H

#include <stdint.h>
#include <string.h>
#include "rtc.h"
#include "timer.h"
#include "main.h"
// 函数声明
// 1. 将时间结构体转换为64位整数（8字节存储）
uint64_t Time64_StructToUint64(const Time64_Struct *time);

// 2. 将64位整数解析为时间结构体
uint8_t Time64_Uint64ToStruct(uint64_t time64, Time64_Struct *time);

// 3. 判断闰年（解析日期时需用到）
uint8_t Time64_IsLeapYear(uint16_t year);

uint8_t Time64_ParseString(const uint8_t *str, Time64_Struct *time);

/**
 * @brief  将uint64_t格式时间解析为Time64_Struct结构体
 * @param  time64：待解析的64位时间（通过Time64_StructToUint64生成）
 * @param  time：输出的时间结构体指针
 * @retval 1：解析成功且时间合法，0：解析失败或时间无效
 */
uint8_t TimeInterval_Uint64ToStruct(uint64_t time64, Time64_Struct *time);

/**
 * @brief  将Time64_Struct结构体转换为总秒数（从公元0年开始）
 * @param  time：时间结构体指针
 * @retval 总秒数（int64_t类型，支持大范围时间计算）
 */
int64_t TimeInterval_StructToTotalSec(const Time64_Struct *time);

/**
 * @brief  计算两个64位时间之间按60秒间隔的记录次数
 * @param  time1：第一个时间（基准时间）
 * @param  time2：第二个时间（对比时间）
 * @retval 间隔次数：
 *         正数 → time2比time1晚，数值为间隔次数
 *         负数 → time2比time1早，绝对值为间隔次数
 *         0 → 解析失败或间隔小于60秒
 */
int32_t TimeInterval_Calc60sCount(uint64_t time1, uint64_t time2);
void Time_AddSeconds(Time64_Struct *time, int32_t add_seconds);
Time64_Struct RTC_GetCurrentTime64(void);
uint64_t Time64_StructToUint64(const Time64_Struct *time);
#endif // __TIME64_H

