/// 实时时间处理模块

#include "time64.h"

// 每个月份的天数（非闰年），索引0对应1月，索引11对应12月
static const uint8_t g_month_days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
// 声明RTC句柄（需与你的工程中RTC初始化句柄一致，此处为示例名）
extern RTC_HandleTypeDef RTC_Handler;
/**
 * @brief  判断是否为闰年
 * @param  year：待判断的年份（结构体中的原始year值）
 * @retval 1：闰年，0：非闰年
 */
uint8_t Time64_IsLeapYear(uint16_t year)
{
    // 实际年份 = 结构体year值 + 偏移（如项目中用2000为基准，则year实际为2000+结构体year）
    // 此处默认结构体year为实际年份，若有偏移需修改（如year += 2000）
    if ((year % 4 == 0 && year % 100 != 0) || (year % 400 == 0))
    {
        return 1;
    }
    return 0;
}

/**
 * @brief  时间结构体转64位整数
 * @param  time：待转换的时间结构体指针（需确保各字段值合法）
 * @retval 转换后的64位整数（8字节存储）
 */
// uint64_t Time64_StructToUint64(const Time64_Struct *time)
//{
//     uint64_t time64 = 0;
//     // 按位分配拼接：年(12位)<<26 | 月(4位)<<22 | 日(5位)<<17 | 时(5位)<<12 | 分(6位)<<6 | 秒(6位)
//     time64 |= ((uint64_t)(time->year & 0xFFF)) << 26;  // 年：取低12位，左移26位
//     time64 |= ((uint64_t)(time->month & 0xF)) << 22;  // 月：取低4位，左移22位
//     time64 |= ((uint64_t)(time->day & 0x1F)) << 17;   // 日：取低5位，左移17位
//     time64 |= ((uint64_t)(time->hour & 0x1F)) << 12;  // 时：取低5位，左移12位
//     time64 |= ((uint64_t)(time->minute & 0x3F)) << 6; // 分：取低6位，左移6位
//     time64 |= (uint64_t)(time->second & 0x3F);        // 秒：取低6位，不偏移
//     return time64;
// }
uint64_t Time64_StructToUint64(const Time64_Struct *time)
{
    if (time == NULL)
        return 0; // 补充空指针检查（原代码缺失，避免崩溃）

    uint64_t time64 = 0;
    // 关键修复：年份掩码从0xFFF（12位）改为0xFFFF（16位），确保高位不丢失
    time64 |= ((uint64_t)(time->year & 0xFFFF)) << 26; // 年：16位（支持0~65535年），左移26位（与解析逻辑匹配）
    time64 |= ((uint64_t)(time->month & 0xF)) << 22;   // 月：4位（不变，解析逻辑匹配）
    time64 |= ((uint64_t)(time->day & 0x1F)) << 17;    // 日：5位（不变，解析逻辑匹配）
    time64 |= ((uint64_t)(time->hour & 0x1F)) << 12;   // 时：5位（不变，解析逻辑匹配）
    time64 |= ((uint64_t)(time->minute & 0x3F)) << 6;  // 分：6位（不变，解析逻辑匹配）
    time64 |= (uint64_t)(time->second & 0x3F);         // 秒：6位（不变，解析逻辑匹配）
    return time64;
}
/**
 * @brief  64位整数转时间结构体
 * @param  time64：待解析的64位时间整数
 * @param  time：存储解析结果的结构体指针
 * @retval 1：解析成功且数据合法，0：解析后数据不合法（如月份13、日期32）
 */
uint8_t Time64_Uint64ToStruct(uint64_t time64, Time64_Struct *time)
{
    // 按位提取各字段
    time->year = (uint16_t)((time64 >> 26) & 0xFFF); // 年：右移26位，取低12位
    time->month = (uint8_t)((time64 >> 22) & 0xF);   // 月：右移22位，取低4位
    time->day = (uint8_t)((time64 >> 17) & 0x1F);    // 日：右移17位，取低5位
    time->hour = (uint8_t)((time64 >> 12) & 0x1F);   // 时：右移12位，取低5位
    time->minute = (uint8_t)((time64 >> 6) & 0x3F);  // 分：右移6位，取低6位
    time->second = (uint8_t)(time64 & 0x3F);         // 秒：直接取低6位

    // 校验数据合法性（避免解析出无效时间，如月份0/13、日期32等）
    if (time->month < 1 || time->month > 12)
        return 0;
    if (time->hour > 23 || time->minute > 59 || time->second > 59)
        return 0;

    // 校验日期（根据月份和闰年判断）
    uint8_t max_day = g_month_days[time->month - 1];
    if (time->month == 2 && Time64_IsLeapYear(time->year))
    {
        max_day = 29; // 闰年2月29天
    }
    if (time->day < 1 || time->day > max_day)
        return 0;

    return 1; // 解析合法
}
/**
 * @brief  将"YYYY/MM/DD HH:MM:SS"格式字符串解析为时间结构体
 * @param  str: 输入字符串，格式必须为"YYYY/MM/DD HH:MM:SS"
 * @param  time: 输出时间结构体指针
 * @retval 1: 解析成功且时间合法，0: 解析失败或时间不合法
 */
uint8_t Time64_ParseString(const uint8_t *str, Time64_Struct *time)
{
    // 检查输入合法性（字符串长度至少为19，格式如"1980/01/01 05:30:00"）
    if (str == NULL || time == NULL || strlen((char *)str) < 19)
    {
        return 0;
    }

    // 检查格式分隔符是否正确
    if (str[4] != '/' || str[7] != '/' || str[10] != ' ' ||
        str[13] != ':' || str[16] != ':')
    {
        return 0;
    }

    // 提取各字段并转换为数字（字符转数字：'0'->0，...，'9'->9）
    uint16_t year = ((str[0] - '0') * 1000) + // 年千位
                    ((str[1] - '0') * 100) +  // 年百位
                    ((str[2] - '0') * 10) +   // 年十位
                    (str[3] - '0');           // 年个位

    uint8_t month = (str[5] - '0') * 10 + (str[6] - '0');    // 月
    uint8_t day = (str[8] - '0') * 10 + (str[9] - '0');      // 日
    uint8_t hour = (str[11] - '0') * 10 + (str[12] - '0');   // 时
    uint8_t minute = (str[14] - '0') * 10 + (str[15] - '0'); // 分
    uint8_t second = (str[17] - '0') * 10 + (str[18] - '0'); // 秒

    // 填充结构体
    time->year = year;
    time->month = month;
    time->day = day;
    time->hour = hour;
    time->minute = minute;
    time->second = second;

    // 调用已有函数校验时间合法性
    return Time64_Uint64ToStruct(Time64_StructToUint64(time), time);
}

/**
 * @brief  静态辅助函数：计算从公元0年到指定日期的总天数
 * @param  year：年份（Time64_Struct中的year值）
 * @param  month：月份（1-12）
 * @param  day：日期（1-31）
 * @retval 总天数（uint32_t类型，支持最大约4294万年）
 */
static uint32_t get_total_days(uint16_t year, uint8_t month, uint8_t day)
{
    uint32_t days = 0;

    // 1. 累加完整年份的天数（包含闰年）
    for (uint16_t y = 0; y < year; y++)
    {
        days += 365;
        if (Time64_IsLeapYear(y))
        { // 复用time64.h中的闰年判断函数
            days += 1;
        }
    }

    // 2. 累加当月之前的月份天数（处理闰年2月）
    for (uint8_t m = 1; m < month; m++)
    {
        days += g_month_days[m - 1];
        // 闰年且当前月为2月时，额外加1天
        if (m == 2 && Time64_IsLeapYear(year))
        {
            days += 1;
        }
    }

    // 3. 累加当月天数（日期从1开始，需减1）
    days += (day - 1);

    return days;
}

/**
 * @brief  实现：将uint64_t格式时间解析为Time64_Struct结构体
 */
uint8_t TimeInterval_Uint64ToStruct(uint64_t time64, Time64_Struct *time)
{
    // 输入合法性检查
    if (time == NULL)
    {
        return 0;
    }

    // 按原位分配规则提取各字段（与Time64_StructToUint64严格对应）
    time->year = (uint16_t)((time64 >> 26) & 0xFFF); // 年：12位（0xFFF）
    time->month = (uint8_t)((time64 >> 22) & 0xF);   // 月：4位（0xF）
    time->day = (uint8_t)((time64 >> 17) & 0x1F);    // 日：5位（0x1F）
    time->hour = (uint8_t)((time64 >> 12) & 0x1F);   // 时：5位（0x1F）
    time->minute = (uint8_t)((time64 >> 6) & 0x3F);  // 分：6位（0x3F）
    time->second = (uint8_t)(time64 & 0x3F);         // 秒：6位（0x3F）

    // 校验时间合法性（避免无效值）
    // 1. 校验月、时、分、秒范围
    if (time->month < 1 || time->month > 12)
        return 0;
    if (time->hour > 23 || time->minute > 59 || time->second > 59)
        return 0;

    // 2. 校验日期范围（结合闰年）
    uint8_t max_day = g_month_days[time->month - 1];
    if (time->month == 2 && Time64_IsLeapYear(time->year))
    {
        max_day = 29; // 闰年2月29天
    }
    if (time->day < 1 || time->day > max_day)
        return 0;

    return 1;
}

/**
 * @brief  实现：将Time64_Struct结构体转换为总秒数
 */
int64_t TimeInterval_StructToTotalSec(const Time64_Struct *time)
{
    // 输入合法性检查
    if (time == NULL)
    {
        return 0;
    }

    int64_t total_sec = 0;
    // 1. 天数转秒数（每天86400秒）
    total_sec = (int64_t)get_total_days(time->year, time->month, time->day) * 86400LL;
    // 2. 累加当天的时、分、秒
    total_sec += (int64_t)time->hour * 3600LL; // 小时→秒（1小时=3600秒）
    total_sec += (int64_t)time->minute * 60LL; // 分钟→秒（1分钟=60秒）
    total_sec += (int64_t)time->second;        // 秒

    return total_sec;
}

/**
 * @brief  实现：计算两个64位时间之间按60秒间隔的记录次数
 */
int32_t TimeInterval_Calc60sCount(uint64_t time1, uint64_t time2)
{
    Time64_Struct t1, t2;
    // 1. 解析两个64位时间
    if (TimeInterval_Uint64ToStruct(time1, &t1) == 0 ||
        TimeInterval_Uint64ToStruct(time2, &t2) == 0)
    {
        return 0; // 解析失败，返回0
    }

    // 2. 转换为总秒数
    int64_t sec1 = TimeInterval_StructToTotalSec(&t1);
    int64_t sec2 = TimeInterval_StructToTotalSec(&t2);

    // 3. 计算时间差并除以60，得到间隔次数（自动向下取整）
    return (int32_t)((sec2 - sec1) / 60LL);
}
// 辅助函数：给时间结构体累加指定秒数（处理进位）
void Time_AddSeconds(Time64_Struct *time, int32_t add_seconds)
{
    if (time == NULL)
        return;

    // 1. 先转换为总秒数，累加后再转换回结构体（简化进位处理）
    int64_t total_sec = TimeInterval_StructToTotalSec(time);
    total_sec += add_seconds; // 累加秒数（支持正负值）

    // 2. 将总秒数转换回年月日时分秒（核心：处理进位）
    // 计算天数和当天秒数
    int64_t days = total_sec / 86400LL;
    int32_t sec_of_day = total_sec % 86400LL;
    if (sec_of_day < 0)
    { // 处理负秒数（如total_sec为负）
        sec_of_day += 86400;
        days--;
    }

    // 计算当天的时、分、秒
    time->hour = sec_of_day / 3600;
    int32_t rem = sec_of_day % 3600;
    time->minute = rem / 60;
    time->second = rem % 60;

    // 计算年月日（从公元0年1月1日开始累加天数）
    time->year = 0;
    time->month = 1;
    time->day = 1;

    // 累加天数到年月日（处理闰年和月份天数）
    while (days > 0)
    {
        uint16_t year = time->year;
        uint32_t days_in_year = Time64_IsLeapYear(year) ? 366 : 365;

        if (days >= days_in_year)
        {
            days -= days_in_year;
            time->year++;
        }
        else
        {
            // 累加月份
            while (days > 0)
            {
                uint8_t month = time->month;
                uint8_t max_day = g_month_days[month - 1];
                if (month == 2 && Time64_IsLeapYear(year))
                {
                    max_day = 29;
                }

                if (days >= max_day)
                {
                    days -= max_day;
                    time->month++;
                    if (time->month > 12)
                    {
                        time->month = 1;
                        time->year++;
                    }
                }
                else
                {
                    time->day += days;
                    days = 0;
                }
            }
        }
    }
}

/**
 * @brief  校验Time64_Struct合法性（避免无效时间）
 * @param  time：待校验的时间结构体
 * @retval 1=合法，0=非法
 */
static uint8_t Time64_ValidateStruct(const Time64_Struct *time)
{
    if (time == NULL)
        return 0U;

    // 基础范围校验
    if (time->year < 2015 || time->year > 3030 || // 与编码逻辑一致的年份范围
        time->month < 1 || time->month > 12 ||
        time->day < 1 || time->day > 31 ||
        time->hour > 23 || time->minute > 59 || time->second > 59)
    {
        return 0U;
    }

    // 日期细校验（根据月份和闰年）
    uint8_t max_day = g_month_days[time->month - 1];
    if (time->month == 2 && Time64_IsLeapYear(time->year))
    {
        max_day = 29;
    }
    return (time->day <= max_day) ? 1U : 0U;
}
/**
 * @brief  直接通过HAL库读取RTC，转换为Time64_Struct结构体
 * @param  time：输出参数，存储转换后的时间结构体
 * @retval 1=读取成功且时间合法，0=读取失败或时间非法
 * @note   1. 自动适配RTC初始化格式（BCD码/二进制），无需手动转换；
 *         2. 年份基准2015年（RTC_DateStruct.Year为偏移量）；
 *         3. 严格遵循HAL库读取顺序：先读时间，后读日期。
 */
uint8_t RTC_GetTime64Struct(Time64_Struct *time)
{
    if (time == NULL)
        return 0U;

    RTC_TimeTypeDef rtc_time = {0};
    RTC_DateTypeDef rtc_date = {0};

// 确保与RTC初始化格式一致（二选一）
#define RTC_FORMAT RTC_FORMAT_BCD // 你的RTC格式（BCD/二进制）
    // #define RTC_FORMAT  RTC_FORMAT_BIN

    // 读取RTC（先时间后日期）
    if (HAL_RTC_GetTime(&RTC_Handler, &rtc_time, RTC_FORMAT) != HAL_OK)
        return 0U;
    if (HAL_RTC_GetDate(&RTC_Handler, &rtc_date, RTC_FORMAT) != HAL_OK)
        return 0U;

    // 打印RTC原始值（验证偏移量是否为0）
    // printf("RTC原始值：Year=%d（格式：%s）\n",
    //       rtc_date.Year, RTC_FORMAT == RTC_FORMAT_BCD ? "BCD" : "BIN");
    // 预期输出：RTC原始值：Year=0（格式：BCD）

    // 修正年份计算（格式转换+基准年叠加）
    if (RTC_FORMAT == RTC_FORMAT_BCD)
    {
        // BCD码转二进制（0x00→0，避免偏移量错误）
        uint8_t year_offset = ((rtc_date.Year >> 4) * 10) + (rtc_date.Year & 0x0F);
        time->year = 2015 + year_offset; // 基准年2015 + 偏移量0 → 2015
        time->month = ((rtc_date.Month >> 4) * 10) + (rtc_date.Month & 0x0F);
        time->day = ((rtc_date.Date >> 4) * 10) + (rtc_date.Date & 0x0F);
        time->hour = ((rtc_time.Hours >> 4) * 10) + (rtc_time.Hours & 0x0F);
        time->minute = ((rtc_time.Minutes >> 4) * 10) + (rtc_time.Minutes & 0x0F);
        time->second = ((rtc_time.Seconds >> 4) * 10) + (rtc_time.Seconds & 0x0F);
    }
    else
    {
        // 二进制格式：直接取偏移量（限制0-99）
        uint8_t year_offset = rtc_date.Year & 0x63;
        time->year = 2015 + year_offset; // 2015+0=2015
        time->month = rtc_date.Month;
        time->day = rtc_date.Date;
        time->hour = rtc_time.Hours;
        time->minute = rtc_time.Minutes;
        time->second = rtc_time.Seconds;
    }

    // 校验时间合法性
    if (!Time64_ValidateStruct(time))
    {
        memset(time, 0, sizeof(Time64_Struct));
        return 0U;
    }

    // 打印结构体中year的实际值（验证是否为2015）
    // printf("结构体year实际值：%u\n", time->year); // 预期输出：2015

    return 1U;
}

/**
 * @brief  读取RTC并直接获取uint64_t时间戳（整合结构体转换+编码）
 * @retval uint64_t：编码后的时间戳（无效时返回0）
 */
uint64_t RTC_GetCurrentTime64AsUint64(void)
{
    Time64_Struct time;
    if (!RTC_GetTime64Struct(&time))
    {
        return 0ULL; // 读取失败或时间无效
    }

    //    // 结构体编码为uint64_t时间戳（与Time64_Uint64ToStruct解析逻辑对称）
    //    //uint64_t time64 = 0ULL;
    //    Time64_Struct t1;
    //		uint8_t result_buf[100];
    //			HAL_RTC_GetTime(&RTC_Handler,&RTC_TimeStruct,RTC_FORMAT_BIN);
    //			HAL_RTC_GetDate(&RTC_Handler,&RTC_DateStruct,RTC_FORMAT_BIN);
    //		sprintf((char*)result_buf,"#R %04d/%02d/%02d %02d:%02d:%02d \r\n",RTC_DateStruct.Year+2000,RTC_DateStruct.Month,RTC_DateStruct.Date,RTC_TimeStruct.Hours,RTC_TimeStruct.Minutes,RTC_TimeStruct.Seconds);
    //		Uart4send((uint8_t *)result_buf, strlen((char *)result_buf));
    //		delay_ms(10);
    //		uint8_t tt1 = Time64_ParseString(result_buf,&t1);
    //		uint64_t time641 = Time64_StructToUint64(&t1);

    return 0;
}
