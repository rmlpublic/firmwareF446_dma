/// AD值到辐射值数据转换模块

#include "w25qxx.h"
#include "stdint.h"
#include "string.h"
// 新增：添加打印所需头文件（根据你的平台修改，裸机用串口打印如usart.h，仿真用stdio.h）
#include "stdio.h"
#include "value.h"
#include "delay.h"

/// @brief 根据刻度区系数调整辐射输出值
/// @param radio ：调整前的辐射值
/// @return 调整后的辐射值
float adjusted_radio(float radio)
{
    /*
        分6个刻度区间，分别是：
        0nGy/h-----600nGy/h
        600nGy/h-----6300nGy/h
        6300nGy/h-----50μGy/h
        50μGy/h-----30mGy/h
        30mGy/h-----3Gy/h
        3Gy/h-----
    */
    float radioRanges[5] = {600.0f, 6300.0f, 50000.0f, 30000000, 3000000000}; // 辐射量调整分段点，5点分6段。
    int i;
    for (i = 0; i < sizeof(radioRanges); i++)
        if (radio < radioRanges[i])
            break;
    double rate = gConfigParams.adjustRate[i];
    return rate * radio;
}

/* 线性插值锚点表 */
typedef struct
{
    float adc;       /* ADC值 */
    float radiation; /* 辐射强度 */
} LookupPoint;
#define TABLE_LENGTH 62 // 表长度，增加数据时修改此数。只需要改这个长度
const LookupPoint lookup_table[TABLE_LENGTH] = {
    {0.000000f, 0.00000000f},
    {117267.00000000f, 900.000000f},
    {234535.00000000f, 1800.000000f},
    {351802.00000000f, 2700.000000f},
    {469070.00000000f, 3600.000000f},
    {586337.00000000f, 4500.000000f},
    {703605.00000000f, 5400.00000f},
    {820872.000000f, 6300.00000000f},
    {1367702.000000f, 11078.00000000f},
    {1786910.000000f, 15192.00000000f},
    {2308659.000000f, 20808.00000000f},
    {2654098.000000f, 24900.00000000f},
    {3101730.000000f, 30948.00000000f},
    {3429343.000000f, 35648.00000000f},
    {3806474.000000f, 41328.00000000f},
    {4017839.000000f, 44580.00000000f},
    {4502912.000000f, 50712.00000000f},
    {4790879.000000f, 57628.00000000f},
    {5017086.000000f, 61616.00000000f},
    {5148630.000000f, 64340.00000000f},
    {5291103.000000f, 70348.00000000f},
    {5767654.000000f, 77184.00000000f},
    {5927910.000000f, 81028.00000000f},
    {6697383.000000f, 99136.00000000f},
    {10390722.000000f, 215800.00000000f},
    {12414375.000000f, 303200.00000000f},
    {14270437.000000f, 408800.00000000f},
    {15581137.000000f, 510480.00000000f},
    {16571866.000000f, 621880.00000000f},
    {17096622.000000f, 701520.00000000f},
    {17595465.000000f, 797680.00000000f},
    {18076601.000000f, 916440.00000000f},
    {18526272.000000f, 1057900.00000000f},
    {19570957.000000f, 1605200.00000000f},
    {20051246.000000f, 2019600.00000000f},
    {20463521.000000f, 2558400.00000000f},
    {20717107.000000f, 3002800.00000000f},
    {20973025.000000f, 3558400.00000000f},
    {21149154.000000f, 4031600.00000000f},
    {21326623.000000f, 4616400.00000000f},
    {21415919.000000f, 4943600.00000000f},
    {21602523.000000f, 5716800.00000000f},
    {21695707.000000f, 6170400.00000000f},
    {21794438.000000f, 6680400.00000000f},
    {21894263.000000f, 7257200.00000000f},
    {21995579.000000f, 7909200.00000000f},
    {22103307.000000f, 8654800.00000000f},
    {22210257.000000f, 9518400.00000000f},
    {22318353.000000f, 10504000.00000000f},
    {22431699.000000f, 11654000.00000000f},
    {22548387.000000f, 12996000.00000000f},
    {22669584.000000f, 14604000.00000000f},
    {22794815.000000f, 16500000.00000000f},
    {22924929.000000f, 18744000.00000000f},
    {23061994.000000f, 21060000.00000000f},
    {23207552.000000f, 23352000.00000000f},
    {23361993.000000f, 30054000.00000000f},
    {24500000.000000f, 60000000.00000000f},
    {26000000.000000f, 120000000.00000000f},
    {29000000.000000f, 500000000.00000000f},
    {30500000.000000f, 1000000000.00000000f},
    {33000000.000000f, 2000000000.00000000f},
};
const int LOOKUP_POINTS = TABLE_LENGTH;
const float ADC_MAX = 33000000.000000f;
const float RADIATION_MAX = 2000000000.00000000f;
const float EXTRAPOLATION_SLOPE = 400.00000000f;

/* 根据ADC值计算辐射强度（线性插值） */
float adc_to_radiation(float adc)
{
    // 小于0返回0
    if (adc <= 0.0f)
    {
        return 0.0f;
    }

    // 超出最大值，线性外推
    if (adc >= ADC_MAX)
    {
        return RADIATION_MAX + EXTRAPOLATION_SLOPE * (adc - ADC_MAX);
    }

    // 二分查找确定所在区间
    int left = 0, right = LOOKUP_POINTS - 2;
    while (left < right)
    {
        int mid = (left + right) / 2;
        if (adc >= lookup_table[mid].adc && adc < lookup_table[mid + 1].adc)
        {
            left = mid;
            break;
        }
        else if (adc < lookup_table[mid].adc)
        {
            right = mid - 1;
        }
        else
        {
            left = mid + 1;
        }
    }

    // 线性插值计算
    float x0 = lookup_table[left].adc;
    float y0 = lookup_table[left].radiation;
    float x1 = lookup_table[left + 1].adc;
    float y1 = lookup_table[left + 1].radiation;
    return y0 + (adc - x0) * (y1 - y0) / (x1 - x0);
}

/**
 * @brief  线性插值或外推计算指定硬件缩放档位、指定PGA前AD值对应的辐射值
 * @param  gear_idx: 档位索引（0~3）
 * @param  nopga_adc: double，ADC芯片输入信号对应的AD值（已消除PGA增益影响，还原为实际输入信号强度对应的ADC值）
 * @retval 计算得到的辐射值（double）；异常时返回0.0并打印错误信息
 * @note   1. 调用前必须先执行 Gear_Data_Preprocess(gear_idx) 完成排序和最值更新
 *         2. 正常范围线性插值，超出范围用端点两点拟合一次函数计算
 *         3. 无有效数据/仅1组有效数据时返回0.0
 */
double Get_Rad_By_Linear_Interp(uint8_t gear_idx, double nopga_adc)
{
    typedef float typeadc; // 定义ADC数据类型为double则确保精度，float则保速度

    // 1. 参数合法性检查
    if (nopga_adc < 0.0 || gear_idx >= 3)
    {
        return 0.0;
    }

    // 2. 根据gear_idx对应的硬件放大倍数计算硬件放大前的信号对应的ADC值
    typeadc gear_gain[3] = {1.0, GAIN_GPIO_PB7, GAIN_GPIO_PB7 * GAIN_4051_CH0};
    typeadc adc_before_gain = (typeadc)nopga_adc / (typeadc)gear_gain[gear_idx];

    // 3. 通过插值计算辐射值
    float radio = adc_to_radiation(adc_before_gain);

    // 4. 根据分段调整辐射值
    return adjusted_radio(radio);
}

/**
 * @brief 将无符号浮点数转换为特定格式的字符串
 * @param value 输入的浮点数（必须 >= 0）
 * @param buffer 用于存储结果的字符数组
 * @param bufferSize 缓冲区大小，防止溢出
 */
void FloatTo4DigitStr(double value, char *buffer, int bufferSize)
{
    int precision = 0; // 默认不显示小数

    // 直接根据数值大小判断整数部分的位数
    if (value >= 1000.0)
    {
        // 整数部分 >= 4位 (1000及以上)，不显示小数
        precision = 0;
    }
    else if (value >= 100.0)
    {
        // 3位整数 (100-999)，留1位小数
        precision = 1;
    }
    else if (value >= 10.0)
    {
        // 2位整数 (10-99)，留2位小数
        precision = 2;
    }
    else
    {
        // 1位整数 (0-9)，留3位小数
        precision = 3;
    }

    // 动态生成格式化字符串并写入缓冲区
    // 使用 snprintf 防止缓冲区溢出
    char fmtStr[8];
    snprintf(fmtStr, sizeof(fmtStr), "%%.%df", precision);
    snprintf(buffer, bufferSize, fmtStr, value);
}
