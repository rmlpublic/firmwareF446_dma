/// AD值到辐射值数据转换模块

#include "w25qxx.h"
#include "stdint.h"
#include "string.h"
// 新增：添加打印所需头文件（根据你的平台修改，裸机用串口打印如usart.h，仿真用stdio.h）
#include "stdio.h"  
#include "value.h"
#include "delay.h"

/**
 * @brief  检查8字节缓冲区是否为全0xFF（判断是否为无效数据）
 * @param  pByteBuf: 8字节数据缓冲区指针
 * @retval 1: 全0xFF，0: 不是全0xFF
 */
uint8_t is_All_0xFF(uint8_t *buf, uint32_t len) {
    for (uint32_t i = 0; i < len; i++) {
        if (buf[i] != 0xFF) {
            return 0;
        }
    }
    return 1;
}

/**
 * @brief  写入“数据有效”标志
 */
void Flash_Set_Valid_Flag(void)
{
    uint32_t magic = VALID_MAGIC;
    W25QXX_Erase_Sector(VALID_FLAG_ADDR & 0xFFFFF000);
    HAL_Delay(20);
    W25QXX_Write((uint8_t*)&magic, VALID_FLAG_ADDR, 4);
}

/**
 * @brief  检查Flash数据是否有效
 */
uint8_t Flash_Check_Valid_Flag(void)
{
    uint32_t magic = 0;
    W25QXX_Read((uint8_t*)&magic, VALID_FLAG_ADDR, 4);
    return (magic == VALID_MAGIC) ? 0 : 1;
}

/************************* 以下为新增核心代码 *************************/
#define FLOAT_EPS          1e-6    // 浮点精度阈值


extern double mpulse;
extern double mnormol;

extern volatile int fflash;

// 全局显示变量
volatile int g_display_ad1, g_display_ad2;
volatile double g_display_r1, g_display_r2;
volatile uint8_t g_display_update_flag = 0;


/* 线性插值锚点表 */
typedef struct {
    float adc;        /* ADC值 */
    float radiation;  /* 辐射强度 */
} LookupPoint;

const LookupPoint lookup_table[56] = {
    { 0.000000f, 0.00000000f },
    { 820872.000000f, 6300.00000000f },
    { 1367702.000000f, 11078.00000000f },
    { 1786910.000000f, 15192.00000000f },
    { 2308659.000000f, 20808.00000000f },
    { 2654098.000000f, 24900.00000000f },
    { 3101730.000000f, 30948.00000000f },
    { 3429343.000000f, 35648.00000000f },
    { 3806474.000000f, 41328.00000000f },
    { 4017839.000000f, 44580.00000000f },
    { 4502912.000000f, 50712.00000000f },
    { 4790879.000000f, 57628.00000000f },
    { 5017086.000000f, 61616.00000000f },
    { 5148630.000000f, 64340.00000000f },
    { 5291103.000000f, 70348.00000000f },
    { 5767654.000000f, 77184.00000000f },
    { 5927910.000000f, 81028.00000000f },
    { 6697383.000000f, 99136.00000000f },
    { 10390722.000000f, 215800.00000000f },
    { 12414375.000000f, 303200.00000000f },
    { 14270437.000000f, 408800.00000000f },
    { 15581137.000000f, 510480.00000000f },
    { 16571866.000000f, 621880.00000000f },
    { 17096622.000000f, 701520.00000000f },
    { 17595465.000000f, 797680.00000000f },
    { 18076601.000000f, 916440.00000000f },
    { 18526272.000000f, 1057900.00000000f },
    { 19570957.000000f, 1605200.00000000f },
    { 20051246.000000f, 2019600.00000000f },
    { 20463521.000000f, 2558400.00000000f },
    { 20717107.000000f, 3002800.00000000f },
    { 20973025.000000f, 3558400.00000000f },
    { 21149154.000000f, 4031600.00000000f },
    { 21326623.000000f, 4616400.00000000f },
    { 21415919.000000f, 4943600.00000000f },
    { 21602523.000000f, 5716800.00000000f },
    { 21695707.000000f, 6170400.00000000f },
    { 21794438.000000f, 6680400.00000000f },
    { 21894263.000000f, 7257200.00000000f },
    { 21995579.000000f, 7909200.00000000f },
    { 22103307.000000f, 8654800.00000000f },
    { 22210257.000000f, 9518400.00000000f },
    { 22318353.000000f, 10504000.00000000f },
    { 22431699.000000f, 11654000.00000000f },
    { 22548387.000000f, 12996000.00000000f },
    { 22669584.000000f, 14604000.00000000f },
    { 22794815.000000f, 16500000.00000000f },
    { 22924929.000000f, 18744000.00000000f },
    { 23061994.000000f, 21060000.00000000f },
    { 23207552.000000f, 23352000.00000000f },
    { 23361993.000000f, 30054000.00000000f },
    { 24500000.000000f, 60000000.00000000f },
    { 26000000.000000f, 120000000.00000000f },
    { 29000000.000000f, 500000000.00000000f },
    { 30500000.000000f, 1000000000.00000000f },
    { 33000000.000000f, 2000000000.00000000f },
};
const int LOOKUP_POINTS = 56;
const float ADC_MAX = 33000000.000000f;
const float RADIATION_MAX = 2000000000.00000000f;
const float EXTRAPOLATION_SLOPE = 400.00000000f;

/* 根据ADC值计算辐射强度（线性插值） */
float adc_to_radiation(float adc) {
    // 小于0返回0
    if (adc <= 0.0f) {
        return 0.0f;
    }

    // 超出最大值，线性外推
    if (adc >= ADC_MAX) {
        return RADIATION_MAX + EXTRAPOLATION_SLOPE * (adc - ADC_MAX);
    }

    // 二分查找确定所在区间
    int left = 0, right = LOOKUP_POINTS - 2;
    while (left < right) {
        int mid = (left + right) / 2;
        if (adc >= lookup_table[mid].adc && adc < lookup_table[mid + 1].adc) {
            left = mid;
            break;
        } else if (adc < lookup_table[mid].adc) {
            right = mid - 1;
        } else {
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
    typedef float typeadc;  // 定义ADC数据类型为double则确保精度，float则保速度

    // 1. 参数合法性检查
    if(nopga_adc < 0.0||gear_idx >= 3)
    {
        return 0.0;
    }
    
    // 2. 根据gear_idx对应的硬件放大倍数计算硬件放大前的信号对应的ADC值
    typeadc gear_gain[3] = {1.0, GAIN_GPIO1, GAIN_GPIO1*GAIN_4051_CH0};
    typeadc adc_before_gain =  (typeadc)nopga_adc/(typeadc)gear_gain[gear_idx];


    // 3. 通过插值计算辐射值
    return adc_to_radiation(adc_before_gain);
}
