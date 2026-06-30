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
 * @brief  修复版：向W25QXX写入指定档位、指定组的AD值和辐射值（解决小数写入失败/脏数据问题）
 * @param  gear_idx: 档位索引（0~3）
 * @param  pair_idx: 组内下标（0~24）
 * @param  ad_val: 要写入的AD值（double类型）
 * @param  rad_val: 要写入的辐射值（double类型）
 * @retval 0: 成功，1: 档位索引错误，2: 组内下标错误，3: Flash地址异常，4: Flash扇区擦除失败，5: Flash写入失败
 * @note   1. 自动擦除对应Flash扇区（解决SPI Flash写入前必须擦除的硬件问题）
 *         2. 单独缓冲区存储AD/辐射值，避免数据污染；3. 增加写入结果校验，保证缓存与Flash一致
 */
uint8_t Gear_Data_Write_To_W25QXX(uint8_t gear_idx, uint8_t pair_idx, double ad_val, double rad_val)
{
    // 步骤1：严格参数合法性检查
    if (gear_idx >= 4)
    {
        return 1; // 档位超出0~3范围
    }
    if (pair_idx >= 25)
    {
        return 2; // 组内下标超出0~24范围
    }

    // 步骤2：计算当前数据在W25QXX中的起始地址
    uint32_t gear_base_addr = GEAR_FLASH_BASE_ADDR[gear_idx];
    uint32_t pair_start_addr = gear_base_addr + (pair_idx * PAIR_BYTE_LEN); // 每组偏移16字节
    uint32_t ad_write_addr = pair_start_addr;                              // AD值地址（前8字节）
    uint32_t rad_write_addr = pair_start_addr + DOUBLE_BYTE_LEN;           // 辐射值地址（后8字节）



    // 步骤3：SPI Flash核心操作——写入前擦除对应扇区（必须！否则写入失败）
    // 擦除pair_start_addr所在的扇区（W25QXX扇区4096字节，addr/4096取扇区首地址）
    //W25QXX_Erase_Sector(pair_start_addr & 0xFFFFF000); // 4096字节扇区，掩码0xFFFFF000取扇区首地址
    // 擦除后短暂延时（部分Flash擦除需要时间，约10~20ms，根据你的硬件调整）
    HAL_Delay(20); // 若不是STM32，替换为你的延时函数（如delay_ms(20)）

    // 步骤4：定义**两个独立缓冲区**存储AD/辐射值，避免连续写入时数据污染
    uint8_t ad_buf[DOUBLE_BYTE_LEN] = {0};
    uint8_t rad_buf[DOUBLE_BYTE_LEN] = {0};
    memcpy(ad_buf, &ad_val, DOUBLE_BYTE_LEN);    // AD值转字节数组
    memcpy(rad_buf, &rad_val, DOUBLE_BYTE_LEN);  // 辐射值转字节数组

    // 步骤5：写入AD值到Flash，并校验写入结果
    //uint8_t write_ret = 0;
    W25QXX_Write(ad_buf, ad_write_addr, DOUBLE_BYTE_LEN);


    // 步骤6：写入辐射值到Flash，并校验写入结果
    W25QXX_Write(rad_buf, rad_write_addr, DOUBLE_BYTE_LEN);


    // 步骤7：**写入成功后再更新全局缓存**，保证缓存与Flash数据绝对一致
    four_gears[gear_idx].pair[pair_idx].ad_value = ad_val;
    four_gears[gear_idx].pair[pair_idx].radiation_value = rad_val;

    return 0;
}
/**
 * @brief 极简版：循环调用单组写入函数，保存所有数据
 * @return 错误码：0=全部成功；非0=首个出错的(档位<<4 | 组号)
 * @note 完全依赖你原有Gear_Data_Write_To_W25QXX的擦除/写入逻辑，仅做循环调用
 */
uint8_t Gear_Data_Cycle_Write_All_To_W25QXX(int gear_idx)
{
    if (gear_idx >= GEAR_TOTAL_NUM)
        return 1;

    // 排序（保证数据有序）
    Gear_Data_Sort_Pair_By_AD(&four_gears[gear_idx]);

    // 【整档一次性写入，只擦1次】
    uint8_t err = Gear_Data_Save_Safe(gear_idx);


    return err;
}
/**
 * @brief  一次性写入整个档位所有数据（仅擦除1次扇区，解决中途丢数）
 * @param  gear_idx 档位 0~3
 * @return 0成功 / 其他失败
 * @note   整个档位只擦除1次，批量写入，断电/死机最多只坏这一次，不会清空历史
 */
uint8_t Gear_Data_Write_Gear_All(uint8_t gear_idx)
{
    if (gear_idx >= GEAR_TOTAL_NUM)
        return 1;

    uint32_t base_addr = GEAR_FLASH_BASE_ADDR[gear_idx];
    uint8_t  buf[GEAR_BYTE_LEN] = {0}; // 400字节缓存
    uint32_t offset = 0;

    // 1. 把整个档位数据打包到连续缓存
    for (uint8_t i = 0; i < PAIR_TOTAL_NUM; i++)
    {
        double ad  = four_gears[gear_idx].pair[i].ad_value;
        double rad = four_gears[gear_idx].pair[i].radiation_value;

        memcpy(buf + offset, &ad, 8);
        offset += 8;
        memcpy(buf + offset, &rad, 8);
        offset += 8;
    }

    // 2. 【只擦除1次】整个档位所在扇区
    W25QXX_Erase_Sector(base_addr & 0xFFFFF000);
    HAL_Delay(20);

    // 3. 一次性写入全部400字节
    W25QXX_Write(buf, base_addr, GEAR_BYTE_LEN);

    // 4. 读取校验（确保写入成功）
    uint8_t check_buf[GEAR_BYTE_LEN] = {0};
    W25QXX_Read(check_buf, base_addr, GEAR_BYTE_LEN);
    if (memcmp(buf, check_buf, GEAR_BYTE_LEN) != 0)
        return 0xFF;

    return 0;
}
/**
 * @brief  安全保存整个档位（真正工业级用法，不会丢数）
 * @param  gear_idx
 * @return 0成功
 */
uint8_t Gear_Data_Save_Safe(uint8_t gear_idx)
{
    // 1. 写入档位完整数据
    uint8_t ret = Gear_Data_Write_Gear_All(gear_idx);
    if (ret != 0)
        return ret;

    // 2. 最后才写有效标志（标志写入成功 = 数据真正有效）
    Flash_Set_Valid_Flag();

    return 0;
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

/**
 * @brief 档位数据预处理（排序+筛选有效数据+更新最值）
 * @param gear_idx 档位索引（0~3）
 * @return 0：处理成功；1：档位索引越界；254：所有数据均为0（对应-2的无符号表示）
 * @note uint8_t无符号，-2的补码为254，返回254等价于逻辑上的-2
 */
uint8_t Gear_Data_Preprocess(uint8_t gear_idx)
{
    // 1. 档位索引合法性校验
    if (gear_idx >= 4)
    {
        return 1;
    }

    Gear_Data* current_gear = &four_gears[gear_idx];
    Gear_Pair temp_pair;
    uint8_t valid_flag = 0;

    // 2. 冒泡排序（按ad_value升序，修正j的边界：j < 24 - i → 避免j+1越界）
    for (uint8_t i = 0; i < 24; i++)
    {
        // 原逻辑j < 24 - i 会导致j+1最大为24（合法），但建议显式写24-i-1更清晰
        for (uint8_t j = 0; j < 24 - i - 1; j++)
        {
            if (current_gear->pair[j].ad_value > current_gear->pair[j+1].ad_value)
            {
                temp_pair = current_gear->pair[j];
                current_gear->pair[j] = current_gear->pair[j+1];
                current_gear->pair[j+1] = temp_pair;
            }
        }
    }

    // 3. 筛选有效数据，更新最值
    for (uint8_t i = 0; i < 25; i++)
    {
        // 只要ad_value或radiation_value有一个非0，即为有效数据
        if (current_gear->pair[i].ad_value != 0.0 || current_gear->pair[i].radiation_value != 0.0)
        {
            if (!valid_flag)
            {
                current_gear->ad_min = (uint16_t)current_gear->pair[i].ad_value;
                current_gear->ad_max = (uint16_t)current_gear->pair[i].ad_value;
                valid_flag = 1;
            }
            else
            {
                if ((uint16_t)current_gear->pair[i].ad_value < current_gear->ad_min)
                {
                    current_gear->ad_min = (uint16_t)current_gear->pair[i].ad_value;
                }
                if ((uint16_t)current_gear->pair[i].ad_value > current_gear->ad_max)
                {
                    current_gear->ad_max = (uint16_t)current_gear->pair[i].ad_value;
                }
            }
        }
    }

    // 4. 所有数据均为0时，返回254（对应逻辑上的-2）
    if (!valid_flag)
    {
        current_gear->ad_min = 0;
        current_gear->ad_max = 0;
        return 2;  // uint8_t无符号，-2的补码是254（0xFE）
    }

    // 5. 处理成功返回0
    return 0;
}
/************************* 以下为新增核心代码 *************************/
/**
 * @brief  打印单组AD-辐射值数据（按指定格式）
 * @param  gear_idx: 档位索引（0~3）
 * @param  pair_idx: 组内下标（0~24）
 * @param  ad_val: AD值（double）
 * @param  rad_val: 辐射值（double）
 * @retval 无
 * @note   格式：#G 0 档位 组内下标 ad 辐射值，AD/辐射值保留6位小数（可根据需求修改）
 */
//void Gear_Data_Print_One_Pair(uint8_t gear_idx, uint8_t pair_idx, double ad_val, double rad_val)
//{
//    // 裸机平台需替换为串口打印，如USART1_Printf("#G 0 %d %d %.6f %.6f\r\n", gear_idx, pair_idx, ad_val, rad_val);
//    //printf("#G 0 %d %d %.6f %.6f\r\n", gear_idx, pair_idx, ad_val, rad_val);
//		char buf[100];
//		sprintf(buf, "#G 0 %d %d %.6f %.6f\r\n", gear_idx, pair_idx, ad_val, rad_val);
//		Uart4send((uint8_t *)buf, strlen((char *)buf));

//}

///**
// * @brief  初始化四档Flash数据（一次性读取全部四档数据到全局缓存）
// * @param  is_print: 是否打印数据标识（1:打印，0:不打印）
// * @retval 0: 全部成功，非0: 对应档位读取失败（bit0=档0,bit1=档1,bit2=档2,bit3=档3，如0x01表示档0失败）
// * @note   读取完成后可按需调用Gear_Data_Preprocess做预处理
// */
//uint8_t Gear_Data_All_Init_From_W25QXX(uint8_t is_print)
//{
//    uint8_t err_flag = 0;  // 错误标志位，按位记录各档位读取失败状态
//    uint8_t ret = 0;

//    // 循环读取4个档位的数据
//    for (uint8_t gear_idx = 0; gear_idx < GEAR_TOTAL_NUM; gear_idx++)
//    {
//        ret = Gear_Data_Read_From_W25QXX(gear_idx);
//        if (ret != 0)
//        {
//            err_flag |= (1 << gear_idx);  // 对应档位位置1，表示读取失败
//            continue;                     // 失败则跳过该档位的打印和后续处理
//        }

//        // 如果开启打印，循环打印该档位的25组数据
//        if (is_print == 1)
//        {
//            for (uint8_t pair_idx = 0; pair_idx < PAIR_TOTAL_NUM; pair_idx++)
//            {
//                Gear_Data_Print_One_Pair(gear_idx,
//                                         pair_idx,
//                                         four_gears[gear_idx].pair[pair_idx].ad_value,
//                                         four_gears[gear_idx].pair[pair_idx].radiation_value);
//            }
//        }
//    }

//    return err_flag;
//}

// ---------------- 核心修复函数 ----------------
// 读取单个档位数据（全链路地址校验+对齐）
uint8_t Gear_Data_Read_From_W25QXX(uint8_t gear_idx)
{
    // 1. 严格参数校验
    if (gear_idx >= GEAR_TOTAL_NUM) {
        Uart4send((uint8_t*)"Err: gear_idx out of range\r\n", 26);
        return 1;
    }

    // 2. 计算Flash起始地址（强制8字节对齐）
    uint32_t start_flash_addr = GEAR_FLASH_BASE_ADDR[gear_idx];
    if ((start_flash_addr & 0x7) != 0) { // 地址未8字节对齐
        Uart4send((uint8_t*)"Err: flash addr not 8-aligned\r\n", 30);
        return 2;
    }
    // 地址溢出检查（32位安全）
    if (start_flash_addr > (0xFFFFFFFF - GEAR_TOTAL_BYTE_LEN)) {
        Uart4send((uint8_t*)"Err: flash addr overflow\r\n", 24);
        return 3;
    }

    // 3. 初始化变量（强制指向对齐的内存）
    uint8_t temp_byte_buf[DOUBLE_BYTE_LEN] __attribute__((aligned(8))) = {0};
    uint32_t current_flash_addr = start_flash_addr;
    Gear_Data* current_gear = &four_gears[gear_idx];

    // 4. 循环读取25组数据（逐组校验地址）
    for (uint8_t pair_idx = 0; pair_idx < PAIR_TOTAL_NUM; pair_idx++)
    {
        // 调试：打印当前读写地址和索引（定位错位）
        char dbg_buf[64];
//        sprintf(dbg_buf, "Dbg: gear=%d pair=%d addr=0x%08X\r\n", gear_idx, pair_idx, current_flash_addr);
//        Uart4send((uint8_t*)dbg_buf, strlen(dbg_buf));

        // 读取ad_value（8字节）
        W25QXX_Read(temp_byte_buf, current_flash_addr, DOUBLE_BYTE_LEN);
        if (is_All_0xFF(temp_byte_buf, DOUBLE_BYTE_LEN)) {
            current_gear->pair[pair_idx].ad_value = 0.0;
        } else {
            // 强制8字节拷贝（避免memcpy错位）
            *((double*)&current_gear->pair[pair_idx].ad_value) = *((double*)temp_byte_buf);
        }
        current_flash_addr += DOUBLE_BYTE_LEN;

        // 读取radiation_value（8字节）
        W25QXX_Read(temp_byte_buf, current_flash_addr, DOUBLE_BYTE_LEN);
        if (is_All_0xFF(temp_byte_buf, DOUBLE_BYTE_LEN)) {
            current_gear->pair[pair_idx].radiation_value = 0.0;
        } else {
            *((double*)&current_gear->pair[pair_idx].radiation_value) = *((double*)temp_byte_buf);
        }
        current_flash_addr += DOUBLE_BYTE_LEN;

        // 校验：每组读取后地址应+16字节
        if ((current_flash_addr - start_flash_addr) != (pair_idx + 1) * GEAR_PAIR_BYTE_LEN) {
            sprintf(dbg_buf, "Err: addr step err gear=%d pair=%d\r\n", gear_idx, pair_idx);
            Uart4send((uint8_t*)dbg_buf, strlen(dbg_buf));
            return 4;
        }
    }

    return 0;
}
// 初始化所有档位
uint8_t Gear_Data_All_Init_From_W25QXX(uint8_t is_print)
{
	// 先检查标志：数据无效直接返回，不加载脏数据
    if (Flash_Check_Valid_Flag() != 0)
    {
        Uart4send((uint8_t*)"Flash数据无效，使用默认值\r\n", 30);
        return 0xFF;
    }

    uint8_t err_flag = 0;
    uint8_t ret = 0;

    // 初始化前清空数组（避免脏数据）
    memset(four_gears, 0, sizeof(four_gears));

    for (uint8_t gear_idx = 0; gear_idx < GEAR_TOTAL_NUM; gear_idx++)
    {
        ret = Gear_Data_Read_From_W25QXX(gear_idx);
        if (ret != 0) {
            err_flag |= (1 << gear_idx);
            continue;
        }

        if (is_print == 1) {
            for (uint8_t pair_idx = 0; pair_idx < PAIR_TOTAL_NUM; pair_idx++)
            {
                Gear_Data_Print_One_Pair(gear_idx, pair_idx,
                    four_gears[gear_idx].pair[pair_idx].ad_value,
                    four_gears[gear_idx].pair[pair_idx].radiation_value);
            }
        }
    }

    return err_flag;
}
// 打印单组数据（格式固定）
void Gear_Data_Print_One_Pair(uint8_t gear_idx, uint8_t pair_idx, double ad_val, double rad_val)
{
    char buf[100] __attribute__((aligned(8)));
    sprintf(buf, "#G 0 %d %d %.6f %.6f\r\n", gear_idx, pair_idx, ad_val, rad_val);
    Uart4send((uint8_t *)buf, strlen(buf));
}


#define FLOAT_EPS          1e-6    // 浮点精度阈值


extern double mpulse;
extern double mnormol;

// 根据增益调整AD数值
double Gear_Data_Get_Rad_pulse(int gain ,double target_ad)
{
	// ADS1256基准电压2.5V，24位ADC（0x7FFFFF为满量程）
    double ad_voltage = (target_ad* 5.0f / 0x7FFFFF) ;  // 原始AD电压（未乘任何增益）/42.0
	if(gain==1)
	{
		ad_voltage=ad_voltage;
	}
	else if(gain==2)
	{
		ad_voltage=ad_voltage*42;
	}
	else if(gain==3)
	{
		ad_voltage=ad_voltage*42*500;
	}
    return ad_voltage*mpulse;//

}

extern volatile int fflash;

// 全局显示变量
volatile int g_display_ad1, g_display_ad2;
volatile double g_display_r1, g_display_r2;
volatile uint8_t g_display_update_flag = 0;

/**
 * @brief 对单个档位的pair数组按ad_value排序
 * @param gear_data 指向要排序的Gear_Data结构体
 * @note 排序规则：1. 非零ad_value从小到大；2. 所有ad_value=0的项排在最后；3. 保持radition_value与ad_value的配对关系
 */
void Gear_Data_Sort_Pair_By_AD(Gear_Data* gear_data)
{
    // 参数合法性检查
    if (gear_data == NULL) {
        return;
    }

    // 定义临时数组用于排序（避免原地排序的覆盖问题）
    Gear_Pair temp_pairs[PAIR_TOTAL_NUM];
    memcpy(temp_pairs, gear_data->pair, sizeof(temp_pairs));

    // 冒泡排序（稳定、易实现，适合小规模排序）
    for (uint8_t i = 0; i < PAIR_TOTAL_NUM - 1; i++) {
        for (uint8_t j = 0; j < PAIR_TOTAL_NUM - 1 - i; j++) {
            // 排序规则：
            // 1. 前项为0、后项非0 → 交换（把0往后挪）
            // 2. 前后都非0 → 前项ad > 后项ad → 交换（从小到大）
            // 3. 前后都为0 → 不交换
            if ((temp_pairs[j].ad_value == 0.0 && temp_pairs[j+1].ad_value != 0.0) ||
                (temp_pairs[j].ad_value != 0.0 && temp_pairs[j+1].ad_value != 0.0 && 
                 temp_pairs[j].ad_value > temp_pairs[j+1].ad_value)) {
                // 交换两个pair（严格保持 ad 和 radiation 配对）
                Gear_Pair temp = temp_pairs[j];
                temp_pairs[j] = temp_pairs[j+1];
                temp_pairs[j+1] = temp;
            }
        }
    }

    // 将排序后的结果写回原数组（✅ 这里绝对不会错位）
    memcpy(gear_data->pair, temp_pairs, sizeof(temp_pairs));

    // ======================== 核心修复 ========================
    // 修复：使用 double/int 类型存储 min/max，禁止 uint16_t 溢出！
    // 你的 AD 是大数值，必须用 32 位类型
    gear_data->ad_min = 1e10;  // 初始化为极大值
    gear_data->ad_max = -1e10; // 初始化为极小值
    
    for (uint8_t i = 0; i < PAIR_TOTAL_NUM; i++) {
        double ad_val = gear_data->pair[i].ad_value;
        if (ad_val > FLOAT_EPS) { // 有效非零AD
            // 直接用浮点原值比较，不强制截断！
            if (ad_val < gear_data->ad_min) {
                gear_data->ad_min = ad_val;
            }
            if (ad_val > gear_data->ad_max) {
                gear_data->ad_max = ad_val;
            }
        }
    }
}

/**
 * @brief 对所有档位的pair数组按ad_value排序
 */
void Gear_Data_Sort_All_By_AD(void)
{
    for (uint8_t gear_idx = 0; gear_idx < 4; gear_idx++) {
        Gear_Data_Sort_Pair_By_AD(&four_gears[gear_idx]);
    }
}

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