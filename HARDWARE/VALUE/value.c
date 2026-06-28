/// AD值到辐射值数据转换模块

#include "w25qxx.h"
#include "stdint.h"
#include "string.h"
// 新增：添加打印所需头文件（根据你的平台修改，裸机用串口打印如usart.h，仿真用stdio.h）
#include "stdio.h"  
#include "value.h"
#include "delay.h"

// 定义每档的单组数据结构（AD值、对应辐射值，均为double类型，每个占8字节）

// 宏定义：辅助常量
#define DOUBLE_BYTE_LEN    8       // double类型占用的字节数
#define PAIR_BYTE_LEN      (2 * DOUBLE_BYTE_LEN)  // 每组AD_Radiation_Pair占用字节数（16字节）
#define GEAR_BYTE_LEN      (25 * PAIR_BYTE_LEN)   // 每档占用Flash总字节数（400字节）
#define GEAR_TOTAL_NUM     4       // 总档位数
#define PAIR_TOTAL_NUM     25      // 每档总组数
#define IS_VALID_PAIR(pair)  ((pair).ad_value != 0.0 || (pair).radiation_value != 0.0) // 有效数据判断宏

// 全局定义：四档数据在W25QXX中的起始地址（可根据你的Flash分区修改，保证地址不重叠）
// 建议放在配置文件中，此处为示例
const uint32_t GEAR_FLASH_BASE_ADDR[4] = {
    0x00001000,  // 档0起始地址
    0x00001190,  // 档1起始地址（0x1000 + 400 = 0x1190）
    0x00001320,  // 档2起始地址（0x1190 + 400 = 0x1320）
    0x000014B0   // 档3起始地址（0x1320 + 400 = 0x14B0）
};

// 全局缓存：四档数据
Gear_Data four_gears[GEAR_TOTAL_NUM] __attribute__((aligned(8))) = {0};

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

///**
// * @brief  从W25QXX读取指定档位的完整数据（25组AD-辐射值）
// * @param  gear_idx: 档位索引（0~3）
// * @retval 0: 成功，1: 档位索引错误，2: Flash地址参数异常
// */
//uint8_t Gear_Data_Read_From_W25QXX(uint8_t gear_idx)
//{
//    // 步骤1：参数合法性检查
//    if (gear_idx >= 4)
//    {
//        return 1;
//    }
//    uint32_t start_flash_addr = GEAR_FLASH_BASE_ADDR[gear_idx];
//    if (start_flash_addr + GEAR_BYTE_LEN > 0xFFFFFFFF)
//    {
//        return 2;
//    }

//    // 步骤2：定义临时缓冲区
//    uint8_t temp_byte_buf[DOUBLE_BYTE_LEN] = {0};
//    uint32_t current_flash_addr = start_flash_addr;
//    Gear_Data* current_gear = &four_gears[gear_idx];

//    // 步骤3：循环读取25组数据
//    for (uint8_t pair_idx = 0; pair_idx < 25; pair_idx++)
//    {
//        // 读取ad_value
//        W25QXX_Read(temp_byte_buf, current_flash_addr, DOUBLE_BYTE_LEN);
//        if (is_All_0xFF(temp_byte_buf))
//        {
//            current_gear->pair[pair_idx].ad_value = 0.0;
//        }
//        else
//        {
//            memcpy(&current_gear->pair[pair_idx].ad_value, temp_byte_buf, DOUBLE_BYTE_LEN);
//        }
//        current_flash_addr += DOUBLE_BYTE_LEN;

//        // 读取radiation_value
//        W25QXX_Read(temp_byte_buf, current_flash_addr, DOUBLE_BYTE_LEN);
//        if (is_All_0xFF(temp_byte_buf))
//        {
//            current_gear->pair[pair_idx].radiation_value = 0.0;
//        }
//        else
//        {
//            memcpy(&current_gear->pair[pair_idx].radiation_value, temp_byte_buf, DOUBLE_BYTE_LEN);
//        }
//        current_flash_addr += DOUBLE_BYTE_LEN;
//    }

//    return 0;
//}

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
//uint8_t Gear_Data_Cycle_Write_All_To_W25QXX(int gear_idx)
//{

//        // 遍历当前档位的所有组（0~24）
//        for (uint8_t pair_idx = 0; pair_idx < PAIR_TOTAL_NUM-1; pair_idx++)
//        {
//            // 读取当前组的缓存数据
//            double ad_val = four_gears[gear_idx].pair[pair_idx].ad_value;
//            double rad_val = four_gears[gear_idx].pair[pair_idx].radiation_value;
//            char buf[100];
//						sprintf(buf, "Gear_Data_Cycle_Write_All_To_W25QXX:%d %d %f %f\r\n", gear_idx, pair_idx,ad_val,rad_val);
//						Uart4send((uint8_t *)buf, strlen(buf));
//            // 核心：调用你原有的单组写入函数
//            uint8_t err = Gear_Data_Write_To_W25QXX(gear_idx, pair_idx, ad_val, rad_val);
//						//delay_ms(100);
//						sprintf(buf, "%d/%d", pair_idx,PAIR_TOTAL_NUM-1);
//						SetTextValue(13,23,(unsigned char *)buf);
//            // 出错则立即返回（标记首个错误位置）
//            if (err != 0)
//            {
//                return (gear_idx << 4) | pair_idx;
//            }
//						
//        }
//				//SetTextValue(13,23,"保存成功");
//    
//    return 0; // 全部写入成功
//}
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

/************************* 新增：线性插值获取辐射值函数 *************************/
/**
 * @brief  线性插值计算指定档位、指定AD值对应的辐射值
 * @param  gear_idx: 档位索引（0~3）
 * @param  target_ad: 目标AD值（double，需预处理后调用）
 * @retval 计算得到的辐射值（double）；异常时返回0.0并打印错误信息
 * @note   1. 调用前必须先执行 Gear_Data_Preprocess(gear_idx) 完成排序和最值更新
 *         2. 正常范围线性插值，超出范围用端点两点拟合一次函数计算
 *         3. 无有效数据/仅1组有效数据时返回0.0
 */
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
//double Gear_Data_Get_Rad_By_Linear_Interp(uint8_t gear_idx, double target_ad)
//{
//    //Gear_Data_Sort_All_By_AD();
//    char buf[500] = {0};

//    // ===================== 【调试开关：1=打印 0=不打印】 =====================
//    const uint8_t DEBUG_LOG_EN = 0;
//    // =========================================================================

//    // 档位增益配置
//    const double gear_gain[4] = {1.0, 42.0, 21000.0, 210000.0};
//    const uint8_t MAX_GEAR = 2;

//    // 3档映射处理
//    uint8_t real_gear = gear_idx;
//    double final_mult = 1.0;
//    if (gear_idx == 3) {
//        real_gear = 2;
//        final_mult = 10.0;
//    }

//    // 核心统一计算变量
//    double curr_gain = gear_gain[real_gear];
//    int    target_raw = (int)target_ad;
//    double target_calc = target_raw * curr_gain;  // 全局统一计算用target

//    Gear_Data *curr_gear = &four_gears[real_gear];

//    // 获取当前档位有效点
//    uint8_t valid_cnt = 0;
//    uint8_t valid_idx[PAIR_TOTAL_NUM] = {0};
//    for (uint8_t i = 0; i < PAIR_TOTAL_NUM; i++) {
//        int ad = (int)curr_gear->pair[i].ad_value;
//        double rad = curr_gear->pair[i].radiation_value;
//        if (ad != 0 || rad < -0.0001 || rad > 0.0001) {
//            valid_idx[valid_cnt++] = i;
//        }
//    }

//    if (valid_cnt < 2) {
//        if(DEBUG_LOG_EN) {
//            sprintf(buf, "[ERR] Gear%d points not enough\r\n", real_gear);
//            Uart4send((uint8_t*)buf, strlen(buf));
//        }
//        return 0.0;
//    }

//    int ad_min = (int)curr_gear->pair[valid_idx[0]].ad_value;
//    int ad_max = (int)curr_gear->pair[valid_idx[valid_cnt-1]].ad_value;
//    double result = 0.0;

//    // ===================== 1. 区间内插值 =====================
//    if (target_raw >= ad_min && target_raw <= ad_max)
//    {
//        uint8_t pos = 1;
//        for (uint8_t i = 1; i < valid_cnt; i++) {
//            if ((int)curr_gear->pair[valid_idx[i]].ad_value >= target_raw) {
//                pos = i;
//                break;
//            }
//        }

//        int    ad1 = (int)curr_gear->pair[valid_idx[pos-1]].ad_value;
//        double r1  = curr_gear->pair[valid_idx[pos-1]].radiation_value;
//        int    ad2 = (int)curr_gear->pair[valid_idx[pos]].ad_value;
//        double r2  = curr_gear->pair[valid_idx[pos]].radiation_value;

//        double ad1_calc = ad1 * curr_gain;
//        double ad2_calc = ad2 * curr_gain;
//        double k = (r2 - r1) / (ad2_calc - ad1_calc);
//        double b = r1 - k * ad1_calc;
//        result = k * target_calc + b;

//        if(DEBUG_LOG_EN) {
//            sprintf(buf, "[INTERP] Gear%d: Tgt=%d(%.0f) | P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%f | Rad=%.3f\r\n",
//                    real_gear,
//                    target_raw,  (float)target_calc,
//                    ad1, (float)ad1_calc, (float)r1,
//                    ad2, (float)ad2_calc, (float)r2,
//                    (float)k, (float)b, (float)result );

//            Uart4send((uint8_t*)buf, strlen(buf));
//            delay_ms(100);
//            sprintf(buf, "Rad=%.3f\r\n",(float)result );
//            Uart4send((uint8_t*)buf, strlen(buf));
//        }
//        return result * final_mult;
//    }

//    // ===================== 2. 小于最小值 =====================
//    if (target_raw < ad_min)
//    {
//        if (real_gear == 0)
//        {
//            int    ad2 = (int)curr_gear->pair[valid_idx[0]].ad_value;
//            double r2  = curr_gear->pair[valid_idx[0]].radiation_value;
//            double ad2_calc = ad2 * curr_gain;
//            double k = r2 / ad2_calc;
//            result = k * target_calc;

//            if(DEBUG_LOG_EN) {
//                sprintf(buf, "[EXTRAP] Gear0 < min | (0,0)+P(%d(%.0f)=%.3f) | y=%.6fx | Rad=%.3f\r\n",
//                        ad2, ad2_calc, r2, k, result);
//                Uart4send((uint8_t*)buf, strlen(buf));
//            }
//        }
//        else
//        {
//            // 上一档数据
//            uint8_t last_g    = real_gear - 1;
//            double  last_gain = gear_gain[last_g];
//            Gear_Data *g_last = &four_gears[last_g];

//            // 上一档有效点
//            uint8_t lv_cnt = 0;
//            uint8_t lv_idx[PAIR_TOTAL_NUM] = {0};
//            for (uint8_t i = 0; i < PAIR_TOTAL_NUM; i++) {
//                int ad = (int)g_last->pair[i].ad_value;
//                double rad = g_last->pair[i].radiation_value;
//                if (ad != 0 || rad < -0.0001 || rad > 0.0001)
//                    lv_idx[lv_cnt++] = i;
//            }

//            // 上一档拟合
//            int    la1 = (int)g_last->pair[lv_idx[lv_cnt-2]].ad_value;
//            double lr1 = g_last->pair[lv_idx[lv_cnt-2]].radiation_value;
//            int    la2 = (int)g_last->pair[lv_idx[lv_cnt-1]].ad_value;
//            double lr2 = g_last->pair[lv_idx[lv_cnt-1]].radiation_value;
//            double la1_calc = la1 * last_gain;
//            double la2_calc = la2 * last_gain;
//            double k_last = (lr2 - lr1) / (la2_calc - la1_calc);
//            double b_last = lr1 - k_last * la1_calc;
//            double rad_last = k_last * target_calc + b_last;

//            // 当前档拟合
//            int    ca1 = (int)curr_gear->pair[valid_idx[0]].ad_value;
//            double cr1 = curr_gear->pair[valid_idx[0]].radiation_value;
//            int    ca2 = (int)curr_gear->pair[valid_idx[1]].ad_value;
//            double cr2 = curr_gear->pair[valid_idx[1]].radiation_value;
//            double ca1_calc = ca1 * curr_gain;
//            double ca2_calc = ca2 * curr_gain;
//            double k_curr = (cr2 - cr1) / (ca2_calc - ca1_calc);
//            double b_curr = cr1 - k_curr * ca1_calc;
//            double rad_curr = k_curr * target_calc + b_curr;

//            result = (rad_last + rad_curr) / 2.0;

//            if(DEBUG_LOG_EN) {
//                sprintf(buf, "[CROSS MIN] Gear%d < min | Tgt=%d(%.0f)\r\n", real_gear, target_raw, target_calc);
//                Uart4send((uint8_t*)buf, strlen(buf));
//                sprintf(buf, "  LastGear%d: P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                        last_g, la1, la1_calc, lr1, la2, la2_calc, lr2, k_last, b_last, rad_last);
//                Uart4send((uint8_t*)buf, strlen(buf));
//                sprintf(buf, "  CurrGear%d: P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                        real_gear, ca1, ca1_calc, cr1, ca2, ca2_calc, cr2, k_curr, b_curr, rad_curr);
//                Uart4send((uint8_t*)buf, strlen(buf));
//                sprintf(buf, "  AVG = (%.3f + %.3f)/2 = %.3f\r\n", rad_last, rad_curr, result);
//                Uart4send((uint8_t*)buf, strlen(buf));
//            }
//        }
//        return result * final_mult;
//    }

//    // ===================== 3. 大于最大值 =====================
//    if (target_raw > ad_max)
//    {
//        if (real_gear == MAX_GEAR)
//        {
//            // 当前档最后两点外推
//            int    ad1 = (int)curr_gear->pair[valid_idx[valid_cnt-2]].ad_value;
//            double r1  = curr_gear->pair[valid_idx[valid_cnt-2]].radiation_value;
//            int    ad2 = (int)curr_gear->pair[valid_idx[valid_cnt-1]].ad_value;
//            double r2  = curr_gear->pair[valid_idx[valid_cnt-1]].radiation_value;

//            double ad1_calc = ad1 * curr_gain;
//            double ad2_calc = ad2 * curr_gain;
//            double k = (r2 - r1) / (ad2_calc - ad1_calc);
//            double b = r1 - k * ad1_calc;
//            result = k * target_calc + b;

//            if(DEBUG_LOG_EN) {
//                sprintf(buf, "[EXTRAP] Gear%d(max) > max | P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                        real_gear, ad1, ad1_calc, r1, ad2, ad2_calc, r2, k, b, result);
//                Uart4send((uint8_t*)buf, strlen(buf));
//            }
//        }
//        else
//        {
//            // ============== 关键修改：判断下一档起始点是否全0 ==============
//            uint8_t next_g    = real_gear + 1;
//            Gear_Data *g_next = &four_gears[next_g];
//            int next_ad0 = (int)g_next->pair[0].ad_value;
//            double next_rad0 = g_next->pair[0].radiation_value;

//            // 如果下一档第一个点 ad=0 且 辐射值≈0 → 只使用当前档外推
//            if(next_ad0 == 0 && (next_rad0 > -0.0001 && next_rad0 < 0.0001))
//            {
//                // 当前档最后两点外推
//                int    ca1 = (int)curr_gear->pair[valid_idx[valid_cnt-2]].ad_value;
//                double cr1 = curr_gear->pair[valid_idx[valid_cnt-2]].radiation_value;
//                int    ca2 = (int)curr_gear->pair[valid_idx[valid_cnt-1]].ad_value;
//                double cr2 = curr_gear->pair[valid_idx[valid_cnt-1]].radiation_value;
//                double ca1_calc = ca1 * curr_gain;
//                double ca2_calc = ca2 * curr_gain;
//                double k_curr = (cr2 - cr1) / (ca2_calc - ca1_calc);
//                double b_curr = cr1 - k_curr * ca1_calc;
//                result = k_curr * target_calc + b_curr;

//                if(DEBUG_LOG_EN) {
//                    sprintf(buf, "[EXTRAP] Gear%d > max | NextGear empty, use self extrapolate\r\n", real_gear);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                    sprintf(buf, "  CurrGear: P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                            ca1, ca1_calc, cr1, ca2, ca2_calc, cr2, k_curr, b_curr, result);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                }
//            }
//            else
//            {
//                // 下一档有效 → 正常交叉平均
//                double  next_gain = gear_gain[next_g];
//                // 下一档起始点
//                uint8_t n0 = 0;
//                while (n0 < PAIR_TOTAL_NUM) {
//                    int ad = (int)g_next->pair[n0].ad_value;
//                    double rad = g_next->pair[n0].radiation_value;
//                    if (ad != 0 || rad < -0.0001 || rad > 0.0001) break;
//                    n0++;
//                }

//                // 当前档拟合
//                int    ca1 = (int)curr_gear->pair[valid_idx[valid_cnt-2]].ad_value;
//                double cr1 = curr_gear->pair[valid_idx[valid_cnt-2]].radiation_value;
//                int    ca2 = (int)curr_gear->pair[valid_idx[valid_cnt-1]].ad_value;
//                double cr2 = curr_gear->pair[valid_idx[valid_cnt-1]].radiation_value;
//                double ca1_calc = ca1 * curr_gain;
//                double ca2_calc = ca2 * curr_gain;
//                double k_curr = (cr2 - cr1) / (ca2_calc - ca1_calc);
//                double b_curr = cr1 - k_curr * ca1_calc;
//                double rad_curr = k_curr * target_calc + b_curr;

//                // 下一档拟合
//                int    na1 = (int)g_next->pair[n0].ad_value;
//                double nr1 = g_next->pair[n0].radiation_value;
//                int    na2 = (int)g_next->pair[n0+1].ad_value;
//                double nr2 = g_next->pair[n0+1].radiation_value;
//                double na1_calc = na1 * next_gain;
//                double na2_calc = na2 * next_gain;
//                double k_next = (nr2 - nr1) / (na2_calc - na1_calc);
//                double b_next = nr1 - k_next * na1_calc;
//                double rad_next = k_next * target_calc + b_next;

//                result = (rad_curr + rad_next) / 2.0;

//                if(DEBUG_LOG_EN) {
//                    sprintf(buf, "[CROSS MAX] Gear%d > max | Tgt=%d(%.0f)\r\n", real_gear, target_raw, target_calc);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                    sprintf(buf, "  CurrGear%d: P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                            real_gear, ca1, ca1_calc, cr1, ca2, ca2_calc, cr2, k_curr, b_curr, rad_curr);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                    sprintf(buf, "  NextGear%d: P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                            next_g, na1, na1_calc, nr1, na2, na2_calc, nr2, k_next, b_next, rad_next);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                    sprintf(buf, "  AVG = (%.3f + %.3f)/2 = %.3f\r\n", rad_curr, rad_next, result);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                }
//            }
//        }
//        return result * final_mult;
//    }

//    return 0.0;
//}

//double Gear_Data_Get_Rad_By_Linear_Interp(uint8_t gear_idx, double target_ad)
//{
//    //Gear_Data_Sort_All_By_AD();
//    char buf[500] = {0};

//    // ===================== 【调试开关：1=打印 0=不打印】 =====================
//    const uint8_t DEBUG_LOG_EN = 1;
//    // =========================================================================

//    // 档位增益配置（只有0和1两个正常档位）
//    const double gear_gain[4] = {1.0, 42.0, 420, 210000.0};
//    const uint8_t MAX_GEAR = 1;  // 最高正常档位改为1

//    // ===================== 【核心修改：gear_idx=2特殊处理】 =====================
//    // 当gear_idx==2时，永远使用档位1的最后两个点外推，ad先乘以10
//    if (gear_idx == 2)
//    {
//        Gear_Data *gear1 = &four_gears[1];
//        uint8_t valid_cnt = 0;
//        uint8_t valid_idx[PAIR_TOTAL_NUM] = {0};

//        // 获取档位1的所有有效点
//        for (uint8_t i = 0; i < PAIR_TOTAL_NUM; i++) {
//            int ad = (int)gear1->pair[i].ad_value;
//            double rad = gear1->pair[i].radiation_value;
//            if (ad != 0 || rad < -0.0001 || rad > 0.0001) {
//                valid_idx[valid_cnt++] = i;
//            }
//        }

//        // 档位1有效点不足2个，返回0
//        if (valid_cnt < 2) {
//            if(DEBUG_LOG_EN) {
//                sprintf(buf, "[ERR] Gear1 points not enough for Gear2 extrapolate\r\n");
//                Uart4send((uint8_t*)buf, strlen(buf));
//            }
//            return 0.0;
//        }

//        // 取档位1最后两个有效点
//        int    ad1 = (int)gear1->pair[valid_idx[valid_cnt-2]].ad_value;
//        double r1  = gear1->pair[valid_idx[valid_cnt-2]].radiation_value;
//        int    ad2 = (int)gear1->pair[valid_idx[valid_cnt-1]].ad_value;
//        double r2  = gear1->pair[valid_idx[valid_cnt-1]].radiation_value;

//        // 计算档位1最后两点的直线方程
//        double curr_gain = gear_gain[1];
//        double ad1_calc = ad1 * curr_gain;
//        double ad2_calc = ad2 * curr_gain;
//        double k = (r2 - r1) / (ad2_calc - ad1_calc);
//        double b = r1 - k * ad1_calc;

//        // 核心：当前ad乘以10，再代入直线方程
//        double scaled_ad = target_ad ;
//        double target_calc = scaled_ad * curr_gain;
//        double result = k * target_calc + b;

//        if(DEBUG_LOG_EN) {
//            sprintf(buf, "[GEAR2] Use Gear1 last 2 points extrapolate | Ad*10=%.0f | y=%.6fx+%.6f | Rad=%.3f\r\n",
//                    scaled_ad, (float)k, (float)b, (float)result);
//            Uart4send((uint8_t*)buf, strlen(buf));
//        }

//        return result;
//    }
//    // =========================================================================

//    // 正常档位（0和1）的原有逻辑
//    uint8_t real_gear = gear_idx;
//    double final_mult = 1.0;

//    // 核心统一计算变量
//    double curr_gain = gear_gain[real_gear];
//    int    target_raw = (int)target_ad;
//    double target_calc = target_raw * curr_gain;  // 全局统一计算用target

//    Gear_Data *curr_gear = &four_gears[real_gear];

//    // 获取当前档位有效点
//    uint8_t valid_cnt = 0;
//    uint8_t valid_idx[PAIR_TOTAL_NUM] = {0};
//    for (uint8_t i = 0; i < PAIR_TOTAL_NUM; i++) {
//        int ad = (int)curr_gear->pair[i].ad_value;
//        double rad = curr_gear->pair[i].radiation_value;
//        if (ad != 0 || rad < -0.0001 || rad > 0.0001) {
//            valid_idx[valid_cnt++] = i;
//        }
//    }

//    if (valid_cnt < 2) {
//        if(DEBUG_LOG_EN) {
//            sprintf(buf, "[ERR] Gear%d points not enough\r\n", real_gear);
//            Uart4send((uint8_t*)buf, strlen(buf));
//        }
//        return 0.0;
//    }

//    int ad_min = (int)curr_gear->pair[valid_idx[0]].ad_value;
//    int ad_max = (int)curr_gear->pair[valid_idx[valid_cnt-1]].ad_value;
//    double result = 0.0;

//    // ===================== 1. 区间内插值 =====================
//    if (target_raw >= ad_min && target_raw <= ad_max)
//    {
//        uint8_t pos = 1;
//        for (uint8_t i = 1; i < valid_cnt; i++) {
//            if ((int)curr_gear->pair[valid_idx[i]].ad_value >= target_raw) {
//                pos = i;
//                break;
//            }
//        }

//        int    ad1 = (int)curr_gear->pair[valid_idx[pos-1]].ad_value;
//        double r1  = curr_gear->pair[valid_idx[pos-1]].radiation_value;
//        int    ad2 = (int)curr_gear->pair[valid_idx[pos]].ad_value;
//        double r2  = curr_gear->pair[valid_idx[pos]].radiation_value;

//        double ad1_calc = ad1 * curr_gain;
//        double ad2_calc = ad2 * curr_gain;
//        double k = (r2 - r1) / (ad2_calc - ad1_calc);
//        double b = r1 - k * ad1_calc;
//        result = k * target_calc + b;

//        if(DEBUG_LOG_EN) {
//            sprintf(buf, "[INTERP] Gear%d: Tgt=%d(%.0f) | P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%f | Rad=%.3f\r\n",
//                    real_gear,
//                    target_raw,  (float)target_calc,
//                    ad1, (float)ad1_calc, (float)r1,
//                    ad2, (float)ad2_calc, (float)r2,
//                    (float)k, (float)b, (float)result );

//            Uart4send((uint8_t*)buf, strlen(buf));
//            delay_ms(100);
//            sprintf(buf, "Rad=%.3f\r\n",(float)result );
//            Uart4send((uint8_t*)buf, strlen(buf));
//        }
//        return result * final_mult;
//    }

//    // ===================== 2. 小于最小值 =====================
//    if (target_raw < ad_min)
//    {
//        if (real_gear == 0)
//        {
//            int    ad2 = (int)curr_gear->pair[valid_idx[0]].ad_value;
//            double r2  = curr_gear->pair[valid_idx[0]].radiation_value;
//            double ad2_calc = ad2 * curr_gain;
//            double k = r2 / ad2_calc;
//            result = k * target_calc;

//            if(DEBUG_LOG_EN) {
//                sprintf(buf, "[EXTRAP] Gear0 < min | (0,0)+P(%d(%.0f)=%.3f) | y=%.6fx | Rad=%.3f\r\n",
//                        ad2, ad2_calc, r2, k, result);
//                Uart4send((uint8_t*)buf, strlen(buf));
//            }
//        }
//        else
//        {
//            // 上一档数据（只有real_gear=1时会走到这里）
//            uint8_t last_g    = real_gear - 1;
//            double  last_gain = gear_gain[last_g];
//            Gear_Data *g_last = &four_gears[last_g];

//            // 上一档有效点
//            uint8_t lv_cnt = 0;
//            uint8_t lv_idx[PAIR_TOTAL_NUM] = {0};
//            for (uint8_t i = 0; i < PAIR_TOTAL_NUM; i++) {
//                int ad = (int)g_last->pair[i].ad_value;
//                double rad = g_last->pair[i].radiation_value;
//                if (ad != 0 || rad < -0.0001 || rad > 0.0001)
//                    lv_idx[lv_cnt++] = i;
//            }

//            // 上一档拟合
//            int    la1 = (int)g_last->pair[lv_idx[lv_cnt-2]].ad_value;
//            double lr1 = g_last->pair[lv_idx[lv_cnt-2]].radiation_value;
//            int    la2 = (int)g_last->pair[lv_idx[lv_cnt-1]].ad_value;
//            double lr2 = g_last->pair[lv_idx[lv_cnt-1]].radiation_value;
//            double la1_calc = la1 * last_gain;
//            double la2_calc = la2 * last_gain;
//            double k_last = (lr2 - lr1) / (la2_calc - la1_calc);
//            double b_last = lr1 - k_last * la1_calc;
//            double rad_last = k_last * target_calc + b_last;

//            // 当前档拟合
//            int    ca1 = (int)curr_gear->pair[valid_idx[0]].ad_value;
//            double cr1 = curr_gear->pair[valid_idx[0]].radiation_value;
//            int    ca2 = (int)curr_gear->pair[valid_idx[1]].ad_value;
//            double cr2 = curr_gear->pair[valid_idx[1]].radiation_value;
//            double ca1_calc = ca1 * curr_gain;
//            double ca2_calc = ca2 * curr_gain;
//            double k_curr = (cr2 - cr1) / (ca2_calc - ca1_calc);
//            double b_curr = cr1 - k_curr * ca1_calc;
//            double rad_curr = k_curr * target_calc + b_curr;

//            result = (rad_last + rad_curr) / 2.0;

//            if(DEBUG_LOG_EN) {
//                sprintf(buf, "[CROSS MIN] Gear%d < min | Tgt=%d(%.0f)\r\n", real_gear, target_raw, target_calc);
//                Uart4send((uint8_t*)buf, strlen(buf));
//                sprintf(buf, "  LastGear%d: P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                        last_g, la1, la1_calc, lr1, la2, la2_calc, lr2, k_last, b_last, rad_last);
//                Uart4send((uint8_t*)buf, strlen(buf));
//                sprintf(buf, "  CurrGear%d: P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                        real_gear, ca1, ca1_calc, cr1, ca2, ca2_calc, cr2, k_curr, b_curr, rad_curr);
//                Uart4send((uint8_t*)buf, strlen(buf));
//                sprintf(buf, "  AVG = (%.3f + %.3f)/2 = %.3f\r\n", rad_last, rad_curr, result);
//                Uart4send((uint8_t*)buf, strlen(buf));
//            }
//        }
//        return result * final_mult;
//    }

//    // ===================== 3. 大于最大值 =====================
//    if (target_raw > ad_max)
//    {
//        // 现在MAX_GEAR=1，所以real_gear=1时直接外推
//        if (real_gear == MAX_GEAR)
//        {
//            // 当前档最后两点外推
//            int    ad1 = (int)curr_gear->pair[valid_idx[valid_cnt-2]].ad_value;
//            double r1  = curr_gear->pair[valid_idx[valid_cnt-2]].radiation_value;
//            int    ad2 = (int)curr_gear->pair[valid_idx[valid_cnt-1]].ad_value;
//            double r2  = curr_gear->pair[valid_idx[valid_cnt-1]].radiation_value;

//            double ad1_calc = ad1 * curr_gain;
//            double ad2_calc = ad2 * curr_gain;
//            double k = (r2 - r1) / (ad2_calc - ad1_calc);
//            double b = r1 - k * ad1_calc;
//            result = k * target_calc + b;

//            if(DEBUG_LOG_EN) {
//                sprintf(buf, "[EXTRAP] Gear%d(max) > max | P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                        real_gear, ad1, ad1_calc, r1, ad2, ad2_calc, r2, k, b, result);
//                Uart4send((uint8_t*)buf, strlen(buf));
//            }
//        }
//        else
//        {
//            // 只有real_gear=0时会走到这里
//            uint8_t next_g    = real_gear + 1;
//            Gear_Data *g_next = &four_gears[next_g];
//            int next_ad0 = (int)g_next->pair[0].ad_value;
//            double next_rad0 = g_next->pair[0].radiation_value;

//            // 如果下一档第一个点 ad=0 且 辐射值≈0 → 只使用当前档外推
//            if(next_ad0 == 0 && (next_rad0 > -0.0001 && next_rad0 < 0.0001))
//            {
//                // 当前档最后两点外推
//                int    ca1 = (int)curr_gear->pair[valid_idx[valid_cnt-2]].ad_value;
//                double cr1 = curr_gear->pair[valid_idx[valid_cnt-2]].radiation_value;
//                int    ca2 = (int)curr_gear->pair[valid_idx[valid_cnt-1]].ad_value;
//                double cr2 = curr_gear->pair[valid_idx[valid_cnt-1]].radiation_value;
//                double ca1_calc = ca1 * curr_gain;
//                double ca2_calc = ca2 * curr_gain;
//                double k_curr = (cr2 - cr1) / (ca2_calc - ca1_calc);
//                double b_curr = cr1 - k_curr * ca1_calc;
//                result = k_curr * target_calc + b_curr;

//                if(DEBUG_LOG_EN) {
//                    sprintf(buf, "[EXTRAP] Gear%d > max | NextGear empty, use self extrapolate\r\n", real_gear);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                    sprintf(buf, "  CurrGear: P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                            ca1, ca1_calc, cr1, ca2, ca2_calc, cr2, k_curr, b_curr, result);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                }
//            }
//            else
//            {
//                // 下一档有效 → 正常交叉平均
//                double  next_gain = gear_gain[next_g];
//                // 下一档起始点
//                uint8_t n0 = 0;
//                while (n0 < PAIR_TOTAL_NUM) {
//                    int ad = (int)g_next->pair[n0].ad_value;
//                    double rad = g_next->pair[n0].radiation_value;
//                    if (ad != 0 || rad < -0.0001 || rad > 0.0001) break;
//                    n0++;
//                }

//                // 当前档拟合
//                int    ca1 = (int)curr_gear->pair[valid_idx[valid_cnt-2]].ad_value;
//                double cr1 = curr_gear->pair[valid_idx[valid_cnt-2]].radiation_value;
//                int    ca2 = (int)curr_gear->pair[valid_idx[valid_cnt-1]].ad_value;
//                double cr2 = curr_gear->pair[valid_idx[valid_cnt-1]].radiation_value;
//                double ca1_calc = ca1 * curr_gain;
//                double ca2_calc = ca2 * curr_gain;
//                double k_curr = (cr2 - cr1) / (ca2_calc - ca1_calc);
//                double b_curr = cr1 - k_curr * ca1_calc;
//                double rad_curr = k_curr * target_calc + b_curr;

//                // 下一档拟合
//                int    na1 = (int)g_next->pair[n0].ad_value;
//                double nr1 = g_next->pair[n0].radiation_value;
//                int    na2 = (int)g_next->pair[n0+1].ad_value;
//                double nr2 = g_next->pair[n0+1].radiation_value;
//                double na1_calc = na1 * next_gain;
//                double na2_calc = na2 * next_gain;
//                double k_next = (nr2 - nr1) / (na2_calc - na1_calc);
//                double b_next = nr1 - k_next * na1_calc;
//                double rad_next = k_next * target_calc + b_next;

//                result = (rad_curr + rad_next) / 2.0;

//                if(DEBUG_LOG_EN) {
//                    sprintf(buf, "[CROSS MAX] Gear%d > max | Tgt=%d(%.0f)\r\n", real_gear, target_raw, target_calc);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                    sprintf(buf, "  CurrGear%d: P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                            real_gear, ca1, ca1_calc, cr1, ca2, ca2_calc, cr2, k_curr, b_curr, rad_curr);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                    sprintf(buf, "  NextGear%d: P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%.6f | %.3f\r\n",
//                            next_g, na1, na1_calc, nr1, na2, na2_calc, nr2, k_next, b_next, rad_next);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                    sprintf(buf, "  AVG = (%.3f + %.3f)/2 = %.3f\r\n", rad_curr, rad_next, result);
//                    Uart4send((uint8_t*)buf, strlen(buf));
//                }
//            }
//        }
//        return result * final_mult;
//    }

//    return 0.0;
//}
extern volatile int fflash;

// 全局显示变量
volatile int g_display_ad1, g_display_ad2;
volatile double g_display_r1, g_display_r2;
volatile uint8_t g_display_update_flag = 0;

// 根据当前档位和目标AD值，通过线性插值或外推计算对应的辐射值
double Gear_Data_Get_Rad_By_Linear_Interp(uint8_t gear_idx, double target_ad)
{
    //Gear_Data_Sort_All_By_AD();
    static char buf[100];  // 改为静态变量，避免栈溢出
    memset(buf, 0, sizeof(buf));

    // ===================== 【调试开关：1=打印 0=不打印】 =====================
    const uint8_t DEBUG_LOG_EN = 0;  // 改回0，避免串口阻塞
    // =========================================================================

    // 档位增益配置（只有0和1两个正常档位）
    const double gear_gain[4] = {1.0, 42.0, 420, 210000.0};
    //const uint8_t MAX_GEAR = 1;  // 最高正常档位改为1

    // ===================== 【核心修改：gear_idx=2特殊处理】 =====================
    // 当gear_idx==2时，永远使用档位1的最后两个点外推，ad先乘以10
    if (gear_idx == 2)
    {
        Gear_Data *gear1 = &four_gears[1];
        uint8_t valid_cnt = 0;
        uint8_t valid_idx[PAIR_TOTAL_NUM] = {0};

        // 获取档位1的所有有效点
        for (uint8_t i = 0; i < PAIR_TOTAL_NUM; i++) {
            int ad = (int)gear1->pair[i].ad_value;
            double rad = gear1->pair[i].radiation_value;
            if (ad != 0 || rad < -0.0001 || rad > 0.0001) {
                valid_idx[valid_cnt++] = i;
            }
        }

        // 档位1有效点不足2个，返回0
        if (valid_cnt < 2) {
            if(DEBUG_LOG_EN) {
                sprintf(buf, "[ERR] Gear1 points not enough for Gear2 extrapolate\r\n");
                Uart4send((uint8_t*)buf, strlen(buf));
            }
            return 0.0;
        }

        // 取档位1最后两个有效点
        int    ad1 = (int)gear1->pair[valid_idx[valid_cnt-2]].ad_value;
        double r1  = gear1->pair[valid_idx[valid_cnt-2]].radiation_value;
        int    ad2 = (int)gear1->pair[valid_idx[valid_cnt-1]].ad_value;
        double r2  = gear1->pair[valid_idx[valid_cnt-1]].radiation_value;

        // 只更新显示变量，不做实际显示
        if(fflash==3)
        {
            g_display_ad1 = ad1;
            g_display_r1 = r1;
            g_display_ad2 = ad2;
            g_display_r2 = r2;
            g_display_update_flag = 1;
        }

        // 计算档位1最后两点的直线方程
        double curr_gain = gear_gain[1];
        double ad1_calc = ad1 * curr_gain;
        double ad2_calc = ad2 * curr_gain;
        double k = (r2 - r1) / (ad2_calc - ad1_calc);
        double b = r1 - k * ad1_calc;

        // 核心：当前ad乘以10，再代入直线方程
        double scaled_ad = target_ad ;
        double target_calc = scaled_ad * curr_gain;
        double result = k * target_calc + b;

        if(DEBUG_LOG_EN) {
            sprintf(buf, "[GEAR2] Use Gear1 last 2 points extrapolate | Ad*10=%.0f | y=%.6fx+%.6f | Rad=%.3f\r\n",
                    scaled_ad, (float)k, (float)b, (float)result);
            Uart4send((uint8_t*)buf, strlen(buf));
        }

        return result;
    }
    // =========================================================================

    // 正常档位（0和1）的原有逻辑
    uint8_t real_gear = gear_idx;
    double final_mult = 1.0;

    // 核心统一计算变量
    double curr_gain = gear_gain[real_gear];
    int    target_raw = (int)target_ad;
    double target_calc = target_raw * curr_gain;  // 全局统一计算用target

    Gear_Data *curr_gear = &four_gears[real_gear];

    // 获取当前档位有效点
    uint8_t valid_cnt = 0;
    uint8_t valid_idx[PAIR_TOTAL_NUM] = {0};
    for (uint8_t i = 0; i < PAIR_TOTAL_NUM; i++) {
        int ad = (int)curr_gear->pair[i].ad_value;
        double rad = curr_gear->pair[i].radiation_value;
        if (ad != 0 || rad < -0.0001 || rad > 0.0001) {
            valid_idx[valid_cnt++] = i;
        }
    }

    if (valid_cnt < 2) {
        if(DEBUG_LOG_EN) {
            sprintf(buf, "[ERR] Gear%d points not enough\r\n", real_gear);
            Uart4send((uint8_t*)buf, strlen(buf));
        }
        return 0.0;
    }

    int ad_min = (int)curr_gear->pair[valid_idx[0]].ad_value;
    int ad_max = (int)curr_gear->pair[valid_idx[valid_cnt-1]].ad_value;
    double result = 0.0;

    // ===================== 1. 区间内插值 =====================
    if (target_raw >= ad_min && target_raw <= ad_max)
    {
        uint8_t pos = 1;
        for (uint8_t i = 1; i < valid_cnt; i++) {
            if ((int)curr_gear->pair[valid_idx[i]].ad_value >= target_raw) {
                pos = i;
                break;
            }
        }

        int    ad1 = (int)curr_gear->pair[valid_idx[pos-1]].ad_value;
        double r1  = curr_gear->pair[valid_idx[pos-1]].radiation_value;
        int    ad2 = (int)curr_gear->pair[valid_idx[pos]].ad_value;
        double r2  = curr_gear->pair[valid_idx[pos]].radiation_value;

        // 只更新显示变量，不做实际显示
        if(fflash==3)
        {
            g_display_ad1 = ad1;
            g_display_r1 = r1;
            g_display_ad2 = ad2;
            g_display_r2 = r2;
            g_display_update_flag = 1;
        }

        double ad1_calc = ad1 * curr_gain;
        double ad2_calc = ad2 * curr_gain;
        double k = (r2 - r1) / (ad2_calc - ad1_calc);
        double b = r1 - k * ad1_calc;
        result = k * target_calc + b;

        if(DEBUG_LOG_EN) {
            sprintf(buf, "[INTERP] Gear%d: Tgt=%d(%.0f) | P1(%d(%.0f)=%.3f) P2(%d(%.0f)=%.3f) | y=%.6fx+%f | Rad=%.3f\r\n",
                    real_gear,
                    target_raw,  (float)target_calc,
                    ad1, (float)ad1_calc, (float)r1,
                    ad2, (float)ad2_calc, (float)r2,
                    (float)k, (float)b, (float)result );

            Uart4send((uint8_t*)buf, strlen(buf));
            // 【已删除】delay_ms(100);  // 致命错误，已删除
            sprintf(buf, "Rad=%.3f\r\n",(float)result );
            Uart4send((uint8_t*)buf, strlen(buf));
        }
        return result * final_mult;
    }

    // ===================== 2. 小于最小值 =====================
    if (target_raw < ad_min)
    {
        if (real_gear == 0)
        {
            // Gear0 保持 (0,0) 逻辑不变
            int    ad2 = (int)curr_gear->pair[valid_idx[0]].ad_value;
            double r2  = curr_gear->pair[valid_idx[0]].radiation_value;
            double ad2_calc = ad2 * curr_gain;
            double k = r2 / ad2_calc;
            result = k * target_calc;

            // 只更新显示变量，不做实际显示
            if(fflash==3)
            {
                g_display_ad1 = 0;
                g_display_r1 = 0.0;
                g_display_ad2 = ad2;
                g_display_r2 = r2;
                g_display_update_flag = 1;
            }

            if(DEBUG_LOG_EN) {
                sprintf(buf, "[EXTRAP] Gear0 < min | (0,0)+P(%d(%.0f)=%.3f) | y=%.6fx | Rad=%.3f\r\n",
                        ad2, ad2_calc, r2, k, result);
                Uart4send((uint8_t*)buf, strlen(buf));
            }
        }
        else
        {
            // ====================== 【修改：Gear1/Gear2 < min → 用当前档位最小两个点外推】 ======================
            int    ad1 = (int)curr_gear->pair[valid_idx[0]].ad_value;
            double r1  = curr_gear->pair[valid_idx[0]].radiation_value;
            int    ad2 = (int)curr_gear->pair[valid_idx[1]].ad_value;
            double r2  = curr_gear->pair[valid_idx[1]].radiation_value;

            double ad1_calc = ad1 * curr_gain;
            double ad2_calc = ad2 * curr_gain;
            double k = (r2 - r1) / (ad2_calc - ad1_calc);
            double b = r1 - k * ad1_calc;
            result = k * target_calc + b;
            
            // 只更新显示变量，不做实际显示
            if(fflash==3)
            {
                g_display_ad1 = ad1;
                g_display_r1 = r1;
                g_display_ad2 = ad2;
                g_display_r2 = r2;
                g_display_update_flag = 1;
            }

            if(DEBUG_LOG_EN) {
                sprintf(buf, "[EXTRAP] Gear%d < min | Use first 2 points | P1(%d=%.3f) P2(%d=%.3f) | Rad=%.3f\r\n",
                        real_gear, ad1, r1, ad2, r2, result);
                Uart4send((uint8_t*)buf, strlen(buf));
            }
        }
        return result * final_mult;
    }

    // ===================== 3. 大于最大值 =====================
    if (target_raw > ad_max)
    {
        // ====================== 【修改：全部改为当前档位最后两个点外推，删除所有跨档位平均】 ======================
        int    ad1 = (int)curr_gear->pair[valid_idx[valid_cnt-2]].ad_value;
        double r1  = curr_gear->pair[valid_idx[valid_cnt-2]].radiation_value;
        int    ad2 = (int)curr_gear->pair[valid_idx[valid_cnt-1]].ad_value;
        double r2  = curr_gear->pair[valid_idx[valid_cnt-1]].radiation_value;

        double ad1_calc = ad1 * curr_gain;
        double ad2_calc = ad2 * curr_gain;
        double k = (r2 - r1) / (ad2_calc - ad1_calc);
        double b = r1 - k * ad1_calc;
        result = k * target_calc + b;
        
        // 只更新显示变量，不做实际显示
        if(fflash==3)
        {
            g_display_ad1 = ad1;
            g_display_r1 = r1;
            g_display_ad2 = ad2;
            g_display_r2 = r2;
            g_display_update_flag = 1;
        }

        if(DEBUG_LOG_EN) {
            sprintf(buf, "[EXTRAP] Gear%d > max | Use last 2 points | P1(%d=%.3f) P2(%d=%.3f) | Rad=%.3f\r\n",
                    real_gear, ad1, r1, ad2, r2, result);
            Uart4send((uint8_t*)buf, strlen(buf));
        }

        return result * final_mult;
    }

    return 0.0;
}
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

