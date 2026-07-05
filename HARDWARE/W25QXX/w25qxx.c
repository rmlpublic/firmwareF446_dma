/// W25QXX FLASH存储驱动代码

#include "w25qxx.h"
#include "spi.h"
#include "delay.h"
#include "usart.h"
#include "stm32f4xx_hal_gpio.h"
#include "stm32f4xx_hal.h"
#include <stdint.h>
#include "rs485.h"

DATACOUNT_TYPE g_datacount = 0UL;
uint32_t current_addr = FLASH_START_ADDR;
ConfigParams gConfigParams = {16000, {1.0f}, 888888, 121, VALID_MAGIC}; // 可配置变量全局集中保存。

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

u16 W25QXX_TYPE = W25Q128; // 默认是W25Q256//电路上是：W25Q128JVSIQ，初始化时会自动读取芯片ID，如果是W25Q128则会修改为W25Q128

// 4Kbytes为一个Sector
// 16个扇区为1个Block
// W25Q256
// 容量为32M字节,共有512个Block,8192个Sector

// 初始化SPI FLASH的IO口
void W25QXX_Init(void)
{
    u8 temp;
    GPIO_InitTypeDef GPIO_Initure;

    __HAL_RCC_GPIOB_CLK_ENABLE(); // 使能GPIOF时钟

    // PF6
    GPIO_Initure.Pin = GPIO_PIN_12;          // PF6
    GPIO_Initure.Mode = GPIO_MODE_OUTPUT_PP; // 推挽输出
    GPIO_Initure.Pull = GPIO_PULLUP;         // 上拉
    GPIO_Initure.Speed = GPIO_SPEED_FAST;    // 快速
    HAL_GPIO_Init(GPIOB, &GPIO_Initure);     // 初始化

    W25QXX_CS = 1;                          // SPI FLASH不选中
    SPI2_Init();                            // 初始化SPI
    SPI2_SetSpeed(SPI_BAUDRATEPRESCALER_2); // 设置为45M时钟,高速模式
    W25QXX_TYPE = W25QXX_ReadID();          // 读取FLASH ID.
    if (W25QXX_TYPE == W25Q256)             // SPI FLASH为W25Q256
    {
        temp = W25QXX_ReadSR(3); // 读取状态寄存器3，判断地址模式
        if ((temp & 0X01) == 0)  // 如果不是4字节地址模式,则进入4字节地址模式
        {
            W25QXX_CS = 0;                            // 选中
            SPI2_ReadWriteByte(W25X_Enable4ByteAddr); // 发送进入4字节地址模式指令
            W25QXX_CS = 1;                            // 取消片选
        }
    }
}

// 读取W25QXX的状态寄存器，W25QXX一共有3个状态寄存器
// 状态寄存器1：
// BIT7  6   5   4   3   2   1   0
// SPR   RV  TB BP2 BP1 BP0 WEL BUSY
// SPR:默认0,状态寄存器保护位,配合WP使用
// TB,BP2,BP1,BP0:FLASH区域写保护设置
// WEL:写使能锁定
// BUSY:忙标记位(1,忙;0,空闲)
// 默认:0x00
// 状态寄存器2：
// BIT7  6   5   4   3   2   1   0
// SUS   CMP LB3 LB2 LB1 (R) QE  SRP1
// 状态寄存器3：
// BIT7      6    5    4   3   2   1   0
// HOLD/RST  DRV1 DRV0 (R) (R) WPS ADP ADS
// regno:状态寄存器号，范:1~3
// 返回值:状态寄存器值
u8 W25QXX_ReadSR(u8 regno)
{
    u8 byte = 0, command = 0;
    switch (regno)
    {
    case 1:
        command = W25X_ReadStatusReg1; // 读状态寄存器1指令
        break;
    case 2:
        command = W25X_ReadStatusReg2; // 读状态寄存器2指令
        break;
    case 3:
        command = W25X_ReadStatusReg3; // 读状态寄存器3指令
        break;
    default:
        command = W25X_ReadStatusReg1;
        break;
    }
    W25QXX_CS = 0;                   // 使能器件
    SPI2_ReadWriteByte(command);     // 发送读取状态寄存器命令
    byte = SPI2_ReadWriteByte(0Xff); // 读取一个字节
    W25QXX_CS = 1;                   // 取消片选
    return byte;
}
// 写W25QXX状态寄存器
void W25QXX_Write_SR(u8 regno, u8 sr)
{
    u8 command = 0;
    switch (regno)
    {
    case 1:
        command = W25X_WriteStatusReg1; // 写状态寄存器1指令
        break;
    case 2:
        command = W25X_WriteStatusReg2; // 写状态寄存器2指令
        break;
    case 3:
        command = W25X_WriteStatusReg3; // 写状态寄存器3指令
        break;
    default:
        command = W25X_WriteStatusReg1;
        break;
    }
    W25QXX_CS = 0;               // 使能器件
    SPI2_ReadWriteByte(command); // 发送写取状态寄存器命令
    SPI2_ReadWriteByte(sr);      // 写入一个字节
    W25QXX_CS = 1;               // 取消片选
}
// W25QXX写使能
// 将WEL置位
void W25QXX_Write_Enable(void)
{
    W25QXX_CS = 0;                        // 使能器件
    SPI2_ReadWriteByte(W25X_WriteEnable); // 发送写使能
    W25QXX_CS = 1;                        // 取消片选
}
// W25QXX写禁止
// 将WEL清零
void W25QXX_Write_Disable(void)
{
    W25QXX_CS = 0;                         // 使能器件
    SPI2_ReadWriteByte(W25X_WriteDisable); // 发送写禁止指令
    W25QXX_CS = 1;                         // 取消片选
}

// 读取芯片ID
// 返回值如下:
// 0XEF13,表示芯片型号为W25Q80
// 0XEF14,表示芯片型号为W25Q16
// 0XEF15,表示芯片型号为W25Q32
// 0XEF16,表示芯片型号为W25Q64
// 0XEF17,表示芯片型号为W25Q128
// 0XEF18,表示芯片型号为W25Q256
u16 W25QXX_ReadID(void)
{
    u16 Temp = 0;
    W25QXX_CS = 0;
    SPI2_ReadWriteByte(0x90); // 发送读取ID命令
    SPI2_ReadWriteByte(0x00);
    SPI2_ReadWriteByte(0x00);
    SPI2_ReadWriteByte(0x00);
    Temp |= SPI2_ReadWriteByte(0xFF) << 8;
    Temp |= SPI2_ReadWriteByte(0xFF);
    W25QXX_CS = 1;
    return Temp;
}
// 读取SPI FLASH
// 在指定地址开始读取指定长度的数据
// pBuffer:数据存储区
// ReadAddr:开始读取的地址(24bit)
// NumByteToRead:要读取的字节数(最大65535)
void W25QXX_Read(u8 *pBuffer, u32 ReadAddr, u16 NumByteToRead)
{
    u16 i;
    W25QXX_CS = 0;                     // 使能器件
    SPI2_ReadWriteByte(W25X_ReadData); // 发送读取命令
    if (W25QXX_TYPE == W25Q256)        // 如果是W25Q256的话地址为4字节的，要发送最高8位
    {
        SPI2_ReadWriteByte((u8)((ReadAddr) >> 24));
    }
    SPI2_ReadWriteByte((u8)((ReadAddr) >> 16)); // 发送24bit地址
    SPI2_ReadWriteByte((u8)((ReadAddr) >> 8));
    SPI2_ReadWriteByte((u8)ReadAddr);
    for (i = 0; i < NumByteToRead; i++)
    {
        pBuffer[i] = SPI2_ReadWriteByte(0XFF); // 循环读数
    }
    W25QXX_CS = 1;
}
// SPI在一页(0~65535)内写入少于256个字节的数据
// 在指定地址开始写入最大256字节的数据
// pBuffer:数据存储区
// WriteAddr:开始写入的地址(24bit)
// NumByteToWrite:要写入的字节数(最大256),该数不应该超过该页的剩余字节数!!!
void W25QXX_Write_Page(u8 *pBuffer, u32 WriteAddr, u16 NumByteToWrite)
{
    u16 i;
    W25QXX_Write_Enable();                // SET WEL
    W25QXX_CS = 0;                        // 使能器件
    SPI2_ReadWriteByte(W25X_PageProgram); // 发送写页命令
    if (W25QXX_TYPE == W25Q256)           // 如果是W25Q256的话地址为4字节的，要发送最高8位
    {
        SPI2_ReadWriteByte((u8)((WriteAddr) >> 24));
    }
    SPI2_ReadWriteByte((u8)((WriteAddr) >> 16)); // 发送24bit地址
    SPI2_ReadWriteByte((u8)((WriteAddr) >> 8));
    SPI2_ReadWriteByte((u8)WriteAddr);
    for (i = 0; i < NumByteToWrite; i++)
        SPI2_ReadWriteByte(pBuffer[i]); // 循环写数
    W25QXX_CS = 1;                      // 取消片选
    W25QXX_Wait_Busy();                 // 等待写入结束
}
// 无检验写SPI FLASH
// 必须确保所写的地址范围内的数据全部为0XFF,否则在非0XFF处写入的数据将失败!
// 具有自动换页功能
// 在指定地址开始写入指定长度的数据,但是要确保地址不越界!
// pBuffer:数据存储区
// WriteAddr:开始写入的地址(24bit)
// NumByteToWrite:要写入的字节数(最大65535)
// CHECK OK
void W25QXX_Write_NoCheck(u8 *pBuffer, u32 WriteAddr, u16 NumByteToWrite)
{
    u16 pageremain;
    pageremain = 256 - WriteAddr % 256; // 单页剩余的字节数
    if (NumByteToWrite <= pageremain)
        pageremain = NumByteToWrite; // 不大于256个字节
    while (1)
    {
        W25QXX_Write_Page(pBuffer, WriteAddr, pageremain);
        if (NumByteToWrite == pageremain)
            break; // 写入结束了
        else       // NumByteToWrite>pageremain
        {
            pBuffer += pageremain;
            WriteAddr += pageremain;

            NumByteToWrite -= pageremain; // 减去已经写入了的字节数
            if (NumByteToWrite > 256)
                pageremain = 256; // 一次可以写入256个字节
            else
                pageremain = NumByteToWrite; // 不够256个字节了
        }
    };
}
// 写SPI FLASH
// 在指定地址开始写入指定长度的数据
// 该函数带擦除操作!
// pBuffer:数据存储区
// WriteAddr:开始写入的地址(24bit)
// NumByteToWrite:要写入的字节数(最大65535)
u8 W25QXX_BUFFER[4096];
void W25QXX_Write(u8 *pBuffer, u32 WriteAddr, u16 NumByteToWrite)
{
    u32 secpos;
    u16 secoff;
    u16 secremain;
    u16 i;
    u8 *W25QXX_BUF;
    W25QXX_BUF = W25QXX_BUFFER;
    secpos = WriteAddr / 4096; // 扇区地址
    secoff = WriteAddr % 4096; // 在扇区内的偏移
    secremain = 4096 - secoff; // 扇区剩余空间大小
    // printf("ad:%X,nb:%X\r\n",WriteAddr,NumByteToWrite);//测试用
    if (NumByteToWrite <= secremain)
        secremain = NumByteToWrite; // 不大于4096个字节
    while (1)
    {
        W25QXX_Read(W25QXX_BUF, secpos * 4096, 4096); // 读出整个扇区的内容
        for (i = 0; i < secremain; i++)               // 校验数据
        {
            if (W25QXX_BUF[secoff + i] != 0XFF)
                break; // 需要擦除
        }
        if (i < secremain) // 需要擦除
        {
            W25QXX_Erase_Sector(secpos);    // 擦除这个扇区
            for (i = 0; i < secremain; i++) // 复制
            {
                W25QXX_BUF[i + secoff] = pBuffer[i];
            }
            W25QXX_Write_NoCheck(W25QXX_BUF, secpos * 4096, 4096); // 写入整个扇区
        }
        else
            W25QXX_Write_NoCheck(pBuffer, WriteAddr, secremain); // 写已经擦除了的,直接写入扇区剩余区间.
        if (NumByteToWrite == secremain)
            break; // 写入结束了
        else       // 写入未结束
        {
            secpos++;   // 扇区地址增1
            secoff = 0; // 偏移位置为0

            pBuffer += secremain;        // 指针偏移
            WriteAddr += secremain;      // 写地址偏移
            NumByteToWrite -= secremain; // 字节数递减
            if (NumByteToWrite > 4096)
                secremain = 4096; // 下一个扇区还是写不完
            else
                secremain = NumByteToWrite; // 下一个扇区可以写完了
        }
    };
}
void W25QXX_Write_NoCopy(u8 *pBuffer, u32 WriteAddr, u16 NumByteToWrite)
{
    u32 secpos;
    u16 secoff;
    u16 secremain;
    u16 i;
    u8 *W25QXX_BUF;
    W25QXX_BUF = W25QXX_BUFFER;
    secpos = WriteAddr / 4096; // 扇区地址
    secoff = WriteAddr % 4096; // 在扇区内的偏移
    secremain = 4096 - secoff; // 扇区剩余空间大小
    // printf("ad:%X,nb:%X\r\n",WriteAddr,NumByteToWrite);//测试用
    if (NumByteToWrite <= secremain)
        secremain = NumByteToWrite; // 不大于4096个字节
    while (1)
    {
        W25QXX_Read(W25QXX_BUF, secpos * 4096, 4096); // 读出整个扇区的内容
        for (i = 0; i < secremain; i++)               // 校验数据
        {
            if (W25QXX_BUF[secoff + i] != 0XFF)
                break; // 需要擦除
        }
        if (i < secremain) // 需要擦除
        {
            W25QXX_Erase_Sector(secpos); // 擦除这个扇区
        }
        else
            W25QXX_Write_NoCheck(pBuffer, WriteAddr, secremain); // 写已经擦除了的,直接写入扇区剩余区间.
        if (NumByteToWrite == secremain)
            break; // 写入结束了
        else       // 写入未结束
        {
            secpos++;   // 扇区地址增1
            secoff = 0; // 偏移位置为0

            pBuffer += secremain;        // 指针偏移
            WriteAddr += secremain;      // 写地址偏移
            NumByteToWrite -= secremain; // 字节数递减
            if (NumByteToWrite > 4096)
                secremain = 4096; // 下一个扇区还是写不完
            else
                secremain = NumByteToWrite; // 下一个扇区可以写完了
        }
    };
}
// 擦除整个芯片
// 等待时间超长...
void W25QXX_Erase_Chip(void)
{
    W25QXX_Write_Enable(); // SET WEL
    W25QXX_Wait_Busy();
    W25QXX_CS = 0;                      // 使能器件
    SPI2_ReadWriteByte(W25X_ChipErase); // 发送片擦除命令
    W25QXX_CS = 1;                      // 取消片选
    W25QXX_Wait_Busy();                 // 等待芯片擦除结束
}
/// @brief 擦除一个扇区
/// 擦除一个扇区的最少时间:150ms
/// @param Dst_sector 扇区地址
void W25QXX_Erase_Sector(u32 Dst_sector)
{
    // 监视falsh擦除情况,测试用
    // printf("fe:%x\r\n",Dst_Addr);
    u32 Dst_Addr = Dst_sector * 4096;
    W25QXX_Write_Enable(); // SET WEL
    W25QXX_Wait_Busy();
    W25QXX_CS = 0;                        // 使能器件
    SPI2_ReadWriteByte(W25X_SectorErase); // 发送扇区擦除指令
    if (W25QXX_TYPE == W25Q256)           // 如果是W25Q256的话地址为4字节的，要发送最高8位
    {
        SPI2_ReadWriteByte((u8)((Dst_Addr) >> 24));
    }
    SPI2_ReadWriteByte((u8)((Dst_Addr) >> 16)); // 发送24bit地址
    SPI2_ReadWriteByte((u8)((Dst_Addr) >> 8));
    SPI2_ReadWriteByte((u8)Dst_Addr);
    W25QXX_CS = 1;      // 取消片选
    W25QXX_Wait_Busy(); // 等待擦除完成
}
/// @brief 死循环等待空闲
void W25QXX_Wait_Busy(void)
{
    while ((W25QXX_ReadSR(1) & 0x01) == 0x01)
        ; // 等待BUSY位清空
}
// 进入掉电模式
void W25QXX_PowerDown(void)
{
    W25QXX_CS = 0;                      // 使能器件
    SPI2_ReadWriteByte(W25X_PowerDown); // 发送掉电命令
    W25QXX_CS = 1;                      // 取消片选
    delay_us(3);                        // 等待TPD
}
// 唤醒
void W25QXX_WAKEUP(void)
{
    W25QXX_CS = 0;                             // 使能器件
    SPI2_ReadWriteByte(W25X_ReleasePowerDown); //  send W25X_PowerDown command 0xAB
    W25QXX_CS = 1;                             // 取消片选
    delay_us(3);                               // 等待TRES1
}

uint64_t datacount = 100;
double Flash_readaddr()
{
    double addr = 0;
    W25QXX_Read((u8 *)&addr, FLASH_START_ADDR - DOUBLE_SIZE, DOUBLE_SIZE);
    if (addr < FLASH_START_ADDR)
    {
        addr = FLASH_START_ADDR;
    }

    return addr;
}
void write_double(double data)
{

    W25QXX_Write((u8 *)&data, current_addr, DOUBLE_SIZE);
    W25QXX_Write((u8 *)&current_addr, FLASH_START_ADDR - DOUBLE_SIZE, DOUBLE_SIZE);
    current_addr = current_addr + DOUBLE_SIZE;
    if (current_addr > FLASH_START_ADDR + USED_SIZE_LIMIT - DOUBLE_SIZE)
    {
        current_addr = FLASH_START_ADDR;
    }
}
double read_double(u32 addr)
{
    double data = 0;
    if (addr > FLASH_START_ADDR + USED_SIZE_LIMIT - DOUBLE_SIZE)
    {
        addr = FLASH_START_ADDR;
    }
    W25QXX_Read((u8 *)&data, addr + FLASH_START_ADDR, DOUBLE_SIZE);
    return data;
}

void read_data(uint64_t count, double *data, int64_t *time)
{
    current_addr = FLASH_DATA_START + count * DOUBLE_SIZE * 2;
    W25QXX_Read((u8 *)time, current_addr, DOUBLE_SIZE);
    W25QXX_Read((u8 *)data, current_addr + DOUBLE_SIZE, DOUBLE_SIZE);
}
DATACOUNT_TYPE datacount_init(void)
{
    DATACOUNT_TYPE max_count = 0UL;
    DATACOUNT_TYPE temp_count = 0UL;
    uint32_t read_addr = COUNT_SECTOR_START;
    uint8_t empty_flag = 1U; // 标记扇区是否全为0xFF（首次使用）

    // 遍历整个计数扇区（0x1000~0x1FFF），每次读8字节（uint64_t）
    while (read_addr <= COUNT_SECTOR_END)
    {
        // 从Flash读取1条uint64_t类型计数记录
        W25QXX_Read((uint8_t *)&temp_count, read_addr, DATACOUNT_SIZE);

        if (temp_count != 0xFFFFFFFFFFFFFFFFUL)
        { // 跳过擦除后的无效值（uint64_t全1）
            empty_flag = 0U;
            if (temp_count > max_count)
            {
                max_count = temp_count; // 记录最大值（即最新计数）
            }
        }

        read_addr += COUNT_ADDR_STEP; // 地址累加8字节（关键修改）
    }

    // 初始化当前计数和下一次写入地址
    g_datacount = max_count;
    if (empty_flag)
    {
        // 扇区首次使用：从0x1000开始写入
        g_current_count_addr = COUNT_SECTOR_START;
    }
    else
    {
        // 计算下一个写入地址（最大值对应地址+8字节，满扇区则重置）
        uint32_t max_count_index = max_count % MAX_COUNT_RECORDS; // 最大值在扇区中的索引
        g_current_count_addr = COUNT_SECTOR_START + (max_count_index + 1) * COUNT_ADDR_STEP;
        if (g_current_count_addr > COUNT_SECTOR_END)
        {
            // 扇区已满，下次写入前会触发擦除，地址重置为0x1000
            g_current_count_addr = COUNT_SECTOR_START;
        }
    }

    // printf("上电恢复datacount：%llu，下一次写入地址：0x%X\n",
    //       (unsigned long long)g_datacount, g_current_count_addr);
    return g_datacount;
}
DATACOUNT_TYPE datacount_update(void)
{
    g_datacount++; // 计数+1（uint64_t范围足够大，无需担心溢出）
    if (g_datacount >= 2 * MAX_DATA_COUNT)
    {
        g_datacount -= MAX_DATA_COUNT;
    }
    // 调用W25QXX_Write写入：自动处理擦除（复用原有逻辑）
    // - 地址未写满：目标地址为0xFF，直接写入（不擦除）
    // - 地址写满（0x1000非0xFF）：W25QXX_Write先擦除整个0x1000~0x2000扇区，再写入
    W25QXX_Write((uint8_t *)&g_datacount, g_current_count_addr, DATACOUNT_SIZE);

    // 更新下一次写入地址（累加8字节）
    g_current_count_addr += COUNT_ADDR_STEP;
    if (g_current_count_addr > COUNT_SECTOR_END)
    {
        // 扇区已写满512条记录，下次写入地址重置为0x1000（触发擦除）
        g_current_count_addr = COUNT_SECTOR_START;
        // Uart4SendString("W25QXX_Erase_Sector SUCCESSED!!!\r\n");
        W25QXX_Erase_Sector(COUNT_SECTOR_START / 4096);
        W25QXX_Write((uint8_t *)&g_datacount, g_current_count_addr, DATACOUNT_SIZE);
        // printf("datacount扇区写满（512条），下次写入会擦除整个扇区\n");
    }

    return g_datacount;
}
void datacount_clear(void)
{
    g_datacount = 0;
    g_current_count_addr = COUNT_SECTOR_START;
    W25QXX_Erase_Sector(COUNT_SECTOR_START / 4096);
}
uint8_t write_data(double data, uint64_t time)
{

    // 1. 计算当前数据存储地址
    uint32_t current_data_addr = 0UL;
    if (g_datacount >= MAX_DATA_COUNT)
    {
        current_data_addr = FLASH_DATA_START + (g_datacount - MAX_DATA_COUNT) * DATA_BLOCK_SIZE;
    }
    else
    {
        current_data_addr = FLASH_DATA_START + g_datacount * DATA_BLOCK_SIZE;
    }

    // 2. 检测目标地址是否已有数据（16字节数据块）
    uint8_t check_ret = check_addr_has_data(current_data_addr, DATA_BLOCK_SIZE);

    // 3. 若有数据，擦除当前数据所在的扇区（4KB）
    if (check_ret == 1U)
    {
        uint32_t data_secpos = current_data_addr / 4096; // 数据所在扇区索引
        /// uint32_t data_sec_addr = data_secpos * 4096;       // 数据所在扇区起始地址
        W25QXX_Erase_Sector(data_secpos); // 擦除数据扇区（已修正地址参数）
        Uart4SendString("目标地址已有数据，擦除扇区\n");
        // delay_ms(500);
    }
    // 4. 按16字节结构写入数据（时间戳+double）
    W25QXX_Write((uint8_t *)&time, current_data_addr, DOUBLE_SIZE);               // 0~7字节：时间
    W25QXX_Write((uint8_t *)&data, current_data_addr + DOUBLE_SIZE, DOUBLE_SIZE); // 8~15字节：数据

    return 0;
}
uint8_t write_data_count(double data, uint64_t time, uint64_t count)
{

    // 1. 计算当前数据存储地址
    uint32_t current_data_addr = 0UL;
    if (count >= MAX_DATA_COUNT)
    {
        current_data_addr = FLASH_DATA_START + (count - MAX_DATA_COUNT) * DATA_BLOCK_SIZE;
    }
    else
    {
        current_data_addr = FLASH_DATA_START + count * DATA_BLOCK_SIZE;
    }

    // 2. 检测目标地址是否已有数据（16字节数据块）
    uint8_t check_ret = check_addr_has_data(current_data_addr, DATA_BLOCK_SIZE);

    // 3. 若有数据，擦除当前数据所在的扇区（4KB）
    if (check_ret == 1U)
    {
        uint32_t data_secpos = current_data_addr / 4096; // 数据所在扇区索引
        /// uint32_t data_sec_addr = data_secpos * 4096;       // 数据所在扇区起始地址
        W25QXX_Erase_Sector(data_secpos); // 擦除数据扇区（已修正地址参数）
        Uart4SendString("目标地址已有数据，擦除扇区\n");
        // delay_ms(500);
    }
    // 4. 按16字节结构写入数据（时间戳+double）
    W25QXX_Write((uint8_t *)&time, current_data_addr, DOUBLE_SIZE);               // 0~7字节：时间
    W25QXX_Write((uint8_t *)&data, current_data_addr + DOUBLE_SIZE, DOUBLE_SIZE); // 8~15字节：数据

    return 0;
}
/**
 * @brief  检测目标地址是否已有数据（非0xFF）
 * @param  check_addr：要检测的起始地址
 * @param  check_len：检测的字节长度
 * @retval 0=无数据（全0xFF），1=有数据（需擦除），2=检测失败
 */
static uint8_t check_addr_has_data(uint32_t check_addr, uint16_t check_len)
{
    uint8_t temp_buf[32] = {0}; // 临时缓存（最大检测32字节，可调整）
    uint16_t read_len = (check_len > sizeof(temp_buf)) ? sizeof(temp_buf) : check_len;

    // 读取目标地址的数据
    W25QXX_Read(temp_buf, check_addr, read_len);

    // 检测是否全为0xFF（未写入状态）
    for (uint16_t i = 0; i < read_len; i++)
    {
        if (temp_buf[i] != 0xFF)
        {
            return 1U; // 有数据，需擦除
        }
    }
    return 0U; // 无数据，可直接写
}
/**
 * @brief  清空g_datacount的Flash存储区，并写入指定初始值（默认0）
 * @param  init_value: 要写入的初始计数值（默认0）
 * @retval 0: 成功，1: 擦除失败（仅做扩展，实际返回0即可）
 * @note   1. 清空逻辑：擦除COUNT_SECTOR_START所在的4KB扇区（0x1000~0x1FFF）
 *         2. 写入逻辑：将初始值写入计数扇区起始地址，同时更新全局变量
 *         3. 适配原有datacount_init/datacount_update的地址规则
 */
uint8_t datacount_reset(DATACOUNT_TYPE init_value)
{
    // 步骤1：擦除g_datacount所在的整个4KB扇区（COUNT_SECTOR_START~COUNT_SECTOR_END）
    uint32_t count_sector_idx = COUNT_SECTOR_START / 4096; // 计算扇区索引
    W25QXX_Erase_Sector(count_sector_idx);                 // 擦除计数扇区
    W25QXX_Wait_Busy();                                    // 等待擦除完成
    Uart4SendString("datacount存储扇区擦除完成\r\n");

    // 步骤2：初始化全局变量（计数值+下一次写入地址）
    g_datacount = init_value;                  // 设置初始计数值（默认0）
    g_current_count_addr = COUNT_SECTOR_START; // 写入地址重置为扇区起始

    // 步骤3：将初始值写入Flash（计数扇区首地址）
    W25QXX_Write((uint8_t *)&g_datacount, g_current_count_addr, DATACOUNT_SIZE);
    W25QXX_Wait_Busy(); // 等待写入完成

    // 步骤4：打印提示信息（可选，便于调试）
    char info_buf[64] = {0};
    sprintf(info_buf, "datacount已重置为：%llu，存储地址：0x%X\r\n",
            (unsigned long long)g_datacount, g_current_count_addr);
    Uart4SendString(info_buf);

    return 0; // 执行成功
}
/**
 * @brief  Cyclic write data to W25Q128 (erase old sector when reach max count)
 * @param  data1: First double data to write
 * @param  data2: Second double data to write
 * @param  time: Timestamp (uint64_t)
 * @retval 0: Success, 1: Erase failed, 2: Write failed
 */
uint8_t write_data_cycle(double data1, double data2, uint64_t time)
{
    static uint32_t data_index = 0; // Current data index (start from 0)
    uint32_t current_addr = 0;
    uint32_t sector_idx = 0;

    // Step 1: Calculate current data address (16-byte aligned)
    current_addr = FLASH_DATA_START + data_index * 16;

    // Step 2: Check if reach max count, trigger cyclic erase & write
    if (data_index >= MAX_DATA_COUNT)
    {
        // Calculate old sector index to erase (erase the oldest sector)
        uint32_t old_data_idx = data_index - MAX_DATA_COUNT;               // Start index of old data
        sector_idx = (FLASH_DATA_START + old_data_idx * 16) / SECTOR_SIZE; // Old sector index

        // Erase old sector
        W25QXX_Erase_Sector(sector_idx);
        W25QXX_Wait_Busy();
        Uart4SendString("Cyclic erase triggered, erase old sector\r\n");

        // Reset index to 0 (cycle)
        data_index = 0;
        current_addr = FLASH_DATA_START + data_index * 16;
    }

    // Step 3: Check if target address has data (erase current sector if needed)
    uint8_t check_ret = check_addr_has_data(current_addr, 16);
    if (check_ret == 1U)
    {
        sector_idx = current_addr / SECTOR_SIZE;
        W25QXX_Erase_Sector(sector_idx);
        W25QXX_Wait_Busy();
        Uart4SendString("Target address has data, erase sector first\r\n");
    }

    // Step 4: Write 16-byte data (2 doubles + timestamp, adjust as per your structure)
    // Note: Adjust the write order/size based on your actual data structure
    W25QXX_Write((uint8_t *)&time, current_addr, 8);      // First 8 bytes: Timestamp
    W25QXX_Write((uint8_t *)&data1, current_addr + 8, 8); // Next 8 bytes: First double
                                                          // W25QXX_Write((uint8_t*)&data2, current_addr + 16, 8); // Uncomment if need second double (ensure 16-byte total)

    // Step 5: Increment index
    datacount_update();
    data_index++;
    Uart4SendString("Data write success\r\n");
    return 0;
}
/**
 * @brief 读取Flash中最早写入的有效时间戳，并按指定格式串口输出
 * @return 成功：最早的64位时间戳；失败：-1（无有效数据）/-2（参数异常）
 * @note 1. 输出格式：#R a %04d/%02d/%02d %02d:%02d:%02d \r\n
 *       2. 完全适配w25qxx.h中的宏定义（FLASH_DATA_START/MAX_DATA_COUNT等）
 *       3. 自动跳过Flash中未写入的区域（全0xFF）
 */
int64_t readEarliestWrittenTime(void)
{
    // 1. 初始化变量
    int64_t earliest_time = INT64_MAX;        // 初始化为最大int64值，用于筛选最小值
    uint8_t has_valid_data = 0U;              // 标记是否存在有效数据
    uint8_t flash_buf[DATA_BLOCK_SIZE] = {0}; // 单条数据块缓冲区（16字节）
    uint32_t valid_record_count = 0UL;        // 有效记录总数
    int start_index = 0;                      // 遍历起始索引（兼容循环存储）

    // 2. 校验全局计数合法性
    if (g_datacount > UINT32_MAX)
    {
        Uart4send((uint8_t *)"[ERROR] Invalid g_datacount!\r\n", 30);
        return -2;
    }

    // 3. 确定有效记录范围和遍历起始点（适配循环存储逻辑）
    valid_record_count = (g_datacount > MAX_DATA_COUNT) ? MAX_DATA_COUNT : (uint32_t)g_datacount;
    if (g_datacount > MAX_DATA_COUNT)
    {
        // 循环存储模式：起始索引为 g_datacount - MAX_DATA_COUNT
        start_index = (int)(g_datacount - MAX_DATA_COUNT);
        start_index = (start_index < 0) ? 0 : start_index;
    }

    // 4. 遍历所有有效记录，筛选最早时间
    for (uint32_t i = 0; i < valid_record_count; i++)
    {
        // 计算当前记录的实际索引（循环取模，避免越界）
        uint32_t actual_idx = (uint32_t)((start_index + i) % MAX_DATA_COUNT);
        // 计算当前记录在Flash中的地址（适配FLASH_DATA_START和DATA_BLOCK_SIZE）
        uint32_t flash_addr = FLASH_DATA_START + (actual_idx * DATA_BLOCK_SIZE);

        // 清空缓冲区，避免残留数据干扰
        memset(flash_buf, 0, DATA_BLOCK_SIZE);

        // 读取Flash中的单条数据记录（time+data，16字节）
        W25QXX_Read(flash_buf, flash_addr, DATA_BLOCK_SIZE);

        // 跳过未写入的区域（Flash擦除后全为0xFF，仅校验前8字节时间戳）
        uint8_t is_empty = 1U;
        for (uint8_t j = 0; j < DOUBLE_SIZE; j++)
        {
            if (flash_buf[j] != 0xFF)
            {
                is_empty = 0U;
                break;
            }
        }
        if (is_empty)
        {
            continue;
        }

        // 解析时间戳（前8字节为uint64_t时间戳，适配DATA_BLOCK_SIZE结构）
        uint64_t time64 = *(uint64_t *)&flash_buf[0];
        Time64_Struct time_struct = {0};

        // 校验时间戳合法性（解析为结构体并检查字段有效性）
        if (Time64_Uint64ToStruct(time64, &time_struct) == 1U)
        {
            has_valid_data = 1U;
            // 筛选最早时间（取最小的时间戳）
            if ((int64_t)time64 < earliest_time)
            {
                earliest_time = (int64_t)time64;
            }
        }
    }

    // 5. 结果处理与串口输出（严格按指定格式）
    char buf[64] = {0};
    if (!has_valid_data || earliest_time == INT64_MAX)
    {
        // 无有效数据时的统一格式输出
        sprintf(buf, "#R %d a No valid time record! \r\n", nowid - 0x30);
        Uart4send((uint8_t *)buf, strlen(buf));
        return -1; // 无有效数据
    }
    else
    {
        // 解析最早时间为结构体，按指定格式拼接字符串
        Time64_Struct earliest_struct = {0};
        Time64_Uint64ToStruct((uint64_t)earliest_time, &earliest_struct);

        // 严格按照 #R a %04d/%02d/%02d %02d:%02d:%02d \r\n 格式拼接
        sprintf(buf, "#R %d a %04d/%02d/%02d %02d:%02d:%02d \r\n", nowid - 0x30,
                earliest_struct.year,
                earliest_struct.month,
                earliest_struct.day,
                earliest_struct.hour,
                earliest_struct.minute,
                earliest_struct.second);

        // 发送格式化后的字符串
        Uart4send((uint8_t *)buf, strlen(buf));
    }

    return earliest_time;
}
/**
 * @brief  检查8字节缓冲区是否为全0xFF（判断是否为无效数据）
 * @param  pByteBuf: 8字节数据缓冲区指针
 * @retval 1: 全0xFF，0: 不是全0xFF
 */
uint8_t is_All_0xFF(uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++)
    {
        if (buf[i] != 0xFF)
        {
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
    W25QXX_Erase_Sector(VALID_FLAG_ADDR >> 12); // ？？？？扇区零存有重要数据，不宜擦除，建议使用单独的扇区存储标志位
    // W25QXX_Wait_Busy(); //需要测试是否阻塞？
    HAL_Delay(20);
    W25QXX_Write((uint8_t *)&magic, VALID_FLAG_ADDR, 4);
}

/**
 * @brief  检查Flash数据是否有效
 */
uint8_t Flash_Check_Valid_Flag(void)
{
    uint32_t magic = 0;
    W25QXX_Read((uint8_t *)&magic, VALID_FLAG_ADDR, 4);
    return (magic == VALID_MAGIC) ? 0 : 1;
}

/// @brief 从FLASH里面读取配置
void LoadConfigParams(void)
{
    W25QXX_Read((u8 *)&gConfigParams, ADDR_CONFIG, sizeof(ConfigParams));
    if (gConfigParams.validFlag != VALID_MAGIC)
    {
        // 如果读取的配置无效，则使用默认值
        gConfigParams.buzzThreshold = 16000;
        for (int i = 0; i < 6; i++)
            gConfigParams.adjustRate[i] = 1.0f;
        gConfigParams.password = 888888;
        gConfigParams.deviceAddr = 121;
        gConfigParams.validFlag = VALID_MAGIC;
        SaveConfigParams();
        HAL_Delay(20);
    }

    W25QXX_Read(&g4now, ADDR_4G, 8);
    set4g(g4now);
    SetSelectorValue(3, 1, g4now);

    W25QXX_Read((u8 *)&datacount, ADDR_COUNT, 8);
}
/// @brief 将当前配置写入FLASH
void SaveConfigParams(void)
{
    W25QXX_Write((u8 *)&gConfigParams, ADDR_CONFIG, sizeof(ConfigParams));
}
