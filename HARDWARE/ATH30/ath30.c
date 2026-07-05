//// AHT30数字温湿度传感器处理

#include "ath30.h"
#include "delay.h"

u8 AHT30_Write_Data(void)
{
    IIC_Start();
    IIC_Send_Byte(0x70); // 发送器件地址+写命令

    if (IIC_Wait_Ack()) // 等待应答
    {
        IIC_Stop();
        return 1;
    }

    IIC_Send_Byte(0xAC); // 写寄存器地址
    IIC_Wait_Ack();      // 等待应答

    IIC_Send_Byte(0x33); // 写寄存器地址
    IIC_Wait_Ack();      // 等待应答
    IIC_Send_Byte(0x00); // 写寄存器地址
    IIC_Wait_Ack();      // 等待应答
    IIC_Stop();
    return 0;
}
u8 AHT30_Read_Data(u8 *data, u8 len)
{
    IIC_Start();
    IIC_Send_Byte(0x71); // 发送器件地址+读命令

    if (IIC_Wait_Ack()) // 等待应答
    {
        IIC_Stop();
        return 1;
    }

    for (u8 i = 0; i < len; i++)
    {
        if (i == (len - 1))
            data[i] = IIC_Read_Byte(0); // 读数据,发送nACK

        else
            data[i] = IIC_Read_Byte(1); // 读数据,发送ACK
    }

    IIC_Stop();
    return 0;
}
u8 AHT30_get_t_h(float *r)
{
    u8 temp[6];

    u8 res;
    u8 len = 6;
    AHT30_Write_Data();
    delay_ms(1);
    res = AHT30_Read_Data(temp, len);
    r[0] = ((temp[3] & 0xf) << 16 | temp[4] << 8 | temp[5]) * 200.0 / (1 << 20) - 50;
    r[1] = ((temp[1]) << 12 | temp[2] << 4 | (temp[3] & 0xF0)) * 100.0 / (1 << 20);
    r[3] = temp[0];
    return res;
}
u8 AHT30_get_t_h_1(u8 *r)
{
    // u8 temp[7];

    u8 res;
    u8 len = 7;
    AHT30_Write_Data();
    delay_ms(100);
    res = AHT30_Read_Data(r, len);
    //	r[0] = ((temp[3] & 0xf) << 16 | temp[4] << 8 | temp[5]) * 200.0 / (1 << 20) - 50;
    //	r[1] = ((temp[1]) << 12 | temp[2] << 4 | (temp[3] & 0xF0)) * 100.0 / (1 << 20);
    //	r[3]=temp[0];
    return res;
}

u8 AHT30_Init(void)
{

    IIC_Init();

    return 0;
}
