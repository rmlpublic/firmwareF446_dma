#include "timer.h"
#include "hmi_driver.h"
#include "ads1256.h"
#include "ath30.h"
#include "usart3.h"
#include "gps.h"
#include "usart.h"
#include "math.h"
#include "cmd_queue.h"
#include "usb_device.h"
#include "stdlib.h"
#include "atk_mo1218.h"
#include "CD4051.h"
#include "adc.h"
#include "iwdg.h"
#include "delay.h"
#include "w25qxx.h"
#include <stdio.h>
#include <stdlib.h>
#include <float.h>
#include "rs485.h"
#include "screen.h"

//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK STM32F429开发板
//定时器中断驱动代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//创建日期:2016/1/6
//版本：V1.0
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2014-2024
//All rights reserved									  
////////////////////////////////////////////////////////////////////////////////// 	


TIM_HandleTypeDef TIM3_Handler;      // 定时器3句柄，用于周期性任务和超时检测
TIM_HandleTypeDef TIM4_Handler;      // 定时器4句柄，用于屏幕刷新和其他周期性事件
TIM_HandleTypeDef TIM2_Handler;      // 定时器2句柄，用于按键、唤醒和状态检测
TIM_HandleTypeDef TIM1_Handler;      // 定时器1句柄，用于2ms采样和档位控制
uint8  cmd_buffer[CMD_MAX_SIZE];      // 通用命令缓存区

// 通知/消息码定义：用于屏幕、FLASH、RTC、控件等事件通知处理
#define NOTIFY_TOUCH_PRESS         0X01  // 触摸屏按下通知
#define NOTIFY_TOUCH_RELEASE       0X03  //触摸屏松开通知
#define NOTIFY_WRITE_FLASH_OK      0X0C  //写FLASH成功
#define NOTIFY_WRITE_FLASH_FAILD   0X0D  //写FLASH失败
#define NOTIFY_READ_FLASH_OK       0X0B  //读FLASH成功
#define NOTIFY_READ_FLASH_FAILD    0X0F  //读FLASH失败
#define NOTIFY_MENU                0X14  //菜单事件通知
#define NOTIFY_TIMER               0X43  //定时器超时通知
#define NOTIFY_CONTROL             0XB1  //控件更新通知
#define NOTIFY_READ_RTC            0XF7  //读取RTC时间
#define MSG_GET_CURRENT_SCREEN     0X01  //画面ID变化通知
#define MSG_GET_DATA               0X11  //控件数据通知
#define NOTIFY_HandShake           0X55  //握手通知
#define SIZE sizeof(TEXT_Buffer)
#define PTR2U16(PTR) ((((uint8 *)(PTR))[0]<<8)|((uint8 *)(PTR))[1])  //从缓冲区取16位数据
#define PTR2U32(PTR) ((((uint8 *)(PTR))[0]<<24)|(((uint8 *)(PTR))[1]<<16)|(((uint8 *)(PTR))[2]<<8)|((uint8 *)(PTR))[3])  //从缓冲区取32位数据



// 定义多项式的最大阶数
#define MAX_DEGREE 10
u8 fgetu3=0;
u8 initstate=0;
double nowad=0;
//double xvalue[8]={0,0,0,0,0,0,0,0};
//double yvalue[8]={100,100,100,100,100,100,100,100};
u32 sleepcount=0;
u32 sleepmax=10000000;
u32 wakemax=20;
u32 wakecount=0;
u8 pa5=0;
u8 cd4051now = 0;
u8 g4now=0;
u8 screennow=0;
u16 screencount=0;
int screenmax=30;
int f4g=0;
u32 buzzerThreshold[1]={65535};
	  RTC_TimeTypeDef RTC_TimeStruct;
    RTC_DateTypeDef RTC_DateStruct;
extern double mnormol;
extern double mpulse;
/**
 * @brief 将小时/日期值转换成 BCD 格式，用于 RTC/外设命令传输
 * @param hour 0~99 的十进制值
 * @return BCD 码，例如 25 -> 0x25
 */
uint8_t hour_to_cmd6(uint8_t hour) {
    uint8_t tens = hour / 10;    // 十位数（如 25 → 2）
    uint8_t ones = hour % 10;    // 个位数（如 25 → 5）
    return (tens << 4) | ones;   // 组合成 BCD 码（0x25）
}

/**
 * @brief 将字符串转换为 double，支持正负号和小数点
 * @param str 输入字符串
 * @param len 字符串长度
 * @return 转换后的 double 值；解析失败返回 0.0，溢出返回 ±INFINITY
 */
double string_to_double(const char* str, int len) { 
    if (str == NULL || len <= 0) {
        return 0.0;
    }

    double result = 0.0;
    int sign = 1;
    int i = 0;
    double decimal_factor = 0.1;  
    int has_decimal = 0;         
    int is_overflow = 0;        


    if (str[i] == '-') {
        sign = -1;
        i++;
    } else if (str[i] == '+') {
        i++;
    }


    while (i < len && str[i] != '\0') {
        if (str[i] == '.') {

            if (has_decimal == 0) {
                has_decimal = 1;
            }
            i++;
            continue;
        }

        if (str[i] < '0' || str[i] > '9') {
            break;
        }

        if (!has_decimal) {

            if (result > (DBL_MAX - (str[i] - '0')) / 10.0) {
                is_overflow = 1;
                break;
            }
            result = result * 10.0 + (str[i] - '0');
        } 

        else {

            if (result > DBL_MAX - (str[i] - '0') * decimal_factor) {
                is_overflow = 1;
                break;
            }
            result += (str[i] - '0') * decimal_factor;
            decimal_factor *= 0.1;  
        }

        i++;
    }


    if (is_overflow) {
        return sign == 1 ? INFINITY : -INFINITY;
    }

    return result * sign;
}

/**
 * @brief 以十六进制格式打印字节数组，用于调试串口输出
 * @param data 字节数组指针
 * @param length 数组长度
 * @param uppercase 1 表示使用大写字母 A-F，0 表示小写
 * @param with_prefix 1 表示输出带 0x 前缀
 */
void print_char_array_as_hex(u8* data, size_t length, int uppercase, int with_prefix) {
    if (data == NULL || length == 0) {
        return; 
    }
    
    const char *format;
    if (with_prefix) {
        format = uppercase ? "0x%02X " : "0x%02x ";
    } else {
        format = uppercase ? "%02X " : "%02x ";
    }
    
    for (size_t i = 0; i < length; i++) {
        printf(format, (unsigned char)data[i]);
    }
    printf("\n");
}

/**
 * @brief 读取 RTC 当前时间并写入外设（以 BCD 格式传输）
 */
void initrtc()
{
    HAL_RTC_GetTime(&RTC_Handler,&RTC_TimeStruct,RTC_FORMAT_BIN);
	HAL_RTC_GetDate(&RTC_Handler,&RTC_DateStruct,RTC_FORMAT_BIN);
//	u8 tbuf[40];
//	sprintf((char*)tbuf,"Time:%02d:%02d:%02d",RTC_TimeStruct.Hours,RTC_TimeStruct.Minutes,RTC_TimeStruct.Seconds); 
//	HAL_UART_Transmit(&UART2_Handler,(uint8_t*)tbuf,40,1000);	//发送接收到的数据
//		while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
//	sprintf((char*)tbuf,"Date:20%02d-%02d-%02d",RTC_DateStruct.Year,RTC_DateStruct.Month,RTC_DateStruct.Date); 
//	HAL_UART_Transmit(&UART2_Handler,(uint8_t*)tbuf,40,1000);	//发送接收到的数据
//		while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
	WriteRTC(hour_to_cmd6(RTC_DateStruct.Year),hour_to_cmd6(RTC_DateStruct.Month),hour_to_cmd6(RTC_DateStruct.WeekDay),hour_to_cmd6(RTC_DateStruct.Date),hour_to_cmd6(RTC_TimeStruct.Hours),hour_to_cmd6(RTC_TimeStruct.Minutes),hour_to_cmd6(RTC_TimeStruct.Seconds));

}
/**
 * @brief 多项式拟合函数，使用最小二乘法求解系数
 * @param n 数据点数量
 * @param x 自变量数组
 * @param y 因变量数组
 * @param degree 拟合多项式阶数
 * @param coeffs 输出系数数组，长度 degree+1
 */
void polynomialFit(int n, double x[], double y[], int degree, double coeffs[]) {
    double X[2 * MAX_DEGREE + 1] = {0}; // 存储 x 的幂次和
    double Y[MAX_DEGREE + 1] = {0}; // 存储 x 的幂次与 y 的乘积和
    double B[MAX_DEGREE + 1][MAX_DEGREE + 2] = {0}; // 增广矩阵

    // 计算x的幂次和
    for (int i = 0; i < 2 * degree + 1; i++) {
        for (int j = 0; j < n; j++) {
            X[i] += pow(x[j], i);
        }
    }

    // 计算x的幂次与y的乘积和
    for (int i = 0; i < degree + 1; i++) {
        for (int j = 0; j < n; j++) {
            Y[i] += pow(x[j], i) * y[j];
        }
    }

    // 构建增广矩阵
    for (int i = 0; i <= degree; i++) {
        for (int j = 0; j <= degree; j++) {
            B[i][j] = X[i + j];
        }
        B[i][degree + 1] = Y[i];
    }

    // 高斯消元法求解线性方程组
    for (int i = 0; i <= degree; i++) {
        for (int j = i + 1; j <= degree; j++) {
            double ratio = B[j][i] / B[i][i];
            for (int k = 0; k <= degree + 1; k++) {
                B[j][k] -= ratio * B[i][k];
            }
        }
    }

    // 回代求解系数
    for (int i = degree; i >= 0; i--) {
        coeffs[i] = B[i][degree + 1];
        for (int j = i + 1; j <= degree; j++) {
            coeffs[i] -= B[i][j] * coeffs[j];
        }
        coeffs[i] /= B[i][i];
    }
}
// 计算方差的函数
double calculateVariance(int n, double x[], double y[], int degree, double coeffs[]) {
    double variance = 0.0;

    // 遍历所有数据点
    for (int i = 0; i < n; i++) {
        double predictedY = 0.0;
        // 计算拟合曲线上的y值
        for (int j = 0; j <= degree; j++) {
            predictedY += coeffs[j] * pow(x[i], j);
        }
        // 累加误差平方
        variance += pow(y[i] - predictedY, 2);
    }

    // 计算方差
    variance /= n;
    return variance;
}
// 计算R-squared的函数
double calculateRSquared(int n, double x[], double y[], int degree, double coeffs[]) {
    double yMean = 0.0;
    double ssTotal = 0.0; // 总平方和
    double ssResidual = 0.0; // 残差平方和

    // 计算y的均值
    for (int i = 0; i < n; i++) {
        yMean += y[i];
    }
    yMean /= n;

    // 计算总平方和和残差平方和
    for (int i = 0; i < n; i++) {
        double predictedY = 0.0;
        // 计算拟合曲线上的y值
        for (int j = 0; j <= degree; j++) {
            predictedY += coeffs[j] * pow(x[i], j);
        }
        ssTotal += pow(y[i] - yMean, 2); // 总平方和
        ssResidual += pow(y[i] - predictedY, 2); // 残差平方和
    }

    // 计算R-squared
    double rSquared = 1 - (ssResidual / ssTotal);
    return rSquared;
}
/**
 * @brief 获取数组中非零元素的下标
 * @param input_array 输入数组
 * @param input_size 数组长度
 * @param output_indices 输出下标数组指针，函数内部动态分配内存
 * @return 非零元素个数，失败返回 -1
 */
int get_non_zero_indices(double *input_array, int input_size, int **output_indices) {
    int count = 0;

    // 首先计算非零元素的数量
    for (int i = 0; i < input_size; i++) {
        if (input_array[i] != 0) {
            count++;
        }
    }

    // 分配新数组的内存
    *output_indices = (int *)malloc(count * sizeof(int));
    if (*output_indices == NULL) {
        fprintf(stderr, "内存分配失败\n");
        return -1;
    }

    // 将非零元素的下标复制到新数组
    int index = 0;
    for (int i = 0; i < input_size; i++) {
        if (input_array[i] != 0) {
            (*output_indices)[index++] = i;
        }
    }

    return count;
}






u8 flagpw=0;
int nowdr=0;


unsigned char* int_to_uchar_str_add_adc(int num, unsigned char* str, size_t max_len) {
    if (str == NULL || max_len < 5) { 
        return NULL;
    }

    int len = snprintf((char*)str, max_len - 4, "%d", num);
    if (len < 0 || len >= (int)(max_len - 4)) {
        return NULL;
    }

    strcat( "密码错误",(char*)str);
    
    return str;
}



double bytesToDouble(const uint8_t* bytes) {
    // 使用联合体进行字节到double的转换（小端模式）
    union {
        uint8_t byte[8];
        double d;
    } converter;
    
    // 复制8字节到联合体（小端模式：低地址存低字节）
    for (int i = 0; i < 8; i++) {
        converter.byte[i] = bytes[i];
    }
    
    return converter.d;
}

//void getSelector(u16 screen_id,u16 control_id,u8 v);
				



//通用定时器3中断初始化
//arr：自动重装值。
//psc：时钟预分频数
//定时器溢出时间计算方法:Tout=((arr+1)*(psc+1))/Ft us.
//Ft=定时器工作频率,单位:Mhz
//这里使用的是定时器3!(定时器3挂在APB1上，时钟为HCLK/2)
/**
 * @brief 初始化定时器3并启动中断
 * @param arr 自动重装载值
 * @param psc 时钟预分频值
 */
void TIM3_Init(u16 arr,u16 psc)
{  
    TIM3_Handler.Instance = TIM3;                          // 通用定时器3
    TIM3_Handler.Init.Prescaler = psc;                     // 分频系数
    TIM3_Handler.Init.CounterMode = TIM_COUNTERMODE_UP;    // 向上计数
    TIM3_Handler.Init.Period = arr;                        // 自动装载值
    TIM3_Handler.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1; // 时钟分频因子
    HAL_TIM_Base_Init(&TIM3_Handler);
    
    HAL_TIM_Base_Start_IT(&TIM3_Handler); // 启动定时器3及更新中断
}
void TIM4_Init(u16 arr,u16 psc)
{  
    TIM4_Handler.Instance=TIM4;                          //通用定时器4
    TIM4_Handler.Init.Prescaler=psc;                     //分频系数
    TIM4_Handler.Init.CounterMode=TIM_COUNTERMODE_UP;    //向上计数器
    TIM4_Handler.Init.Period=arr;                        //自动装载值
    TIM4_Handler.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;//时钟分频因子
    HAL_TIM_Base_Init(&TIM4_Handler);
    
    HAL_TIM_Base_Start_IT(&TIM4_Handler); //使能定时器3和定时器3更新中断：TIM_IT_UPDATE   
}
void TIM2_Init(u16 arr,u16 psc)
{  
    TIM2_Handler.Instance=TIM2;                          //通用定时器2
    TIM2_Handler.Init.Prescaler=psc;                     //分频系数
    TIM2_Handler.Init.CounterMode=TIM_COUNTERMODE_UP;    //向上计数器
    TIM2_Handler.Init.Period=arr;                        //自动装载值
    TIM2_Handler.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;//时钟分频因子
    HAL_TIM_Base_Init(&TIM2_Handler);
    
    HAL_TIM_Base_Start_IT(&TIM2_Handler); //使能定时器3和定时器3更新中断：TIM_IT_UPDATE   
}
void TIM1_Init(u16 arr,u16 psc)
{  
    TIM1_Handler.Instance=TIM1;                          //通用定时器1
    TIM1_Handler.Init.Prescaler=psc;                     //分频系数
    TIM1_Handler.Init.CounterMode=TIM_COUNTERMODE_UP;    //向上计数器
    TIM1_Handler.Init.Period=arr;                        //自动装载值
    TIM1_Handler.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;//时钟分频因子
    HAL_TIM_Base_Init(&TIM1_Handler);
    
    HAL_TIM_Base_Start_IT(&TIM1_Handler); //使能定时器1和定时器1更新中断：TIM_IT_UPDATE   
}
//定时器底册驱动，开启时钟，设置中断优先级
//此函数会被HAL_TIM_Base_Init()函数调用
/**
 * @brief HAL 定时器底层 MSP 初始化函数
 * @param htim 指向定时器句柄
 * @note 该函数在 HAL_TIM_Base_Init() 内部被调用
 */
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        __HAL_RCC_TIM3_CLK_ENABLE();            // 使能 TIM3 时钟
        HAL_NVIC_SetPriority(TIM3_IRQn, 1, 3);  // 设置 TIM3 中断优先级
        HAL_NVIC_EnableIRQ(TIM3_IRQn);          // 开启 TIM3 中断
    }
	if(htim->Instance==TIM4)
	{
		__HAL_RCC_TIM4_CLK_ENABLE();            //使能TIM4时钟
		HAL_NVIC_SetPriority(TIM4_IRQn,1,1);    //设置中断优先级
		HAL_NVIC_EnableIRQ(TIM4_IRQn);          //开启ITM4中断   
	}
	if(htim->Instance==TIM2)
	{
		__HAL_RCC_TIM2_CLK_ENABLE();            //使能TIM2时钟
		HAL_NVIC_SetPriority(TIM2_IRQn,1,2);    //设置中断优先级
		HAL_NVIC_EnableIRQ(TIM2_IRQn);          //开启ITM2中断   
	}
	if(htim->Instance==TIM1)
	{
		__HAL_RCC_TIM1_CLK_ENABLE();            //使能TIM1时钟
		HAL_NVIC_SetPriority(TIM1_UP_TIM10_IRQn,2,2);    //设置中断优先级
		HAL_NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);          //开启ITM1中断   
	}
}
double lon=0;
double lat=0;
double height=0;
static u8 send4g[100];
static u8 bbb[]={"sendtest\r\n"};
void analysisGPS(u8* buf,u32 len)
{
	
	u8 Lon0 = buf[68];
	u8 Lon1 =  buf[69];
	u8 Lon2 =  buf[70];
	u8 Lon3 =  buf[71];
	lon = (Lon3<<24)|(Lon2<<16)|(Lon1<<8)|Lon0;
	lon/=10000000.00000000;
                lon = (float)(lon-(int)lon)*100/60.0000000+(int)lon;
	u8 Lat0 =  buf[72];
	u8 Lat1 =  buf[73];
	u8 Lat2 =  buf[74];
	u8 Lat3 =  buf[75];
	lat = (Lat3<<24)|(Lat2<<16)|(Lat1<<8)|Lat0;
lat/=10000000.00000000;
                lat = (float)(lat-(int)lat)*100/60.0000000+(int)lat;
	height=( buf[79]+(buf[80]<<8))/10;
}

//定时器3中断服务函数
/**
 * @brief TIM3 中断服务入口
 */
void TIM3_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&TIM3_Handler);
}

/**
 * @brief TIM4 中断服务入口
 */
void TIM4_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&TIM4_Handler);
}

/**
 * @brief TIM2 中断服务入口
 */
void TIM2_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&TIM2_Handler);
}

/**
 * @brief TIM1 更新中断服务入口
 */
void TIM1_UP_TIM10_IRQHandler(void) {
    HAL_TIM_IRQHandler(&TIM1_Handler);
}
uint8_t ch_num=1;
int32_t adc[8];
int32_t volt[8];
u32 i=0;
extern double nowad;
extern double nowadsum;

extern u8 initstate;
extern double coe[5];
//回调函数，定时器中断服务函数调用


int updatecount=0;;
u8 issend=0;
u8 issend2=0;
double vv=0;
float r[3];
u16 adcx=0;
uint32_t lon32=0;
uint32_t lat32=0;
u16 alt16=0;


extern uint32_t current_addr;
double vdata[60]={0};
int vcount=0;
/**
 * @brief 比较两个 double 值，用于 qsort 降序排序
 * @param a 指向第一个值
 * @param b 指向第二个值
 * @return 如果 a 大于 b 返回 -1，如果 a 小于 b 返回 1，否则返回 0
 */
int compare_desc(const void *a, const void *b) {
    double val1 = *(const double *)a;
    double val2 = *(const double *)b;
    if (val1 > val2) return -1;
    if (val1 < val2) return 1;
    return 0;
}

/**
 * @brief  找出数组vdata[60]中第四大的数（不去重）
 * @note   若数组元素不足4个，返回最小的有效值；重复值占排名（如10,10,9,8的第四大是8）
 * @param  vdata: 输入数组（长度固定60）
 * @retval 第四大的数值；数组无有效数据时返回0
 */
double find_fourth_largest(double vdata[60]) {
    // 1. 复制数组（避免修改原数组）
    double temp[60];
    for (int i = 0; i < 60; i++) {
        temp[i] = vdata[i];
    }

    // 2. 降序排序
    qsort(temp, 60, sizeof(double), compare_desc);

    // 3. 处理边界：数组有效元素不足4个的情况
    int valid_count = 0;
    for (int i = 0; i < 60; i++) {
        // 假设0为无效值（可根据你的业务调整，如改为NaN）
        if (temp[i] != 0) {
            valid_count++;
        }
    }

    // 4. 返回对应排名的数值
    if (valid_count >= 4) {
        return temp[3];  // 降序排序后，索引3是第四大（0=第一，1=第二，2=第三，3=第四）
    } else if (valid_count > 0) {
        // 有效元素不足4个，返回最后一个有效值（最小的有效值）
        return temp[valid_count - 1];
    } else {
        // 无有效数据
        return 0.0;
    }
}

/**
 * @brief 保存计算得到的辐射值到持久存储，并打印数据计数
 * @param v 要保存的辐射值
 */
void save_rad(double v)
{
    Time64_Struct t1;
			uint8_t result_buf[100];
			uint8_t buf2[100];
			char buf[100];
				HAL_RTC_GetTime(&RTC_Handler,&RTC_TimeStruct,RTC_FORMAT_BIN);
				HAL_RTC_GetDate(&RTC_Handler,&RTC_DateStruct,RTC_FORMAT_BIN);
			sprintf((char*)result_buf,"%04d/%02d/%02d %02d:%02d:%02d",RTC_DateStruct.Year+2000,RTC_DateStruct.Month,RTC_DateStruct.Date,RTC_TimeStruct.Hours,RTC_TimeStruct.Minutes,RTC_TimeStruct.Seconds); 
			uint8_t tt1 = Time64_ParseString(result_buf,&t1);
			uint64_t time641 = Time64_StructToUint64(&t1);
			
			write_data(v,time641);
			DATACOUNT_TYPE g = datacount_update();
			sprintf(buf, "g_datacount:%d\r\n",g);
			Uart4send((uint8_t *)buf, strlen((char *)buf));
}
long int nowmulti[4] = {1, 42, 21000, 210000};
long int multiup[3] = {3855700, 4128400, 0};
long int multidown[3] = {69590, 4492, 0};
int fmulti = 0;

/**
 * @brief 根据当前 AD 值在多档位区间内切换档位，并设置通道选择
 * @note 该函数目前未被主流程调用，保留为备用档位切换策略
 */
void getmulti()
{
    if (nowgear_idx == 0)
	{
		if(nowad>multiup[0])
		{
			nowgear_idx=1;
			vcount=0;
			GPIO1=1;
			GPIO2=0;
		}
	}
	else if(nowgear_idx==1)
	{
		if(nowad>multiup[1])
		{
			nowgear_idx=2;
			vcount=0;
			GPIO1=1;
			GPIO2=1;
		}
		if(nowad<multidown[0])
		{
			nowgear_idx=0;
			vcount=0;
			GPIO1=0;
			GPIO2=0;
		}
	}
	else if(nowgear_idx==2)
	{
		if(nowad<multidown[1])
		{
			nowgear_idx=1;
			vcount=0;
			GPIO1=1;
			GPIO2=0;
		}
	}
}
double vvv;
void updatedata()
{
	//IWDG_Feed(); 
	updatecount++;
					uint8_t ret;
        atk_mo1218_time_t utc;
        atk_mo1218_position_t position;
        int16_t altitude;
        uint16_t speed;
        atk_mo1218_fix_info_t fix_info;
        
	      ret = atk_mo1218_update(&utc, &position, &altitude, &speed, &fix_info, NULL, NULL, 30);
        if (ret == ATK_MO1218_EOK)
        {
					lon32=position.longitude.degree;
					lat32=position.latitude.degree;
					alt16=altitude;
							lon=lon32 / 100000.00000;
							lat=lat32 / 100000.00000;
							height = alt16 / 10.0;
				}
//				for (int i = 0; i < 1; i++)
//							{
//								/* 从全局缓冲区读取采样结果。 采样结果是在中断服务程序中读取的。*/
//								nowad = ADS1256_GetAdc(i);
//								//nowad = 6227;

//							}
				
//				nowad = nowadsum/500;
				//-0.2mv
//				if(nowad>1017){
//					nowad=nowad-1017;
//				}else{
//					nowad=0;
//				}
				
				
				 		vv  = 0;
			

//			write_double(nowad);
//			double rd=read_double(current_addr-FLASH_START_ADDR-8);
//			printf("nowad:%f,readad:%f\r\n",nowad,rd);
			
//			for(int i=0;i<4;i++){
//				vv+=coe2[i]*pow(nowad,i);
//			}

			vv= Gear_Data_Get_Rad_By_Linear_Interp(current_gain-1, nowad);
//			if(fmulti==0)
//			{
//				getmulti();
//			}
			
			vvv=vv;//*nowmulti[nowgear_idx];
//			char buf[100];
//			sprintf(buf, "vv:%d %d %d\r\n",(int)(vvv),nowgear_idx,(int)vv);
//			Uart4send((uint8_t *)buf, strlen((char *)buf));	
			if(vvv<0){
				vvv=0;
			}
			vdata[vcount++]=vvv;
			
			
			//vv=abs(vv);

			if(vcount>=60)
			{
				vcount=0;
				double v= find_fourth_largest(vdata);
				save_rad(v);
			}
			//if(PAout(5)==1){
//				if(nowad>pa5multi[1])
//				{
//					PAout(5)=0;
//				}
//				
//			}else{
//				vv= vv*pa5multi[0];
//				
//			}
						//判断是否ad大于阈值
			if(vvv>coe[4]){
				PCout(13)=1;
			}else{
				PCout(13)=0;
			}

			
			
//			AHT30_get_t_h(r);
//			adcx=Get_Adc(ADC_CHANNEL_6);
			
						u16 ii =0;
		
			send4g[ii++]=0xfd;
			send4g[ii++]=0x01;
			send4g[ii++]=0x00;
			send4g[ii++]=32;
//			uint64_t vvv=vv*1000;
//			send4g[ii++]=vvv >> 56;
//			send4g[ii++]=vvv >> 48;
//			send4g[ii++]=vvv >> 40;
//			send4g[ii++]=vvv >> 32;
//			send4g[ii++]=vvv >> 24;
//			send4g[ii++]=vvv >> 16;
//			send4g[ii++]=vvv >> 8;
//			send4g[ii++]=vvv;
			double_to_bytes_ptr(vv, send4g+4);
			ii=ii+8;
			u32 ad32=nowad;
			send4g[ii++]=ad32>>24;
			send4g[ii++]=ad32>>16;
			send4g[ii++]=ad32>>8;
			send4g[ii++]=ad32;
			
			send4g[ii++]=adcx*4>>24;
			send4g[ii++]=adcx*4>>16;
			send4g[ii++]=adcx*4>>8;
			send4g[ii++]=adcx*4;
			
			send4g[ii++]=lon32>>24;
			send4g[ii++]=lon32>>16;
			send4g[ii++]=lon32>>8;
			send4g[ii++]=lon32;
			
			send4g[ii++]=lat32>>24;
			send4g[ii++]=lat32>>16;
			send4g[ii++]=lat32>>8;
			send4g[ii++]=lat32;

			send4g[ii++]=0;
			send4g[ii++]=0;
			send4g[ii++]=alt16>>8;
			send4g[ii++]=alt16;
			
			send4g[ii++]=((unsigned int)(r[0]*10))/256;
			send4g[ii++]=((unsigned int)(r[0]*10))%256;
			send4g[ii++]=((unsigned int)(r[1]*10))/256;
			send4g[ii++]=((unsigned int)(r[1]*10))%256;
			
			send4g[ii++]=0xfd;
			if(f4g==1){
				HAL_UART_Transmit(&UART2_Handler,(uint8_t*)send4g,37,100);	//发送接收到的数据
				//HAL_UART_Transmit(&UART2_Handler,(uint8_t*)bbb,sizeof(bbb),1000);	//发送接收到的数据
				while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
				//HAL_UART_Transmit_DMA(&UART2_Handler,send4g,37);
				updatecount=0;
			}else{
				if(updatecount>=5){
				HAL_UART_Transmit(&UART2_Handler,(uint8_t*)send4g,37,100);	//发送接收到的数据
				while(__HAL_UART_GET_FLAG(&UART2_Handler,UART_FLAG_TC)!=SET);
				//HAL_UART_Transmit_DMA(&UART2_Handler,send4g,37);
				updatecount=0;
				}
			}
			// 2. 发送字符串变量（推荐）
//uint8_t send4g2[] = "4G Module Receive Data: ABC123\r\n";  // 末尾带\0，是标准C字符串
//HAL_UART_Transmit(&UART2_Handler, send4g2, strlen(send4g2), 1000);  // strlen()自动忽略\0
		//	delay_ms(10);
			//Uart4send((uint8_t*)send4g,37);
			//Uart4SendString("Valid #Q Command\r\n");

}
/**
 * @brief 更新屏幕显示数据、计算显示单位并刷新滑块值
 * @note 仅用于将当前测量结果显示到触摸屏界面
 */
void sendalldata()
{        
	    // Uart4SendString("sendalldata\r\n");
		//	updatedata();
							
			AHT30_get_t_h(r);
			adcx=Get_Adc(ADC_CHANNEL_6);
			//SetTextInt32(1,23,nowad,1,1);
			//SetTextInt32(1,23,nowad,1,1);
			//SetTextInt32(2,1,nowad,1,1);
			SetTextFloat(0,9,(float)lon,5,1);
			SetTextFloat(0,10,(float)lat,5,1);
			//SetTextFloat(0,8,(float)height,1,1);
			double vv2=0;
			int mmax = 200;
			if(vvv<1){
				vv2=vvv*1000;
				SetTextValue(0,14,(unsigned char *)"nGy/h");
				if(vv2<200)
				{
					SetTextInt32(0,17,200,1,1);
					mmax = 200;
				}else{
					SetTextInt32(0,17,1000,1,1);
					mmax = 1000;
				}
				
			}
			else if(vvv>1000000)
			{
				vv2=vvv/1000000.000;
				mmax = 1000;
				SetTextInt32(0,17,1000,1,1);
				SetTextValue(0,14,(unsigned char *)"Gy/h");
			}
			else if(vvv>1000)
			{
				vv2=vvv/1000.000;
				mmax = 1000;
				SetTextInt32(0,17,1000,1,1);
				SetTextValue(0,14,(unsigned char *)"mGy/h");
			}
			else{
				vv2=vvv;
				mmax = 1000;
				SetTextInt32(0,17,1000,1,1);
				SetTextValue(0,14,(unsigned char *)"μGy/h");

			}
			int slider = vv2*100/mmax;
			SetSliderValue(0,7,slider);
			SetTextFloat(0,21,vv2,3,1);
			//SetTextFloat(1,25,vv2,3,1);
			//SetTextFloat(2,21,vv2,3,1);
//			int mmax = 1000;
//			if(vv2>=100){
//				mmax=1000;
//			}
//			else if(vv2>=30){
//				mmax=100;
//			}
//			
//			else if(vv2>=10){
//				mmax=30;
//			}
//			else if(vv2>=1){
//				mmax=10;
//			}else{
//				mmax=1;
//			}
//			SetTextInt32(0,17,mmax,1,1);

//			int slider = vv2*100/mmax;
//			if(slider<0){
//				slider=0;
//			}
//			if(slider>200){
//				slider=200;
//			}
//			SetSliderValue(0,7,slider);
			
			SetTextFloat(0,11,r[0],1,1);
			SetTextFloat(0,12,r[1],1,0);
			
			
		
			double add = adcx*4/1000.000;
			SetTextFloat(0,19,add,3,1);
			
			
			
			
//			Time64_Struct t1;
//			uint8_t result_buf[100];
//			uint8_t buf2[100];
//				HAL_RTC_GetTime(&RTC_Handler,&RTC_TimeStruct,RTC_FORMAT_BIN);
//				HAL_RTC_GetDate(&RTC_Handler,&RTC_DateStruct,RTC_FORMAT_BIN);
//			sprintf((char*)result_buf,"%04d/%02d/%02d %02d:%02d:%02d",RTC_DateStruct.Year+2000,RTC_DateStruct.Month,RTC_DateStruct.Date,RTC_TimeStruct.Hours,RTC_TimeStruct.Minutes,RTC_TimeStruct.Seconds); 
//			uint8_t tt1 = Time64_ParseString(result_buf,&t1);
//			uint64_t time641 = Time64_StructToUint64(&t1);

//			write_data(vv,time641);
//			datacount_update();
			//SetTextInt32(0,19,adcx*4,1,1);
			

}
// 定义保存最大三个AD值的数组，初始化为0
static double ad_max_three[3] = {0};
void clar_ad_max_three()
{
	ad_max_three[0]=0;
	ad_max_three[1]=0;
	ad_max_three[2]=0;
}
/**
 * @brief  更新最大三个AD值的数组，保持数组按从大到小排序
 * @param  ad: 新的AD采样值（STM32F4的ADC一般为12位，所以用uint16_t）
 * @retval 无
 */
void update_ad_max_three(double ad)
{
    // 临时变量，用于交换数据
    double temp;
    uint8_t i, j;

    // 第一步：将新AD值插入到数组（如果比数组中最小值大）
    // 先检查是否比数组中最小的数大，若不大则直接返回
    if (ad <= ad_max_three[2])
    {
        return;
    }

    // 若比最小值大，先替换最小值
    ad_max_three[2] = ad;

    // 第二步：对数组进行从大到小排序（冒泡排序，简单高效）
    for (i = 0; i < 2; i++)  // 只需要排序2轮（3个元素）
    {
        for (j = 0; j < 2 - i; j++)
        {
            if (ad_max_three[j] < ad_max_three[j + 1])
            {
                // 交换两个元素
                temp = ad_max_three[j];
                ad_max_three[j] = ad_max_three[j + 1];
                ad_max_three[j + 1] = temp;
            }
        }
    }
}
u32 nowadpulse=0;
int statepulse=0;
int bstatepulse=0;
u8 fgear3=0;
extern int nowpulsegain;

/**
 * @brief 更新脉冲模式下的显示与调试信息，并发送最大峰值计算结果
 */
void sendalldata2()
{ 
    char buf[100] = {0};
    PCout(13) = 0;
	AHT30_get_t_h(r);
	adcx=Get_Adc(ADC_CHANNEL_6);
	//SetTextFloat(0,9,(float)lon,5,1);
	//SetTextFloat(0,10,(float)lat,5,1);
	double add = adcx*4/1000.000;
	SetTextFloat(12,19,add,3,1);
	SetTextFloat(12,11,r[0],1,1);
	SetTextFloat(12,12,r[1],1,0);
	double nowad2 = 0;
	if(nowpulsegain==1)
	{
		nowad2=nowad;
	}
	else if(nowpulsegain==2)
	{
		nowad2=nowad*42;
	}
	else if(nowpulsegain==3)
	{
		nowad2=nowad*42*500;
	}
	if(nowad2>3*nowadpulse){
		statepulse=1;
	}else if(nowad2<2.5*nowadpulse){
		statepulse=0;
	}
	if(bstatepulse==0&&statepulse==1)
	{
		ad_max_three[0]=0;
		ad_max_three[1]=0;
		ad_max_three[2]=0;
	}
	bstatepulse=statepulse;
	double ad1= 0;
	double ad2=0;
	double ad3=0;
//	if(fgear3==2){
//		ad1 = Gear_Data_Get_Rad_By_Linear_Interp(0,ad_max_three[0]);
//		ad2 = Gear_Data_Get_Rad_By_Linear_Interp(0,ad_max_three[1]);
//		ad3 = Gear_Data_Get_Rad_By_Linear_Interp(0,ad_max_three[2]);
//	}else{
//		ad1 = Gear_Data_Get_Rad_By_Linear_Interp(3,ad_max_three[0]);
//		ad2 = Gear_Data_Get_Rad_By_Linear_Interp(3,ad_max_three[1]);
//		ad3 = Gear_Data_Get_Rad_By_Linear_Interp(3,ad_max_three[2]);
//	}
	
	ad1 = Gear_Data_Get_Rad_pulse(nowpulsegain,ad_max_three[0]);
	ad2 = Gear_Data_Get_Rad_pulse(nowpulsegain,ad_max_three[1]);
	ad3 = Gear_Data_Get_Rad_pulse(nowpulsegain,ad_max_three[2]);
	sprintf(buf, "ad1:%f,%f %d\r\n",ad1,ad_max_three[0],current_pga);	//,ad_max_three[0],ad_max_three[1],ad_max_three[2]		
	Uart4send((uint8_t *)buf, strlen((char *)buf));
	if(statepulse==1)
	{
		double ad11=0;
		if(ad1<1){
			ad11=ad1*1000;
			SetTextValue(12,7,"mV");
		}
		else{
			ad11=ad1;
			SetTextValue(12,7,"V");
		}
		double ad21=0;
		if(ad2<1){
			ad21=ad2*1000;
			SetTextValue(12,8,"mV");
		}
		else{
			ad21=ad2;
			SetTextValue(12,8,"V");
		}
		double ad31=0;
		if(ad3<1){
			ad31=ad3*1000;
			SetTextValue(12,9,"mV");
		}
		else{
			ad31=ad3;
			SetTextValue(12,9,"V");
		}
		
			
		SetTextFloat(12,21,ad11,3,0);
		SetTextFloat(12,2,ad21,3,0);
		SetTextFloat(12,3,ad31,3,0);
		SetTextValue(12,4,"寻找峰值中");
	}else{
		SetTextValue(12,4,"等待脉冲");
	}		
	
	sprintf(buf, "sendalldata2:%f,%d,%d,%d\r\n",nowad2,nowadpulse,statepulse,fpulse);	//,ad_max_three[0],ad_max_three[1],ad_max_three[2]		
	Uart4send((uint8_t *)buf, strlen((char *)buf));
}
int clickcount=0;
int flagclick=0;
	static u8 aaa[]={"pb3click\r\n"};
	static u8 ccc[]={" \r\n"};
u8 flagwake=1;

/**
 * @brief 从 FLASH 读取配置参数并初始化界面控件显示
 */
void readConfig()
{
    W25QXX_Read((u8*)coe,0,40);
			//W25QXX_Read((u8*)coe2,0,40);
			
			SetTextInt32(7,2,coe[4],0,0);
			SetTextInt32(9,6,coe[4],0,0);					
				W25QXX_Read(&g4now,ADDR_4G,8);
				set4g(g4now);

						SetSelectorValue(3,1,g4now);
;
						
			W25QXX_Read((u8*)&datacount,ADDR_COUNT,8);
			W25QXX_Read((u8*)&mnormol,ADDR_MN,8);
			W25QXX_Read((u8*)&mpulse,ADDR_MP,8);	
			if(mnormol == 0xFFFFFFFFFFFFFFFF)  
			{
					// 空数据，未写入过
					mnormol = 1; // 设置默认值
			}
			if(mpulse == 0xFFFFFFFFFFFFFFFF)  
			{
					// 空数据，未写入过
					mpulse = 1; // 设置默认值
			}
			SetTextFloat(16,3,mnormol,3,0);
			SetTextFloat(16,4,mpulse,3,0);
//						W25QXX_Read((u8*)coe3,ADDR_COE2,32);
//						W25QXX_Read((u8*)coe4,ADDR_COE3,32);
//						W25QXX_Read((u8*)coe5,ADDR_COE4,32);
						u8 index =1;
						W25QXX_Read(&index,COE_INDEX,1);
//						for(int i=0;i<4;i++)
//						{
//							if(index==1)
//							{
//								GPIO1=0;
//								GPIO2=0;
//								coe2[i]=coe[i];
//							}
//							else
//								if(index==2)
//							{
//								GPIO1=0;
//								GPIO2=1;
//								coe2[i]=coe3[i];
//							}
//							else
//								if(index==3)
//							{
//								GPIO1=1;
//								GPIO2=0;
//								coe2[i]=coe4[i];
//							}
//							else
//								if(index==4)
//							{
//								GPIO1=1;
//								GPIO2=1;
//								coe2[i]=coe5[i];
//							}
//						}
						SetTextFloat(10,29,coe2[0],10,1);
						SetTextFloat(10,30,coe2[1],10,1);
						SetTextFloat(10,31,coe2[2],10,1);
						SetTextFloat(10,32,coe2[3],10,1);
//		Gear_Data_All_Init_From_W25QXX(0);
//		Gear_Data_Preprocess(0);
//		Gear_Data_Preprocess(1);
//		Gear_Data_Preprocess(2);
//		fgear3=Gear_Data_Preprocess(3);
}
u16 nowadcount=0;
extern uint8_t tokens[MAX_TOKENS][MAX_TOKEN_LEN];
u16 pwcount=0;
u16 countcd4051=0;



/**
 * @brief 切换档位函数（需你根据硬件实现）
 * @param gain 目标档位（1-4）
 */
void change_gain(GainLevel gain)
{
	current_gain=gain;
	if(gain==GAIN_LEVEL_1)
	{
		GPIO1=0;
		GPIO2=0;
		cd4051_change_channal(1);
	}
	else if(gain==GAIN_LEVEL_2)
	{
		GPIO1=1;
		GPIO2=0;
		cd4051_change_channal(1);
	}
	else if(gain==GAIN_LEVEL_3)
	{
//		GPIO1=1;
//		GPIO2=1;
//		cd4051_change_channal(1);
		GPIO1=1;
		GPIO2=0;
		cd4051_change_channal(0);
	}
//	else if(gain==GAIN_LEVEL_4)
//	{
//		GPIO1=1;
//		GPIO2=1;
//		cd4051_change_channal(0);
//	}
}


/**
 * @brief 获取档位对应的倍数
 * @param gain 档位
 * @return 倍数（1/42/21000/210000）
 */
static uint32_t get_gain_multiple(GainLevel gain)
{
    switch(gain) {
        case GAIN_LEVEL_1: return 1;
        case GAIN_LEVEL_2: return 42;
        case GAIN_LEVEL_3: 
					return 420;
					//return 21000;
        //case GAIN_LEVEL_4: return 210000;
        default: return 1;
    }
}

/**
 * @brief 计算当前档位+PGA的实际电压值
 * @param ad_raw ADS1256原始读取值
 * @return 真实电压值（V）
 */
static double calc_real_voltage(double ad_raw)
{
    // ADS1256基准电压2.5V，24位ADC（0x7FFFFF为满量程）
    double ad_voltage = (ad_raw / 0x7FFFFF) * 5.0f;  // 原始AD电压（未乘任何增益）
    // 真实电压 = AD原始电压 / (档位增益 × PGA增益)
    uint32_t total_gain = get_gain_multiple(current_gain) * current_pga;
    return ad_voltage / (double)total_gain;
}
/**
 * @brief 计算未缩放的 ADS1256 电压值（只考虑 ADC 仪表放大器基准）
 * @param ad_raw ADS1256 原始读数
 * @return 对应的电压值（V）
 */
static double calc_voltage(double ad_raw)
{
    // ADS1256基准电压2.5V，24位ADC（0x7FFFFF为满量程）
    double ad_voltage = (ad_raw / 0x7FFFFF) * 5.0f;  // 原始AD电压（未乘任何增益）
    return ad_voltage;
}

/**
 * @brief 切换 PGA 增益并重新配置 ADS1256
 * @param pga 目标 PGA 增益
 */
void change_pga(PgaGain pga)
{
    current_pga = pga;
    if (PGA_GAIN_1 == pga)
    {
		ADS1256_CfgADC(ADS1256_GAIN_1, ADS1256_100SPS);
	}
	else	if(PGA_GAIN_16==pga)
	{
		ADS1256_CfgADC(ADS1256_GAIN_16, ADS1256_100SPS);
	}
}
// 加到你的全局变量区
uint8_t  gear_cooldown_en   = 0;    // 档位冷却标志：1=冷却中 0=正常
uint16_t gear_cooldown_cnt  = 0;    // 冷却计数器
#define GEAR_COOL_DOWN_MS   2000   // 档位冷却时间 ms
#define TICK_MS             2      // 定时器节拍2ms
#define COOL_DOWN_TICKS     (GEAR_COOL_DOWN_MS / TICK_MS)  // 档位冷却所需的定时器节拍数
/**
 * @brief 定时器2ms中断回调函数（核心逻辑）
 */
/**
 * @brief 2ms 定时器回调函数，用于档位/PGA检测、采集、计算和输出
 */
void Timer2ms_Callback(void)
{
    double ad_raw = 0.0;         // ADS1256 原始 AD 值
    double real_voltage = 0.0;    // 当前档位+PGA 的实际电压
    double real_voltage_raw = 0.0; // 未缩放的电压值

    // ===================== 档位冷却计时 =====================
    if (gear_cooldown_en == 1)
    {
        gear_cooldown_cnt++;
        // 达到5秒冷却 → 关闭冷却
        if (gear_cooldown_cnt >= COOL_DOWN_TICKS)
        {
            gear_cooldown_en = 0;
            gear_cooldown_cnt = 0;
        }
    }
    // =============================================================

    switch (work_state)
    {
        case STATE_CHECK_GAIN:
            // ===================== 关键：冷却中 → 不判断档位切换 =====================
            if (gear_cooldown_en == 1)
            {
                // 冷却期间直接跳去检查PGA，不做任何升档降档
                work_state = STATE_CHECK_PGA;
                break;
            }
            // ========================================================================

            // 1. 读取AD原始值，转换为真实电压
            ad_raw = ADS1256_GetAdc(0);
            if(current_pga==PGA_GAIN_16)
            {
                ad_raw/=16;
            }
            real_voltage = calc_real_voltage(ad_raw);

            // 2. 判断是否需要升档
            if (current_gain == GAIN_LEVEL_1 && ad_raw >= GAIN1_UP_THRESHOLD) {
                current_gain = GAIN_LEVEL_2;
                change_gain(current_gain);
                wait_cnt = 0;
                work_state = STATE_WAIT_GAIN_STABLE;

                // ========= 切换档位 → 启动冷却 =========
                gear_cooldown_en = 1;
                gear_cooldown_cnt = 0;
            }
            else if (current_gain == GAIN_LEVEL_2 && ad_raw >= GAIN2_UP_THRESHOLD) {
                current_gain = GAIN_LEVEL_3;
                change_gain(current_gain);
                wait_cnt = 0;
                work_state = STATE_WAIT_GAIN_STABLE;

                gear_cooldown_en = 1;
                gear_cooldown_cnt = 0;
            }
//            else if (current_gain == GAIN_LEVEL_3 && ad_raw >= GAIN3_UP_THRESHOLD) {
//                current_gain = GAIN_LEVEL_4;
//                change_gain(current_gain);
//                wait_cnt = 0;
//                work_state = STATE_WAIT_GAIN_STABLE;

//                gear_cooldown_en = 1;
//                gear_cooldown_cnt = 0;
//            }
//            // 3. 判断是否需要降档
//            else if (current_gain == GAIN_LEVEL_4 && ad_raw <= GAIN4_DOWN_THRESHOLD) {
//                current_gain = GAIN_LEVEL_3;
//                change_gain(current_gain);
//                wait_cnt = 0;
//                work_state = STATE_WAIT_GAIN_STABLE;

//                gear_cooldown_en = 1;
//                gear_cooldown_cnt = 0;
//            }
            else if (current_gain == GAIN_LEVEL_3 && ad_raw <= GAIN3_DOWN_THRESHOLD) {
                current_gain = GAIN_LEVEL_2;
                change_gain(current_gain);
                wait_cnt = 0;
                work_state = STATE_WAIT_GAIN_STABLE;

                gear_cooldown_en = 1;
                gear_cooldown_cnt = 0;
            }
            else if (current_gain == GAIN_LEVEL_2 && ad_raw <= GAIN2_DOWN_THRESHOLD) {
                current_gain = GAIN_LEVEL_1;
                change_gain(current_gain);
                wait_cnt = 0;
                work_state = STATE_WAIT_GAIN_STABLE;

                gear_cooldown_en = 1;
                gear_cooldown_cnt = 0;
            }
            // 4. 无需切换档位
            else {
                work_state = STATE_CHECK_PGA;
            }
            break;

        case STATE_WAIT_GAIN_STABLE:
            // 等待档位切换后50ms稳定
            wait_cnt++;
            if (wait_cnt >= WAIT_GAIN_MS) {
                wait_cnt = 0;
                work_state = STATE_CHECK_PGA;
            }
            break;

        case STATE_CHECK_PGA:
            ad_raw = ADS1256_GetAdc(0);
            if (ad_raw >= PGA_HIGH_THRESHOLD && current_pga != PGA_GAIN_1) {
                current_pga = PGA_GAIN_1;
                change_pga(current_pga);
                wait_cnt = 0;
                work_state = STATE_WAIT_PGA_STABLE;
            }
            else if (ad_raw <= PGA_LOW_THRESHOLD && current_pga != PGA_GAIN_16) {
                current_pga = PGA_GAIN_16;
                change_pga(current_pga);
                wait_cnt = 0;
                work_state = STATE_WAIT_PGA_STABLE;
            }
            else {
                collect_cnt = 0;
                ad_sum = 0.0;
                ad_raw_sum=0.0;
                ad_sum_real =0.0;
                work_state = STATE_COLLECT_AVG;
            }
            break;

        case STATE_WAIT_PGA_STABLE:
            wait_cnt++;
            if (wait_cnt >= WAIT_PGA_MS) {
                wait_cnt = 0;
                collect_cnt = 0;
                ad_sum = 0.0;
                ad_raw_sum=0.0;
                ad_sum_real=0.0;
                work_state = STATE_COLLECT_AVG;
            }
            break;

        case STATE_COLLECT_AVG:
            if(collect_cnt%10==0){
                ad_raw = ADS1256_GetAdc(0);
                if(current_pga==PGA_GAIN_16)
                {
                    ad_raw/=16;
                }
                real_voltage = calc_real_voltage(ad_raw);
                real_voltage_raw = calc_voltage(ad_raw);
                ad_sum += real_voltage;
                ad_raw_sum += ad_raw;
                ad_sum_real += real_voltage_raw;
            }
            collect_cnt++;

            if (collect_cnt >= 400) {
                final_ad_avg = ad_sum / 40.0;
                final_ad_scaled_avg = ad_raw_sum / 40.0;
                final_real_ad= ad_sum_real/40.0;
                collect_cnt = 0;
                ad_sum = 0.0;
                ad_raw_sum=0;
                ad_sum_real=0;
                work_state = STATE_OUTPUT_RESULT;
            }
            break;

        case STATE_OUTPUT_RESULT:
            work_state = STATE_CHECK_GAIN;
            nowad=final_ad_scaled_avg;
            nowadpulse=nowad;

            if(current_gain==GAIN_LEVEL_1) {
                nowadpulse=nowad;
            } else if(current_gain==GAIN_LEVEL_2) {
                nowadpulse=nowad*42;
            } else if(current_gain==GAIN_LEVEL_3) {
             //   nowadpulse=nowad*42*500;
							nowadpulse=nowad*42*10;
            }
//						else if(current_gain==GAIN_LEVEL_4) {
//                nowadpulse=nowad*42*500*10;
//            }
            updatedata();
            break;

        default:
            work_state = STATE_CHECK_GAIN;
            current_gain = GAIN_LEVEL_1;
            current_pga = PGA_GAIN_1;
            break;
    }
}

/**
 * @brief 初始化函数（定时器启动前调用）
 */
void AD_Gain_PGA_Init(void)
{
    current_gain = GAIN_LEVEL_1;
    current_pga = PGA_GAIN_1;
    work_state = STATE_CHECK_GAIN;
    wait_cnt = 0;
    collect_cnt = 0;
    ad_sum = 0.0;
    final_ad_avg = 0.0;
    change_gain(GAIN_LEVEL_1);   // 初始切换到1档
    change_pga(PGA_GAIN_1);      // 初始禁用PGA
}

extern int fflash;
u32 countpulse=0;
int countinit=0;
int finit=0;
int clickcount2=0;
int fclick2=0;
extern volatile int g_display_ad1, g_display_ad2;
extern volatile double g_display_r1, g_display_r2;
extern volatile uint8_t g_display_update_flag;
/**
 * @brief HAL 定时器周期中断回调，分发 TIMER3/TIMER4/TIMER2/TIMER1 的周期任务
 * @param htim 当前触发中断的定时器句柄
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &TIM3_Handler)
    {
			if(f4g==1){
				sleepcount++;
				if(sleepcount>=sleepmax)
				{
					PBout(4)=1;
					wakecount++;
					if(wakecount>=wakemax)
					{
						PBout(4)=0;
						wakecount=0;
						sleepcount=0;
					}
				}
			}
    }
		else if(htim==(&TIM4_Handler)){

			screencount++;
			IWDG_Feed(); 
			if(fflash==1){
				if(fpulse==0){
					sendalldata();
				}else{
					sendalldata2();
				}
			}
			else if(fflash==2){

				SetTextInt32(1,23,nowad,1,1);
			}
			else if(fflash==3){
				SetTextInt32(14,1,nowad,1,1);
				SetTextInt32(14,3,current_gain,1,1);
				
				double vv2=0;
				if(vvv<1){
				vv2=vvv*1000;
				SetTextValue(14,7,(unsigned char *)"nGy/h");
				
			}
			else if(vvv>1000000)
			{
				vv2=vvv/1000000.000;

				SetTextValue(14,7,(unsigned char *)"Gy/h");
			}
			else if(vvv>1000)
			{
				vv2=vvv/1000.000;

				SetTextValue(14,7,(unsigned char *)"mGy/h");
			}
			else{
				vv2=vvv;

				SetTextValue(14,7,(unsigned char *)"μGy/h");

			}
				SetTextFloat(14,6,vv2,3,1);
				if(current_gain==1){
					SetTextValue(14,4,"X1");
				}
				else if(current_gain==2)
				{
					SetTextValue(14,4,"X42");
				}
				else if(current_gain==3)
				{
					//SetTextValue(14,4,"X21000");
					SetTextValue(14,4,"X420");
				}
//				else if(current_gain==4)
//				{
//					SetTextValue(14,4,"X210000");
//				}
				//SetTextValue(14,3,"");
			}else if(fflash==4){
			}
			if(fflash==3)
        {
					if(g_display_update_flag)
					{

            char text_buf[32];
            sprintf(text_buf, "%d", g_display_ad1);
            SetTextValue(14, 8, text_buf);
            sprintf(text_buf, "%.3f", g_display_r1);
            SetTextValue(14, 9, text_buf);
            sprintf(text_buf, "%d", g_display_ad2);
            SetTextValue(14, 10, text_buf);
            sprintf(text_buf, "%.3f", g_display_r2);
            SetTextValue(14, 11, text_buf);
            
            g_display_update_flag = 0;
            
					}
				}
//			if(nowscreen==0)
//			{
//				sendalldata();
//			}
//			else if(nowscreen==1)
//			{
//				SetTextInt32(1,23,nowad,1,1);
//			}
//			else if(nowscreen==12)
//			{
//				sendalldata2();
//			}
			if(fpw==1)
			{
				pwcount++;
				if(pwcount>1000)
				{
					fpw=0;
					 nowdr =generate6DigitRandom();
				}
			}else{
				pwcount=0;
			}
			
//			//SetTextFloat(0,11,screencount,1,1);
//				if(screencount==screenmax){
//					//screencount=0;
//					//PCout(0)=0;
//				}
//				if(flagclick==2&&flagwake==1){
//					if(screencount==5){
//						flagclick=0;
//						readConfig();
//						//sendalldata();
//						Uart4SendString("TIM4_Handler\r\n");
//						startTimer();
//						initstate=0;

//						
//						clickcount=0;
//						flagclick=0;
//						initrtc();
//					}
//					screencount++;
////					else if(clickcount>=310){	
////						initrtc();
////						
////					}
//						//SetTextValue(0,23,ccc);
//		//				return;
//		//			}
//					 
//					clickcount++;
//				}else{
//					flagclick=0;
//				}
				
				
		}
		else if(htim==(&TIM2_Handler)){
			//IWDG_Feed(); 
			if(fclick2==0){
				if(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_2)==0) {
						if(flagwake==1){
							flagwake=0;
							PCout(0)=0;
							finit=0;
							///Uart4SendString("TIM4_Handler 0\r\n");
							fclick2=1;
						}else{
							flagwake=1;
							PCout(0)=1;
							finit=1;
							countinit=0;
							
							//Uart4SendString("TIM4_Handler 1\r\n");
							clickcount2=0;
							fclick2=1;
						}
					
				}
		}else{
			clickcount2++;
			if(clickcount2>3)
			{
				fclick2=0;
			}
		}
					if(flagwake)
					{
						countinit++;
						if(finit){
							
							if(countinit>400)
							{
								initrtc();
								Uart4SendString("TIM4_Handler 2\r\n");
								finit=0;
							}
						}
					}
//				if(flagclick==0){
//					if(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_2)==0) {
//						flagclick=1;
//					}
//				}
//				else if(flagclick==1){
//					  if(HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_2)==0) {
//							flagclick=2;
//						}else{
//							flagclick=0;
//						}
//						
//						

////					cd4051_change_channal((countcd4051++)%3);
////					char buf[100] ;
////					sprintf(buf, "cd4051_change_channal:%d\r\n", (countcd4051%3));
////					Uart4send((uint8_t *)buf, strlen(buf));
//					
//				}
//				else if(flagclick==2){
//				//	if(clickcount==0){
//						//SetTextValue(0,23,aaa);

//					
//						//PCout(0)=1;
//						screencount=0;
//						
//						
//				}	


				
		}
		else if(htim==(&TIM1_Handler)){
				
				
				if(fpulse==0){
					Timer2ms_Callback();
//					double ad  = ADS1256_GetAdc(0);
//					//double ad  =0;
//					nowadsum+=ad;
//					nowadcount++;
//					if(nowadcount>=400)
//					{
//						nowad = nowadsum/400;
//						nowadpulse=nowad;
//						updatedata();

//						nowadsum=0;
//						nowadcount=0;
//					}
					
					
//					// 状态机核心逻辑
//         switch(ad_state) {
//            // 状态1：通道1等待稳定（初始/切回后）
//            case STATE_CH1_WAIT_STABLE:
//                cd4051_change_channal(1);  // 锁定通道1
//                ad_stable_count++;
//                if (ad_stable_count >= STABLE_COUNT) {
//                    ad_stable_count = 0;
//                    ad_timer_count = 0;     // 重置总计时
//                    ad_buffer_index = 0;    // 重置缓冲区
//                    ad_state = STATE_CH1_SAMPLING; // 进入通道1采样
//                }
//                break;

//            // 状态2：通道1采样（核心判断逻辑）
//            case STATE_CH1_SAMPLING:
//                ad_timer_count++;
//                
//                // 每10ms读取一次AD值（匹配ADS1256的100sps）
//                if (ad_timer_count % ADS_SAMPLE_INTERVAL == 0) {
//                    int32_t ad_value = ADS1256_GetAdc(0);
//                    ad_sample_buffer[ad_buffer_index++] = ad_value;
//                    if (ad_buffer_index >= 40) ad_buffer_index = 0;

//                    // 通道1值小于阈值，切换到通道2
//                    if (ad_value < AD_TARGET_VALUE) {
//                        ad_stable_count = 0;
//                        ad_state = STATE_CH2_WAIT_STABLE; // 切通道2
//                    }
//                }

//                // 1s周期到（未触发通道2切换），直接输出通道1的值
//                if (ad_timer_count >= SAMPLE_TOTAL_COUNT) {
//                    // 计算平均值赋值给nowad
//                    nowad = calculate_average(ad_sample_buffer, 40);
//                    // 重置状态，重新开始1s周期
//                    ad_timer_count = 0;
//                    ad_buffer_index = 0;
//                    ad_stable_count = 0;
//                    ad_state = STATE_CH1_WAIT_STABLE;
//									updatedata();
//                }
//                break;

//            // 状态3：通道2等待稳定
//            case STATE_CH2_WAIT_STABLE:
//                cd4051_change_channal(2);  // 切换到通道2
//                ad_stable_count++;
//                if (ad_stable_count >= STABLE_COUNT) {
//                    ad_stable_count = 0;
//                    ad_buffer_index = 0;    // 重置缓冲区
//                    ad_state = STATE_CH2_SAMPLING; // 进入通道2采样
//                }
//                break;

//            // 状态4：通道2采样（输出后强制切回通道1）
//            case STATE_CH2_SAMPLING:
//                ad_timer_count++; // 总计时继续（保证整体流程1s）
//                
//                // 每10ms读取一次AD值
//                if (ad_timer_count % ADS_SAMPLE_INTERVAL == 0) {
//                    int32_t ad_value = ADS1256_GetAdc(0);
//                    ad_sample_buffer[ad_buffer_index++] = ad_value;
//                    if (ad_buffer_index >= 40) ad_buffer_index = 0;
//                }

//                // 1s周期到，输出通道2的值（除以倍数）并强制切回通道1
//                if (ad_timer_count >= SAMPLE_TOTAL_COUNT) {
//                    // 计算平均值并除以通道2倍数，赋值给nowad
//                    nowad = calculate_average(ad_sample_buffer, 40) / CHANNEL2_MULTIPLE;
//                    // 重置状态，强制切回通道1
//                    ad_timer_count = 0;
//                    ad_buffer_index = 0;
//                    ad_stable_count = 0;
//                    ad_state = STATE_CH1_WAIT_STABLE; // 切回通道1
//									updatedata();
//                }
//                break;

//            default:
//                ad_state = STATE_CH1_WAIT_STABLE; // 异常复位
//                break;
//        }
				 
				}else{
					if(countpulse++%20==0){
						double ad  = ADS1256_GetAdc(0);
						nowad=ad;
//						if(current_pga==PGA_GAIN_16)
//						{
//							nowad/=16;
//						}
	//					double add = 0;
	//					if(fgear3==2){
	//						add=Gear_Data_Get_Rad_By_Linear_Interp(0, nowad);
	//					}else{
	//						add=Gear_Data_Get_Rad_By_Linear_Interp(3, nowad);
						
							
						update_ad_max_three(nowad);
					}
				}
			}
}
