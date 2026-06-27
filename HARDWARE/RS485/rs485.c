///RS485驱动代码

#include "usart.h"
#include "delay.h"
#include "atk_mo1218.h"
#include "cmd_queue.h"
#include "hmi_driver.h"
#include "usb_device.h"
#include "timer.h"
#include "math.h"
#include "stm32f4xx_hal_uart.h"
#include <stdio.h>
#include <stdlib.h> // 用于 strtod
#include <string.h> // 用于 strchr
#include "w25qxx.h"
#include "rs485.h"
#include "stm32f4xx_hal.h"
#include <string.h>
#include <stdio.h>
#include "value.h"
u8 USART4_RX_BUF[USART_REC_LEN];
u16 USART4_RX_STA=0;
u8 aRx4Buffer[RXBUFFERSIZE];
u16 f485=0;
UART_HandleTypeDef huart4; 
int icount = 0;
u8 adcoe = 0;
u8 g4state=0;
double timet=0;
double gate1=0;;
double gatemulti=0;
double buzzer = 0;
int timeInterval=0;
extern double mnormol;
extern double mpulse;
void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */
	GPIO_InitTypeDef GPIO_Initure;
    __HAL_RCC_GPIOB_CLK_ENABLE();           //开启GPIOB时钟
	
    GPIO_Initure.Pin=GPIO_PIN_2; //PB1,0
    GPIO_Initure.Mode=GPIO_MODE_OUTPUT_PP;  //推挽输出
    GPIO_Initure.Pull=GPIO_PULLDOWN;          //上拉
    GPIO_Initure.Speed=GPIO_SPEED_HIGH;     //高速
    HAL_GPIO_Init(GPIOB,&GPIO_Initure);

	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_2,GPIO_PIN_RESET);
	PBout(2)=0;
  /* USER CODE END UART4_Init 2 */

}
/**
 * @brief 发送C风格字符串（以'\0'结尾）
 * @param str: 待发送的字符串（非空）
 */
void Uart4SendString(const char* str) {
    if (str == NULL) return; // 空指针保护
    
    uint16_t len = strlen(str);
    if (len == 0) return;    // 空字符串不发送
    
    // 类型转换：char* -> uint8_t*，并调用发送函数
    Uart4send((uint8_t*)str, len);
}
 
void Uart4send(uint8_t* data,int len)
{
	PBout(2)=1;
	HAL_UART_Transmit_DMA(&huart4,data,len);	//发送接收到的数据
	delay_ms(10);
	PBout(2)=0;
				
}
int32_t strToInt(uint8_t *str) {
    int32_t result = 0;
    int8_t sign = 1;
    uint8_t i = 0;
    
    // 处理负号
    if (str[0] == '-') {
        sign = -1;
        i = 1;
    }
    
    // 遍历每个字符并转换
    while (str[i] >= '0' && str[i] <= '9') {
        result = result * 10 + (str[i] - '0');
        i++;
    }
    
    return result * sign;
}

// 字符串转无符号整数
uint32_t strToUInt(uint8_t *str) {
    uint32_t result = 0;
    uint8_t i = 0;
    
    // 遍历每个字符并转换
    while (str[i] >= '0' && str[i] <= '9') {
        result = result * 10 + (str[i] - '0');
        i++;
    }
    
    return result;
}

// 字符串转浮点数 (支持正负浮点数和小数)
float strToFloat(uint8_t *str) {
    float result = 0.0f;
    float fraction = 0.0f;
    int8_t sign = 1;
    uint8_t i = 0;
    uint8_t decimalPlaces = 0;
    uint8_t inFraction = 0;
    
    // 处理负号
    if (str[0] == '-') {
        sign = -1;
        i = 1;
    }
    
    while (str[i] != '\0') {
        // 处理小数点
        if (str[i] == '.') {
            inFraction = 1;
            i++;
            continue;
        }
        
        if (str[i] >= '0' && str[i] <= '9') {
            if (!inFraction) {
                // 整数部分
                result = result * 10.0f + (str[i] - '0');
            } else {
                // 小数部分
                decimalPlaces++;
                fraction = fraction * 10.0f + (str[i] - '0');
            }
        } else {
            // 遇到非数字字符则停止转换
            break;
        }
        i++;
    }
    
    // 计算小数部分的值
    if (decimalPlaces > 0) {
        while (decimalPlaces > 0) {
            fraction /= 10.0f;
            decimalPlaces--;
        }
        result += fraction;
    }
    
    return result * sign;
}



u16 len485=0;
u8 step485=0;
static u8 res485[1024];
u8 now485=0;
void process485()
{
	//print_char_array_as_hex(res485, len485+5, 1, 1);
	Uart4send(res485, len485+5);
}
void receive485(u8 res)
{
	if(step485==0)
	{
		if(res==0xfc)
		{
			step485=1;
			res485[now485++]=res;
		}
	}
	else if(step485==1)
	{
		step485=2;
		res485[now485++]=res;
	}
		else if(step485==2)
	{
		len485=res<<8;
		step485=3;
		res485[now485++]=res;
	}
		else if(step485==3)
	{
		len485=len485+res;
		step485=4;
		res485[now485++]=res;
	}
	else
	{
		res485[now485++]=res;
		if(now485>=len485+5)
		{
			step485=0;
			process485();
			now485=0;
		}
	}
}

// 分割字符串并返回子字符串数量
//uint8_t splitStringBySpace(uint8_t *buf, uint8_t *tokens[MAX_TOKENS]) {
//    uint8_t tokenCount = 0;
//    uint8_t inToken = 0;  // 标记是否在一个子字符串中
//    
//    // 初始化所有令牌指针为NULL
//    for (uint8_t i = 0; i < MAX_TOKENS; i++) {
//        tokens[i] = NULL;
//    }
//    
//    // 遍历字符串
//    for (uint8_t i = 0; buf[i] != '\0' && tokenCount < MAX_TOKENS; i++) {
//        // 如果当前字符不是空格且不在令牌中
//        if (buf[i] != ' ' && !inToken) {
//            // 记录新令牌的起始位置
//            tokens[tokenCount++] = &buf[i];
//            inToken = 1;
//        }
//        // 如果当前字符是空格且在令牌中
//        else if (buf[i] == ' ' && inToken) {
//            // 用结束符替换空格，分割字符串
//            buf[i] = '\0';
//            inToken = 0;
//        }
//    }
//    
//    return tokenCount;
//}
uint8_t splitStringBySpace(uint8_t *buf, uint8_t *tokens[MAX_TOKENS]) {
    uint8_t tokenCount = 0;
    uint8_t inToken = 0;
    uint32_t bufLen = strlen((char*)buf);
    char dbg_buf[100] = {0};

    // 1. 初始化令牌指针为NULL
    for (uint8_t i = 0; i < MAX_TOKENS; i++) {
        tokens[i] = NULL;
    }

    // 2. 空缓冲区判断
    if (buf == NULL || bufLen == 0) {
        sprintf(dbg_buf, "Split Info: Empty or NULL buffer\r\n");
        Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));
        return 0;
    }

    // 3. 破坏性分割（核心：空格处替换为\0，确保每个令牌独立）
    for (uint32_t i = 0; i < bufLen && tokenCount < MAX_TOKENS; i++) {
        // 场景1：开始新令牌（仅非空格、未进入令牌时记录起始地址）
        if (buf[i] != ' ' && !inToken) {
            tokens[tokenCount] = &buf[i];
            inToken = 1;
        }
        // 场景2：结束当前令牌（核心：添加\0，截断令牌）
        else if (buf[i] == ' ' && inToken) {
            buf[i] = '\0'; // 关键：给当前令牌添加结束符，strlen计算正常
            tokenCount++;
            inToken = 0;
        }
    }

    // 4. 处理最后一个令牌（末尾无空格的情况）
    if (inToken && tokenCount < MAX_TOKENS) {
        tokenCount++;
    }

    // 5. 过滤空令牌（此时\0已存在，strlen判断有效）
    for (uint8_t i = 0; i < tokenCount; i++) {
        // 此处strlen可靠，因为每个令牌都有\0
        if (tokens[i] == NULL || strlen((char*)tokens[i]) == 0) {
            for (uint8_t j = i; j < tokenCount - 1; j++) {
                tokens[j] = tokens[j+1];
            }
            tokens[--tokenCount] = NULL;
            i--;
        }
    }

//    // 6. 打印分割结果（验证tokens[3]/[4]是否有效）
//    sprintf(dbg_buf, "=== Split Result (Total Tokens: %d) ===\r\n", tokenCount);
//    Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));
//    for (uint8_t i = 0; i < tokenCount; i++) {
//        memset(dbg_buf, 0, sizeof(dbg_buf));
//        if (tokens[i] != NULL) {
//            // 此时打印无重叠，且内容准确
//            sprintf(dbg_buf, "Split Token[%d]: %s (length: %d)\r\n", 
//                    i, tokens[i], strlen((char*)tokens[i]));
//        } else {
//            sprintf(dbg_buf, "Split Token[%d]: (NULL)\r\n", i);
//        }
//        Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));
//    }
//    memset(dbg_buf, 0, sizeof(dbg_buf));
//    sprintf(dbg_buf, "=========================================\r\n");
//    Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));

    return tokenCount;
}
/**
 * @brief  逐行打印所有有效tokens（清晰分行，方便调试）
 * @param  tokens: 令牌指针数组
 * @param  count: 有效令牌数量
 */
void printTokensLineByLine(uint8_t *tokens[MAX_TOKENS], uint8_t count) {
    char dbg_buf[100] = {0};
    sprintf(dbg_buf, "=== Tokens List (Total: %d) ===\r\n", count);
    Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));

    for (uint8_t i = 0; i < count; i++) {
        memset(dbg_buf, 0, sizeof(dbg_buf));
        if (tokens[i] != NULL) {
            sprintf(dbg_buf, "Token[%d]: %s\r\n", i, tokens[i]);
        } else {
            sprintf(dbg_buf, "Token[%d]: (NULL)\r\n", i);
        }
        Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));
    }

    memset(dbg_buf, 0, sizeof(dbg_buf));
    sprintf(dbg_buf, "=============================\r\n");
    Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));
}


u8 fpw=0;
u8 nowid = '1';																																																																																																																																																																																																									
extern int nowdr;
extern double coe[5];
extern double pa5multi[2];

void processGear(uint8_t **tokens,u16 len)
{
	u16 id = tokens[1][0];
	char buf[100];
	if(id!=nowid)
	{
		return;
	}
	int gear_idx = strToInt(tokens[2]);
	int pair_idx = strToInt(tokens[3]);
	float ad = strToFloat(tokens[4]);
	float radiation_value = strToFloat(tokens[5]);
	int ii = Gear_Data_Write_To_W25QXX(gear_idx,pair_idx,ad,radiation_value);
	//sprintf(buf, "Gear_Data_Write_To_W25QXX=%d %f %f\r\n",ii,ad,radiation_value);
	//Uart4send((uint8_t *)buf, strlen((char *)buf));	
	Gear_Data_Print_One_Pair(gear_idx, pair_idx, ad, radiation_value);
}
	
void processPassword(uint8_t **tokens,u16 len)
{
	u16 type=tokens[2][0];
	u16 id = tokens[1][0];
	char buf[100];
	if(id!=nowid)
	{
		return;
	}
	if(type=='0')
	{
			u32 pw = strToInt(tokens[3]);
		if(pw==nowdr)
		{
			fpw=1;
			Uart4SendString("The password is correct!!!\r\n");
			
		}else
		{
			//Uart4SendString("WRONG PASSWORD!!!\r\n");
			sprintf(buf, "WRONG PASSWORD!!!%d %d\r\n",pw ,nowdr);
			Uart4send((uint8_t *)buf, strlen((char *)buf));
		}
	}
}

extern u8 cd4051now;
extern u8 pa5;
#define BUF_SIZE 100
void  printFormattedTime(Time64_Struct *time,char* buf) {
    
    // 使用 %04d 确保年份占4位，%02d 确保月/日/时/分/秒占2位（不足补零）
    sprintf(buf, "%04d/%02d/%02d %02d:%02d:%02d",
            time->year,   // %04d：年份占4位（如2025）
            time->month,  // %02d：月份占2位（如10，不足补零如03）
            time->day,    // %02d：日期占2位（如25，不足补零如05）
            time->hour,   // %02d：小时占2位（如10，不足补零如09）
            time->minute, // %02d：分钟占2位（如13，不足补零如07）
            time->second  // %02d：秒占2位（如00，不足补零）
           );
    
}
// 全局静态拼接缓冲区（供返回使用，static保证本文件可见，避免命名冲突）
#define TIME_COMBINE_BUF_SIZE 32
static uint8_t g_timeCombineBuf[TIME_COMBINE_BUF_SIZE] = {0};

/**
 * @brief 通用版：指定两个令牌索引拼接（中间加空格），打印并返回拼接字符串
 * @param tokens 分割后的令牌数组（同splitStringBySpace的输出）
 * @param tokenCount splitStringBySpace返回的令牌总数
 * @param idx1 第一个需要拼接的令牌索引（如2、3）
 * @param idx2 第二个需要拼接的令牌索引（如4、4）
 * @return const uint8_t* 拼接后的字符串（失败返回NULL），直接供Time64_ParseString使用
 * @note 1.返回指针指向全局静态缓冲区，多次调用会覆盖，需及时使用/拷贝；2.拼接格式：tokens[idx1]  tokens[idx2]
 */
const uint8_t* combineTimeTokenAndPrint(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount,
                                        uint8_t idx1, uint8_t idx2)
{
    char dbg_buf[100] = {0};
    // 每次调用先清空拼接缓冲区，避免旧数据残留
    memset(g_timeCombineBuf, 0, sizeof(g_timeCombineBuf));

    // 【核心强化校验】按优先级依次校验，提前拦截所有非法情况
    // 校验1：令牌数组/数量基础合法性
    if (tokenCount == 0 || tokens == NULL)
    {
        sprintf(dbg_buf, "Combine Time: Empty tokens or NULL pointer!\r\n");
        Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));
        return NULL;
    }
    // 校验2：拼接索引是否越界（必须 < 令牌总数，避免数组越界）
    if (idx1 >= tokenCount || idx2 >= tokenCount)
    {
        sprintf(dbg_buf, "Combine Time: Index out of range! idx1=%d, idx2=%d, total=%d\r\n",
                idx1, idx2, tokenCount);
        Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));
        return NULL;
    }
    // 校验3：指定索引的令牌指针非空
    if (tokens[idx1] == NULL || tokens[idx2] == NULL)
    {
        sprintf(dbg_buf, "Combine Time: Token[%d] or Token[%d] is NULL!\r\n", idx1, idx2);
        Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));
        return NULL;
    }
    // 校验4：指定索引的令牌非空字符串（避免拼接空内容）
    if (strlen((char*)tokens[idx1]) == 0 || strlen((char*)tokens[idx2]) == 0)
    {
        sprintf(dbg_buf, "Combine Time: Token[%d] or Token[%d] is empty string!\r\n", idx1, idx2);
        Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));
        return NULL;
    }

    // 核心：通用拼接逻辑 - 令牌idx1 + 空格 + 令牌idx2，自动加\0
    sprintf((char *)g_timeCombineBuf, "%s %s", tokens[idx1], tokens[idx2]);

//    // 打印拼接结果（调试信息显示拼接的索引，便于定位）
//    memset(dbg_buf, 0, sizeof(dbg_buf));
//    sprintf(dbg_buf, "=== Combine Time Result (Token[%d]+Token[%d]) ===\r\n", idx1, idx2);
//    Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));

//    memset(dbg_buf, 0, sizeof(dbg_buf));
//    sprintf(dbg_buf, "Combined String: %s (length: %d)\r\n",
//            g_timeCombineBuf, strlen((char*)g_timeCombineBuf));
//    Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));

//    memset(dbg_buf, 0, sizeof(dbg_buf));
//    sprintf(dbg_buf, "===============================================\r\n");
//    Uart4send((uint8_t *)dbg_buf, strlen(dbg_buf));

    // 成功返回const uint8_t*，直接供Time64_ParseString解析
    return g_timeCombineBuf;
}
int64_t findborder(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount, uint8_t idx1, uint8_t idx2)
{
    char buf[100] = {0};
    int64_t match_icount = -1;    // 默认无匹配
    int64_t min_time_diff = INT64_MAX;  // 最小时间差（初始为极大值）
    double data = 0.0;
    int64_t timet = 0;

    // 1. 组合并解析时间字符串
    const uint8_t* pCombinedStr = combineTimeTokenAndPrint((uint8_t **)tokens, tokenCount, idx1, idx2);
    Time64_Struct timeObj = {0};
    uint8_t parseRet = Time64_ParseString(pCombinedStr, &timeObj);
    if (!parseRet) {  // 解析失败直接返回
        Uart4send((uint8_t *)"Time parse failed!\r\n", 20);
        return -1;
    }
    uint64_t target_time64 = Time64_StructToUint64(&timeObj);  // 目标时间戳
    sprintf(buf, "Target time: %llu\r\n", (unsigned long long)target_time64);
    Uart4send((uint8_t *)buf, strlen(buf));

    // 2. 确定有效遍历范围（适配循环存储）
    uint32_t valid_count = (g_datacount > MAX_DATA_COUNT) ? MAX_DATA_COUNT : g_datacount;
    int start_idx = 0;
    // 循环存储时，按时间顺序遍历（旧数据→新数据）
    if (g_datacount > MAX_DATA_COUNT) {
        start_idx = g_datacount - MAX_DATA_COUNT;  // 旧数据起始索引
    }

    // 3. 遍历所有有效数据，找最匹配的索引
    for (uint32_t i = 0; i < valid_count; i++)
    {
        // 计算循环存储的实际索引（按时间顺序）
        uint32_t actual_idx = (start_idx + i) % MAX_DATA_COUNT;

        // 读取数据和时间戳
        read_data(actual_idx, &data, &timet);
        
        // 跳过未写入的无效数据（时间戳≤0）
        if (timet <= 0) {
            continue;
        }

        // 4. 计算目标时间与当前数据时间的差值（正数=当前时间晚于目标）
        int64_t time_diff = (int64_t)timet - (int64_t)target_time64;
        
        // 5. 找“≥目标时间且差值最小”的索引（核心逻辑）
        // 若要找“最接近（包括早于）”，移除 time_diff >= 0 条件
        if (time_diff >= 0 && time_diff < min_time_diff) {
            min_time_diff = time_diff;
            match_icount = actual_idx;

            // 精准匹配时直接退出（时间差为0）
            if (min_time_diff == 0) {
                sprintf(buf, "Exact match found at index: %lld\r\n", (long long)match_icount);
                Uart4send((uint8_t *)buf, strlen(buf));
                break;
            }
        }
    }

    // 6. 兜底：若未找到≥目标时间的，返回最后一个有效索引（可选，按需调整）
    if (match_icount == -1 && valid_count > 0) {
        match_icount = (start_idx + valid_count - 1) % MAX_DATA_COUNT;
        Uart4send((uint8_t *)"No later time found, return last valid index\r\n", 45);
    }

    // 7. 打印最终匹配结果
    if (match_icount >= 0) {
        sprintf(buf, "Final match index: %lld\r\n", (long long)match_icount);
        Uart4send((uint8_t *)buf, strlen(buf));
    } else {
        Uart4send((uint8_t *)"No valid data found!\r\n", 21);
    }

    return match_icount;
}

uint8_t tokens2[MAX_TOKENS][MAX_TOKEN_LEN];
void check485(void)
{
	//return;
	if(USART4_RX_STA&0x8000)
				{
					u16 len=USART4_RX_STA&0x3fff;
					
								//Uart4send(USART4_RX_BUF,len);
					uint8_t count = splitStringBySpace(USART4_RX_BUF, (uint8_t **)tokens2);

					int r =receive485_2( (uint8_t **)tokens2,count);
					if (r<0)
					{
						Uart4send(USART4_RX_BUF,len);
					}
						
					if(fquery==0)
						{
							clearTokens((uint8_t **)tokens2);
						}
					USART4_RX_STA=0;
				}
}
void sendDataTime(int i)
{
	char buf[100];
	char buf2[100];
	Time64_Struct t3;
	Time64_Struct t4;
	double data22;
	int64_t  time22;
	Time64_Struct time_out;
	
	read_data(i,&data22,&time22);
	uint8_t parse_res = Time64_Uint64ToStruct(time22, &time_out);
	printFormattedTime(&time_out,buf2);
	sprintf(buf, "#R 1 0 1 %s %f %d\r\n",buf2,data22,i);
	Uart4send((uint8_t *)buf, strlen((char *)buf));
	
	
	check485();
}
void sendDataTimeMulti(int i , int m)
{
	char buf[100];
	char buf2[100];
	Time64_Struct t3;
	Time64_Struct t4;
	double data22;
	int64_t  time22;
	Time64_Struct time_out;
	
	read_data(i,&data22,&time22);
	uint8_t parse_res = Time64_Uint64ToStruct(time22, &time_out);
	printFormattedTime(&time_out,buf2);
	sprintf(buf, "#R 1 0 %d %s %f\r\n",m,buf2,data22);
	Uart4send((uint8_t *)buf, strlen((char *)buf));
}
u8 fqstop=0;
u8 fquery=0;


void queryAll(void)
{
    char buf[100];
    char buf2[100];
    Time64_Struct t3;
    Time64_Struct t4;
    double data22;
    int64_t time22;
    Time64_Struct time_out;

    // 核心逻辑：按时间顺序遍历所有有效数据索引
    if (g_datacount <= MAX_DATA_COUNT)
    {
        // 场景1：未超过最大值，直接按0~g_datacount-1顺序打印
				
        for (int i = 0; i < g_datacount; i++)
        {
						if (fqstop)  // 中断退出标志
            {
                fqstop = 0;
                break;
            }
						if(icount>=timeInterval){
							icount=0;
						}else{
							icount++;
							continue;
						}
            
            sendDataTime(i);  // 打印第i条数据
            delay_ms(10);
        }
    }
    else
		{
				// 核心：按扇区粒度计算打印范围（解决超过最大值后的顺序问题）
				#define DATA_PER_SECTOR 256  // 每个4KB扇区可存256个16字节数据（4096/16）
				
				// 步骤1：计算已擦除的扇区数（即循环覆盖的轮数）
				// 总覆盖数据数 = g_datacount - MAX_DATA_COUNT
				int covered_data = g_datacount - MAX_DATA_COUNT;
				// 已擦除的扇区数 = 覆盖数据数 / 单扇区数据数（向下取整）
				int erased_sector_num = covered_data / DATA_PER_SECTOR;
				
				// 步骤2：计算旧数据起始索引（擦除扇区数+1 的首个数据索引）
				// 例：擦除1个扇区→起始索引=256；擦除2个扇区→起始索引=512（但MAX_DATA_COUNT=512，会从0开始）
				int start_idx = (erased_sector_num + 1) * DATA_PER_SECTOR;
				// 边界处理：若起始索引超过MAX_DATA_COUNT，重置为0（多轮覆盖时）
				start_idx = (start_idx >= MAX_DATA_COUNT) ? 0 : start_idx;

				// 第一步：打印旧数据（从start_idx到MAX_DATA_COUNT-1，未被擦除的旧扇区数据）
				for (int i = start_idx; i < MAX_DATA_COUNT; i++)
				{
					if(icount>=timeInterval){
							icount=0;
						}else{
							icount++;
							continue;
						}
						if (fqstop)
						{
								fqstop = 0;
								break;
						}
						sendDataTime(i);
						delay_ms(10);
				}
				
				// 第二步：打印新数据（从0到covered_data，擦除后重新写入的新数据）
				// 覆盖数据数=当前计数-MAX_DATA_COUNT，即新写入的有效数据数
				for (int i = 0; i < covered_data; i++)
				{
					if(icount>=timeInterval){
							icount=0;
						}else{
							icount++;
							continue;
						}
						if (fqstop)
						{
								fqstop = 0;
								break;
						}
						sendDataTime(i);
						delay_ms(10);
				}
		}
}
extern uint8_t tokens[MAX_TOKENS][MAX_TOKEN_LEN];
//void queryAfter(uint8_t *date,uint8_t *time)
//{
//		char buf[100];
//	char buf2[100];
//	Time64_Struct t3;
//	Time64_Struct t4;
//		double data22;
//	int64_t  time22;
//	Time64_Struct time_out;
//	//int start = findborder(date,time);
//	int start =0;
//	clearTokens((uint8_t **)tokens);
//	if (g_datacount<MAX_DATA_COUNT){
//		for(int i=start;i<g_datacount;i++)
//		{
//			if(fqstop)
//				{
//					fqstop=0;
//					break;
//				}
//			sendDataTime(i);
//			delay_ms(10);
//		}
//	}
//	else
//	{
//		u32 start2 = ((u32)((g_datacount-MAX_DATA_COUNT)/4096)+1)*4096;
//		if (start<g_datacount-MAX_DATA_COUNT){
//			for(int i=start;i<g_datacount-MAX_DATA_COUNT;i++)
//			{
//				if(fqstop)
//				{
//					fqstop=0;
//					break;
//				}
//				sendDataTime(i);
//				delay_ms(10);
//			}
//		}else
//		{
//			for(int i=start;i<MAX_DATA_COUNT;i++)
//			{
//				if(fqstop)
//				{
//					fqstop=0;
//					break;
//				}
//				sendDataTime(i);
//				delay_ms(10);
//			}
//			for(int i=0;i<g_datacount-MAX_DATA_COUNT;i++)
//			{
//				if(fqstop)
//				{
//					fqstop=0;
//					break;
//				}
//				sendDataTime(i);
//				delay_ms(10);
//			}
//		}
//	}
//}
void queryAfter(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount)
{
    char buf[100];
    Time64_Struct time_out;
    double data22;
    int64_t time22;

    // 1. 获取指定时间对应的起始数据索引
    int start_idx = findborder((uint8_t **)tokens, tokenCount, 3, 4);
    sprintf(buf, "start index:%d\r\n", start_idx);
    Uart4send((uint8_t *)buf, strlen(buf));
    clearTokens((uint8_t **)tokens);

    // 边界保护：起始索引超出范围时直接返回
    if (start_idx < 0 || start_idx >= (int)g_datacount) {
        Uart4send((uint8_t *)"Start index out of range!\r\n", 24);
        return;
    }

    // 2. 未超过最大值：直接打印start_idx到g_datacount-1
    if (g_datacount <= MAX_DATA_COUNT)
    {
        for (int i = start_idx; i < (int)g_datacount; i++)
        {
					if(icount>=timeInterval){
							icount=0;
						}else{
							icount++;
							continue;
						}
            if (fqstop) {
                fqstop = 0;
                break;
            }
            sendDataTime(i);
            delay_ms(10);
        }
    }
    // 3. 超过最大值：按循环存储的时间顺序打印后续数据
    else
    {
        // 关键：计算循环覆盖的起始索引（新数据区=0~cover_start-1，旧数据区=cover_start~MAX_DATA_COUNT-1）
        int cover_start = (int)(g_datacount - MAX_DATA_COUNT);

        // 场景1：起始索引在「新数据区」（0~cover_start-1）
        if (start_idx < cover_start)
        {
					
            // 打印：start_idx → cover_start-1（新数据区后续）
            for (int i = start_idx; i < cover_start; i++)
            {
							if(icount>=timeInterval){
								icount=0;
							}else{
								icount++;
								continue;
							}
                if (fqstop) {
                    fqstop = 0;
                    break;
                }
                sendDataTime(i);
                delay_ms(10);
            }
        }
        // 场景2：起始索引在「旧数据区」（cover_start~MAX_DATA_COUNT-1）
        else
        {
            // 第一步：打印旧数据区后续（start_idx → MAX_DATA_COUNT-1）
            for (int i = start_idx; i < MAX_DATA_COUNT; i++)
            {
							if(icount>=timeInterval){
								icount=0;
							}else{
								icount++;
								continue;
							}
                if (fqstop) {
                    fqstop = 0;
                    break;
                }
                sendDataTime(i);
                delay_ms(10);
            }
            // 第二步：打印新数据区全部（0 → cover_start-1）
            for (int i = 0; i < cover_start; i++)
            {
							if(icount>=timeInterval){
								icount=0;
							}else{
								icount++;
								continue;
							}
                if (fqstop) {
                    fqstop = 0;
                    break;
                }
                sendDataTime(i);
                delay_ms(10);
            }
        }
    }
}
//void queryInterval(uint8_t *date1,uint8_t *time1,uint8_t *date2,uint8_t *time2)
void queryInterval(uint8_t *tokens[MAX_TOKENS], uint8_t tokenCount)
{
	char buf[100];
	char buf2[100];
	Time64_Struct t3;
	Time64_Struct t4;
	int start = findborder((uint8_t **)tokens,tokenCount,3,4);
	int end = 0;
	if(tokenCount>7){
		end =	findborder((uint8_t **)tokens,tokenCount,6,7);
	}else{
		end =	findborder((uint8_t **)tokens,tokenCount,5,6);
	}
	
	//int start =0;
	//int end =0;
	clearTokens((uint8_t **)tokens);
	double data22;
	int64_t  time22;
	Time64_Struct time_out;

	if(start<end)
	{
		for(int i=start;i<=end;i++)
		{
						if(icount>=timeInterval){
							icount=0;
						}else{
							icount++;
							continue;
						}
			if(fqstop)
			{
				fqstop=0;
				break;
			}
			sendDataTime(i);
			delay_ms(10);
		}
	}else{
		for(int i=start;i<MAX_DATA_COUNT;i++)
		{
						if(icount>=timeInterval){
							icount=0;
						}else{
							icount++;
							continue;
						}
			if(fqstop)
			{
				fqstop=0;
				break;
			}
			sendDataTime(i);
			delay_ms(10);
		}
		for(int i=0;i<=end;i++)
		{
			
						if(icount>=timeInterval){
							icount=0;
						}else{
							icount++;
							continue;
						}
			if(fqstop)
			{
				fqstop=0;
				break;
			}
			sendDataTime(i);
			delay_ms(10);
		}
	}
	
	
//	char buf[100];
//			 uint8_t result_buf[BUF_SIZE] = {0}; // 拼接结果缓冲区（初始化全0，避免脏数据）
//			 Time64_Struct t1;
//			 Time64_Struct t2;
//				Time64_Struct t3;
//			 Time64_Struct t4;
//			// 1. 复制第一个字符串（日期）到结果缓冲区
//			strcpy((char*)result_buf, (char*)date1);
//			// 2. 拼接空格
//			strcat((char*)result_buf, " ");
//			// 3. 拼接第二个字符串（时间）
//			strcat((char*)result_buf, (char*)time1);
//		 uint8_t tt1 = Time64_ParseString(result_buf,&t1);
//			 			// 1. 复制第一个字符串（日期）到结果缓冲区
//			strcpy((char*)result_buf, (char*)date2);
//			// 2. 拼接空格
//			strcat((char*)result_buf, " ");
//			// 3. 拼接第二个字符串（时间）
//			strcat((char*)result_buf, (char*)time2);
//		 uint8_t tt2 = Time64_ParseString(result_buf,&t2);
//		 uint64_t time641=0;
//		uint64_t time642=0;
//		uint64_t timestart=0;
//		uint64_t timeend=0;
//		double datastart;
//		double dataend;
//		uint64_t tstart;
//		uint64_t tend;
//		read_data(0,&datastart,&tstart);
//		read_data(datacount-1,&dataend,&tend);
//		if(tt1)
//		{
//			
//			time641 = Time64_StructToUint64(&t1);
//			time642 = Time64_StructToUint64(&t2);
//			if((time641<tstart && time642<tstart) ||(time641>tend && time642>tend))
//			{
//				
//				sprintf(buf, "#E 1 Not in the interval\r\n");
//				Uart4send((uint8_t *)buf, strlen((char *)buf));
//				Time64_Uint64ToStruct(tstart,&t3);
//				printFormattedTime(&t3,buf);
//				Uart4send((uint8_t *)buf, strlen((char *)buf));
//				Uart4SendString("-");
//				Time64_Uint64ToStruct(tend,&t4);
//				printFormattedTime(&t4,buf);
//				Uart4send((uint8_t *)buf, strlen((char *)buf));
//				Uart4SendString("\r\n");
//			}
//			else
//					{
//						Uart4SendString("In the interval\r\n");
//						if(time641<tstart)
//						{
//							time641=tstart;
//						}
//						if(time642>tend)
//						{
//							time642=tend;
//						}
//						int32_t interval_start = TimeInterval_Calc60sCount(tstart,time641);
//						int32_t interval_end = TimeInterval_Calc60sCount( tstart,time642);
//						double data11;
//						uint64_t  time11;
//						read_data(interval_start,&data11,&time11);
//						double data22;
//						uint64_t  time22;
//						read_data(interval_end,&data22,&time22);
//						
//						sprintf(buf, "#R 1 %d %f %lld %d %f %lld\r\n",interval_start,data11,time11,interval_end,data22,time22);
//						Uart4send((uint8_t *)buf, strlen((char *)buf));
//						Time64_Uint64ToStruct(time11,&t3);
//						Time64_Uint64ToStruct(time22,&t4);
//						printFormattedTime(&t3,buf);
//						Uart4send((uint8_t *)buf, strlen((char *)buf));
//						Uart4SendString("-");
//						printFormattedTime(&t4,buf);
//						Uart4send((uint8_t *)buf, strlen((char *)buf));
//						Uart4SendString("\r\n");
//					}
//		}
		
}
void printTimeBy485()
{
			char buf[100];
			HAL_RTC_GetTime(&RTC_Handler,&RTC_TimeStruct,RTC_FORMAT_BIN);
			HAL_RTC_GetDate(&RTC_Handler,&RTC_DateStruct,RTC_FORMAT_BIN);
			sprintf((char*)buf,"#R %04d/%02d/%02d %02d:%02d:%02d \r\n",RTC_DateStruct.Year,RTC_DateStruct.Month,RTC_DateStruct.Date,RTC_TimeStruct.Hours,RTC_TimeStruct.Minutes,RTC_TimeStruct.Seconds); 
			Uart4send((uint8_t *)buf, strlen((char *)buf));
}
static uint8_t RTC_GetWeekFromDate(uint16_t year, uint8_t month, uint8_t day) {
    if (month == 1 || month == 2) {
        month += 12;
        year--;
    }
    uint8_t week = (day + 2*month + 3*(month+1)/5 + year + year/4 - year/100 + year/400) % 7;
    return (week == 0) ? 7 : week;  // 转换为 1=周一，7=周日（STM32 RTC 兼容）
}

void processQuery(uint8_t **tokens,u16 len)
{
	char buf[500];
	if(len<2)
	{
		sprintf(buf, "#R %d\r\n",nowid-0x30);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		return;
	}
	
	u16 type = tokens[2][0];
//	sprintf(buf, "#R %d %d len:%d\r\n",nowid-0x30,type,len);
//	Uart4send((uint8_t *)buf, strlen((char *)buf));
	if (type=='0')
	{
			if(len<4)
			{
				fquery=1;
				//queryAll();
			}
			else if(len<6)
			{
				fquery=2;
				//queryAfter(tokens[3],tokens[4]);
			}
			else if(len<8)
			{
				fquery=3;
				//queryInterval(tokens[3],tokens[4],tokens[5],tokens[6]);
			}
			else if(len<9)
			{
				fquery=4;
				//Uart4SendString("queryInterval\r\n");
				//queryInterval(tokens[3],tokens[4],tokens[6],tokens[7]);
			}
			else
			{
				Uart4SendString("COMMAND ERROR!!!\r\n");
			}
				
	}
		else if(type=='1')
	{

		sprintf(buf, "#R %d %d %d \r\n",nowid-0x30,4,g4now);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		memset(buf, 0, sizeof(buf));
		delay_ms(10);
		
		sprintf(buf, "#R %d %d %.10f \r\n",nowid-0x30,3,coe[4]);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		memset(buf, 0, sizeof(buf));
		delay_ms(10);
		
		sprintf(buf, "#R %d c %f %f\r\n",nowid-0x30,mnormol,mpulse);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		memset(buf, 0, sizeof(buf));
		delay_ms(10);

	}
		else if(type=='2')
	{
		sprintf(buf, "#R %d %d %.10f %.10f %.10f %.10f \r\n",nowid-0x30,2,coe[0],coe[1],coe[2],coe[3]);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
	}
		else if(type=='3')
	{
		sprintf(buf, "#R %d %d %.10f \r\n",nowid-0x30,3,coe[4]);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		memset(buf, 0, sizeof(buf));
	}
		else if(type=='4')
	{
		sprintf(buf, "#R %d %d %d \r\n",nowid-0x30,4,cd4051now);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
	}
		else if(type=='5')
	{
		HAL_RTC_GetTime(&RTC_Handler,&RTC_TimeStruct,RTC_FORMAT_BIN);
		HAL_RTC_GetDate(&RTC_Handler,&RTC_DateStruct,RTC_FORMAT_BIN);
		sprintf((char*)buf,"#R %d %d %02d/%02d/%02d %02d:%02d:%02d \r\n",nowid-0x30,5,RTC_DateStruct.Year,RTC_DateStruct.Month,RTC_DateStruct.Date,RTC_TimeStruct.Hours,RTC_TimeStruct.Minutes,RTC_TimeStruct.Seconds); 
		Uart4send((uint8_t *)buf, strlen((char *)buf));
	}
		else if(type=='6')
	{
		sprintf(buf, "#R %d %d %.10f %.10f \r\n",nowid-0x30,6,gate1,gatemulti);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		memset(buf, 0, sizeof(buf));
		delay_ms(10);
	}
		else if(type=='7')
	{
			double data;
			int64_t  timet;
			int i = strToInt(tokens[3]);
			Time64_Struct t3;
			read_data(i,&data,&timet);
			sprintf(buf, "#R %d %d %d %.10f %lld \r\n",nowid-0x30,6,i,data,timet);
			Uart4send((uint8_t *)buf, strlen((char *)buf));
			Time64_Uint64ToStruct(timet,&t3);
			printFormattedTime(&t3,buf);
			Uart4send((uint8_t *)buf, strlen((char *)buf));
		
	}
		else if(type=='8')
	{
		sprintf(buf, "#R %d %d 1 %.10f %.10f %.10f %.10f %f %f \r\n",nowid-0x30,8,coe[0],coe[1],coe[2],coe[3],rstart1,rend1);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		memset(buf, 0, sizeof(buf));
		delay_ms(10);
		sprintf(buf, "#R %d %d 2 %.10f %.10f %.10f %.10f %f %f \r\n",nowid-0x30,8,coe3[0],coe3[1],coe3[2],coe3[3],rstart2,rend2);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		memset(buf, 0, sizeof(buf));
		delay_ms(10);
		sprintf(buf, "#R %d %d 3 %.10f %.10f %.10f %.10f %f %f \r\n",nowid-0x30,8,coe4[0],coe4[1],coe4[2],coe4[3],rstart3,rend3);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		memset(buf, 0, sizeof(buf));
		delay_ms(10);
		sprintf(buf, "#R %d %d 4 %.10f %.10f %.10f %.10f %f %f \r\n",nowid-0x30,8,coe5[0],coe5[1],coe5[2],coe5[3],rstart4,rend4);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		memset(buf, 0, sizeof(buf));
		delay_ms(10);
	}
		else if(type=='9')
	{
		uint64_t start=0;
		uint64_t end=0;
		if(datacount==0)
		{
			start=0;
			end=0;
		}
		if(datacount>MAX_COUNT)
		{
			start=datacount-MAX_COUNT;
			end = datacount-1-MAX_COUNT;
		}
		else{
			end = datacount-1;
			start=0;
		}
		double data1;
		int64_t time1;
		double data2;
		int64_t time2;
		Time64_Struct time_out1;
		Time64_Struct time_out2;
		char buf2[100];
		char buf3[100];
		read_data(start,&data1,&time1);
		read_data(end,&data2,&time2);
		Time64_Uint64ToStruct((uint64_t) time1, &time_out1);
		Time64_Uint64ToStruct((uint64_t) time2, &time_out2);
		printFormattedTime(&time_out1,buf2);
		printFormattedTime(&time_out2,buf3);
		sprintf(buf, "#R %d %d %s %s \r\n",nowid-0x30,9,buf2,buf3);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		memset(buf, 0, sizeof(buf));
		delay_ms(10);
	}
	else if(type=='p')
	{
		u32 pp = strToInt(tokens[3]);
		if(pp==135246)
		{
			sprintf(buf, "#R %d %d %d %s \r\n",nowid-0x30,'p'-0x30,nowdr);
			Uart4send((uint8_t *)buf, strlen((char *)buf));
		}
	}
	else if(type=='t')
	{
		//printTimeBy485();
		int ti=strToInt(tokens[3]);
		ti = ti-1;
		if(ti<0){
			timeInterval=0;
		}else{
			timeInterval=ti;
		}
		icount=0;
		//sprintf(buf, "#R timeInterval=%d\r\n",timeInterval);
		//Uart4send((uint8_t *)buf, strlen((char *)buf));
	}
	else if(type=='s')
	{
		sprintf(buf, "#R fqstop=%d\r\n",fqstop);
		Uart4send((uint8_t *)buf, strlen((char *)buf));
		fqstop=1;
	}
	else if(type=='g')
	{
		
		int ii = Gear_Data_All_Init_From_W25QXX(1);
		Gear_Data_Preprocess(0);
		Gear_Data_Preprocess(1);
		Gear_Data_Preprocess(2);
		Gear_Data_Preprocess(3);
		//sprintf(buf, "#R Gear_Data_All_Init_From_W25QXX=%d\r\n",ii);
		//Uart4send((uint8_t *)buf, strlen((char *)buf));
	}
	else if(type=='a')
	{
		readEarliestWrittenTime();
	}
}
void processClear(uint8_t **tokens,u16 len)
{
	u16 id = tokens[1][0];
	if(id!=nowid)
	{
		return;
	}
//	if(fpw==0)
//	{
//		Uart4SendString("#R 1 p Please Enter Password!!! \r\n");
//	}
	u16 type = tokens[2][0];
	if (type=='g')
	{
		datacount_reset(strToInt(tokens[3]));
	}
	
}
int nowgear_idx=0;
int nowshowadmode=2;
int nowgain=1;
extern double mnormol;
extern double mpulse;
void changeadstate()
{
				if(nowgain==0)
			{
				ADS1256_CfgADC(ADS1256_GAIN_1, ADS1256_100SPS);
				cd4051_change_channal(3);
			}
			else if(nowgain==1)
			{
				ADS1256_CfgADC(ADS1256_GAIN_1, ADS1256_100SPS);
				cd4051_change_channal(1);
			}
			else if(nowgain==2)
			{
				ADS1256_CfgADC(ADS1256_GAIN_16, ADS1256_100SPS);
				cd4051_change_channal(1);
			}
}
void processSet(uint8_t **tokens, u16 len)
{
	u16 id = tokens[1][0];
	u16 index = tokens[3][0];
	if (id != nowid)
	{
		return;
	}
	//	if(fpw==0)
	//	{
	//		Uart4SendString("#R 1 p Please Enter Password!!! \r\n");
	//		return;
	//	}

	u16 type = tokens[2][0];
	if (type == '0')
	{
		Uart4SendString("set 0!!!");
	}
	else if (type == '1')
	{
		fmulti = strToInt(tokens[3]);
		if (fmulti == 0)
		{
			if (nowgear_idx == 0)
			{
				GPIO1 = 0;
				GPIO2 = 0;
			}
			else if (nowgear_idx == 1)
			{
				GPIO1 = 1;
				GPIO2 = 0;
			}
			else if (nowgear_idx == 2)
			{
				GPIO1 = 1;
				GPIO2 = 1;
			}
		}
		else
		{
			int m = strToInt(tokens[4]);
			if (m == 0)
			{
				GPIO1 = 0;
				GPIO2 = 0;
			}
			else if (m == 1)
			{
				GPIO1 = 1;
				GPIO2 = 0;
			}
			else if (m == 2)
			{
				GPIO1 = 1;
				GPIO2 = 1;
			}
		}
	}
	else if (type == '2')
	{
		if (len >= 7)
		{
			coe[0] = strToFloat(tokens[3]);
			coe[1] = strToFloat(tokens[4]);
			coe[2] = strToFloat(tokens[5]);
			coe[3] = strToFloat(tokens[6]);
			W25QXX_Write((u8 *)coe, ADDR_COE, 40);
			Uart4SendString("#R %d s Write successful!!! \r\n");
		}
		else
		{
			Uart4SendString("#R %d t There is too little data. \r\n");
		}
	}
	else if (type == '3')
	{
		//		u8 adcoe = 0;
		// u8 g4state=0;
		// double timet=0;
		// double gate1=0;;
		// double gatemulti=0;
		// double buzzer = 0;
		adcoe = strToFloat(tokens[3]);
	}
	else if (type == '4')
	{
		g4now = strToInt(tokens[3]);
		set4g(g4now);
		// W25QXX_Read(&g4now,ADDR_4G,8);
		W25QXX_Write(&g4now, ADDR_4G, 8);
	}
	else if (type == '5')
	{
		uint16_t year;
		uint8_t month, day, hour, min, sec, week;
		char dateBuf[16], timeBuf[16];
		// 2. 解析日期（yyyy/MM/dd）
		sscanf(tokens[3], "%hu/%hhu/%hhu", &year, &month, &day);

		// 3. 解析时间（hh:mm:ss）
		sscanf(tokens[4], "%hhu:%hhu:%hhu", &hour, &min, &sec);
		// 5. 直接调用 RTC 设置函数

		RTC_Set_Time(hour, min, sec, RTC_HOURFORMAT_24);
		week = RTC_GetWeekFromDate(year, month, day);
		RTC_Set_Date(year % 100, month, day, week); // year 取后两位（STM32 要求）
		HAL_RTC_GetTime(&RTC_Handler, &RTC_TimeStruct, RTC_FORMAT_BIN);
		HAL_RTC_GetDate(&RTC_Handler, &RTC_DateStruct, RTC_FORMAT_BIN);
		WriteRTC(hour_to_cmd6(RTC_DateStruct.Year), hour_to_cmd6(RTC_DateStruct.Month), hour_to_cmd6(RTC_DateStruct.WeekDay), hour_to_cmd6(RTC_DateStruct.Date), hour_to_cmd6(RTC_TimeStruct.Hours), hour_to_cmd6(RTC_TimeStruct.Minutes), hour_to_cmd6(RTC_TimeStruct.Seconds));
	}
	else if (type == '6')
	{
		gate1 = strToFloat(tokens[3]);
		gatemulti = strToFloat(tokens[4]);
	}
	// 设置蜂鸣器阈值
	else if (type == '7')
	{
		coe[4] = strToFloat(tokens[3]);
		W25QXX_Write((u8 *)coe, ADDR_COE, 40);
	}
	else if (type == '8')
	{
		if (index == '1')
		{
			coe[0] = strToFloat(tokens[3 + 1]);
			coe[1] = strToFloat(tokens[4 + 1]);
			coe[2] = strToFloat(tokens[5 + 1]);
			coe[3] = strToFloat(tokens[6 + 1]);
			rstart1 = strToFloat(tokens[8]);
			rend1 = strToFloat(tokens[9]);
			W25QXX_Write((u8 *)coe, ADDR_COE, 40);
			W25QXX_Write((u8 *)&rstart1, ADDR_COE_START, 8);
			W25QXX_Write((u8 *)&rend1, ADDR_COE_END, 8);
		}
		else if (index == '2')
		{
			coe3[0] = strToFloat(tokens[3 + 1]);
			coe3[1] = strToFloat(tokens[4 + 1]);
			coe3[2] = strToFloat(tokens[5 + 1]);
			coe3[3] = strToFloat(tokens[6 + 1]);
			rstart2 = strToFloat(tokens[8]);
			rend2 = strToFloat(tokens[9]);
			// W25QXX_Write((u8*)coe3,ADDR_COE2,32);
			// W25QXX_Write((u8*)&rstart2,ADDR_COE2_START,8);
			W25QXX_Write((u8 *)&rend2, ADDR_COE2_END, 8);
			// W25QXX_Write((u8*)coe,ADDR_COE,40);
		}
		else if (index == '3')
		{
			coe4[0] = strToFloat(tokens[3 + 1]);
			coe4[1] = strToFloat(tokens[4 + 1]);
			coe4[2] = strToFloat(tokens[5 + 1]);
			coe4[3] = strToFloat(tokens[6 + 1]);
			rstart3 = strToFloat(tokens[8]);
			rend3 = strToFloat(tokens[9]);
			W25QXX_Write((u8 *)coe4, ADDR_COE3, 32);
			W25QXX_Write((u8 *)&rstart3, ADDR_COE3_START, 8);
			W25QXX_Write((u8 *)&rend3, ADDR_COE3_END, 8);
			// W25QXX_Write((u8*)coe,ADDR_COE,40);
		}
		else if (index == '4')
		{
			coe5[0] = strToFloat(tokens[3 + 1]);
			coe5[1] = strToFloat(tokens[4 + 1]);
			coe5[2] = strToFloat(tokens[5 + 1]);
			coe5[3] = strToFloat(tokens[6 + 1]);
			rstart4 = strToFloat(tokens[8]);
			rend4 = strToFloat(tokens[9]);
			W25QXX_Write((u8 *)coe5, ADDR_COE4, 32);
			W25QXX_Write((u8 *)&rstart4, ADDR_COE4_START, 8);
			W25QXX_Write((u8 *)&rend4, ADDR_COE4_END, 8);
			// W25QXX_Write((u8*)coe,ADDR_COE,40);
		}
	}
	else if (type == '9')
	{
		u8 index = strToFloat(tokens[3]);
		W25QXX_Write((u8 *)&index, COE_INDEX, 8);
		for (int i = 0; i < 4; i++)
		{
			if (index == 1)
			{
				GPIO1 = 0;
				GPIO2 = 0;
				coe2[i] = coe[i];
			}
			else if (index == 2)
			{
				GPIO1 = 0;
				GPIO2 = 1;
				coe2[i] = coe3[i];
			}
			else if (index == 3)
			{
				GPIO1 = 1;
				GPIO2 = 0;
				coe2[i] = coe4[i];
			}
			else if (index == 4)
			{
				GPIO1 = 1;
				GPIO2 = 1;
				coe2[i] = coe5[i];
			}
		}
	}
	else if (type == 'a')
	{
		datacount_clear();
		datacount_update();
		g_datacount = 0;
	}
	else if (type == 'g')
	{
		nowgear_idx = strToInt(tokens[3]);
	}
	else if (type == 'b')
	{
		nowshowadmode = strToInt(tokens[3]);
		nowgain = strToInt(tokens[4]);
		changeadstate();
	}
	else if (type == 'c')
	{
		mnormol = strToFloat(tokens[3]);
		mpulse = strToFloat(tokens[4]);
		W25QXX_Write((u8 *)&mnormol, ADDR_MN, 8);
		W25QXX_Write((u8 *)&mpulse, ADDR_MP, 8);
	}
	Uart4SendString("#R s Write successful!!! \r\n");
}

// 每个月的天数（非闰年）
static const uint8_t month_days[] = {31,28,31,30,31,30,31,31,30,31,30,31};

/**
 * @brief  计算从公元0年到指定日期的总天数（内部辅助函数）
 * @param  year: 年份
 * @param  month: 月份（1-12）
 * @param  day: 日期（1-31）
 * @retval 总天数
 */
static uint32_t get_total_days(uint16_t year, uint8_t month, uint8_t day) {
    uint32_t days = 0;
    
    // 累加完整年份的天数（包含闰年）
    for (uint16_t y = 0; y < year; y++) {
        days += 365;
        if (Time64_IsLeapYear(y)) {
            days += 1; // 闰年多一天
        }
    }
    
    // 累加当月之前的月份天数
    for (uint8_t m = 1; m < month; m++) {
        days += month_days[m-1];
        // 闰年2月加1天
        if (m == 2 && Time64_IsLeapYear(year)) {
            days += 1;
        }
    }
    
    // 加当月天数
    days += (day - 1); // 日期从1开始，需减1
    
    return days;
}

/**
 * @brief  计算时间结构体对应的总秒数（从公元0年开始）
 * @param  time: 时间结构体
 * @retval 总秒数
 */
static int64_t time_to_seconds(const Time64_Struct *time) {
    // 计算总天数对应的秒数（每天86400秒）
    int64_t seconds = (int64_t)get_total_days(time->year, time->month, time->day) * 86400LL;
    // 加上当天的秒数
    seconds += (int64_t)time->hour * 3600LL;   // 小时转秒
    seconds += (int64_t)time->minute * 60LL;   // 分钟转秒
    seconds += (int64_t)time->second;          // 秒
    
    return seconds;
}

/**
 * @brief  比较两个时间并计算秒数差（time2 - time1）
 * @param  time1: 第一个时间
 * @param  time2: 第二个时间
 * @retval 时间差（秒）：
 *         正数：time2 比 time1 晚
 *         负数：time2 比 time1 早
 *         0：两个时间相同
 */
int64_t compare_time(const Time64_Struct *time1, const Time64_Struct *time2) {
    // 校验输入
    if (time1 == NULL || time2 == NULL) {
        return 0; // 输入无效
    }
    
    // 转换为总秒数
    int64_t sec1 = time_to_seconds(time1);
    int64_t sec2 = time_to_seconds(time2);
    
    // 返回差值（time2 - time1）
    return sec2 - sec1;
}

// 修正后的主循环代码
void corrected_loop(int times, int32_t sp, Time64_Struct *initial_time2) {
    char buf[50];
    Time64_Struct current_time = *initial_time2;  // 复制初始时间
		datacount=0;
    for (int i = 0; i < times; i++) {
        // 1. 计算当前时间（累加 sp*i 秒）
        if (i > 0) {
            // 从初始时间开始，累加 sp 秒（第i次循环总共累加 sp*i 秒）
            Time_AddSeconds(&current_time, sp);
        }
			
        // 2. 转换为64位格式
        uint64_t time64 = Time64_StructToUint64(&current_time);

        // 3. 写入数据和发送串口（保持原有逻辑）
        write_data(i * 10, time64);
        sprintf(buf, "#T %llu %d\r\n", (unsigned long long)time64,i);
        Uart4send((uint8_t *)buf, strlen((char *)buf));
    }
}
extern u16 adcx;
void processTest(uint8_t **tokens,u16 len)
{
	u16 id = tokens[1][0];
	u16 type = tokens[2][0];
	
	
	Time64_Struct time;
	Time64_Struct time_out;
	
	uint64_t time64;  
	char buf[100];
	
	//sprintf(buf, "#T %d %d\r\n",id,type);
	//Uart4send((uint8_t *)buf, strlen((char *)buf));	
	int size = 20;
	Time64_Struct time2 = {2025, 10, 25, 10, 15, 30};
	if(type=='0'){
		 uint8_t result_buf[BUF_SIZE] = {0}; // 拼接结果缓冲区（初始化全0，避免脏数据）

			// 1. 复制第一个字符串（日期）到结果缓冲区
			strcpy((char*)result_buf, (char*)tokens[3]);
			// 2. 拼接空格
			strcat((char*)result_buf, " ");
			// 3. 拼接第二个字符串（时间）
			strcat((char*)result_buf, (char*)tokens[4]);
		 uint8_t tt = Time64_ParseString(result_buf,&time);
		 
		if(tt)
		{
			time64 = Time64_StructToUint64(&time);
			sprintf(buf, "#T %llu\r\n",time64);
			Uart4send((uint8_t *)buf, strlen((char *)buf));		
			uint8_t parse_res = Time64_Uint64ToStruct(time64, &time_out);
			printFormattedTime(&time_out,buf);
			Uart4send((uint8_t *)buf, strlen((char *)buf));	
			
			int64_t diff = compare_time(&time, &time2);
			sprintf(buf, "#T %lld-\r\n",diff);
			Uart4send((uint8_t *)buf, strlen((char *)buf));		
		}
		else
		{
			Uart4SendString("The time format is incorrect.\r\n");
		}
	}
	else if(type=='1')
	{
		datacount=0;
		u32 times = strToInt(tokens[3]);
		u32 sp = strToInt(tokens[4]);
		corrected_loop(times,sp,&time2);

	}
	else if(type=='2')
	{
		double data;
		int64_t  time;
		uint64_t count=strToInt(tokens[3]);
		read_data(datacount,&data,&time);
		write_data_count(count,strToFloat(tokens[4]),time);
		//write_data(strToInt(tokens[4]),time);
		
	}
	else if(type=='3')
	{
		double data;
		int64_t  time;
		read_data(strToInt(tokens[3]),&data,&time);
		sprintf(buf, "#T %f %llu\r\n",data,time);
		
		Uart4send((uint8_t *)buf, strlen((char *)buf));	
		uint8_t parse_res = Time64_Uint64ToStruct(time, &time_out);
		printFormattedTime(&time_out,buf);
		Uart4send((uint8_t *)buf, strlen((char *)buf));	
		Uart4SendString("\r\n");
		//write_data(strToInt(tokens[4]),time);
	}
	else if(type=='4')
	{
		f485=0;
	}
		else if(type=='5')
	{
		datacount_init();
		sprintf(buf, "#T %llu\r\n",g_datacount);
			Uart4send((uint8_t *)buf, strlen((char *)buf));		
		f485=1;
	}
	else if(type=='6')
	{
		datacount_clear();
		datacount_update();
		g_datacount=0;
		sprintf(buf, "#T %llu\r\n",g_datacount);
		Uart4send((uint8_t *)buf, strlen((char *)buf));	
	}
	else if(type=='7')
	{
		for(int i=0;i<strToInt(tokens[3]);i++)
		{
			Time64_Struct t1;
			uint8_t result_buf[100];
			uint8_t buf2[100];
				HAL_RTC_GetTime(&RTC_Handler,&RTC_TimeStruct,RTC_FORMAT_BIN);
				HAL_RTC_GetDate(&RTC_Handler,&RTC_DateStruct,RTC_FORMAT_BIN);
			sprintf((char*)result_buf,"%04d/%02d/%02d %02d:%02d:%02d",RTC_DateStruct.Year+2000,RTC_DateStruct.Month,RTC_DateStruct.Date,RTC_TimeStruct.Hours,RTC_TimeStruct.Minutes,RTC_TimeStruct.Seconds); 
			uint8_t tt1 = Time64_ParseString(result_buf,&t1);
			if(tt1==0)
			{
				Uart4SendString("解析失败或时间不合法\r\n");
				return;
			}
			uint64_t time641 = Time64_StructToUint64(&t1);
			sprintf(buf, "%d %llu\r\n",i+1,time641);
			Uart4send((uint8_t *)buf, strlen((char *)buf));
			write_data(i+1,time641);
			datacount_update();
		}
		
				sprintf(buf, "#T %llu\r\n",g_datacount);
			Uart4send((uint8_t *)buf, strlen((char *)buf));		
	}
	else if(type=='8')
	{
		sendDataTime(strToFloat(tokens[3]));
	}
	else if(type=='9')
	{
		Time64_Struct t1;
			uint8_t result_buf[100];
			uint8_t buf2[100];
				HAL_RTC_GetTime(&RTC_Handler,&RTC_TimeStruct,RTC_FORMAT_BIN);
				HAL_RTC_GetDate(&RTC_Handler,&RTC_DateStruct,RTC_FORMAT_BIN);
			sprintf((char*)result_buf,"%04d/%02d/%02d %02d:%02d:%02d",RTC_DateStruct.Year+2000,RTC_DateStruct.Month,RTC_DateStruct.Date,RTC_TimeStruct.Hours,RTC_TimeStruct.Minutes,RTC_TimeStruct.Seconds); 
			uint8_t tt1 = Time64_ParseString(result_buf,&t1);
			uint64_t time641 = Time64_StructToUint64(&t1);
			write_data_count(adcx*4/1000.000,time641,strToFloat(tokens[3]));
			//write_data_count(123.33,);
	}
	else if(type=='a')
	{
		PCout(0)=strToInt(tokens[3]);
	}
	else if(type=='b')
	{
		datacount_reset(0);
		Uart4SendString("TEST WRITE start!!!\r\n");
		uint8_t result_buf[100];
		Time64_Struct t1={0};
		HAL_RTC_GetTime(&RTC_Handler,&RTC_TimeStruct,RTC_FORMAT_BIN);
		HAL_RTC_GetDate(&RTC_Handler,&RTC_DateStruct,RTC_FORMAT_BIN);
		sprintf((char*)result_buf,"%04d/%02d/%02d %02d:%02d:%02d",RTC_DateStruct.Year+2000,RTC_DateStruct.Month,RTC_DateStruct.Date,RTC_TimeStruct.Hours,RTC_TimeStruct.Minutes,RTC_TimeStruct.Seconds); 
		uint8_t tt1 = Time64_ParseString(result_buf,&t1);
		uint64_t time641 = Time64_StructToUint64(&t1);
		for (int i=0; i<strToInt(tokens[3]); i++) {
			double d1 = (double)i;
			double d2 = (double)i*2;
			uint64_t t = time641+i;
			write_data_cycle(d1, d2, t);
			delay_ms(10);  // 短延时，避免写入过快
		}
	}
	Uart4SendString("TEST WRITE SUCCESSED!!!\r\n");
}

int receive485_2(uint8_t **tokens,u16 len)
{
	

	u16 type=0;
	if(tokens[0][0]=='#')
	{

			if(tokens[0][1]=='Q')
			{
				//Uart4SendString("#Q.\r\n");
				processQuery(tokens,len);
				
			}
			else
			if(tokens[0][1]=='S')
			{
				if(fpw==0)
				{
					Uart4SendString("#R 1 p Please Enter Password!!! \r\n");
					return 0;
				}
				processSet(tokens,len);
			}
			else
			if(tokens[0][1]=='C')
			{
				if(fpw==0)
				{
					Uart4SendString("#R 1 p Please Enter Password!!! \r\n");
					return 0;
				}
				processClear(tokens,len);
			}
			else
			if(tokens[0][1]=='P')
			{
				processPassword(tokens,len);
			}
			else
			if(tokens[0][1]=='T')
			{
				//Uart4SendString("#t.\r\n");
				processTest(tokens,len);
			}
			else
			if(tokens[0][1]=='G')
			{
				if(fpw==0)
				{
					Uart4SendString("#R 1 p Please Enter Password!!! \r\n");
					return 0;
				}
				processGear(tokens,len);
			}
			else{
				Uart4SendString("COMMAND ERROR!!!\r\n");
				return -1;
			}
	}
	else{
		Uart4SendString("COMMAND ERROR!!!\r\n");
		return -1;
	}
	return 0;
}
void clearTokens(uint8_t **tokens)
{
	for(int i =0;i<MAX_TOKENS;i++)
	{
		for(int j =0;j<MAX_TOKEN_LEN;j++)
		{
			tokens[i][j]=NULL;
		}
	}
}
void UART4_IRQHandler(void)                	
{ 
	static u8 Res;
#if SYSTEM_SUPPORT_OS	 	//使用OS
	OSIntEnter();    
#endif
	if((__HAL_UART_GET_FLAG(&huart4,UART_FLAG_RXNE)!=RESET)) 
	{
    HAL_UART_Receive(&huart4,&Res,1,1000);
		if((USART4_RX_STA&0x8000)==0)//接收未完成
		{
			if(USART4_RX_STA&0x4000)//接收到了0x0d
			{
				if(Res!=0x0a)USART4_RX_STA=0;//接收错误,重新开始
				else 
				{
					USART4_RX_STA|=0x8000;	//接收完成了 

//					u16 len=USART4_RX_STA&0x3fff;
//					uint8_t tokens[MAX_TOKENS][MAX_TOKEN_LEN];
//					//Uart4send(USART4_RX_BUF,len);
//					uint8_t count = splitStringBySpace(USART4_RX_BUF, (uint8_t **)tokens);
//    
//					// 打印分割结果
////					for (uint8_t i = 0; i < count; i++) {
////							// 这里可以添加发送到串口或其他处理代码
////							// printf("Token %d: %s\n", i+1, tokens[i]);
////						Uart4send(tokens[i],strlen((char *)tokens[i]));
////						Uart4SendString("\r\n");
////					}
//					receive485_2( (uint8_t **)tokens,count);
//					clearTokens((uint8_t **)tokens);
//					USART4_RX_STA=0;

				}
				
					
			}
			else //还没收到0X0D
			{	
				if(Res==0x0d)USART4_RX_STA|=0x4000;
				else
				{
					USART4_RX_BUF[USART4_RX_STA&0X3FFF]=Res ;
					USART4_RX_STA++;
					if(USART4_RX_STA>(USART_REC_LEN-1))USART4_RX_STA=0;//接收数据错误,重新开始接收	  
				}		 
			}
		}
 		 
	}
	HAL_UART_IRQHandler(&huart4);	
#if SYSTEM_SUPPORT_OS	 	//使用OS
	OSIntExit();  											 
#endif
} 