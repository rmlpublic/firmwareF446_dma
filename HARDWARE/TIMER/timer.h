#ifndef _TIMER_H
#define _TIMER_H
#include "time64.h"
#include "sys.h"
#include "cmd_queue.h"
#include "hmi_driver.h"
#include "rtc.h"
#include "w25qxx.h"
#include <stdint.h>
#include "value.h"
#include "main.h"


//typedef enum {
//    STATE_CH1_WAIT_STABLE,    // 通道1等待稳定
//    STATE_CH1_SAMPLING,       // 通道1采样（判断是否切通道2）
//    STATE_CH2_WAIT_STABLE,    // 通道2等待稳定
//    STATE_CH2_SAMPLING,       // 通道2采样（完成后强制切回）
//} AD_StateTypeDef;

//// 配置参数
//#define AD_TARGET_VALUE       10000    // 阈值
//#define STABLE_TIME_MS        20       // 切换档位后稳定时间(ms)
//#define SAMPLE_INTERVAL_S     1        // 最终输出周期(1s)
//#define TIMER_PERIOD_MS       6.25f     // 定时器周期(2.5ms)

//// 计算定时器计数阈值
//#define STABLE_COUNT          (uint16_t)(STABLE_TIME_MS / TIMER_PERIOD_MS)  // 8次定时器中断(20ms)
//#define SAMPLE_TOTAL_COUNT    (uint16_t)(SAMPLE_INTERVAL_S * 1000 / TIMER_PERIOD_MS)  // 400次定时器中断(1s)
//#define CHANNEL2_MULTIPLE     10       // 通道2放大倍数（可修改）

//#define ADS_SAMPLE_INTERVAL   (uint16_t)(10 / TIMER_PERIOD_MS)              // 4次(10ms，匹配100sps)

// 档位定义（1-4档，顺次切换，不可跳档）
// 档位定义（1-4档，顺次切换，不可跳档）
typedef enum {
    GAIN_LEVEL_1 = 1,  // ×1
    GAIN_LEVEL_2 = 2,  // ×42
    GAIN_LEVEL_3 = 3,  // ×21000 (42×500)
    GAIN_LEVEL_4 = 4   // ×210000 (21000×10)
} GainLevel;

// PGA增益定义（仅支持×1/×16）
typedef enum {
    PGA_GAIN_1 = 1,    // 无PGA增益（默认）
    PGA_GAIN_16 = 16   // PGA×16增益
} PgaGain;

// 状态机定义（新增PGA相关状态）
typedef enum {
    STATE_CHECK_GAIN = 0,        // 检查是否需要切换档位
    STATE_WAIT_GAIN_STABLE,      // 切换档位后等待50ms稳定
    STATE_CHECK_PGA,             // 检查是否需要切换PGA
    STATE_WAIT_PGA_STABLE,       // 切换PGA后等待20ms稳定
    STATE_COLLECT_AVG,           // 档位+PGA稳定后采集40次取平均
    STATE_OUTPUT_RESULT         // 输出最终平均值
} WorkState;

// 全局变量（volatile确保中断中数据实时更新）
static volatile GainLevel current_gain = GAIN_LEVEL_1;  // 当前档位（初始1档）
static volatile PgaGain current_pga = PGA_GAIN_1;       // 当前PGA增益（初始×1）
static volatile WorkState work_state = STATE_CHECK_GAIN;// 当前工作状态
static volatile uint16_t wait_cnt = 0;                  // 等待计数（50ms/20ms）
static volatile uint16_t collect_cnt = 0;               // 采集计数（40次）
static volatile double ad_sum = 0.0;                    // AD值累加和
static volatile double final_ad_avg = 0.0;              // 最终平均值
static volatile double ad_raw_sum = 0.0; 
static volatile double ad_sum_real = 0;
static volatile double final_ad_scaled_avg = 0.0; 
static volatile double final_real_ad = 0.0; 
// 档位切换阈值（严格按要求定义）
#define GAIN1_UP_THRESHOLD    4833000    // 1档升2档：≥3.0V
#define GAIN2_UP_THRESHOLD    5033000    // 2档升3档：≥3.1V
#define GAIN3_UP_THRESHOLD    5133000    // 3档升4档：≥3.2V
#define GAIN4_DOWN_THRESHOLD  309098   // 4档降3档：≤0.22V
//#define GAIN3_DOWN_THRESHOLD  9000  // 3档降2档：≤0.0052V
#define GAIN3_DOWN_THRESHOLD  300000
#define GAIN2_DOWN_THRESHOLD  94018 //104018    // 2档降1档：≈0.0619V

// PGA切换阈值（基于当前档位真实电压，预留5%余量）
#define PGA_LOW_THRESHOLD     167772    // 真实电压≤0.1V时启用PGA×16（放大弱小信号）
#define PGA_HIGH_THRESHOLD    4697619    // 真实电压≥2.8V时禁用PGA×16（防止信号饱和）
#define WAIT_PGA_MS           10      // PGA切换后等待20ms（2ms/次，需10次）
#define WAIT_GAIN_MS          250      // 档位切换后等待500ms（2ms/次，需250次）

extern TIM_HandleTypeDef TIM3_Handler;      //定时器句柄 
extern TIM_HandleTypeDef TIM4_Handler;
extern TIM_HandleTypeDef TIM2_Handler;
void polynomialFit(int n, double x[], double y[], int degree, double coeffs[]);
int get_non_zero_indices(double *input_array, int input_size, int **output_indices);
void print_char_array_as_hex(u8 *data, size_t length, int uppercase, int with_prefix);
void sendalldatatomain(void);
void TIM3_Init(u16 arr,u16 psc);
void TIM4_Init(u16 arr,u16 psc);
void TIM2_Init(u16 arr,u16 psc);
void TIM1_Init(u16 arr,u16 psc);
void readConfig(void);
extern RTC_TimeTypeDef RTC_TimeStruct;
extern RTC_DateTypeDef RTC_DateStruct;
extern u8 g4now;
extern double coe3[4];
extern double coe2[4];
extern double coe4[4];
extern double coe5[4];
extern double rstart1,rend1;
extern double rstart2,rend2;
extern double rstart3,rend3;
extern double rstart4,rend4;
extern int fpulse;
extern int fmulti;
uint8_t hour_to_cmd6(uint8_t hour);
double string_to_double(const char* str, int len) ;
typedef struct
{
    uint8    cmd_head;                    //帧头

    uint8    cmd_type;                    //命令类型(UPDATE_CONTROL)    
    uint8    ctrl_msg;                    //CtrlMsgType-指示消息的类型
    uint16   screen_id[2];                   //产生消息的画面ID
    //uint16   control_id;                  //产生消息的控件ID
    uint8    control_type;                //控件类型

    uint8    param[256];                  //可变长度参数，最多256个字节

    uint8  cmd_tail[4];                   //帧尾
}CTRL_MSG,*PCTRL_MSG;
extern uint8  cmd_buffer[CMD_MAX_SIZE];
///void ProcessMessage( PCTRL_MSG msg, uint16 size ); ///暂未使用，删除 rml

void startTimer(void);
void updatedata(void);
int generate6DigitRandom(void);
extern int nowdr;
void initrtc(void);
double calculateRSquared(int n, double x[], double y[], int degree, double coeffs[]);
int get_non_zero_indices(double *input_array, int input_size, int **output_indices);
void set4g(int v);
void clar_ad_max_three(void);
void change_gain(GainLevel gain);
void change_pga(PgaGain pga);
#endif

