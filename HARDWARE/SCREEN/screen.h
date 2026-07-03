#ifndef _SCREEN_H
#define _SCREEN_H
#include <stdint.h>
#include "hmi_driver.h"
void ProcessMessageUart1(uint8 *cmd,int size);
extern int nowgaintx;
extern int nowpage;
extern double mnormol;
extern double mpulse;
extern volatile int fflash;
extern volatile int fsavegear;

// 全局状态定义
typedef enum
{
    PWD_CHECK_IDLE = 0,    // 空闲
    PWD_CHECK_RIGHT,       // 密码正确
    PWD_CHECK_WRONG        // 密码错误
} PwdCheckState_e;

extern PwdCheckState_e g_pwdCheckState;
extern uint64_t g_inputPwd;

void readpage(int page,int gain);
#endif
