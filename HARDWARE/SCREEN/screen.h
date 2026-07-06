#ifndef _SCREEN_H
#define _SCREEN_H
#include <stdint.h>
#include "hmi_driver.h"
void ProcessMessageUart1(uint8 *cmd, int size);
extern int nowgaintx;
extern int nowpage;
extern volatile int fflash;
extern volatile int fsavegear;

extern volatile int currentScreen;  // 当前屏幕ID
extern volatile u32 accumulateStartTick; // 累积开始时间的tick计数
extern volatile u32 accumulateLastTick; // 上次累积时间的tick计数
extern volatile float accumulateRadio; // 累积剂量值

void readpage(int page, int gain);
void main_call_pwd_check(void);
void ShowConfigValue(void);
#endif
