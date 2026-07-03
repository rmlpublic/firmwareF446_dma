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

void readpage(int page,int gain);
void main_call_pwd_check(void);
void ShowConfigValue(void);
#endif
