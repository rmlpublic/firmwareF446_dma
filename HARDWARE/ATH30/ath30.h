#ifndef _ath30_H
#define _ath30_H
#include "sys.h"
#include "myiic.h"


 
u8 AHT30_Init(void);

u8 AHT30_Write_Data(void);
u8 AHT30_Read_Data(u8 *data, u8 len);
u8 AHT30_get_t_h(float*r);
u8 AHT30_get_t_h_1(u8*r);
#endif

