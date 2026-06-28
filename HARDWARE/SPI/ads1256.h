#ifndef __ADS1256_H
#define __ADS1256_H
#include "sys.h"

#define	ADS1256_CS 		PAout(15) 
#define	ADS1256_DRDY		PBin(3) 
//#define	ADS1256_PDWN		PAout(0) 
#define	ADS1256_RST 		PBout(1) 

#define SCK PCout(10) 
#define DI PCout(12) 
#define DOUT PCin(11) 

#define SCK_1() SCK=1
#define SCK_0() SCK=0

#define DI_1() DI=1
#define DI_0() DI=0

#define CS_1() ADS1256_CS=1
#define CS_0() ADS1256_CS=0

#define DO_IS_HIGH() DOUT==1
void ads1256_Init(void);
uint8_t ADS1256_ReadChipID(void);
int readData(void);
void ADS1256_ISR(void);
typedef enum
{
	ADS1256_30000SPS = 0,
	ADS1256_15000SPS,
	ADS1256_7500SPS,
	ADS1256_3750SPS,
	ADS1256_2000SPS,
	ADS1256_1000SPS,
	ADS1256_500SPS,
	ADS1256_100SPS,
	ADS1256_60SPS,
	ADS1256_50SPS,
	ADS1256_30SPS,
	ADS1256_25SPS,
	ADS1256_15SPS,
	ADS1256_10SPS,
	ADS1256_5SPS,
	ADS1256_2d5SPS,
	
	ADS1256_DRATE_MAX
}ADS1256_DRATE_E;
#define ADS1256_DRAE_COUNT = 15;
typedef enum
{
	ADS1256_GAIN_1			= (0),	/* 增益1（缺省） */
	ADS1256_GAIN_2			= (1),	/* 增益2 */
	ADS1256_GAIN_4			= (2),	/* 增益4 */
	ADS1256_GAIN_8			= (3),	/* 增益8 */
	ADS1256_GAIN_16			= (4),	/* 增益16 */
	ADS1256_GAIN_32			= (5),	/* 增益32 */
	ADS1256_GAIN_64			= (6),	/* 增益64 */	
}ADS1256_GAIN_E;
 
typedef struct
{
	ADS1256_GAIN_E Gain;		/* 增益 */
	ADS1256_DRATE_E DataRate;	/* 数据输出速率 */
	int32_t AdcNow[8];			/* 8路ADC采集结果（实时）有符号数 */
	uint8_t Channel;			/* 当前通道 */	
	uint8_t ScanMode;			/* 扫描模式，0表示单端8路， 1表示差分4路 */
}ADS1256_VAR_T;

//void bsp_InitADS1256(void);
//void ADS1256_StartScan(uint8_t _ucScanMode);
//void ADS1256_StopScan(void);
void ADS1256_CfgADC(ADS1256_GAIN_E _gain, ADS1256_DRATE_E _drate);
uint8_t ADS1256_ReadChipID(void);
int32_t ADS1256_GetAdc(uint8_t _ch);

extern ADS1256_VAR_T g_tADS1256;
#endif
