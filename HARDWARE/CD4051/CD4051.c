/// cd4051增益控制芯片处理模块

#include "CD4051.h"

void cd4051_init(void)
{
	// GPIO端口设置
	GPIO_InitTypeDef GPIO_Initure;

	__HAL_RCC_GPIOC_CLK_ENABLE();

	GPIO_Initure.Pin = GPIO_PIN_4 | GPIO_PIN_5;
	GPIO_Initure.Mode = GPIO_MODE_OUTPUT_PP; // 复用推挽输出
	GPIO_Initure.Pull = GPIO_PULLUP;		 // 上拉
	GPIO_Initure.Speed = GPIO_SPEED_HIGH;	 // 高速
	HAL_GPIO_Init(GPIOC, &GPIO_Initure);

	__HAL_RCC_GPIOB_CLK_ENABLE();

	GPIO_Initure.Pin = GPIO_PIN_0;
	GPIO_Initure.Mode = GPIO_MODE_OUTPUT_PP; // 复用推挽输出
	GPIO_Initure.Pull = GPIO_PULLUP;		 // 上拉
	GPIO_Initure.Speed = GPIO_SPEED_HIGH;	 // 高速
	HAL_GPIO_Init(GPIOB, &GPIO_Initure);

	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_4, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5, GPIO_PIN_RESET);
	cd4051_change_channal(1);
}

void g4switch_init()
{
	GPIO_InitTypeDef GPIO_Initure;
	__HAL_RCC_GPIOB_CLK_ENABLE();
	GPIO_Initure.Pin = GPIO_PIN_4;
	GPIO_Initure.Mode = GPIO_MODE_OUTPUT_PP; // 复用推挽输出
	GPIO_Initure.Pull = GPIO_PULLUP;		 // 上拉
	GPIO_Initure.Speed = GPIO_SPEED_HIGH;	 // 高速
	HAL_GPIO_Init(GPIOB, &GPIO_Initure);

	PBout(4) = 1;

	__HAL_RCC_GPIOC_CLK_ENABLE();
	GPIO_Initure.Pin = GPIO_PIN_0;
	GPIO_Initure.Mode = GPIO_MODE_OUTPUT_PP; // 复用推挽输出
	GPIO_Initure.Pull = GPIO_PULLUP;		 // 上拉
	GPIO_Initure.Speed = GPIO_SPEED_HIGH;	 // 高速
	HAL_GPIO_Init(GPIOC, &GPIO_Initure);

	PCout(0) = 1;

	__HAL_RCC_GPIOA_CLK_ENABLE();
	GPIO_Initure.Pin = GPIO_PIN_7;

	HAL_GPIO_Init(GPIOA, &GPIO_Initure);

	PAout(7) = 1;
}
void cd4051_change_channal(int c)
{
	switch (c)
	{
	case 0:
		CDA = 0;
		CDB = 0;
		CDC = 0;
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,GPIO_PIN_RESET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_RESET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_RESET);
		break;
	case 1:
		CDA = 1;
		CDB = 0;
		CDC = 0;
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,GPIO_PIN_RESET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_RESET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_SET);
		break;
	case 2:
		CDA = 0;
		CDB = 1;
		CDC = 0;
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,GPIO_PIN_RESET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_SET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_RESET);
		break;
	case 3:
		CDA = 1;
		CDB = 1;
		CDC = 0;
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,GPIO_PIN_RESET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_SET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_SET);
		break;
	case 4:
		CDA = 0;
		CDB = 0;
		CDC = 1;
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,GPIO_PIN_SET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_RESET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_RESET);
		break;
	case 5:
		CDA = 1;
		CDB = 0;
		CDC = 1;
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,GPIO_PIN_SET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_RESET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_SET);
		break;
	case 6:
		CDA = 0;
		CDB = 1;
		CDC = 1;
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,GPIO_PIN_SET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_SET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_RESET);
		break;
	case 7:
		CDA = 1;
		CDB = 1;
		CDC = 1;
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_3,GPIO_PIN_SET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,GPIO_PIN_SET);
		//			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,GPIO_PIN_SET);
		break;
	}
}
