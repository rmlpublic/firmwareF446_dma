///DMA驱动代码	  

//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK STM32F407开发板
//DMA驱动代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//创建日期:2017/4/13
//版本：V1.0
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2014-2024
//All rights reserved									  
////////////////////////////////////////////////////////////////////////////////// 	
#include "dma.h"
#include "usart.h"

DMA_HandleTypeDef  UART1TxDMA_Handler;      //DMA句柄
DMA_HandleTypeDef  UART4TxDMA_Handler; 
DMA_HandleTypeDef  UART2TxDMA_Handler; 
DMA_HandleTypeDef  UART6TxDMA_Handler; 
extern UART_HandleTypeDef huart4;
extern UART_HandleTypeDef g_uart_handle;
extern UART_HandleTypeDef UART2_Handler;
//DMAx的各通道配置
//这里的传输形式是固定的,这点要根据不同的情况来修改
//从存储器->外设模式/8位数据宽度/存储器增量模式
//DMA_Streamx:DMA数据流,DMA1_Stream0~7/DMA2_Stream0~7
//chx:DMA通道选择,@ref DMA_channel DMA_CHANNEL_0~DMA_CHANNEL_7
void MYDMA_Config(DMA_Stream_TypeDef *DMA_Streamx,u32 chx)
{ 	
	
        __HAL_RCC_DMA2_CLK_ENABLE();//DMA2时钟使能	

        __HAL_RCC_DMA1_CLK_ENABLE();//DMA1时钟使能 

    
    __HAL_LINKDMA(&UART1_Handler,hdmatx,UART1TxDMA_Handler);    //将DMA与USART1联系起来(发送DMA)
    
    //Tx DMA配置
    UART1TxDMA_Handler.Instance=DMA_Streamx;                            //数据流选择
    UART1TxDMA_Handler.Init.Channel=chx;                                //通道选择
    UART1TxDMA_Handler.Init.Direction=DMA_MEMORY_TO_PERIPH;             //存储器到外设
    UART1TxDMA_Handler.Init.PeriphInc=DMA_PINC_DISABLE;                 //外设非增量模式
    UART1TxDMA_Handler.Init.MemInc=DMA_MINC_ENABLE;                     //存储器增量模式
    UART1TxDMA_Handler.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;    //外设数据长度:8位
    UART1TxDMA_Handler.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE;       //存储器数据长度:8位
    UART1TxDMA_Handler.Init.Mode=DMA_NORMAL;                            //外设普通模式
    UART1TxDMA_Handler.Init.Priority=DMA_PRIORITY_MEDIUM;               //中等优先级
    UART1TxDMA_Handler.Init.FIFOMode=DMA_FIFOMODE_DISABLE;              
    UART1TxDMA_Handler.Init.FIFOThreshold=DMA_FIFO_THRESHOLD_FULL;      
    UART1TxDMA_Handler.Init.MemBurst=DMA_MBURST_SINGLE;                 //存储器突发单次传输
    UART1TxDMA_Handler.Init.PeriphBurst=DMA_PBURST_SINGLE;              //外设突发单次传输
    
    HAL_DMA_DeInit(&UART1TxDMA_Handler);   
    HAL_DMA_Init(&UART1TxDMA_Handler);
	
	__HAL_RCC_DMA2_CLK_ENABLE();
	  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 0, 0);
		HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);
} 
void DMAInit()
{
	   __HAL_RCC_DMA2_CLK_ENABLE();//DMA2时钟使能	

     __HAL_RCC_DMA1_CLK_ENABLE();//DMA1时钟使能 

    
    __HAL_LINKDMA(&huart4,hdmatx,UART4TxDMA_Handler);    //将DMA与USART1联系起来(发送DMA)
    
    //Tx DMA配置
    UART4TxDMA_Handler.Instance=DMA1_Stream4;                            //数据流选择
    UART4TxDMA_Handler.Init.Channel=DMA_CHANNEL_4;                                //通道选择
    UART4TxDMA_Handler.Init.Direction=DMA_MEMORY_TO_PERIPH;             //存储器到外设
    UART4TxDMA_Handler.Init.PeriphInc=DMA_PINC_DISABLE;                 //外设非增量模式
    UART4TxDMA_Handler.Init.MemInc=DMA_MINC_ENABLE;                     //存储器增量模式
    UART4TxDMA_Handler.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;    //外设数据长度:8位
    UART4TxDMA_Handler.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE;       //存储器数据长度:8位
    UART4TxDMA_Handler.Init.Mode=DMA_NORMAL;                            //外设普通模式
    UART4TxDMA_Handler.Init.Priority=DMA_PRIORITY_MEDIUM;               //中等优先级
    UART4TxDMA_Handler.Init.FIFOMode=DMA_FIFOMODE_DISABLE;              
    UART4TxDMA_Handler.Init.FIFOThreshold=DMA_FIFO_THRESHOLD_FULL;      
    UART4TxDMA_Handler.Init.MemBurst=DMA_MBURST_SINGLE;                 //存储器突发单次传输
    UART4TxDMA_Handler.Init.PeriphBurst=DMA_PBURST_SINGLE;              //外设突发单次传输
    
    HAL_DMA_DeInit(&UART4TxDMA_Handler);   
    HAL_DMA_Init(&UART4TxDMA_Handler);

	  HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 0, 0);
		HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);
		
		
		
//		    __HAL_LINKDMA(&UART2_Handler,hdmatx,UART2TxDMA_Handler);    //将DMA与USART1联系起来(发送DMA)
//    
//    //Tx DMA配置
//    UART2TxDMA_Handler.Instance=DMA1_Stream5;                            //数据流选择
//    UART2TxDMA_Handler.Init.Channel=DMA_CHANNEL_4;                                //通道选择
//    UART2TxDMA_Handler.Init.Direction=DMA_MEMORY_TO_PERIPH;             //存储器到外设
//    UART2TxDMA_Handler.Init.PeriphInc=DMA_PINC_DISABLE;                 //外设非增量模式
//    UART2TxDMA_Handler.Init.MemInc=DMA_MINC_ENABLE;                     //存储器增量模式
//    UART2TxDMA_Handler.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;    //外设数据长度:8位
//    UART2TxDMA_Handler.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE;       //存储器数据长度:8位
//    UART2TxDMA_Handler.Init.Mode=DMA_NORMAL;                            //外设普通模式
//    UART2TxDMA_Handler.Init.Priority=DMA_PRIORITY_MEDIUM;               //中等优先级
//    UART2TxDMA_Handler.Init.FIFOMode=DMA_FIFOMODE_DISABLE;              
//    UART2TxDMA_Handler.Init.FIFOThreshold=DMA_FIFO_THRESHOLD_FULL;      
//    UART2TxDMA_Handler.Init.MemBurst=DMA_MBURST_SINGLE;                 //存储器突发单次传输
//    UART2TxDMA_Handler.Init.PeriphBurst=DMA_PBURST_SINGLE;              //外设突发单次传输
//    
//    HAL_DMA_DeInit(&UART2TxDMA_Handler);   
//    HAL_DMA_Init(&UART2TxDMA_Handler);

//	  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
//		HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
		
		
		
//		    __HAL_LINKDMA(&g_uart_handle,hdmatx,UART6TxDMA_Handler);    //将DMA与USART1联系起来(发送DMA)
//    
//    //Tx DMA配置
//    UART6TxDMA_Handler.Instance=DMA2_Stream6;                            //数据流选择
//    UART6TxDMA_Handler.Init.Channel=DMA_CHANNEL_5;                                //通道选择
//    UART6TxDMA_Handler.Init.Direction=DMA_MEMORY_TO_PERIPH;             //存储器到外设
//    UART6TxDMA_Handler.Init.PeriphInc=DMA_PINC_DISABLE;                 //外设非增量模式
//    UART6TxDMA_Handler.Init.MemInc=DMA_MINC_ENABLE;                     //存储器增量模式
//    UART6TxDMA_Handler.Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;    //外设数据长度:8位
//    UART6TxDMA_Handler.Init.MemDataAlignment=DMA_MDATAALIGN_BYTE;       //存储器数据长度:8位
//    UART6TxDMA_Handler.Init.Mode=DMA_NORMAL;                            //外设普通模式
//    UART6TxDMA_Handler.Init.Priority=DMA_PRIORITY_MEDIUM;               //中等优先级
//    UART6TxDMA_Handler.Init.FIFOMode=DMA_FIFOMODE_DISABLE;              
//    UART6TxDMA_Handler.Init.FIFOThreshold=DMA_FIFO_THRESHOLD_FULL;      
//    UART6TxDMA_Handler.Init.MemBurst=DMA_MBURST_SINGLE;                 //存储器突发单次传输
//    UART6TxDMA_Handler.Init.PeriphBurst=DMA_PBURST_SINGLE;              //外设突发单次传输
//    
//    HAL_DMA_DeInit(&UART6TxDMA_Handler);   
//    HAL_DMA_Init(&UART6TxDMA_Handler);

//	  HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, 0, 0);
//		HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);
}

//开启一次DMA传输
//huart:串口句柄
//pData：传输的数据指针
//Size:传输的数据量
void MYDMA_USART_Transmit(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
			huart->State = HAL_UART_STATE_READY;
		 UART1TxDMA_Handler.State = HAL_DMA_STATE_READY;
		 __HAL_UNLOCK(&UART1TxDMA_Handler);
    HAL_DMA_Start(huart->hdmatx, (u32)pData, (uint32_t)&huart->Instance->DR, Size);//开启DMA传输
    
    huart->Instance->CR3 |= USART_CR3_DMAT;//使能串口DMA发送
}	  

 
/**
  * @brief This function handles DMA2 stream7 global interrupt.
  */
//void DMA2_Stream7_IRQHandler(void)
//{
//  /* USER CODE BEGIN DMA2_Stream7_IRQn 0 */

//  /* USER CODE END DMA2_Stream7_IRQn 0 */
//  HAL_DMA_IRQHandler(&UART1TxDMA_Handler);
//  /* USER CODE BEGIN DMA2_Stream7_IRQn 1 */

//  /* USER CODE END DMA2_Stream7_IRQn 1 */
//}
/**
  * @brief This function handles DMA2 stream7 global interrupt.
  */
void DMA1_Stream4_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream7_IRQn 0 */

  /* USER CODE END DMA2_Stream7_IRQn 0 */
  HAL_DMA_IRQHandler(&UART4TxDMA_Handler);
  /* USER CODE BEGIN DMA2_Stream7_IRQn 1 */

  /* USER CODE END DMA2_Stream7_IRQn 1 */
}

//void DMA1_Stream5_IRQHandler(void)
//{
//  /* USER CODE BEGIN DMA2_Stream7_IRQn 0 */

//  /* USER CODE END DMA2_Stream7_IRQn 0 */
//  HAL_DMA_IRQHandler(&UART2TxDMA_Handler);
//  /* USER CODE BEGIN DMA2_Stream7_IRQn 1 */

//  /* USER CODE END DMA2_Stream7_IRQn 1 */
//}
//void DMA2_Stream6_IRQHandler(void)
//{
//  /* USER CODE BEGIN DMA2_Stream7_IRQn 0 */

//  /* USER CODE END DMA2_Stream7_IRQn 0 */
//  HAL_DMA_IRQHandler(&UART6TxDMA_Handler);
//  /* USER CODE BEGIN DMA2_Stream7_IRQn 1 */

//  /* USER CODE END DMA2_Stream7_IRQn 1 */
//}
// 重写发送完成回调函数（中断中执行）
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  // 确认是 USART1 触发的中断（多 UART 时必须区分）
  if (huart->Instance == UART4) {
			//PBout(2)=0;
  }
}