/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_uart.c
  * @brief          : bsp uart functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : none
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "bsp_uart.h"
#include "usart.h"
#include "remote_control.h"
#include "image_transmission.h"

/* Private variables ---------------------------------------------------------*/
volatile bool dr16_uart_config_valid;
static uint8_t image_rx_dma[128];
static uint16_t image_rx_position;


void Usart_Justfloat_Transmit(float SendValue1,float SendValue2,float SendValue3){

			static  uint8_t Tx_Buf[16];

			uint8_t *SendValue1_Pointer,*SendValue2_Pointer,*SendValue3_Pointer;

			SendValue1_Pointer = (uint8_t *)&SendValue1;
			SendValue2_Pointer = (uint8_t *)&SendValue2;
			SendValue3_Pointer = (uint8_t *)&SendValue3;


			Tx_Buf[0] =  *SendValue1_Pointer;
			Tx_Buf[1] =  *(SendValue1_Pointer + 1);
			Tx_Buf[2] =  *(SendValue1_Pointer + 2);
			Tx_Buf[3] =  *(SendValue1_Pointer + 3);
			Tx_Buf[4] =  *SendValue2_Pointer;
			Tx_Buf[5] =  *(SendValue2_Pointer + 1);
			Tx_Buf[6] =  *(SendValue2_Pointer + 2);
			Tx_Buf[7] =  *(SendValue2_Pointer + 3);
			Tx_Buf[8] =  *SendValue3_Pointer;
			Tx_Buf[9] =  *(SendValue3_Pointer + 1);
			Tx_Buf[10] = *(SendValue3_Pointer + 2);
			Tx_Buf[11] = *(SendValue3_Pointer + 3);
			Tx_Buf[12] =  0x00;
			Tx_Buf[13] =  0x00;
			Tx_Buf[14] =  0x80;
			Tx_Buf[15] =  0x7F;
			HAL_UART_Transmit_DMA(&huart1,Tx_Buf,sizeof(Tx_Buf));
	
}

/* 2026-12-07 从缓冲起点启动 USART6 环形接收，丢弃重启前的半帧。 */
static void image_uart_rx_start(void)
{
    image_rx_position = 0U;
    image_transmission_rx_reset();
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart6, image_rx_dma, sizeof(image_rx_dma)) != HAL_OK)
    {
        Error_Handler();
    }
}

void BSP_USART_Init(void)
{
    image_uart_rx_start();

    remote_dr16_rx_reset();
    dr16_uart_config_valid = huart3.Init.BaudRate == 100000U &&
        huart3.Init.WordLength == UART_WORDLENGTH_9B && huart3.Init.Parity == UART_PARITY_EVEN &&
        huart3.Init.StopBits == UART_STOPBITS_1;
    /* Keep DR16 offline until the CubeMX candidate has actually been generated. */
    if (dr16_uart_config_valid &&
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, &SBUS_MultiRx_Buf[0][0], sizeof(SBUS_MultiRx_Buf)) != HAL_OK)
    {
        Error_Handler();
    }
}

/* 2026-12-07 把 USART6 环形 DMA 本次新增的字节交给图传分帧。 */
static void image_uart_rx_event(uint16_t position)
{
    if (position < image_rx_position)
    {
        image_transmission_rx_feed(&image_rx_dma[image_rx_position],
                                   sizeof(image_rx_dma) - image_rx_position);
        image_rx_position = 0U;
    }
    if (position > image_rx_position)
    {
        image_transmission_rx_feed(&image_rx_dma[image_rx_position], position - image_rx_position);
        image_rx_position = position;
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart == &huart3)
    {
        remote_dr16_rx_event(size, HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_IDLE);
    }
    else if (huart == &huart6)
    {
        image_uart_rx_event(size);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart3 && dr16_uart_config_valid)
    {
        (void) HAL_UART_AbortReceive(huart);
        remote_dr16_rx_reset();
        if (HAL_UARTEx_ReceiveToIdle_DMA(huart, &SBUS_MultiRx_Buf[0][0], sizeof(SBUS_MultiRx_Buf)) != HAL_OK)
        {
            Error_Handler();
        }
    }
    else if (huart == &huart6)
    {
        (void) HAL_UART_AbortReceive(huart);
        image_uart_rx_start();
    }
}
