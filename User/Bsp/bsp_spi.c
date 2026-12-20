/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_spi.c
  * @brief          : bsp spi functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : none
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "bsp_spi.h"

#include "spi.h"

static bool spi_ok;
void bmi088_spi_begin(void) { spi_ok = true; }
bool bmi088_spi_ok(void) { return spi_ok; }

/**
  * @brief 通过 SPI1 向 BMI088 发送一个字节，同时读取一个字节。
  * @param txdata 待发送的字节。
  * @retval 接收字节。事务状态由 bmi088_spi_ok() 提供。
  */
uint8_t BMI088_Read_Write_Byte(uint8_t txdata)
{
    uint8_t rxdata = 0;

		if (!spi_ok) return 0;
        if (HAL_SPI_TransmitReceive(&hspi1, &txdata, &rxdata, 1, 2) != HAL_OK)
            spi_ok = false;

    return rxdata;
}
//------------------------------------------------------------------------------



