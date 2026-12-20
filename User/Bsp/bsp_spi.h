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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef BSP_SPI_H
#define BSP_SPI_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include <stdbool.h>
void bmi088_spi_begin(void);
bool bmi088_spi_ok(void);


/* Exported functions prototypes ---------------------------------------------*/
/**
  * @brief 通过 SPI1 收发一个字节，事务状态见 bmi088_spi_ok()。
  */
extern uint8_t BMI088_Read_Write_Byte(uint8_t txdata);

#endif //BSP_SPI_H
