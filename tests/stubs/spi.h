#pragma once
#include <stdint.h>
typedef struct { int dummy; } SPI_HandleTypeDef;
extern SPI_HandleTypeDef hspi1;
#define HAL_OK 0
#define HAL_ERROR 1
int HAL_SPI_TransmitReceive(SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t, uint32_t);
