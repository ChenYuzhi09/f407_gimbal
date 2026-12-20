#pragma once
#include "stm32f4xx.h"
extern CAN_HandleTypeDef hcan1,hcan2;
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *hcan);
