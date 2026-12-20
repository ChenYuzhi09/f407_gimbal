#pragma once
#include <stdint.h>
typedef struct { int dummy; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId, IDE, RTR, DLC; } CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
typedef struct {
 uint32_t FilterActivation,FilterMode,FilterScale,FilterIdHigh,FilterIdLow,FilterMaskIdHigh,FilterMaskIdLow,FilterBank,FilterFIFOAssignment,SlaveStartFilterBank;
} CAN_FilterTypeDef;
#define CAN_ID_STD 0
#define CAN_RTR_DATA 0
#define CAN_RX_FIFO0 0
#define CAN_RX_FIFO1 1
#define CAN_FILTERMODE_IDMASK 0
#define CAN_FILTERSCALE_32BIT 0
#define CAN_IT_RX_FIFO0_MSG_PENDING 0
#define CAN_IT_RX_FIFO1_MSG_PENDING 1
#define ENABLE 1
#define HAL_OK 0
#define HAL_ERROR 1
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *,CAN_FilterTypeDef *);
int HAL_CAN_Start(CAN_HandleTypeDef *);
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef *,uint32_t);
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *,CAN_TxHeaderTypeDef *,uint8_t *,uint32_t *);
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *,uint32_t,CAN_RxHeaderTypeDef *,uint8_t *);
uint32_t HAL_GetTick(void);
void Error_Handler(void);
