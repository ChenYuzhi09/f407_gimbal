/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_can.c
  * @brief          : bsp can functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to enable the can filter
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef BSP_CAN_H
#define BSP_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include <stdbool.h>
#include "stm32f4xx.h"
#include "math.h"
/* Exported types ------------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/
typedef struct {
		CAN_HandleTypeDef *hcan; /* 接收控制器句柄，区分 CAN1/CAN2。 */
    CAN_RxHeaderTypeDef header; /* 标识符、帧类型和 DLC，分发前须检查。 */
    uint8_t 			Data[8]; /* 本帧原始负载，由设备/应用协议解码。 */
} CAN_RxFrame_TypeDef;

typedef struct {
		CAN_HandleTypeDef *hcan; /* 发送控制器句柄，须与设备实际接线一致。 */
    CAN_TxHeaderTypeDef header; /* 标识符、帧类型和 DLC。 */
    uint8_t				Data[8]; /* 待发协议字节，不是结构体内存直接拷贝。 */
}CAN_TxFrame_TypeDef;

extern CAN_TxFrame_TypeDef Pitch_TxFrame, Yaw_TxFrame;

/**
  * @brief  Configures the CAN Filter.
  */
extern void BSP_CAN_Init(void);
typedef struct {
    uint32_t tx_queued; /* HAL 成功入邮箱的次数，不代表已发送或对端已执行。 */
    uint32_t tx_failed; /* HAL 入邮箱失败累计数。 */
} CanDiagnostics;

extern volatile CanDiagnostics can_diagnostics[2]; /* 下标 0/1 对应 CAN1/CAN2。 */

/**
  * @brief  USER function to transmit the Specifies message.
  */
extern void USER_CAN_TxMessage(CAN_TxFrame_TypeDef *TxHeader);

#endif //BSP_CAN_H

