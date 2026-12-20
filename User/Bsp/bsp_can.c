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

/* Includes ------------------------------------------------------------------*/
#include "bsp_can.h"
#include "can.h"
#include "main.h"
#include "motor.h"
#include "remote_control.h"
#include "cmsis_os.h"
#include "can_task.h"

/* Private variables ---------------------------------------------------------*/
volatile CanDiagnostics can_diagnostics[2];

CAN_RxFrame_TypeDef CAN1_RxFrame;
CAN_RxFrame_TypeDef CAN2_RxFrame;

CAN_TxFrame_TypeDef Pitch_TxFrame ={
		.hcan = &hcan1,
		.header.StdId=0x02,
		.header.IDE=CAN_ID_STD,
		.header.RTR=CAN_RTR_DATA,
		.header.DLC=8,
};
CAN_TxFrame_TypeDef Yaw_TxFrame ={
 		.hcan = &hcan1,
		.header.StdId=0x01,
		.header.IDE=CAN_ID_STD,
		.header.RTR=CAN_RTR_DATA,
		.header.DLC=8,
};
/**
  * @brief  Configures the CAN Filter.
  * @param  None
  * @retval None
  */

 void BSP_CAN_Init(void)
{
  CAN_FilterTypeDef CAN1_FilterConfig = {0};

  /* Update the CAN1 filter Conifguration */
  CAN1_FilterConfig.FilterActivation = ENABLE;
  CAN1_FilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
  CAN1_FilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
  CAN1_FilterConfig.FilterIdHigh = 0x0000;
  CAN1_FilterConfig.FilterIdLow = 0x0000;
  CAN1_FilterConfig.FilterMaskIdHigh = 0x0000;
  CAN1_FilterConfig.FilterMaskIdLow = 0x0000;
  CAN1_FilterConfig.FilterBank = 0;
  CAN1_FilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
  CAN1_FilterConfig.SlaveStartFilterBank = 14;

  /* configures the CAN1 filter */
  if(HAL_CAN_ConfigFilter(&hcan1, &CAN1_FilterConfig) != HAL_OK)
  {	
      Error_Handler();
  }

  /* Start the CAN1 module. */
  HAL_CAN_Start(&hcan1);

  /* Enable CAN1 FIFO0 interrupts */
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

  /* Update the CAN2 filter Conifguration */
	
	CAN_FilterTypeDef CAN2_FilterConfig = {0};
	CAN2_FilterConfig.FilterActivation = ENABLE;
  CAN2_FilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
  CAN2_FilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
  CAN2_FilterConfig.FilterIdHigh = 0x0000;
  CAN2_FilterConfig.FilterIdLow = 0x0000;
  CAN2_FilterConfig.FilterMaskIdHigh = 0x0000;
  CAN2_FilterConfig.FilterMaskIdLow = 0x0000;
  CAN2_FilterConfig.FilterBank = 14;
  CAN2_FilterConfig.FilterFIFOAssignment = CAN_RX_FIFO1;
  CAN2_FilterConfig.SlaveStartFilterBank = 14;
	


  /* configures the CAN2 filter */
  if(HAL_CAN_ConfigFilter(&hcan2, &CAN2_FilterConfig) != HAL_OK)
  {	
      Error_Handler();
  }

  /* Start the CAN2 module. */
  HAL_CAN_Start(&hcan2);

  /* CAN2 的接收过滤器将报文送入 FIFO1。 */
  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);

}

//------------------------------------------------------------------------------

/**
  * @brief 将一帧提交到 CAN 发送邮箱，并记录是否入队成功。
  * @param TxHeader 待发送帧，包含总线句柄、报文头和数据。
  * @retval None
  */

void USER_CAN_TxMessage(CAN_TxFrame_TypeDef *TxHeader)
{
	static uint32_t TxMailbox = 0;
	volatile CanDiagnostics *diagnostics = &can_diagnostics[TxHeader->hcan == &hcan2];
    if (HAL_CAN_AddTxMessage(TxHeader->hcan, &TxHeader->header, TxHeader->Data, &TxMailbox) == HAL_OK)
        ++diagnostics->tx_queued;
    else
        ++diagnostics->tx_failed;
}
/**
  * @brief 按标准 ID 分发 CAN1 FIFO0 收到的电机反馈和板间报文。
  * @param StdId 标准报文 ID。
  * @param Data CAN 数据区。
  * @retval None
  */
static void CAN1_RxFifo0RxHandler(uint32_t *StdId,uint8_t Data[8])
{
    if (*StdId == DM_Yaw_Motor.CANFrame.RxStdId)
    {
        DM_Motor_Info_Update(StdId, Data, &DM_Yaw_Motor);
    }
    else if (*StdId == DM_Pitch_Motor.CANFrame.RxStdId)
    {
        DM_Motor_Info_Update(StdId, Data, &DM_Pitch_Motor);
    }
    else if (*StdId == DM_Fold_Motor.CANFrame.RxStdId)
    {
        DM_Motor_Info_Update(StdId, Data, &DM_Fold_Motor);
    }
    else
    {
        can1_dispatch_rx(*StdId, Data);
    }
}
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------

/**
  * @brief  Rx FIFO 0 message pending callback.
  * @param  hcan pointer to a CAN_HandleTypeDef structure that contains
  *         the configuration information for the specified CAN.
  * @retval None
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  /* Get an CAN frame from the Rx FIFO zone into the message RAM. */
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &CAN1_RxFrame.header,CAN1_RxFrame.Data) != HAL_OK) return;
  if (CAN1_RxFrame.header.IDE != CAN_ID_STD ||
      CAN1_RxFrame.header.RTR != CAN_RTR_DATA || CAN1_RxFrame.header.DLC != 8) return;

  /* judge the instance of receive frame data */
  CAN1_RxFifo0RxHandler(&CAN1_RxFrame.header.StdId,CAN1_RxFrame.Data);
  

}
//------------------------------------------------------------------------------
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  if (hcan != &hcan2) return;
  /* Get an CAN frame from the Rx FIFO zone into the message RAM. */
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &CAN2_RxFrame.header, CAN2_RxFrame.Data) != HAL_OK) return;
  if (CAN2_RxFrame.header.IDE != CAN_ID_STD ||
      CAN2_RxFrame.header.RTR != CAN_RTR_DATA || CAN2_RxFrame.header.DLC != 8) return;

  /* 2026-11-23 CAN2 反馈按 ID 分发给三路摩擦轮和拨弹。 */
  for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
  {
      DJI_Motor_Info_Update(&CAN2_RxFrame.header.StdId, CAN2_RxFrame.Data, &Shoot_Friction_Motor[i]);
  }
  DJI_Motor_Info_Update(&CAN2_RxFrame.header.StdId, CAN2_RxFrame.Data, &Shoot_Feeder_Motor);
}
