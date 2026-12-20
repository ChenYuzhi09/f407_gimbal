/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : can_task.h
  * @brief          : CAN task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */


/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CAN_TASK_H
#define CAN_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include <stdbool.h>
#include "../board_can_protocol.h"

typedef enum
{
    PITCH_OUTPUT_MODE_OFF,         /* 操作者关闭 Pitch，发送零力矩。 */
    PITCH_OUTPUT_ENABLE_REQUESTED, /* 已请求电机使能，等待驱动器就绪。 */
    PITCH_OUTPUT_FEEDBACK_STALE,   /* 电机反馈未到达或已超时。 */
    PITCH_OUTPUT_MOTOR_NOT_READY,  /* 已有反馈，但驱动器状态尚未就绪。 */
    PITCH_OUTPUT_WAIT_RELOCK,      /* 等待控制任务锁定重连目标角。 */
    PITCH_OUTPUT_READY,            /* 本周期可以发送正常控制力矩。 */
} PitchOutputStatus;

/* 本周期 Pitch 的发送判断，供调试器读取。 */
extern volatile PitchOutputStatus pitch_output_status;

void can_task(void *argument);
/* CAN1 标准数据帧通过长度校验后，由应用分发板间报文。 */
void can1_dispatch_rx(uint32_t identifier, const uint8_t data[BOARD_CAN_FRAME_SIZE]);
extern volatile uint32_t fold_tx_failed; /* 折叠轴 CAN 发送失败累计数，供诊断。 */

#endif // CAN_TASK_H
