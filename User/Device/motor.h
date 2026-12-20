/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : motor.c
  * @brief          : motor interfaces functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : to be tested
  ******************************************************************************
  */
/* USER CODE END Header */


/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef DEVICE_MOTOR_H
#define DEVICE_MOTOR_H


/* Includes ------------------------------------------------------------------*/
#include "config.h"
#include "stm32f4xx.h"
#include "main.h"
#include "pid.h"
#include "bsp_can.h"

/* Exported types ------------------------------------------------------------*/

#define SHOOT_FRICTION_MOTOR_NUM 3U /* 三路摩擦轮。 */
#define C610_MOTOR_NUM 4U           /* 三路摩擦轮加一路拨弹。 */
#define DM_MOTOR_STATE_DISABLED 0U
#define DM_MOTOR_STATE_ENABLED  1U
#define PITCH_MOTOR_FEEDBACK_TIMEOUT_MS 100U

/**
 * @brief typedef enum that contains the usage for DJI Motor.
 */
typedef enum{
	Left_Momentum,
	Right_Momentum,
	Yaw,
  DJI_MOTOR_USAGE_NUM,
}DJI_MOTOR_USAGE_e;

/**
 * @brief typedef enum that contains the Frame Identifier for DJI Motor Device.
 */
typedef enum
{
  DJI_TxFrame_HIGH = 0x1ffU,
  DJI_TxFrame_LOW = 0x200U,
  DJI_RxFrame_MIDDLE = 0x204U,
  DJI_MotorFrameId_NUM,
}DJI_MotorFrameId_e;


/**
 * @brief typedef enum that contains the Error status for Motor Device.
 */
typedef enum
{
  MOTOR_ERROR_NONE = 0x00U,   /*!< no error */
  MOTOR_CAN_OFFLINE = 0x01U,    /*!< CAN transfer failed */
  MOTOR_OVER_TEMPERATURE = 0x02U,   /*!< abnormal motor temperature */
}Motor_Status_e;

/**
 * @brief typedef enum that contains the type of DJI Motor Device.
 */
typedef enum{
    DJI_GM6020,
    DJI_M3508,
    DJI_M2006,
    DJI_MOTOR_TYPE_NUM,
}DJI_Motor_Type_e;

/**
 * @brief typedef structure that contains the information for the Motor Error handler.
 */
typedef struct 
{
  uint16_t ErrorCount;    /*!< Error status judgment count */
  Motor_Status_e Status;   /*!< Error status */
}DJI_Motor_ErrorrHandler_Typedef;

/**
 * @brief  typedef enum that control mode the type of DMMotor Device..
 */
typedef enum
{
  MIT,
	POSITION_VELOCITY,
	VELOCITY,
}DM_Motor_Control_Mode_Type_e;

typedef enum{

  Motor_Enable,
  Motor_Disable,
  Motor_Save_Zero_Position,
  DM_Motor_CMD_Type_Num,

}DM_Motor_CMD_Type_e;

/**
 * @brief typedef structure that contains the information for the Motor CAN Transfer.
 */
typedef struct
{
  uint32_t TxStdId;   /*!< Specifies CAN transfer identifier */
  uint32_t RxStdId;   /*!< Specifies CAN transfer identifier */
  uint8_t FrameIndex;   /* index for motor transmit frame */
}Motor_CANFrameInfo_typedef;

/**
 * @brief typedef structure that contains the General information for the Motor Device.
 */
typedef struct 
{
  bool Initlized; /* 反馈初始化标志，由接收路径维护；不能单独代表当前在线。 */

  int16_t  Current; /* 电调反馈电流原始计数，不是 A，换算须按电调协议。 */
  int16_t  Velocity; /* DJI 转子转速，RPM，未除以减速比。 */
  int16_t  Encoder; /* DJI 单圈编码器计数，0~8191。 */
  int16_t  Last_Encoder; /* 上一帧编码器计数，用于计算跨圈增量。 */
  float    Angle; /* DJI 按减速比换算的输出轴角度，deg。 */
  uint8_t  Temperature; /* 电机温度，°C。 */
  uint32_t last_update_ms; /*!< 最近一次收到反馈的时刻（HAL_GetTick）。 */
}DJI_Motor_GeneralInfo_Typedef;

/**
 * @brief typedef structure that contains the Param_Range for the DM_Motor .
 */
typedef struct 
{

  float  P_MAX; /* 达妙协议位置量程正端，rad；须与驱动器一致，不是机械限位。 */
	float  V_MAX; /* 达妙协议速度量程正端，rad/s；须与驱动器一致。 */
	float  T_MAX; /* 达妙协议力矩量程正端，N·m；不是应用层力矩上限。 */

}DM_Motor_Param_Range_Typedef;

/**
 * @brief typedef structure that contains the raw feedback integers for the DM Motor .
 */
typedef struct
{
  uint16_t Position; /* 达妙位置反馈原始计数，0~65535。 */
  uint16_t Velocity; /* 达妙速度反馈原始计数，0~4095；换算后才是 rad/s。 */
  uint16_t Torque;   /*!< 原始力矩，0~4095 */
}DM_Motor_Raw_Typedef;

/**
 * @brief typedef structure that contains the information for the DJI Motor Device.
 */
typedef struct
{
  bool Initlized; /* 反馈初始化标志，由接收路径维护；不能单独代表当前在线。 */
  uint8_t  State; /* 驱动器状态/故障码，反馈已到达不代表驱动器已使能。 */
  DM_Motor_Raw_Typedef Raw; /*!< 原始反馈整数 */
  uint32_t feedback_count; /*!< 有效反馈帧计数，用于到位确认。 */
  uint32_t last_update_ms; /*!< 最近反馈时刻，仅供诊断。 */
	float  Position_Rad; /* 解码的达妙电机位置，rad；机械限位还需扣参考角并回绕。 */
  float  Velocity_RadPS; /* 解码的达妙电机角速度，rad/s。 */
  float  Torque_Nm; /* 驱动器反馈力矩，N·m，与控制器发送的目标力矩不同。 */
  float  Temperature_MOS; /* 驱动功率管温度，°C。 */
	float  Temperature_Rotor; /* 电机转子温度，°C。 */
  float  Angle; /* 模板保留字段，当前达妙反馈位置使用 Position_Rad。 */
}DM_Motor_GeneralInfo_Typedef;

/**
 * @brief typedef structure that contains the information for the Damiao Motor Device.
 */
typedef struct
{
	DJI_Motor_Type_e Type;   /*!< Type of Motor */
  Motor_CANFrameInfo_typedef CANFrame;    /*!< information for the CAN Transfer */
	DJI_Motor_GeneralInfo_Typedef Data;   /*!< information for the Motor Device */
	DJI_Motor_ErrorrHandler_Typedef ERRORHandler;   /*!< information for the Motor Error */
}DJI_Motor_Info_Typedef;

/**
 * @brief typedef structure that contains the information for the DJI Motor Device.
 */
typedef struct
{
  DM_Motor_Control_Mode_Type_e	Control_Mode;
  Motor_CANFrameInfo_typedef CANFrame;    /*!< information for the CAN Transfer */
	DM_Motor_Param_Range_Typedef Param_Range;
	DM_Motor_GeneralInfo_Typedef Data;   /*!< information for the Motor Device */
}DM_Motor_Info_Typedef;

typedef struct
{
  float Position; /* MIT 目标位置，rad，与电机反馈位置使用同一零点。 */
	float Velocity; /* MIT 目标速度，rad/s。 */
	float KP; /* MIT 位置增益，N·m/rad。 */
	float KD; /* MIT 速度阻尼，N·m/(rad/s)。 */
	float Torque; /* MIT 前馈力矩，N·m。 */
	float Angle; /* 模板保留字段，MIT 位置指令使用 Position。 */
}DM_Motor_Contorl_Info_Typedef;

extern DM_Motor_Info_Typedef DM_Yaw_Motor , DM_Pitch_Motor , DM_Fold_Motor;

extern DJI_Motor_Info_Typedef Shoot_Friction_Motor[SHOOT_FRICTION_MOTOR_NUM];
extern DJI_Motor_Info_Typedef Shoot_Feeder_Motor;

typedef struct
{
    uint8_t state;
    bool received;
    bool fresh;
    bool ready;
} DmMotorFeedbackStatus;

/* 2026-12-14 原子读取达妙（DM）驱动反馈，控制与发送共用同一就绪判据。 */
static inline DmMotorFeedbackStatus dm_motor_feedback_snapshot(const DM_Motor_Info_Typedef *motor, uint32_t timeout_ms)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    DmMotorFeedbackStatus status = {
        .state = motor->Data.State,
        .received = motor->Data.feedback_count != 0U,
    };
    const uint32_t updated_ms = motor->Data.last_update_ms;
    __set_PRIMASK(key);
    status.fresh = status.received && (uint32_t)(HAL_GetTick() - updated_ms) < timeout_ms;
    status.ready = status.fresh && status.state == DM_MOTOR_STATE_ENABLED;
    return status;
}

/* Exported functions prototypes ---------------------------------------------*/
/**
  * @brief  Update the DJI motor Information
  */
extern void DJI_Motor_Info_Update(uint32_t *StdId, uint8_t *Rx_Buf,DJI_Motor_Info_Typedef *DJI_Motor);

extern void DM_Motor_Info_Update(uint32_t *StdId,uint8_t *Rx_Buf,DM_Motor_Info_Typedef *DM_Motor);

extern void DM_Motor_Command(CAN_TxFrame_TypeDef *CAN_TxFrame,DM_Motor_Info_Typedef *DM_Motor , uint8_t CMD);
void DM_Motor_Request_Status(CAN_TxFrame_TypeDef *frame, const DM_Motor_Info_Typedef *motor);

extern void DM_Motor_CAN_TxMessage(CAN_TxFrame_TypeDef *CAN_TxFrame,DM_Motor_Info_Typedef *DM_Motor,float Postion, float Velocity, float KP, float KD, float Torque);

/* 返回 DM 电机位置相对零点 Zero_Rad 的连续角，单位 rad，跨 ±P_MAX 时回绕补齐。 */
extern float DM_Motor_Position_From_Zero(const DM_Motor_Info_Typedef *DM_Motor, float Zero_Rad);

#endif //DEVICE_MOTOR_H
