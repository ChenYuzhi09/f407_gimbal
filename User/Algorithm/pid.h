/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : pid.c
  * @brief          : pid functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROLLER_PID_H
#define CONTROLLER_PID_H

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include "lpf.h"
/* Exported defines -----------------------------------------------------------*/
/**
 * @brief macro definition of the VAL_LIMIT that restricts the value of the specified variable.
 * @param x: the specified variable
 * @param min: the minimum value of the specified variable
 * @param max: the maximum value of the specified variable
 * @retval none
 */
#define VAL_LIMIT(x,min,max)  do{ \
                                    if ((x) > (max)) {(x) = (max);} \
                                    else if ((x) < (min)) {(x) = (min);} \
                                }while(0U)

/**
 * @brief macro definition of the number of pid parameters
*/
#ifndef PID_PARAMETER_NUM 
#define PID_PARAMETER_NUM 7							
#endif

/* Exported types ------------------------------------------------------------*/
/**
 * @brief typedef enum that contains the Error status for the pid controller.
 */
typedef enum
{
    PID_ERROR_NONE = 0x00U,        /*!< No error */
    PID_FAILED_INIT = 0x01U,        /*!< Initialization failed */
		PID_CALC_NANINF = 0x02U,      /*!< Not-a-number (NaN) or infinity is generated */
    PID_Status_NUM,
}PID_Status_e;

/**
 * @brief typedef enum that contains the type for the pid controller.
 */
typedef enum
{
		PID_Type_None = 0x00U,         /*!< 无 */
		PID_POSITION = 0x01U,          /*!< 位置式PID */
		PID_VELOCITY = 0x02U,          /*!< 增量式PID  */
    PID_TYPE_NUM,
}PID_Type_e;

/**
 * @brief typedef structure that contains the information for the pid Error handler.
 */
typedef struct
{
    uint16_t ErrorCount;    /*!< Error status judgment count */
    PID_Status_e Status;    /*!< Error Status */
}PID_ErrorHandler_Typedef;

/**
 * @brief typedef structure that contains the parameters for the pid controller.
 */
typedef struct
{
    float kp; /* 比例系数；输出单位/误差单位，由所用控制环决定。 */
    float ki; /* 每次调用的积分系数；内部累加误差，不额外乘 dt。 */
    float kd; /* 每次调用的差分系数；内部取相邻误差差，不额外除 dt。 */
    float alpha; /* 微分项一阶低通系数；仅在 0 < alpha < 1 时启用。 */
		float deadband; /* 误差死区；小于此值时保留上次输出及积分。 */
    float limit_integral; /* 位置式误差累加值的绝对上限；积分力矩/速度上限还须乘 Ki。 */
    float limit_output; /* 本 PID 输出的绝对上限；前馈求和后的总限幅由应用层处理。 */
    bool anti_windup; /* 默认关闭；只识别本 PID 的输出饱和，不识别外部前馈或编码器限位。 */
}PID_Parameter_Typedef;

/**
 * @brief typedef structure that contains the information for the pid controller.
 */
typedef struct _PID_TypeDef
{
		PID_Type_e Type;    //PID类型 位置式or增量式 通常使用位置式
	
		float Target;       //目标值
		float Measure;      //实际值
	
    float Err[3]; /* 误差 = 目标 - 反馈；[0] 本拍，[1] 上拍，[2] 上上拍。 */
		float Integral; /* 位置式累计误差，未乘 Ki；Ki 为 0 时清零。 */
    float Pout; /* 比例项；位置式为 Kp × 当前误差。 */
    float Iout; /* 积分项；位置式为 Ki × 累计误差。 */
    float Dout; /* 微分项；位置式为 Kd × 相邻误差差，可经过低通。 */
    float Output; /* 本 PID 限幅后的输出；位置式为 P/I/D 求和，增量式为累加结果。 */
	
	  LowPassFilter1p_Info_TypeDef Dout_LPF; //微分输出的一阶滤波器
	
		PID_Parameter_Typedef param;            //PID参数结构体
    PID_ErrorHandler_Typedef ERRORHandler;  //PID错误处理结构体

    /**
     * @brief 初始化PID参数的函数指针，将PID参数装载至PID参数结构体中。
     * @param PID: 指向_pid_TypeDef结构的指针，包含PID控制器的信息。
     * @param param: 指向PID参数的浮点型指针，包含PID参数。
     * @retval PID错误状态 返回PID是否初始化成功。
     */
    PID_Status_e (*PID_Param_Init)(struct _PID_TypeDef *PID,float *param);

    /**
     * @brief 清除pid计算函数的简短指针。
     * @param PID:指向_pid_TypeDef结构的指针，包含PID控制器的信息。
     * @retval 无.
     */
		void (*PID_Calc_Clear)(struct _PID_TypeDef *PID);
				
}PID_Info_TypeDef;


/* 固定周期离散 PID：积分累加误差，微分使用相邻误差差值；增益与调用周期有关。
 * anti_windup 仅作用于位置式，旧七参数数组初始化时默认关闭。
 * 数值异常当周期返回零并记录状态，不代表电机失能。
 */
/* Exported functions prototypes ---------------------------------------------*/
/**
 * @brief 初始化PID控制器.
 */
extern void PID_Init(PID_Info_TypeDef *Pid,PID_Type_e type,float para[PID_PARAMETER_NUM]);
void PID_InitWithParam(PID_Info_TypeDef *pid, PID_Type_e type, const PID_Parameter_Typedef *param);
void PID_Reset(PID_Info_TypeDef *pid);
/**
  * @brief  计算PID
  */
extern float PID_Calculate(PID_Info_TypeDef *PID, float Target,float Measure);

#endif //CONTROLLER_PID_H


