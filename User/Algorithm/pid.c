/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : PID.c
  * @brief          : PID functions 
  * @author         : GrassFan Wang
  * @date           : 2024/12/29
  * @version        : v1.1
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "pid.h"
#include <math.h>
#include <string.h>

/* Includes ------------------------------------------------------------------*/

/* 2026-11-21 装载命名的比例、积分、微分（PID）参数并初始化滤波器。 */
static PID_Status_e PID_ApplyParam(PID_Info_TypeDef *PID, const PID_Parameter_Typedef *param)
{
    if ((PID->Type != PID_POSITION && PID->Type != PID_VELOCITY) || param == NULL)
    {
        return PID_FAILED_INIT;
    }

    if (!isfinite(param->kp) || !isfinite(param->ki) || !isfinite(param->kd) ||
        !isfinite(param->alpha) || !isfinite(param->deadband) ||
        !isfinite(param->limit_integral) || !isfinite(param->limit_output) ||
        param->alpha < 0.0f || param->alpha > 1.0f || param->deadband < 0.0f ||
        param->limit_integral < 0.0f || param->limit_output < 0.0f)
    {
        return PID_FAILED_INIT;
    }
    PID->param = *param;
    if (PID->param.alpha > 0.0f && PID->param.alpha < 1.0f)
    {
        LowPassFilter1p_Init(&PID->Dout_LPF, PID->param.alpha);
    }
    PID->ERRORHandler.ErrorCount = 0;
    return PID_ERROR_NONE;
}

/* 2026-11-21 将旧的浮点参数数组转成命名的比例、积分、微分（PID）参数。 */
static PID_Status_e PID_Param_Init(PID_Info_TypeDef *PID, float param[PID_PARAMETER_NUM])
{
    if ((PID->Type != PID_POSITION && PID->Type != PID_VELOCITY) || param == NULL)
    {
        return PID_FAILED_INIT;
    }
    const PID_Parameter_Typedef named = {
        .kp = param[0],
        .ki = param[1],
        .kd = param[2],
        .alpha = param[3],
        .deadband = param[4],
        .limit_integral = param[5],
        .limit_output = param[6],
    };
    return PID_ApplyParam(PID, &named);
}
//------------------------------------------------------------------------------

/**
 * @brief 清除PID计算值，将所有输出赋0.
 * @Param PID: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
 * @retval 无.
 */
static void PID_Calc_Clear(PID_Info_TypeDef *PID)
{
	//将所有输出赋0
	memset(PID->Err,0,sizeof(PID->Err));
	PID->Integral = 0;
		
	PID->Pout = 0;
	PID->Iout = 0;
	PID->Dout = 0;
	PID->Output = 0;
    memset(&PID->Dout_LPF, 0, sizeof(PID->Dout_LPF));
}
//------------------------------------------------------------------------------


/* 2026-11-21 初始化两种参数入口共用的比例、积分、微分（PID）状态。 */
static void PID_InitState(PID_Info_TypeDef *PID, PID_Type_e type)
{
    PID->Type = type;
    PID->PID_Calc_Clear = PID_Calc_Clear;
    PID->PID_Param_Init = PID_Param_Init;
    PID_Calc_Clear(PID);
}

/* 保留旧的浮点数组初始化入口。 */
void PID_Init(PID_Info_TypeDef *PID, PID_Type_e type, float param[PID_PARAMETER_NUM])
{
    if (PID == NULL)
        return;
    PID_InitState(PID, type);
    PID->ERRORHandler.Status = PID_Param_Init(PID, param);
}

/* 2026-11-21 将默认结构体复制到比例、积分、微分（PID）控制器的运行参数。 */
void PID_InitWithParam(PID_Info_TypeDef *PID, PID_Type_e type, const PID_Parameter_Typedef *param)
{
    if (PID == NULL)
        return;
    PID_InitState(PID, type);
    PID->ERRORHandler.Status = PID_ApplyParam(PID, param);
}

/* 2026-11-20 重置比例、积分、微分（PID）计算值和错误状态。 */
void PID_Reset(PID_Info_TypeDef *pid)
{
    if (pid == NULL)
        return;
    PID_Calc_Clear(pid);
    /* 初始化失败必须重新初始化，复位不能使非法配置变成有效配置。 */
    if (pid->ERRORHandler.Status != PID_FAILED_INIT)
        pid->ERRORHandler.Status = PID_ERROR_NONE;
}
//------------------------------------------------------------------------------


/**
  * @brief 判断PID错误状态
  * @Param PID: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
  * @retval 无.
  */
/* 2026-11-27 记录本周期 PID 数值异常并清除计算状态。 */
static float PID_BadInput(PID_Info_TypeDef *PID)
{
    if (PID->ERRORHandler.ErrorCount != UINT16_MAX)
        ++PID->ERRORHandler.ErrorCount;
    PID_Calc_Clear(PID);
    PID->ERRORHandler.Status = PID_CALC_NANINF;
    return 0.0f;
}
//------------------------------------------------------------------------------

/**
  * @brief  PID控制器计算函数
  * @Param  *PID PID: 指向PID_Info_TypeDef结构的指针，包含PID控制器的信息.
  * @Param  Target：PID控制器的期望值
  * @Param  Measure PID控制器的实际值
  * @retval PID总输出
  */
float PID_Calculate(PID_Info_TypeDef *PID, float Target,float Measure)
{		
  /* 检查PID控制器错误状态 */
  if (PID == NULL)
      return 0.0f;
  if(PID->ERRORHandler.Status != PID_ERROR_NONE)
  {
    PID->PID_Calc_Clear(PID);
    return 0;
  }
  
  /* 拒绝非有限输入及目标与反馈相减后的溢出。 */
  if (!isfinite(Target) || !isfinite(Measure) || !isfinite(Target - Measure))
      return PID_BadInput(PID);

  const float previous_integral = PID->Integral;
  /* 更新PID期望值和实际值 */
  PID->Target =  Target;
  PID->Measure = Measure;

  /* 更新误差值 */
	PID->Err[2] = PID->Err[1];
	PID->Err[1] = PID->Err[0];
	PID->Err[0] = PID->Target - PID->Measure;
		
	/*  死区检查 误差值的绝对值小于死区 PID控制器停止计算 */
  if(fabsf(PID->Err[0]) >= PID->param.deadband)
  {
		/* 位置式PID */
		if(PID->Type == PID_POSITION)
		{
      /* 计算PID积分项 误差的累加 */
      if(PID->param.ki != 0)
        PID->Integral += PID->Err[0];
      else
        PID->Integral = 0;

            if (!isfinite(PID->Integral))
                return PID_BadInput(PID);
			/* 积分限幅 */
      VAL_LIMIT(PID->Integral,-PID->param.limit_integral,PID->param.limit_integral);
      
      /* 更新PID控制器的比例输出 积分输出 微分输出 */
      PID->Pout = PID->param.kp * PID->Err[0];
      PID->Iout = PID->param.ki * PID->Integral;
      PID->Dout = PID->param.kd * (PID->Err[0] - PID->Err[1]);
			
            if (!isfinite(PID->Pout) || !isfinite(PID->Iout) || !isfinite(PID->Dout))
                return PID_BadInput(PID);
			/* 微分输出的一阶低通滤波 */
      if( PID->param.alpha > 0.f &&  PID->param.alpha < 1.f){
			
				 PID->Dout_LPF.Alpha = PID->param.alpha;
			   PID->Dout = LowPassFilter1p_Update(&PID->Dout_LPF, PID->Dout);
			
			}
			
      /* 更新PID总输出 */
      PID->Output = PID->Pout + PID->Iout + PID->Dout;
      if (!isfinite(PID->Output))
          return PID_BadInput(PID);
      const float integral_change = PID->param.ki * (PID->Integral - previous_integral);
      if (PID->param.anti_windup &&
          ((PID->Output > PID->param.limit_output && integral_change > 0.0f) ||
           (PID->Output < -PID->param.limit_output && integral_change < 0.0f)))
      {
          PID->Integral = previous_integral;
          PID->Iout = PID->param.ki * PID->Integral;
          PID->Output = PID->Pout + PID->Iout + PID->Dout;
      }
      if (!isfinite(PID->Output))
          return PID_BadInput(PID);
      VAL_LIMIT(PID->Output,-PID->param.limit_output,PID->param.limit_output);
		}
		
		/* 增量式PID */
		else if(PID->Type == PID_VELOCITY)
		{
      /* 更新PID控制器的比例输出 积分输出 微分输出 */
      PID->Pout = PID->param.kp * (PID->Err[0] - PID->Err[1]);
      PID->Iout = PID->param.ki * (PID->Err[0]);
      PID->Dout = PID->param.kd * (PID->Err[0] - 2.f*PID->Err[1] + PID->Err[2]);
			
            if (!isfinite(PID->Pout) || !isfinite(PID->Iout) || !isfinite(PID->Dout))
                return PID_BadInput(PID);
			/* 更新PID控制器的比例输出 积分输出 微分输出 */
      if( PID->param.alpha > 0.f &&  PID->param.alpha < 1.f){
			
				 PID->Dout_LPF.Alpha = PID->param.alpha;
			   PID->Dout = LowPassFilter1p_Update(&PID->Dout_LPF, PID->Dout);
			
			}
      /* 更新PID总输出 */
      PID->Output += PID->Pout + PID->Iout + PID->Dout;
      if (!isfinite(PID->Output))
          return PID_BadInput(PID);
      VAL_LIMIT(PID->Output,-PID->param.limit_output,PID->param.limit_output);
		}
  }

	/* 返回PID总输出*/
  return PID->Output;
}
//------------------------------------------------------------------------------

