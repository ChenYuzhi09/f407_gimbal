/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Detect_Task.c
  * @brief          : Detect task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "detect_task.h"
#include "control_task.h"
#include "remote_control.h"
#include "bsp_can.h"
#include "bsp_tim.h"
#include "bsp_gpio.h"
#include "ins_task.h"
#include "main.h"

/**
  * @note turn on:  800
	*       turn off: 4150
	*/

/* USER CODE BEGIN Header_Detect_Task */
/**
* @brief Function implementing the StartDetectTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Detect_Task */
void Detect_Task(void *argument)
{
  /* USER CODE BEGIN Detect_Task */
//  TickType_t systick = 0;
	

  /* Infinite loop */
  for(;;)
  {
    Remote_Message_Moniter(&remote_ctrl);
    if (!ins_is_fresh(&ins_info, HAL_GetTick()))
        Heat_Power_Control(0); 
    osDelay(1);
  }
  /* USER CODE END Detect_Task */
}

