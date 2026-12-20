/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Image_Transmission.h
  * @brief          : The header file of Image_Transmission.c
  * @author         : GrassFan Wang
  * @date           : 2025/04/20
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef IMAGE_TRANSMISSION_H
#define IMAGE_TRANSMISSION_H
  
#include "stdint.h"
#include "stdbool.h"
#include "stdlib.h"
#include "string.h"
#include "math.h"
#include <stdio.h>
#include <string.h>

#define FrameHeader_Length    5U   /*!< the length of frame header */
#define CMDID_Length          2U   /*!< the length of CMD ID */
#define CRC16_Length          2U   /*!< the length of CRC ID */

#define CUSTOM_ROBOT_DATA_ID        0x0302U  
#define ROBOT_CUSTOM_DATA_ID        0x0309U  
#define REMOTE_CONTROL_ID           0x0304U  

/**
 * @brief The custom controller sends data to the corresponding robot through the image transmission, id: 0x0302U
 */
typedef struct{

  uint8_t data[30];

}custom_robot_data_t;

/**
 * @brief The robot sends data to the custom controller connected to the player end through the image transmission, id: 0x0309U
 */
typedef struct{

  uint8_t data[30];

}robot_custom_data_t;

/**
 * @brief The keyboard and mouse remote control data sent to the robot through the image transmission, id: 0x0304U
 */
typedef struct{

	int16_t mouse_x;
	int16_t mouse_y;
	int16_t mouse_z;
	int8_t left_button_down;
	int8_t right_button_down;
	union
	{
		uint16_t keyboard_value;
		struct
		{
			uint16_t W:1;
			uint16_t S:1;
			uint16_t A:1;
			uint16_t D:1;
			uint16_t SHIFT:1;
			uint16_t CTRL:1;
			uint16_t Q:1;
			uint16_t E:1;
			uint16_t R:1;
			uint16_t F:1;
			uint16_t G:1;
			uint16_t Z:1;
			uint16_t X:1;
			uint16_t C:1;
			uint16_t V:1;
			uint16_t B:1;
		} Set;
	} Key;
	 
	uint16_t reserved;

}remote_control_t;

typedef struct{

	uint8_t Index;
	uint16_t DataLength;
	
	#ifdef CUSTOM_ROBOT_DATA_ID
	  custom_robot_data_t custom_robot_data;
	#endif
	
	#ifdef ROBOT_CUSTOM_DATA_ID
	  robot_custom_data_t robot_custom_data;
	#endif
	
	#ifdef REMOTE_CONTROL_ID
	  remote_control_t remote_control;
	#endif
}Image_Transmission_Info_TypeDef;


typedef struct{
     
   struct
	{
		int16_t Channel[4]; /* VT13 去中位原始通道：0右横、1右纵、2左纵、3左横；控制入口会重排。 */
		uint8_t Switch; /* VT13 三档原始编码 0/1/2；转换后才对应整车模式。 */
		uint8_t Stop; /* VT13 停止开关，非零时撤销图传输入使能。 */
		uint8_t Left; /* 左自定义按键原始状态，参与整车模式选择。 */
		uint8_t Right; /* 右自定义按键原始状态。 */
		int16_t Wheel; /* 拨轮去中位后的原始计数。 */
		uint8_t Trigger; /* 扳机按键原始状态。 */
	}RC;
	 
	struct
	{
		int16_t X;
		int16_t Y;
		int16_t Z;
		uint8_t Press_L;
		uint8_t Press_R;
		uint8_t Press_M;
	} Mouse;
	  
    union
	{
		uint16_t V;
		struct
		{
			uint16_t W:1;
			uint16_t S:1;
			uint16_t A:1;
			uint16_t D:1;
			uint16_t SHIFT:1;
			uint16_t CTRL:1;
			uint16_t Q:1;
			uint16_t E:1;
			uint16_t R:1;
			uint16_t F:1;
			uint16_t G:1;
			uint16_t Z:1;
			uint16_t X:1;
			uint16_t C:1;
			uint16_t V:1;
			uint16_t B:1;
		} Set;
	} Key;

    uint32_t last_update_ms; /* 最近通过校验的 VT13 帧接收时刻，ms。 */
    uint8_t frame_sequence; /* 每个有效 VT13 帧递增的序号，uint8 自然回绕。 */
    bool received_frame; /* 至少收到过一帧有效 VT13 数据。 */
}VT13_Info_TypeDef;

/* Exported variables ---------------------------------------------------------*/
extern VT13_Info_TypeDef VT13_Info;
extern Image_Transmission_Info_TypeDef Image_Transmission_Info;
extern void Robot_Data_to_Custom_(uint8_t *Data);
void image_transmission_rx_reset(void);
void image_transmission_rx_feed(const uint8_t *data, uint16_t length);

#endif
