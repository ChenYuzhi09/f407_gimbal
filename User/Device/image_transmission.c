/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Image_Transmission.c
  * @brief          : Image_Transmission_Info interfaces functions 
  * @author         : GrassFan Wang
  * @date           : 2025/4/20
  * @version        : v1.0
  ******************************************************************************
  * @attention      : to be tested
  ******************************************************************************
  */
/* USER CODE END Header */

#include "image_transmission.h"
#include "crc.h"
#include "main.h"
#include "usart.h"

#define VT13_FRAME_LENGTH 21U
#define IMAGE_FRAME_OVERHEAD (FrameHeader_Length + CMDID_Length + CRC16_Length)
#define IMAGE_RX_FRAME_CAPACITY (60U + IMAGE_FRAME_OVERHEAD)

Image_Transmission_Info_TypeDef Image_Transmission_Info;
VT13_Info_TypeDef VT13_Info;

static uint8_t image_rx_frame[IMAGE_RX_FRAME_CAPACITY];
static uint16_t image_rx_used;

static int16_t bit8TObit16(uint8_t change_info[2]);
static void vt13_input_receive(const uint8_t *frame);

/* 2026-12-07 分发已通过 CRC（循环冗余校验）的旧版图传数据。 */
static void image_transmission_legacy_receive(uint16_t length)
{
    const uint16_t command = (uint16_t)(image_rx_frame[5] | (image_rx_frame[6] << 8));
    uint8_t *payload = &image_rx_frame[FrameHeader_Length + CMDID_Length];
    Image_Transmission_Info.Index = 0U;
    Image_Transmission_Info.DataLength = length;

    if (command == CUSTOM_ROBOT_DATA_ID && length == IMAGE_FRAME_OVERHEAD + 30U)
    {
        memcpy(Image_Transmission_Info.custom_robot_data.data, payload, 30U);
    }
    else if (command == REMOTE_CONTROL_ID && length == IMAGE_FRAME_OVERHEAD + 12U)
    {
        remote_control_t *input = &Image_Transmission_Info.remote_control;
        input->mouse_x = bit8TObit16(&payload[0]);
        input->mouse_y = bit8TObit16(&payload[2]);
        input->mouse_z = bit8TObit16(&payload[4]);
        input->left_button_down = payload[6];
        input->right_button_down = payload[7];
        input->Key.keyboard_value = (uint16_t)(payload[8] | (payload[9] << 8));
    }
}

/* 2026-12-07 判断候选帧长度，返回 0 等待更多字节、返回 1 跳过坏帧头。 */
static uint16_t image_transmission_frame_length(void)
{
    if (image_rx_frame[0] == 0xA9U)
    {
        if (image_rx_used < 2U)
        {
            return 0U;
        }
        return image_rx_frame[1] == 0x53U ? VT13_FRAME_LENGTH : 1U;
    }
    if (image_rx_frame[0] == 0xA5U)
    {
        if (image_rx_used < FrameHeader_Length)
        {
            return 0U;
        }
        const uint32_t length = (uint32_t)(image_rx_frame[1] | (image_rx_frame[2] << 8)) + IMAGE_FRAME_OVERHEAD;
        if (length <= sizeof(image_rx_frame) && verify_CRC8_check_sum(image_rx_frame, FrameHeader_Length))
        {
            return (uint16_t)length;
        }
    }
    return 1U;
}

/* 2026-12-07 串口重启时清除尚未拼完整的图传帧。 */
void image_transmission_rx_reset(void)
{
    image_rx_used = 0U;
}

/* 2026-12-07 按实际收到的字节拼帧，CRC 失败后继续寻找下一帧。 */
void image_transmission_rx_feed(const uint8_t *data, uint16_t length)
{
    for (uint16_t index = 0U; index < length; ++index)
    {
        image_rx_frame[image_rx_used++] = data[index];
        while (image_rx_used != 0U)
        {
            const uint16_t frame_length = image_transmission_frame_length();
            if (frame_length == 0U || image_rx_used < frame_length)
            {
                break;
            }

            uint16_t consumed = 1U;
            if (frame_length > 1U && verify_CRC16_check_sum(image_rx_frame, frame_length))
            {
                if (image_rx_frame[0] == 0xA9U)
                {
                    vt13_input_receive(image_rx_frame);
                }
                else
                {
                    image_transmission_legacy_receive(frame_length);
                }
                consumed = frame_length;
            }
            image_rx_used -= consumed;
            if (image_rx_used != 0U)
            {
                memmove(image_rx_frame, &image_rx_frame[consumed], image_rx_used);
            }
        }
    }
}

/* 2026-12-07 发布已校验的 VT13 遥控、键盘和鼠标数据。 */
static void vt13_input_receive(const uint8_t *frame)
{
    VT13_Info_TypeDef input = { 0 };
    input.RC.Channel[0] = ((frame[2] | (frame[3] << 8)) & 0x07FF) - 1024;
    input.RC.Channel[1] = (((frame[3] >> 3) | (frame[4] << 5)) & 0x07FF) - 1024;
    input.RC.Channel[2] = (((frame[4] >> 6) | (frame[5] << 2) | (frame[6] << 10)) & 0x07FF) - 1024;
    input.RC.Channel[3] = (((frame[6] >> 1) | (frame[7] << 7)) & 0x07FF) - 1024;
    input.RC.Switch = (frame[7] >> 4) & 0x03;
    input.RC.Stop = (frame[7] >> 6) & 0x01;
    input.RC.Left = (frame[7] >> 7) & 0x01;
    input.RC.Right = frame[8] & 0x01;
    input.RC.Wheel = (((frame[8] >> 1) | (frame[9] << 7)) & 0x07FF) - 1024;
    input.RC.Trigger = (frame[9] >> 4) & 0x01;

    input.Mouse.X = (int16_t)(frame[10] | (frame[11] << 8));
    input.Mouse.Y = (int16_t)(frame[12] | (frame[13] << 8));
    input.Mouse.Z = (int16_t)(frame[14] | (frame[15] << 8));
    input.Mouse.Press_L = frame[16] & 0x03;
    input.Mouse.Press_R = (frame[16] >> 2) & 0x03;
    input.Mouse.Press_M = (frame[16] >> 4) & 0x03;
    input.Key.V = (uint16_t)(frame[17] | (frame[18] << 8));
    input.last_update_ms = HAL_GetTick();
    input.frame_sequence = (uint8_t)(VT13_Info.frame_sequence + 1U);
    input.received_frame = true;
    VT13_Info = input;
}

void Robot_Data_to_Custom_(uint8_t *Data){

    for(uint8_t i = 0; i<30; i++){Image_Transmission_Info.robot_custom_data.data[i] =  Data[i];}
    
    HAL_UART_Transmit_DMA(&huart1,Image_Transmission_Info.robot_custom_data.data,30);
}

/**
 * @brief  transform the bit8 to bit16
*/
static int16_t bit8TObit16(uint8_t change_info[2])
{
	union
	{
        int16_t  bit16;
		uint8_t  byte[2];
	}u16val;

    u16val.byte[0] = change_info[0];
    u16val.byte[1] = change_info[1];

	return u16val.bit16;
}
