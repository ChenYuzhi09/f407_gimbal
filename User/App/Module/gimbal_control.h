#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H

#include "control_task.h"
#include "config.h"
#include "pid.h"

/* 本周期反馈判定结果，与 gimbal.pitch.measure 中的实测反馈配合使用。 */
typedef struct
{
    float pitch_head_down_rad; /* 当前工况的低头编码器边界，rad，低头为正。 */
    uint32_t now_ms;           /* 读取反馈时的系统时刻，ms，可自然回绕。 */
    bool pitch_motor_ready;   /* 已收到反馈、驱动已使能且反馈未超时。 */
} GimbalFeedback;

extern volatile FoldMitParameter fold_mit_param;
extern volatile FoldControlMode fold_control_mode;
extern volatile FoldCascadeParameter fold_cascade_param;
extern volatile FoldMotionParameter fold_motion_param;
extern volatile FoldProfileParameter fold_profile_param;

/* 初始化指定云台的 Pitch 控制器与前馈默认值，以及折叠参数。 */
void gimbal_control_init(GimbalInfo *gimbal);
void gimbal_mode_update(GimbalInfo *gimbal, VehicleMode vehicle_mode);
GimbalFeedback gimbal_measure_update(GimbalInfo *gimbal);
void gimbal_target_update(GimbalInfo *gimbal, ControlMode mode, const Remote_Info_Typedef *remote,
                          const GimbalFeedback *feedback);
void gimbal_output_update(GimbalInfo *gimbal, const GimbalFeedback *feedback);
/* CAN 接收中断记录下板发来的 Yaw 重连请求。 */
void gimbal_yaw_relock_receive(uint8_t sequence);
void gimbal_lower_yaw_status_receive(bool ready);

#endif
