/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : can_task.c
  * @brief          : CAN task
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
#include "can_task.h"
#include "control_task.h"
#include "gimbal_control.h"
#include "motor.h"
#include "bsp_can.h"
#include "remote_control.h"
#include "shoot_control.h"
#include "main.h"
#include "can.h"
#include "clamp.h"
#include <math.h>
#include <string.h>

#define CHASSIS_TX_PERIOD_MS 5U
#define FOLD_TX_PERIOD_MS    20U

volatile uint32_t          fold_tx_failed;
volatile PitchOutputStatus pitch_output_status;

static void can_send_pitch_output(const ControlOutput *output);
static bool can_send_fold_output(const FoldOutput *fold);
static void can_send_shoot(void);
static void can_send_remote_input(const Remote_Info_Typedef *snapshot);
static void can_send_yaw_input(const ControlOutput *output);
static void can_send_yaw_reference(const ControlOutput *output);

/* 2026-11-18 每 1 ms 发送电机命令，每 5 ms 向下板转发遥控数据。 */
void can_task(void *argument)
{
    osDelay(600);
    uint32_t task_tick          = osKernelSysTick();
    uint32_t last_chassis_tx_ms = HAL_GetTick() - CHASSIS_TX_PERIOD_MS;
    uint32_t last_fold_tx_ms    = HAL_GetTick() - FOLD_TX_PERIOD_MS;

    for (;;)
    {
        ControlOutput output;
        control_get_output(&output);
        can_send_pitch_output(&output); /* CAN1 0x002，Pitch 电机使能或力矩。 */
        const uint32_t now = HAL_GetTick();
        const bool remote_due = (uint32_t) (now - last_chassis_tx_ms) >= CHASSIS_TX_PERIOD_MS;
        if (remote_due)
        {
            /* 0x310 超时会关闭下板 Yaw。到期先占邮箱，入队失败则下一拍用最新快照重试。 */
            const uint32_t queued_before = can_diagnostics[0].tx_queued;
            can_send_remote_input(&output.remote_input);
            if (can_diagnostics[0].tx_queued != queued_before)
            {
                last_chassis_tx_ms = now;
            }
        }
        can_send_yaw_input(&output); /* CAN1 0x311，发给下板的 Yaw 目标和反馈。 */
        can_send_shoot();            /* CAN2 0x200，发射电机电流。 */
        if (!remote_due && (uint32_t) (now - last_fold_tx_ms) >= FOLD_TX_PERIOD_MS)
        {
            if (can_send_fold_output(&output.fold)) /* CAN1 0x003 折叠轴命令，0x7FF 查询反馈。 */
            {
                last_fold_tx_ms = now;
            }
        }

        can_send_yaw_reference(&output); /* 余下邮箱发送 0x313，遥控和折叠先入队。 */
        osDelayUntil(&task_tick, 1);
    }
}

/* 2026-12-17 将高字节在前的 4 字节 IEEE-754 float32 还原为 float。 */
static float can_f32_be_decode(const uint8_t data[4])
{
    const uint32_t raw = ((uint32_t) data[0] << 24) | ((uint32_t) data[1] << 16) | ((uint32_t) data[2] << 8) | (uint32_t) data[3];
    float          value;
    memcpy(&value, &raw, sizeof(value));
    return value;
}

/* 2026-12-17 接收下板转发的 Yaw 电机位置，更新本板 Yaw 电机数据。 */
static void can_yaw_motor_receive(const uint8_t data[BOARD_CAN_FRAME_SIZE])
{
    const float position_rad = can_f32_be_decode(&data[BOARD_CAN_YAW_MOTOR_POSITION_OFFSET]);
    if (!isfinite(position_rad))
    {
        return;
    }
    DM_Yaw_Motor.Data.Position_Rad   = position_rad;
    DM_Yaw_Motor.Data.last_update_ms = HAL_GetTick();
    DM_Yaw_Motor.Data.Initlized      = true;
    ++DM_Yaw_Motor.Data.feedback_count;
}

/* 2026-12-09 分发下板的 Yaw 就绪状态、重锁请求和 Yaw 电机数据。 */
void can1_dispatch_rx(uint32_t identifier, const uint8_t data[BOARD_CAN_FRAME_SIZE])
{
    if (identifier == YAW_MOTOR_CAN_ID)
    {
        can_yaw_motor_receive(data);
        return;
    }
    if (identifier != YAW_RELOCK_CAN_ID)
    {
        return;
    }
    const uint8_t status = data[BOARD_CAN_YAW_READY_OFFSET];
    if ((status & BOARD_CAN_YAW_READY_VALID) != 0U)
    {
        gimbal_lower_yaw_status_receive((status & BOARD_CAN_YAW_READY) != 0U);
    }
    if (data[BOARD_CAN_YAW_RELOCK_SEQ_OFFSET] != BOARD_CAN_YAW_RELOCK_NO_REQUEST)
    {
        gimbal_yaw_relock_receive(data[BOARD_CAN_YAW_RELOCK_SEQ_OFFSET]);
    }
}

/* 2026-11-20 将一个 16 位有符号值拆成高、低两个字节。 */
static void can_i16_be_encode(uint8_t data[2], int16_t value)
{
    const uint16_t raw = (uint16_t) value;
    data[0]            = (uint8_t) (raw >> 8);
    data[1]            = (uint8_t) raw;
}

static CAN_TxFrame_TypeDef Yaw_To_Chassis_TxFrame = {
    .hcan         = &hcan1,
    .header.StdId = YAW_INPUT_CAN_ID,
    .header.IDE   = CAN_ID_STD,
    .header.RTR   = CAN_RTR_DATA,
    .header.DLC   = BOARD_CAN_FRAME_SIZE,
};

/* 2026-12-11 编码 CAN（控制器局域网）0x311 并携带轨迹标记。
 * 字节 0-1 目标角，2-3 实测角，4-5 实测角速度，6 状态，7 重锁确认。
 */
static void can_yaw_input_encode(uint8_t data[BOARD_CAN_FRAME_SIZE], const ControlOutput *output)
{
    const bool valid           = isfinite(output->yaw.target_deg) && isfinite(output->yaw.angle_deg) && isfinite(output->yaw.gyro_rad_s);
    const bool reference_valid = valid && output->yaw.active && !output->yaw.imu_stale && !output->yaw.relock_hold && isfinite(output->yaw.rate_rad_s) && isfinite(output->yaw.accel_rad_s2);
    can_i16_be_encode(&data[BOARD_CAN_YAW_TARGET_OFFSET],
                      valid ? (int16_t) lroundf(remainderf(output->yaw.target_deg, 360.0f) * BOARD_CAN_YAW_ANGLE_COUNTS_PER_DEG) : 0);
    can_i16_be_encode(&data[BOARD_CAN_YAW_ANGLE_OFFSET],
                      valid ? (int16_t) lroundf(remainderf(output->yaw.angle_deg, 360.0f) * BOARD_CAN_YAW_ANGLE_COUNTS_PER_DEG) : 0);
    const float gyro_rad_s = valid ? clamp_float(output->yaw.gyro_rad_s, -BOARD_CAN_YAW_GYRO_MAX_RAD_S, BOARD_CAN_YAW_GYRO_MAX_RAD_S) : 0.0f;
    can_i16_be_encode(&data[BOARD_CAN_YAW_GYRO_OFFSET], (int16_t) lroundf(gyro_rad_s * BOARD_CAN_YAW_GYRO_COUNTS_PER_RAD_S));
    data[BOARD_CAN_YAW_STATUS_OFFSET] = (valid && output->yaw.active ? BOARD_CAN_YAW_ACTIVE : 0U) | (output->yaw.vision ? BOARD_CAN_YAW_VISION : 0U) | (output->yaw.imu_stale ? BOARD_CAN_YAW_IMU_STALE : 0U) | (output->yaw.relock_hold ? BOARD_CAN_YAW_RELOCK_HOLD : 0U) | (reference_valid ? output->yaw.reference_tag : 0U);
    data[BOARD_CAN_YAW_ACK_OFFSET]    = output->yaw.relock_ack;
}

/* 2026-11-21 用 CAN（控制器局域网）0x311 向下板转发偏航输入。 */
static void can_send_yaw_input(const ControlOutput *output)
{
    can_yaw_input_encode(Yaw_To_Chassis_TxFrame.Data, output);
    USER_CAN_TxMessage(&Yaw_To_Chassis_TxFrame);
}

static CAN_TxFrame_TypeDef Yaw_Reference_TxFrame = {
    .hcan         = &hcan1,
    .header.StdId = YAW_REFERENCE_CAN_ID,
    .header.IDE   = CAN_ID_STD,
    .header.RTR   = CAN_RTR_DATA,
    .header.DLC   = BOARD_CAN_FRAME_SIZE,
};

/* 2026-12-11 使用剩余 CAN（控制器局域网）邮箱转发同一拍 Yaw 目标角和导数。 */
static void can_send_yaw_reference(const ControlOutput *output)
{
    const uint8_t *input = Yaw_To_Chassis_TxFrame.Data;
    const uint8_t  tag   = input[BOARD_CAN_YAW_STATUS_OFFSET] & BOARD_CAN_YAW_REFERENCE_TAG_MASK;
    if (tag == 0U || HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
    {
        return;
    }
    uint8_t *data     = Yaw_Reference_TxFrame.Data;
    data[0]           = input[BOARD_CAN_YAW_TARGET_OFFSET];
    data[1]           = input[BOARD_CAN_YAW_TARGET_OFFSET + 1U];
    const float rate  = clamp_float(output->yaw.rate_rad_s, -BOARD_CAN_YAW_GYRO_MAX_RAD_S,
                                    BOARD_CAN_YAW_GYRO_MAX_RAD_S);
    const float accel = clamp_float(output->yaw.accel_rad_s2, -BOARD_CAN_YAW_REF_ACCEL_MAX_RAD_S2,
                                    BOARD_CAN_YAW_REF_ACCEL_MAX_RAD_S2);
    can_i16_be_encode(&data[BOARD_CAN_YAW_REF_RATE_OFFSET],
                      (int16_t) lroundf(rate * BOARD_CAN_YAW_GYRO_COUNTS_PER_RAD_S));
    can_i16_be_encode(&data[BOARD_CAN_YAW_REF_ACCEL_OFFSET],
                      (int16_t) lroundf(accel * BOARD_CAN_YAW_REF_ACCEL_COUNTS_PER_RAD_S2));
    data[BOARD_CAN_YAW_REF_TAG_OFFSET]    = tag;
    data[BOARD_CAN_YAW_REF_MANUAL_OFFSET] = output->yaw.vision ? 0U : 1U;
    USER_CAN_TxMessage(&Yaw_Reference_TxFrame);
}

/* 2026-11-23 C 板 CAN2 发射电机控制帧：ID1~3 摩擦轮，ID4 拨弹。 */
static CAN_TxFrame_TypeDef Shoot_TxFrame = {
    .hcan         = &hcan2,
    .header.StdId = 0x200U,
    .header.IDE   = CAN_ID_STD,
    .header.RTR   = CAN_RTR_DATA,
    .header.DLC   = 8,
};

/* 2026-11-23 把四路发射电流打包进 CAN2 0x200。 */
static void can_send_shoot(void)
{
    for (unsigned i = 0; i < C610_MOTOR_NUM; ++i)
    {
        can_i16_be_encode(&Shoot_TxFrame.Data[2U * i], shoot_control.output.send_value[i]);
    }
    USER_CAN_TxMessage(&Shoot_TxFrame);
}

/* 2026-11-20 需要控制 Pitch 时先使能，随后发送力矩。 */
static void can_send_pitch_output(const ControlOutput *output)
{
    const DmMotorFeedbackStatus feedback = dm_motor_feedback_snapshot(&DM_Pitch_Motor, PITCH_MOTOR_FEEDBACK_TIMEOUT_MS);
    if (output->pitch.active && feedback.state == DM_MOTOR_STATE_DISABLED)
    {
        pitch_output_status = PITCH_OUTPUT_ENABLE_REQUESTED;
        DM_Motor_Command(&Pitch_TxFrame, &DM_Pitch_Motor, Motor_Enable);
        return;
    }

    if (!output->pitch.active)
    {
        pitch_output_status = PITCH_OUTPUT_MODE_OFF;
    }
    else if (!feedback.fresh)
    {
        pitch_output_status = PITCH_OUTPUT_FEEDBACK_STALE;
    }
    else if (!feedback.ready)
    {
        pitch_output_status = PITCH_OUTPUT_MOTOR_NOT_READY;
    }
    else
    {
        pitch_output_status = output->pitch.relock_pending ? PITCH_OUTPUT_WAIT_RELOCK : PITCH_OUTPUT_READY;
    }
    const float torque = feedback.ready ? output->pitch.torque_nm : 0.0f;
    DM_Motor_CAN_TxMessage(&Pitch_TxFrame, &DM_Pitch_Motor, 0, 0, 0, 0, torque);
}

/* 达妙驱动按命令填写标准帧 ID，0x003 控制，0x7FF 查询。 */
static CAN_TxFrame_TypeDef Fold_TxFrame = {
    .hcan       = &hcan1,
    .header.IDE = CAN_ID_STD,
    .header.RTR = CAN_RTR_DATA,
    .header.DLC = 8,
};

/* 2026-11-20 发送折叠轴使能、零力矩、位置或失能命令，空闲时查询反馈。 */
static bool can_send_fold_output(const FoldOutput *fold)
{
    static bool    enable_sent;
    const uint32_t queued_before    = can_diagnostics[0].tx_queued;
    bool           next_enable_sent = enable_sent;

    switch (fold->mode)
    {
    case FOLD_OUTPUT_ENABLE:
        DM_Motor_Command(&Fold_TxFrame, &DM_Fold_Motor, Motor_Enable);
        next_enable_sent = true;
        break;
    case FOLD_OUTPUT_ZERO_TORQUE:
        DM_Motor_CAN_TxMessage(&Fold_TxFrame, &DM_Fold_Motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        next_enable_sent = true;
        break;
    case FOLD_OUTPUT_POSITION:
        DM_Motor_CAN_TxMessage(&Fold_TxFrame, &DM_Fold_Motor, fold->position_rad, fold->mit_velocity_rad_s,
                               fold->kp, fold->kd, 0.0f);
        next_enable_sent = true;
        break;
    case FOLD_OUTPUT_TORQUE:
        DM_Motor_CAN_TxMessage(&Fold_TxFrame, &DM_Fold_Motor, 0.0f, 0.0f,
                               0.0f, 0.0f, fold->torque_nm);
        next_enable_sent = true;
        break;
    case FOLD_OUTPUT_IDLE:
        if (enable_sent || DM_Fold_Motor.Data.State == DM_MOTOR_STATE_ENABLED)
        {
            DM_Motor_Command(&Fold_TxFrame, &DM_Fold_Motor, Motor_Disable);
            next_enable_sent = false;
        }
        else
        {
            DM_Motor_Request_Status(&Fold_TxFrame, &DM_Fold_Motor);
        }
        break;
    }
    const bool queued = can_diagnostics[0].tx_queued != queued_before;
    if (queued)
    {
        enable_sent = next_enable_sent;
    }
    else
    {
        ++fold_tx_failed;
    }
    return queued;
}

static CAN_TxFrame_TypeDef Send2Chassis_TxFrame = {
    .hcan         = &hcan1,
    .header.StdId = CHASSIS_REMOTE_CAN_ID,
    .header.IDE   = CAN_ID_STD,
    .header.RTR   = CAN_RTR_DATA,
    .header.DLC   = BOARD_CAN_FRAME_SIZE,
};

/* 2026-11-20 编码 CAN（控制器局域网）0x310。
 * 字节 0-1 右横，2-3 左横，4-5 左纵，6 拨杆与有效标志，7 帧序号。
 */
static void can_remote_frame_encode(uint8_t data[BOARD_CAN_FRAME_SIZE], const Remote_Info_Typedef *snapshot)
{
    can_i16_be_encode(&data[BOARD_CAN_REMOTE_RIGHT_X_OFFSET], snapshot->rc.ch[0]);
    can_i16_be_encode(&data[BOARD_CAN_REMOTE_LEFT_X_OFFSET], snapshot->rc.ch[2]);
    can_i16_be_encode(&data[BOARD_CAN_REMOTE_LEFT_Y_OFFSET], snapshot->rc.ch[3]);

    const uint8_t valid_bit              = snapshot->received_frame ? BOARD_CAN_REMOTE_VALID : 0U;
    const uint8_t switches               = (uint8_t) ((snapshot->rc.s[0] << BOARD_CAN_REMOTE_LEFT_SHIFT) | snapshot->rc.s[1]);
    data[BOARD_CAN_REMOTE_STATUS_OFFSET] = BOARD_CAN_REMOTE_TAG | valid_bit | switches;
    data[BOARD_CAN_REMOTE_SEQ_OFFSET]    = snapshot->frame_sequence;
}

/* 2026-12-07 通过 CAN（控制器局域网）0x310 转发本轮控制使用的遥控快照。 */
static void can_send_remote_input(const Remote_Info_Typedef *snapshot)
{
    can_remote_frame_encode(Send2Chassis_TxFrame.Data, snapshot);
    USER_CAN_TxMessage(&Send2Chassis_TxFrame);
}
