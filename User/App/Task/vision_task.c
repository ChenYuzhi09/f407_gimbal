/**
  ******************************************************************************
  * @file           : Vision_Task.c
  * @brief          : Vision task
  * @author         : Yan Yuanbin
  * @date           : 2023/07/23
  * @version        : v2.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include <string.h>
#include "cmsis_os.h"
#include "vision_task.h"
#include "control_task.h"
#include "ins_task.h"
#include "motor.h"
#include "shoot_control.h"
#include "bsp_dwt.h"
#include "usbd_cdc_if.h"
#include "main.h"
#include "clamp.h"
#include <math.h>

/* Private variables -----------------------------------------------------------*/

static void   vision_send_attitude(void);
VisionControl vision_control;
/* 2026-12-18 调试器 Watch 用：最近一次实际发送的上行负载（含 flags/seq/弹速/热量等）。 */
McuToHostPayload   vision_tx_payload;
McuToHostPayloadV2 vision_tx_payload_v2;
/* 默认 v1，收到合法 v2 帧后自动切到 v2 上行，向上位机 protocol_version 切换兼容。 */
volatile uint8_t vision_protocol_version = VISION_PROTOCOL_VERSION_1;
/* 己方蓝，敌方红。换边时可通过 Watch 修改，重启恢复红色。 */
volatile uint8_t vision_enemy_color = VISION_ENEMY_RED;
/* 2026-12-18 主机 v2 速度前馈增益，联调按 0.5 -> 1.0 渐进放开。 */
volatile float vision_host_ff_gain = VISION_HOST_FF_GAIN_DEFAULT;
volatile bool  vision_host_ff_active;

static VisionTarget vision_target; /* USB 发布区，控制周期通过快照读取。 */
static uint8_t      vision_rx_frame[VISION_MAX_RX_FRAME_SIZE];
static uint32_t     vision_rx_length;
static uint16_t     vision_error_code;
/* 2026-12-18 上位机目标角差分状态，仅用于 v1 生成 100 Hz 更新一次的速度前馈。 */
#if VISION_VELOCITY_FF_ENABLE
static float    vision_yaw_vel_ff;
static float    vision_pitch_vel_ff;
static float    vision_prev_yaw_rad;
static float    vision_prev_pitch_rad;
static uint32_t vision_last_cmd_ms;
static bool     vision_has_prev_cmd;
#endif
/* 2026-12-18 协议 v2 主机速度前馈状态与切入重同步状态。 */
static bool     vision_host_ff_valid;
static uint32_t vision_host_ff_update_ms;
static bool     vision_ff_snapshot_have;
static uint32_t vision_ff_snapshot_ms;
static uint32_t vision_last_v2_valid_ms;
static bool     vision_v2_active;
static float    vision_v2_yaw_target;
static float    vision_v2_pitch_target;
/**
 * @brief structure that contains the information for the Vision.
 */
Vision_Info_Typedef Vision_Info;
/* USER CODE BEGIN Header_Vision_Task */
/**
* @brief Function implementing the StartVisionTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Vision_Task */
void vision_task(void *argument)
{
    /* USER CODE BEGIN Vision_Task */
    TickType_t last_wake = osKernelSysTick();

    /* Infinite loop */
    for (;;)
    {
        vision_send_attitude();

        osDelayUntil(&last_wake, 1);
    }
    /* USER CODE END Vision_Task */
}
//------------------------------------------------------------------------------

/* 2026-12-18 CRC16-CCITT：多项式 0x1021，初值 0xFFFF，无输入/输出反转。 */
static uint16_t vision_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i)
    {
        crc ^= (uint16_t) data[i] << 8;
        for (int bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x8000U) ? (uint16_t) ((crc << 1) ^ 0x1021U) : (uint16_t) (crc << 1);
        }
    }
    return crc;
}

/* 2026-12-17 填充 72 字节 v1 上行负载；v2 共用此上行前缀。 */
static void vision_attitude_encode(McuToHostPayload *payload, uint16_t seq)
{
    memset(payload, 0, sizeof(*payload));
    payload->seq         = seq;
    const uint8_t color = vision_enemy_color;
    payload->enemy_color = color == VISION_ENEMY_BLUE ? VISION_ENEMY_BLUE : VISION_ENEMY_RED;
    const bool aim_enabled = control_info.mode.input != CONTROL_OFF &&
                             control_info.gimbal.pitch.status.mode == GIMBAL_PITCH_VISION;
    /* 主机收到请求后才下发控制。目标有效性只用于本地接管，不能反过来阻塞上行请求。 */
    payload->flags = (uint8_t) (VISION_FLAG_IMU_VALID | VISION_FLAG_QUAT_VALID |
                               (aim_enabled ? VISION_FLAG_AIM_ENABLED : 0U));
    memcpy(payload->quat_wxyz, ins_info.imu.quaternion, sizeof(payload->quat_wxyz));
    payload->yaw_imu_rad   = ins_info.control.angle_rad.yaw;
    payload->pitch_imu_rad = ins_info.control.angle_rad.pitch;
    memcpy(payload->gyro_raw_rads, ins_info.imu.gyro_rad_s, sizeof(payload->gyro_raw_rads));
    memcpy(payload->accel_raw_ms2, ins_info.imu.accel_m_s2, sizeof(payload->accel_raw_ms2));
    payload->yaw_enc_raw_rad   = DM_Yaw_Motor.Data.Position_Rad;
    payload->pitch_enc_raw_rad = DM_Pitch_Motor.Data.Position_Rad;
    payload->v_prev_ms         = 24.0f;
    payload->heat_remaining    = 100.0f;
}

/* 2026-12-18 填充 84 字节 v2 上行负载；前 72 字节与 v1 保持一致。 */
static void vision_attitude_encode_v2(McuToHostPayloadV2 *payload, uint16_t seq)
{
    vision_attitude_encode(&vision_tx_payload, seq);
    memcpy(payload, &vision_tx_payload, sizeof(vision_tx_payload));
    uint16_t status = 0U;
    if (shoot_control.status.friction_ready)
    {
        status |= VISION_STATUS_FRICTION_READY;
    }
    if (shoot_control.status.feeder_ready)
    {
        status |= VISION_STATUS_FEEDER_READY;
    }
    if (vision_host_ff_active)
    {
        status |= VISION_STATUS_FF_ACTIVE;
    }
    payload->mcu_ts_us         = (uint32_t) DWT_GetTimeline_us();
    payload->status_flags      = status;
    payload->last_fire_ack_id  = shoot_control.status.last_fire_ack_id;
    payload->shots_fired_count = shoot_control.status.shots_fired_count;
    payload->error_code        = vision_error_code;
}

/* 2026-12-18 向视觉上位机发送上行状态帧；默认 v1 74 字节，切换 v2 后发送 90 字节 CRC 帧。 */
static void vision_send_attitude(void)
{
    static uint8_t  tx_buf[2][VISION_V2_TX_FRAME_SIZE];
    static uint8_t  next_buf;                 // 用0号还是1号缓冲，函数退出保持
    static uint16_t tx_seq;                   // 下位机发送帧号，每发出成功一帧递增
    uint8_t        *frame = tx_buf[next_buf]; // 选中那块缓冲第 0 个字节的地址
    taskENTER_CRITICAL();
    if (ins_info.valid)
    {
        uint16_t frame_len;
        if (vision_protocol_version == VISION_PROTOCOL_VERSION_2)
        {
            vision_attitude_encode_v2(&vision_tx_payload_v2, tx_seq);
            frame[0] = VISION_FRAME_HEADER;
            frame[1] = VISION_PROTOCOL_VERSION_2;
            frame[2] = (uint8_t) VISION_V2_TX_PAYLOAD_SIZE;
            memcpy(&frame[3], &vision_tx_payload_v2, sizeof(vision_tx_payload_v2));
            const uint16_t crc                    = vision_crc16_ccitt(&frame[1], 2U + VISION_V2_TX_PAYLOAD_SIZE);
            frame[3U + VISION_V2_TX_PAYLOAD_SIZE] = (uint8_t) (crc & 0xFFU);
            frame[4U + VISION_V2_TX_PAYLOAD_SIZE] = (uint8_t) (crc >> 8);
            frame[5U + VISION_V2_TX_PAYLOAD_SIZE] = VISION_FRAME_FOOTER;
            frame_len                             = VISION_V2_TX_FRAME_SIZE;
        }
        else
        {
            vision_attitude_encode(&vision_tx_payload, tx_seq);
            frame[0] = VISION_FRAME_HEADER;
            memcpy(&frame[1], &vision_tx_payload, sizeof(vision_tx_payload));
            frame[VISION_TX_FRAME_SIZE - 1U] = VISION_FRAME_FOOTER;
            frame_len                        = VISION_TX_FRAME_SIZE;
        }

        /* USB 接受本帧后才切换缓冲区并递增帧号。 */
        if (CDC_Transmit_FS(frame, frame_len) == USBD_OK)
        {
            ++tx_seq;
            next_buf ^= 1U;
        }
    }
    taskEXIT_CRITICAL();
}

/* 2026-12-18 将角度回绕到 [-pi, pi)，使用 remainderf 避免超大值循环卡死。 */
static float vision_wrap_pi(float angle)
{
    return remainderf(angle, 6.28318530f);
}

#if VISION_VELOCITY_FF_ENABLE
/* 2026-12-18 从 v2 切回 v1 或切到 v2 时清理旧差分低速滤波状态。 */
static void vision_local_ff_reset(void)
{
    vision_yaw_vel_ff   = 0.0f;
    vision_pitch_vel_ff = 0.0f;
    vision_has_prev_cmd = false;
}
#endif

/* 2026-12-17 解码 16 字节 v1 HostToMcuPayload；control_active/fire 仅接受 0/1。 */
static bool vision_target_decode_v1(const uint8_t *payload_bytes, uint32_t now_ms)
{
    HostToMcuPayload payload;
    memcpy(&payload, payload_bytes, sizeof(payload));
    if (payload.control_active > 1U || payload.fire > 1U)
    {
        vision_error_code |= VISION_ERROR_TARGET_REJECTED;
        return false;
    }
    const VisionCommandMode mode       = !payload.control_active ? VISION_COMMAND_RELEASE : (payload.fire ? VISION_COMMAND_FIRE : VISION_COMMAND_TRACK);
    const bool              finite_cmd = isfinite(payload.yaw_cmd_rad) && isfinite(payload.pitch_cmd_rad);
    if (mode != VISION_COMMAND_RELEASE && !finite_cmd)
    {
        vision_error_code |= VISION_ERROR_TARGET_REJECTED;
        return false;
    }
    /* 2026-12-18 上位机目标角转回本板横装 IMU 坐标系：Yaw +90° 回绕，Pitch 反号；Pitch 先做硬限位。 */
    const float host_yaw_rad   = finite_cmd ? payload.yaw_cmd_rad : 0.0f;
    const float host_pitch_rad = finite_cmd ? clamp_float(payload.pitch_cmd_rad, VISION_PITCH_HARD_MIN_RAD, VISION_PITCH_HARD_MAX_RAD) : 0.0f;
    const float yaw_imu_rad    = vision_wrap_pi(host_yaw_rad + VISION_HOST_TO_IMU_YAW_OFFSET_RAD);
    const float pitch_imu_rad  = VISION_HOST_TO_IMU_PITCH_SIGN * host_pitch_rad;
#if VISION_VELOCITY_FF_ENABLE
    if (mode == VISION_COMMAND_RELEASE)
    {
        vision_local_ff_reset();
    }
    else
    {
        const uint32_t elapsed_ms = now_ms - vision_last_cmd_ms;
        if (vision_has_prev_cmd && elapsed_ms >= VISION_TARGET_TIMEOUT_MS)
        {
            vision_has_prev_cmd = false;
            vision_yaw_vel_ff   = 0.0f;
            vision_pitch_vel_ff = 0.0f;
        }
        if (vision_has_prev_cmd)
        {
            /* 同一毫秒内多帧时不做差分，避免 dt=0 被下限放大成前馈尖峰。 */
            if (elapsed_ms > 0U)
            {
                const float dt         = clamp_float((float) elapsed_ms * 0.001f,
                                                     VISION_FF_DT_MIN_S, VISION_FF_DT_MAX_S);
                const float raw_yaw_ff = clamp_float(
                    vision_wrap_pi(yaw_imu_rad - vision_prev_yaw_rad) / dt,
                    -VISION_YAW_FF_MAX_RAD_S, VISION_YAW_FF_MAX_RAD_S);
                const float raw_pitch_ff = clamp_float((pitch_imu_rad - vision_prev_pitch_rad) / dt,
                                                       -VISION_PITCH_FF_MAX_RAD_S, VISION_PITCH_FF_MAX_RAD_S);
                vision_yaw_vel_ff        = VISION_FF_KEEP * vision_yaw_vel_ff + VISION_FF_NEW * raw_yaw_ff;
                vision_pitch_vel_ff      = VISION_FF_KEEP * vision_pitch_vel_ff + VISION_FF_NEW * raw_pitch_ff;
            }
        }
        else
        {
            vision_yaw_vel_ff   = 0.0f;
            vision_pitch_vel_ff = 0.0f;
        }
        vision_prev_yaw_rad   = yaw_imu_rad;
        vision_prev_pitch_rad = pitch_imu_rad;
        vision_last_cmd_ms    = now_ms;
        vision_has_prev_cmd   = true;
    }
#endif
    const VisionTarget target = {
        .yaw_rad = yaw_imu_rad,
#if VISION_VELOCITY_FF_ENABLE
        .yaw_rate_rad_s = vision_yaw_vel_ff,
#else
        .yaw_rate_rad_s = 0.0f,
#endif
        .yaw_accel_rad_s2 = 0.0f,
        .pitch_rad        = pitch_imu_rad,
#if VISION_VELOCITY_FF_ENABLE
        .pitch_rate_rad_s = vision_pitch_vel_ff,
#else
        .pitch_rate_rad_s = 0.0f,
#endif
        .pitch_accel_rad_s2 = 0.0f,
        .mode               = mode,
        .last_update_ms     = now_ms,
        .frame_count        = vision_target.frame_count + 1U,
        .received           = true,
        .fire_req_id_valid  = false,
        .fire_req_id        = 0U,
    };
    vision_target         = target;
    vision_host_ff_valid  = false;
    vision_host_ff_active = false;
    vision_v2_active      = false;
    return true;
}

/* 2026-12-18 解码 28 字节 v2 负载：主机解析速度前馈、fire_req_id、切入重同步与单步跳变保护。 */
static bool vision_target_decode_v2(const uint8_t *payload_bytes, uint32_t now_ms)
{
    HostToMcuPayloadV2 payload;
    memcpy(&payload, payload_bytes, sizeof(payload));
    if (payload.control_active > 1U || payload.fire > 1U)
    {
        vision_error_code |= VISION_ERROR_TARGET_REJECTED;
        return false;
    }
    const VisionCommandMode mode       = !payload.control_active ? VISION_COMMAND_RELEASE : (payload.fire ? VISION_COMMAND_FIRE : VISION_COMMAND_TRACK);
    const bool              finite_cmd = isfinite(payload.yaw_cmd_rad) && isfinite(payload.pitch_cmd_rad);
    if (payload.control_active && !finite_cmd)
    {
        vision_error_code |= VISION_ERROR_TARGET_REJECTED;
        return false;
    }
    const bool  was_v2         = vision_protocol_version == VISION_PROTOCOL_VERSION_2;
    const float host_yaw_rad   = finite_cmd ? payload.yaw_cmd_rad : 0.0f;
    const float host_pitch_rad = finite_cmd ? clamp_float(payload.pitch_cmd_rad, VISION_PITCH_HARD_MIN_RAD, VISION_PITCH_HARD_MAX_RAD) : 0.0f;
    const float raw_yaw_imu    = vision_wrap_pi(host_yaw_rad + VISION_HOST_TO_IMU_YAW_OFFSET_RAD);
    const float raw_pitch_imu  = VISION_HOST_TO_IMU_PITCH_SIGN * host_pitch_rad;

    float carried_yaw_ff   = was_v2 ? vision_target.yaw_rate_rad_s : 0.0f;
    float carried_pitch_ff = was_v2 ? vision_target.pitch_rate_rad_s : 0.0f;
    float yaw_imu_rad   = raw_yaw_imu;
    float pitch_imu_rad = raw_pitch_imu;
    if (mode == VISION_COMMAND_RELEASE)
    {
        vision_v2_active = false;
    }
    else
    {
        /* 2026-12-19 断流超过 100 ms 后恢复时强制按当前 IMU 重同步，避免目标停留在旧姿态。 */
        if (vision_v2_active && vision_target.received && (uint32_t) (now_ms - vision_target.last_update_ms) >= VISION_TARGET_TIMEOUT_MS)
        {
            vision_v2_active = false;
        }
        if (!vision_v2_active)
        {
            /* 2026-12-18 切入时刻先用当前 IMU 姿态作为内部目标，再经单步限幅逼近主机目标。 */
            vision_v2_yaw_target   = (ins_info.valid && isfinite(ins_info.control.angle_rad.yaw)) ? ins_info.control.angle_rad.yaw : raw_yaw_imu;
            vision_v2_pitch_target = (ins_info.valid && isfinite(ins_info.control.angle_rad.pitch)) ? ins_info.control.angle_rad.pitch : raw_pitch_imu;
            vision_v2_active       = true;
        }
        float yaw_delta         = vision_wrap_pi(raw_yaw_imu - vision_v2_yaw_target);
        yaw_delta               = clamp_float(yaw_delta, -VISION_TARGET_MAX_STEP_RAD, VISION_TARGET_MAX_STEP_RAD);
        vision_v2_yaw_target    = vision_wrap_pi(vision_v2_yaw_target + yaw_delta);
        const float pitch_delta = clamp_float(raw_pitch_imu - vision_v2_pitch_target,
                                              -VISION_TARGET_MAX_STEP_RAD, VISION_TARGET_MAX_STEP_RAD);
        vision_v2_pitch_target += pitch_delta;

        /* 只清除与本轴目标增量反向的旧前馈。新帧有效前馈在下方直接覆盖。 */
        if (yaw_delta * carried_yaw_ff < 0.0f)
        {
            carried_yaw_ff = 0.0f;
        }
        if (pitch_delta * carried_pitch_ff < 0.0f)
        {
            carried_pitch_ff = 0.0f;
        }
        yaw_imu_rad   = vision_v2_yaw_target;
        pitch_imu_rad = vision_v2_pitch_target;
    }

    const bool host_ff_valid    = payload.control_active != 0U && (payload.flags & VISION_HOST_FLAG_FF_VALID) != 0U && isfinite(payload.yaw_rate_ff_rads) && isfinite(payload.pitch_rate_ff_rads);
    if (!was_v2)
    {
#if VISION_VELOCITY_FF_ENABLE
        vision_local_ff_reset();
#endif
    }
    if (host_ff_valid)
    {
        /* 2026-12-20 主机已在主机坐标系施加 tx_*_sign；本板再统一做主机→IMU 坐标变换。
         * Yaw 仅偏置 +90°，速率符号保持不变；Pitch 与目标角一致乘 SIGN，避免正反馈。 */
        const float gain          = isfinite(vision_host_ff_gain) ? clamp_float(vision_host_ff_gain, 0.0f, 1.0f) : 0.0f;
        const float pitch_rate_ff = VISION_HOST_TO_IMU_PITCH_SIGN * payload.pitch_rate_ff_rads;
        carried_yaw_ff            = clamp_float(gain * payload.yaw_rate_ff_rads,
                                                -VISION_YAW_FF_MAX_RAD_S, VISION_YAW_FF_MAX_RAD_S);
        carried_pitch_ff          = clamp_float(gain * pitch_rate_ff,
                                                -VISION_PITCH_FF_MAX_RAD_S, VISION_PITCH_FF_MAX_RAD_S);
        vision_host_ff_valid      = true;
        vision_host_ff_update_ms  = now_ms;
        vision_host_ff_active     = true;
    }
    else
    {
        vision_host_ff_valid  = false;
        vision_host_ff_active = false;
    }

    const VisionTarget target = {
        .yaw_rad            = yaw_imu_rad,
        .yaw_rate_rad_s     = carried_yaw_ff,
        .yaw_accel_rad_s2   = 0.0f,
        .pitch_rad          = pitch_imu_rad,
        .pitch_rate_rad_s   = carried_pitch_ff,
        .pitch_accel_rad_s2 = 0.0f,
        .mode               = mode,
        .last_update_ms     = now_ms,
        .frame_count        = vision_target.frame_count + 1U,
        .received           = true,
        .fire_req_id_valid  = true,
        .fire_req_id        = payload.fire_req_id,
    };
    vision_target = target;
    return true;
}

/* 2026-12-19 丢弃接收缓冲前 count 字节，用于整帧丢弃或字节重同步。 */
static void vision_rx_consume(uint32_t count)
{
    if (count >= vision_rx_length)
    {
        vision_rx_length = 0U;
        return;
    }
    vision_rx_length -= count;
    memmove(vision_rx_frame, &vision_rx_frame[count], vision_rx_length);
}

/* 2026-12-19 v1/v2 自适应收包：v2 错误帧整帧 34 B 丢弃，绝不回落载荷内部按 v1 解析。 */
void vision_frame_receive(const uint8_t *data, uint32_t length)
{
    const uint32_t now_ms = HAL_GetTick();
    for (uint32_t i = 0; i < length; ++i)
    {
        if (vision_rx_length >= sizeof(vision_rx_frame))
        {
            vision_rx_consume(1U);
        }
        vision_rx_frame[vision_rx_length++] = data[i];
        bool progress                       = true;
        while (progress && vision_rx_length > 0U)
        {
            progress = false;
            if (vision_rx_frame[0] != VISION_FRAME_HEADER)
            {
                vision_rx_consume(1U);
                progress = true;
                continue;
            }
            if (vision_rx_length < 3U)
            {
                break;
            }
            const bool v2_version = vision_rx_frame[1] == VISION_PROTOCOL_VERSION_2;
            const bool v2_length  = vision_rx_frame[2] == (uint8_t) VISION_V2_RX_PAYLOAD_SIZE;
            const bool v2_exact   = v2_version && v2_length;
            /* v2 生效后 100 ms 内严格丢弃损坏帧；长时间无有效 v2 才允许回退解析 v1。 */
            const bool v2_mode     = vision_protocol_version == VISION_PROTOCOL_VERSION_2;
            const bool v2_strict   = v2_mode && (uint32_t) (now_ms - vision_last_v2_valid_ms) < VISION_TARGET_TIMEOUT_MS;
            const bool v2_fallback = v2_mode && !v2_strict;

            if (v2_exact)
            {
                if (vision_rx_length < VISION_V2_RX_FRAME_SIZE)
                {
                    break;
                }
                const uint8_t *frame     = vision_rx_frame;
                const uint16_t crc_calc  = vision_crc16_ccitt(&frame[1], 2U + VISION_V2_RX_PAYLOAD_SIZE);
                const uint16_t crc_frame = (uint16_t) frame[3U + VISION_V2_RX_PAYLOAD_SIZE] | ((uint16_t) frame[4U + VISION_V2_RX_PAYLOAD_SIZE] << 8);
                if (frame[VISION_V2_RX_FRAME_SIZE - 1U] == VISION_FRAME_FOOTER && crc_calc == crc_frame && vision_target_decode_v2(&frame[3], now_ms))
                {
                    vision_protocol_version = VISION_PROTOCOL_VERSION_2;
                    vision_last_v2_valid_ms = now_ms;
                    vision_rx_consume(VISION_V2_RX_FRAME_SIZE);
                }
                else
                {
                    if (frame[VISION_V2_RX_FRAME_SIZE - 1U] == VISION_FRAME_FOOTER && crc_calc != crc_frame)
                    {
                        vision_error_code |= VISION_ERROR_CRC;
                    }
                    else
                    {
                        vision_error_code |= VISION_ERROR_FRAME;
                    }
                    /* 解析铁律：任一校验失败整帧丢弃，不扫描载荷内部。 */
                    vision_rx_consume(VISION_V2_RX_FRAME_SIZE);
                }
                progress = true;
                continue;
            }

            if (v2_strict)
            {
                if (v2_version || v2_length)
                {
                    if (vision_rx_length < VISION_V2_RX_FRAME_SIZE)
                    {
                        break;
                    }
                    vision_error_code |= VISION_ERROR_FRAME;
                    vision_rx_consume(VISION_V2_RX_FRAME_SIZE);
                }
                else
                {
                    /* 严格 v2 模式下不接受 v1 帧或噪声载荷，只做字节重同步。 */
                    vision_rx_consume(1U);
                }
                progress = true;
                continue;
            }

            if (v2_fallback && v2_version)
            {
                /* v2 回退期发现 version=0x02 但长度异常，按损坏 v2 帧整帧丢弃。 */
                if (vision_rx_length < VISION_V2_RX_FRAME_SIZE)
                {
                    break;
                }
                vision_error_code |= VISION_ERROR_FRAME;
                vision_rx_consume(VISION_V2_RX_FRAME_SIZE);
                progress = true;
                continue;
            }

            if (vision_rx_length < VISION_RX_FRAME_SIZE)
            {
                break;
            }
            if (vision_rx_frame[VISION_RX_FRAME_SIZE - 1U] == VISION_FRAME_FOOTER && vision_target_decode_v1(&vision_rx_frame[1], now_ms))
            {
                vision_protocol_version = VISION_PROTOCOL_VERSION_1;
                vision_rx_consume(VISION_RX_FRAME_SIZE);
            }
            else
            {
                vision_error_code |= VISION_ERROR_FRAME;
                vision_rx_consume(1U);
                progress = true;
            }
        }
    }
}

/* 2026-12-19 主机前馈失效后按 10 ms 线性衰减到 0；v1 仍沿用 100 ms 超时清零。 */
static float vision_decay_value(float value, float step)
{
    if (value > step)
    {
        return value - step;
    }
    if (value < -step)
    {
        return value + step;
    }
    return 0.0f;
}

/* 2026-12-23 自瞄真正接管的 0→1 沿：内部目标角先取当前 IMU 姿态，并撤掉携带的旧主机前馈。 */
void vision_target_resync(void)
{
    if (!ins_info.valid || !isfinite(ins_info.control.angle_rad.yaw) || !isfinite(ins_info.control.angle_rad.pitch))
    {
        return;
    }
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const float yaw_rad = ins_info.control.angle_rad.yaw;
    const float pitch_rad = ins_info.control.angle_rad.pitch;
    vision_v2_yaw_target = yaw_rad;
    vision_v2_pitch_target = pitch_rad;
    vision_v2_active = true;
#if VISION_VELOCITY_FF_ENABLE
    vision_local_ff_reset();
#endif
    vision_host_ff_valid = false;
    vision_host_ff_active = false;
    if (vision_target.received)
    {
        vision_target.yaw_rad = yaw_rad;
        vision_target.pitch_rad = pitch_rad;
        vision_target.yaw_rate_rad_s = 0.0f;
        vision_target.pitch_rate_rad_s = 0.0f;
        vision_control.sample.yaw_rad = yaw_rad;
        vision_control.sample.pitch_rad = pitch_rad;
        vision_control.sample.yaw_rate_rad_s = 0.0f;
        vision_control.sample.pitch_rate_rad_s = 0.0f;
    }
    __set_PRIMASK(key);
}

/* 2026-12-07 在短临界区复制最新目标，避免控制周期读到两帧混合的数据。 */
void vision_target_snapshot(VisionTarget *target)
{
    const uint32_t now_ms = HAL_GetTick();
    const uint32_t key    = __get_PRIMASK();
    __disable_irq();
    if (vision_protocol_version == VISION_PROTOCOL_VERSION_2)
    {
        uint32_t dt_ms = 1U;
        if (vision_ff_snapshot_have)
        {
            const uint32_t elapsed = now_ms - vision_ff_snapshot_ms;
            dt_ms                  = elapsed == 0U ? 1U : elapsed;
        }
        vision_ff_snapshot_have = true;
        vision_ff_snapshot_ms   = now_ms;
        /* 2026-12-19 断帧超过 20 ms 立即退出 ff_active，随后 10 ms 内线性衰减到 0（总时长 ≤30 ms）。 */
        if (vision_host_ff_valid && (uint32_t) (now_ms - vision_host_ff_update_ms) >= VISION_HOST_FF_TIMEOUT_MS)
        {
            vision_host_ff_active = false;
            vision_host_ff_valid  = false;
        }
        if (vision_target.received && (uint32_t) (now_ms - vision_target.last_update_ms) >= VISION_TARGET_TIMEOUT_MS)
        {
            /* 断流超时后下一次切入必须按当前 IMU 姿态重同步。 */
            vision_v2_active      = false;
            vision_host_ff_active = false;
            vision_host_ff_valid  = false;
        }
        if (!vision_host_ff_valid)
        {
            const float yaw_step           = VISION_YAW_FF_MAX_RAD_S * (float) dt_ms / (float) VISION_HOST_FF_DECAY_TIME_MS;
            const float pitch_step         = VISION_PITCH_FF_MAX_RAD_S * (float) dt_ms / (float) VISION_HOST_FF_DECAY_TIME_MS;
            vision_target.yaw_rate_rad_s   = vision_decay_value(vision_target.yaw_rate_rad_s, yaw_step);
            vision_target.pitch_rate_rad_s = vision_decay_value(vision_target.pitch_rate_rad_s, pitch_step);
        }
        vision_control.status.ff_decay_active = !vision_host_ff_valid &&
            (vision_target.yaw_rate_rad_s != 0.0f || vision_target.pitch_rate_rad_s != 0.0f);
    }
    else
    {
        vision_control.status.ff_decay_active = false;
    }
    *target = vision_target;
    __set_PRIMASK(key);
    /* 2026-12-18 v1 超时后前馈清零，避免快照继续携带旧目标角速度。 */
    if (vision_protocol_version != VISION_PROTOCOL_VERSION_2 && target->received && (uint32_t) (now_ms - target->last_update_ms) >= VISION_TARGET_TIMEOUT_MS)
    {
        target->yaw_rate_rad_s   = 0.0f;
        target->pitch_rate_rad_s = 0.0f;
    }
}
