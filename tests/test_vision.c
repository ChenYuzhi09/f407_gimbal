#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include "main.h"
#define taskENTER_CRITICAL() __disable_irq()
#define taskEXIT_CRITICAL() __set_PRIMASK(0U)
#include "../User/App/Task/vision_task.c"

ControlInfo control_info;
InsInfo ins_info;
DM_Motor_Info_Typedef DM_Yaw_Motor;
DM_Motor_Info_Typedef DM_Pitch_Motor;
ShootControl shoot_control;
FeederJam shoot_feeder_jam;
uint32_t test_primask;
static uint32_t now;
static uint8_t tx_frame[VISION_V2_TX_FRAME_SIZE];
static uint16_t tx_len;
static unsigned tx_count;
static uint8_t tx_result;

uint32_t HAL_GetTick(void) { return now; }
uint64_t DWT_GetTimeline_us(void) { return (uint64_t) now * 1000U; }
static float vision_float_decode(const uint8_t bytes[4])
{
    float value;
    memcpy(&value, bytes, sizeof(value));
    return value;
}
/* 2026-12-17 复制 USB 帧以验证 74 字节上行布局和忙状态下的双缓冲行为。 */
uint8_t CDC_Transmit_FS(uint8_t *data, uint16_t length)
{
    assert(length == VISION_TX_FRAME_SIZE || length == VISION_V2_TX_FRAME_SIZE);
    memcpy(tx_frame, data, length);
    tx_len = length;
    ++tx_count;
    return tx_result;
}
/* 2026-12-17 生成 0xA5 + HostToMcuPayload + 0x5A 的 18 字节下行帧。 */
static void make_frame(uint8_t data[VISION_RX_FRAME_SIZE], uint8_t active, uint8_t fire, float yaw, float pitch)
{
    HostToMcuPayload payload = {
        .seq = 0U,
        .control_active = active,
        .fire = fire,
        .yaw_cmd_rad = yaw,
        .pitch_cmd_rad = pitch,
        .reserved = 0U,
    };
    data[0] = VISION_FRAME_HEADER;
    memcpy(&data[1], &payload, sizeof(payload));
    data[VISION_RX_FRAME_SIZE - 1U] = VISION_FRAME_FOOTER;
}

/* 2026-12-18 生成协议 v2 34 字节下行 CRC 帧。 */
static void make_v2_frame(uint8_t data[VISION_V2_RX_FRAME_SIZE], const HostToMcuPayloadV2 *payload,
                          bool corrupt_crc)
{
    data[0] = VISION_FRAME_HEADER;
    data[1] = VISION_PROTOCOL_VERSION_2;
    data[2] = (uint8_t) VISION_V2_RX_PAYLOAD_SIZE;
    memcpy(&data[3], payload, sizeof(*payload));
    uint16_t crc = vision_crc16_ccitt(&data[1], 2U + VISION_V2_RX_PAYLOAD_SIZE);
    if (corrupt_crc)
    {
        crc ^= 1U;
    }
    data[3U + VISION_V2_RX_PAYLOAD_SIZE] = (uint8_t) (crc & 0xFFU);
    data[4U + VISION_V2_RX_PAYLOAD_SIZE] = (uint8_t) (crc >> 8);
    data[VISION_V2_RX_FRAME_SIZE - 1U] = VISION_FRAME_FOOTER;
}
/* 2026-12-17 验证新协议拆包、粘包、错位恢复、控制模式和上行布局。 */
int main(void)
{
    assert(sizeof(HostToMcuPayload) == VISION_RX_PAYLOAD_SIZE);
    assert(sizeof(McuToHostPayload) == VISION_TX_PAYLOAD_SIZE);
    VisionTarget target;
    vision_target_snapshot(&target);
    assert(!target.received);
    uint8_t frame[VISION_RX_FRAME_SIZE];
    make_frame(frame, 1U, 0U, 0.75f, -0.1f);
    now = 123U;
    vision_frame_receive(frame, 13U);
    vision_target_snapshot(&target);
    assert(!target.received);
    vision_frame_receive(&frame[13], VISION_RX_FRAME_SIZE - 13U);
    vision_target_snapshot(&target);
    assert(target.received && target.frame_count == 1U && target.last_update_ms == 123U);
    /* 2026-12-18 下行目标角转换到本板横装 IMU 坐标系：Yaw +90°，Pitch 反号。 */
    assert(fabsf(target.yaw_rad - (0.75f + VISION_HOST_TO_IMU_YAW_OFFSET_RAD)) < 0.0001f);
    assert(fabsf(target.pitch_rad - 0.1f) < 0.0001f);
    assert(target.mode == VISION_COMMAND_TRACK);
    assert(target.yaw_rate_rad_s == 0.0f && target.yaw_accel_rad_s2 == 0.0f);
    assert(target.pitch_rate_rad_s == 0.0f && target.pitch_accel_rad_s2 == 0.0f);

    uint8_t combined[2U * VISION_RX_FRAME_SIZE];
    make_frame(combined, 1U, 0U, 1.0f, 0.1f);
    make_frame(&combined[VISION_RX_FRAME_SIZE], 1U, 1U, 1.5f, 0.2f);
    vision_frame_receive(combined, sizeof(combined));
    test_primask = 1U;
    vision_target_snapshot(&target);
    assert(test_primask == 1U);
    test_primask = 0;
    assert(target.frame_count == 3U && target.mode == VISION_COMMAND_FIRE);
    assert(fabsf(target.yaw_rad - (1.5f + VISION_HOST_TO_IMU_YAW_OFFSET_RAD)) < 0.0001f);
    assert(target.pitch_rad == -0.2f);

    frame[VISION_RX_FRAME_SIZE - 1U] = 0;
    now = 150U;
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == 3U && target.last_update_ms == 123U);
    const uint8_t noise[] = { 0xFF, VISION_FRAME_HEADER, VISION_FRAME_HEADER, 0x00, VISION_FRAME_FOOTER };
    vision_frame_receive(noise, sizeof(noise));
    make_frame(frame, 1U, 0U, -0.5f, 0.25f);
    for (unsigned i = 0; i < sizeof(frame); ++i) vision_frame_receive(&frame[i], 1U);
    vision_target_snapshot(&target);
    assert(target.frame_count == 4U && target.last_update_ms == 150U);
    assert(fabsf(target.yaw_rad - (-0.5f + VISION_HOST_TO_IMU_YAW_OFFSET_RAD)) < 0.0001f);
    assert(target.pitch_rad == -0.25f);

    make_frame(frame, 2U, 0U, 0, 0);
    vision_frame_receive(frame, sizeof(frame));
    make_frame(frame, 1U, 0U, NAN, 0);
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == 4U);
    make_frame(frame, 0U, 0U, 0, 0);
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == 5U && target.mode == VISION_COMMAND_RELEASE);
    /* reserved 字段无校验语义。 */
    frame[13] = 0x12; frame[14] = 0x34; frame[15] = 0x56; frame[16] = 0x78;
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == 6U);
    /* 2026-12-18 上位机 Yaw +90° 超过 +pi 时回绕到 [-pi, pi)。 */
    make_frame(frame, 1U, 0U, 2.0f, 0.1f);
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == 7U);
    assert(fabsf(target.yaw_rad - (2.0f + VISION_HOST_TO_IMU_YAW_OFFSET_RAD - 6.28318530f)) < 0.0001f);
    assert(target.pitch_rad == -0.1f);

    /* 2026-12-18 速度前馈：release 重置后首帧速率为 0，10 ms 间隔按限幅差分与一阶低通输出。 */
    make_frame(frame, 0U, 0U, 0.0f, 0.0f);
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == 8U && target.yaw_rate_rad_s == 0.0f && target.pitch_rate_rad_s == 0.0f);
    now = 300U;
    make_frame(frame, 1U, 0U, 0.0f, 0.0f);
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == 9U);
    assert(target.yaw_rate_rad_s == 0.0f && target.pitch_rate_rad_s == 0.0f);
    now = 310U;
    make_frame(frame, 1U, 0U, 0.1f, 0.02f);
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == 10U);
    /* 内部坐标 Yaw 差分 0.1 rad / 0.01 s 限幅到 3 rad/s，Pitch 差分 -0.02 rad / 0.01 s 限幅到 -2 rad/s。 */
#if VISION_VELOCITY_FF_ENABLE
    assert(fabsf(target.yaw_rate_rad_s - 1.5f) < 0.0001f);
    assert(fabsf(target.pitch_rate_rad_s - (-1.0f)) < 0.0001f);
#else
    /* 速度前馈停用后目标角速度恒为 0。 */
    assert(target.yaw_rate_rad_s == 0.0f && target.pitch_rate_rad_s == 0.0f);
#endif
    /* 超过 VISION_TARGET_TIMEOUT_MS 未更新时重新起算，速度前馈清零。 */
    now = 420U;
    make_frame(frame, 1U, 0U, 0.1f, 0.02f);
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == 11U);
    assert(target.yaw_rate_rad_s == 0.0f && target.pitch_rate_rad_s == 0.0f);
    /* 2026-12-20 Pitch 硬限位按主机规格：主机 +28° / -24°，转回本板 -28° / +24°。 */
    make_frame(frame, 0U, 0U, 0.0f, 0.0f);
    vision_frame_receive(frame, sizeof(frame));
    now = 500U;
    make_frame(frame, 1U, 0U, 0.0f, 1.0f);
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == 13U);
    assert(target.pitch_rad == -VISION_PITCH_HARD_MAX_RAD);
    assert(fabsf(target.pitch_rad + 28.0f * DegreesToRadians) < 0.0002f);
    assert(target.yaw_rate_rad_s == 0.0f && target.pitch_rate_rad_s == 0.0f);
    make_frame(frame, 0U, 0U, 0.0f, 0.0f);
    vision_frame_receive(frame, sizeof(frame));
    now = 510U;
    make_frame(frame, 1U, 0U, 0.0f, -1.0f);
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == 15U);
    assert(target.pitch_rad == -VISION_PITCH_HARD_MIN_RAD);
    assert(fabsf(target.pitch_rad - 24.0f * DegreesToRadians) < 0.0002f);
    assert(target.yaw_rate_rad_s == 0.0f && target.pitch_rate_rad_s == 0.0f);

    vision_send_attitude();
    assert(tx_count == 0U);
    ins_info.valid = true;
    ins_info.imu.quaternion[0] = 1.0f;
    ins_info.control.angle_rad.yaw = 0.5f;
    ins_info.control.angle_rad.pitch = 0.7f;
    ins_info.imu.gyro_rad_s[0] = 0.1f;
    ins_info.imu.gyro_rad_s[1] = 0.2f;
    ins_info.imu.gyro_rad_s[2] = 0.3f;
    ins_info.imu.accel_m_s2[0] = 0.4f;
    ins_info.imu.accel_m_s2[1] = 0.5f;
    ins_info.imu.accel_m_s2[2] = 9.8f;
    DM_Yaw_Motor.Data.Position_Rad = 0.12f;
    DM_Pitch_Motor.Data.Position_Rad = 0.34f;
    vision_control.status.requested = false;
    vision_send_attitude();
    uint16_t seq;
    memcpy(&seq, &tx_frame[1], sizeof(seq));
    assert(tx_count == 1U && seq == 0U);
    assert(tx_frame[0] == VISION_FRAME_HEADER && tx_frame[VISION_TX_FRAME_SIZE - 1U] == VISION_FRAME_FOOTER);
    assert(tx_frame[3] == 0U); /* 己方蓝，敌方红。 */
    /* 2026-12-18 手动模式仅上报 IMU/四元数有效（0x06），自瞄请求开启后附加 AIM_ENABLED 位（0x07）。 */
    assert(tx_frame[4] == (VISION_FLAG_IMU_VALID | VISION_FLAG_QUAT_VALID));
    assert(tx_frame[4] == 0x06U);
    assert(vision_float_decode(&tx_frame[5]) == 1.0f);
    assert(vision_float_decode(&tx_frame[21]) == 0.5f && vision_float_decode(&tx_frame[25]) == 0.7f);
    assert(vision_float_decode(&tx_frame[29]) == 0.0f);
    assert(vision_float_decode(&tx_frame[33]) == 0.1f && vision_float_decode(&tx_frame[37]) == 0.2f &&
           vision_float_decode(&tx_frame[41]) == 0.3f);
    assert(vision_float_decode(&tx_frame[45]) == 0.4f && vision_float_decode(&tx_frame[49]) == 0.5f &&
           vision_float_decode(&tx_frame[53]) == 9.8f);
    assert(vision_float_decode(&tx_frame[57]) == 0.12f && vision_float_decode(&tx_frame[61]) == 0.34f);
    assert(vision_float_decode(&tx_frame[65]) == 24.0f && vision_float_decode(&tx_frame[69]) == 100.0f);

    /* 尚无目标时也必须先发出请求，否则主机不会下发首个目标。 */
    vision_control.status.target_valid = false;
    vision_control.status.requested = true;
    vision_control.sample.mode = VISION_COMMAND_RELEASE;
    control_info.mode.input = CONTROL_REMOTE;
    control_info.gimbal.pitch.status.mode = GIMBAL_PITCH_VISION;
    vision_send_attitude();
    memcpy(&seq, &tx_frame[1], sizeof(seq));
    assert(tx_count == 2U && seq == 1U);
    assert(tx_frame[4] == 0x07U);
    /* 接管后保持请求。 */
    vision_control.status.target_valid = true;
    vision_send_attitude();
    memcpy(&seq, &tx_frame[1], sizeof(seq));
    assert(tx_count == 3U && seq == 2U);
    assert(tx_frame[4] == (VISION_FLAG_AIM_ENABLED | VISION_FLAG_IMU_VALID | VISION_FLAG_QUAT_VALID));
    assert(tx_frame[4] == 0x07U);

    /* USB 忙时未成功发送的帧号不丢失，下一次成功帧复用同一帧号。 */
    tx_result = USBD_BUSY;
    vision_send_attitude();
    memcpy(&seq, &tx_frame[1], sizeof(seq));
    assert(tx_count == 4U && seq == 3U);
    tx_result = USBD_OK;
    vision_send_attitude();
    memcpy(&seq, &tx_frame[1], sizeof(seq));
    assert(tx_count == 5U && seq == 3U);
    vision_send_attitude();
    memcpy(&seq, &tx_frame[1], sizeof(seq));
    assert(tx_count == 6U && seq == 4U);
    assert(tx_len == VISION_TX_FRAME_SIZE);

    /* 2026-12-18 协议 v2：CRC 自检向量、字段布局及 v1/v2 自动切换。 */
    const uint8_t crc_vector[] = "123456789";
    assert(vision_crc16_ccitt(crc_vector, 9U) == 0x29B1U);
    assert(sizeof(HostToMcuPayloadV2) == VISION_V2_RX_PAYLOAD_SIZE);
    assert(sizeof(McuToHostPayloadV2) == VISION_V2_TX_PAYLOAD_SIZE);
    assert(offsetof(HostToMcuPayloadV2, fire_req_id) == 6U);
    assert(offsetof(HostToMcuPayloadV2, yaw_cmd_rad) == 8U);
    assert(offsetof(HostToMcuPayloadV2, yaw_rate_ff_rads) == 16U);
    assert(offsetof(HostToMcuPayloadV2, host_ts_us) == 24U);
    assert(offsetof(McuToHostPayloadV2, mcu_ts_us) == 72U);
    assert(offsetof(McuToHostPayloadV2, status_flags) == 76U);
    assert(offsetof(McuToHostPayloadV2, last_fire_ack_id) == 78U);
    assert(offsetof(McuToHostPayloadV2, shots_fired_count) == 80U);
    assert(offsetof(McuToHostPayloadV2, error_code) == 82U);

    /* 首帧 v2 切入：当前 IMU 姿态作为重同步起点，主机前馈按增益直接使用。 */
    now = 1000U;
    ins_info.valid = true;
    ins_info.control.angle_rad.yaw = 0.1f + VISION_HOST_TO_IMU_YAW_OFFSET_RAD;
    ins_info.control.angle_rad.pitch = 0.05f;
    vision_host_ff_gain = 0.5f;
    HostToMcuPayloadV2 v2 = {
        .seq = 1U,
        .control_active = 1U,
        .fire = 0U,
        .flags = VISION_HOST_FLAG_FF_VALID,
        .fire_req_id = 7U,
        .yaw_cmd_rad = 0.1f,
        .pitch_cmd_rad = -0.05f,
        .yaw_rate_ff_rads = 3.0f,
        .pitch_rate_ff_rads = 2.0f,
        .host_ts_us = 123456U,
    };
    uint8_t v2frame[VISION_V2_RX_FRAME_SIZE];
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, 13U);
    vision_frame_receive(&v2frame[13], VISION_V2_RX_FRAME_SIZE - 13U);
    vision_target_snapshot(&target);
    assert(vision_protocol_version == VISION_PROTOCOL_VERSION_2);
    assert(target.fire_req_id_valid && target.fire_req_id == 7U);
    assert(target.mode == VISION_COMMAND_TRACK);
    assert(fabsf(target.yaw_rad - (0.1f + VISION_HOST_TO_IMU_YAW_OFFSET_RAD)) < 0.0001f);
    assert(fabsf(target.pitch_rad - 0.05f) < 0.0001f);
    assert(fabsf(target.yaw_rate_rad_s - 1.5f) < 0.0001f);
    /* 2026-12-20 主机 Pitch 前馈在主机坐标系，进入本板坐标系需与目标角同乘 SIGN。 */
    assert(fabsf(target.pitch_rate_rad_s - (-1.0f)) < 0.0001f);
    assert(vision_host_ff_active);

    /* v2 上行 90 字节：CRC、扩展字段和状态位布局。 */
    vision_control.status.requested = false;
    vision_control.status.target_valid = true;
    control_info.mode.input = CONTROL_OFF;
    vision_enemy_color = 1U;
    vision_send_attitude();
    assert(tx_frame[5] == 1U && tx_frame[6] == 0x06U);
    control_info.mode.input = CONTROL_REMOTE;
    control_info.gimbal.pitch.status.mode = GIMBAL_PITCH_MANUAL;
    vision_control.status.requested = true;
    vision_send_attitude();
    assert(tx_frame[6] == 0x06U);
    vision_enemy_color = 99U;
    vision_send_attitude();
    assert(tx_frame[5] == 0U);
    vision_enemy_color = 0U;
    control_info.gimbal.pitch.status.mode = GIMBAL_PITCH_VISION;
    vision_control.status.target_valid = false;
    shoot_control.status.friction_ready = true;
    shoot_control.status.feeder_ready = true;
    shoot_control.status.last_fire_ack_id = 7U;
    shoot_control.status.shots_fired_count = 3U;
    vision_send_attitude();
    assert(tx_len == VISION_V2_TX_FRAME_SIZE);
    assert(tx_frame[5] == 0U && tx_frame[6] == 0x07U);
    assert(tx_frame[0] == VISION_FRAME_HEADER && tx_frame[1] == VISION_PROTOCOL_VERSION_2 &&
           tx_frame[2] == VISION_V2_TX_PAYLOAD_SIZE && tx_frame[VISION_V2_TX_FRAME_SIZE - 1U] == VISION_FRAME_FOOTER);
    const uint16_t tx_crc = vision_crc16_ccitt(&tx_frame[1], 2U + VISION_V2_TX_PAYLOAD_SIZE);
    assert(tx_frame[3U + VISION_V2_TX_PAYLOAD_SIZE] == (uint8_t) (tx_crc & 0xFFU));
    assert(tx_frame[4U + VISION_V2_TX_PAYLOAD_SIZE] == (uint8_t) (tx_crc >> 8));
    assert(vision_tx_payload_v2.mcu_ts_us == now * 1000U);
    assert(vision_tx_payload_v2.status_flags ==
           (VISION_STATUS_FRICTION_READY | VISION_STATUS_FEEDER_READY | VISION_STATUS_FF_ACTIVE));
    assert(vision_tx_payload_v2.last_fire_ack_id == 7U && vision_tx_payload_v2.shots_fired_count == 3U);

    /* 主机前馈 20 ms 超时后 10 ms 线性衰减，从最后一帧算起 30 ms 到 0，并同步清 ff_active。 */
    vision_host_ff_gain = 1.0f;
    v2.seq = 2U;
    v2.yaw_rate_ff_rads = 3.0f;
    v2.pitch_rate_ff_rads = 2.0f;
    now = 1010U;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(fabsf(target.yaw_rate_rad_s - 3.0f) < 0.0001f && fabsf(target.pitch_rate_rad_s - (-2.0f)) < 0.0001f);
    assert(vision_host_ff_active);
    for (now = 1011U; now < 1030U; ++now)
    {
        vision_target_snapshot(&target);
        assert(vision_host_ff_active);
        assert(fabsf(target.yaw_rate_rad_s - 3.0f) < 0.001f);
    }
    now = 1030U;
    vision_target_snapshot(&target);
    assert(!vision_host_ff_active);
    assert(fabsf(target.yaw_rate_rad_s - 2.7f) < 0.001f);
    assert(fabsf(target.pitch_rate_rad_s - (-1.8f)) < 0.001f);
    for (now = 1031U; now <= 1038U; ++now)
    {
        vision_target_snapshot(&target);
    }
    assert(fabsf(target.yaw_rate_rad_s - 0.3f) < 0.001f);
    assert(fabsf(target.pitch_rate_rad_s - (-0.2f)) < 0.001f);
    now = 1039U;
    vision_target_snapshot(&target);
    assert(fabsf(target.yaw_rate_rad_s) < 0.001f && fabsf(target.pitch_rate_rad_s) < 0.001f);

    /* CRC 错误帧丢弃，不更新目标也不切换协议；错误码置 CRC 位。 */
    const uint32_t frames_before = target.frame_count;
    const uint16_t errors_before = vision_tx_payload_v2.error_code;
    now = 1100U;
    make_v2_frame(v2frame, &v2, true);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == frames_before);
    assert((vision_error_code & VISION_ERROR_CRC) != 0U);
    (void) errors_before;

    /* v2 fire_req_id 与 FIRE 模式透传，以及 ff_valid=0 时开始衰减。 */
    v2.seq = 3U;
    v2.control_active = 1U;
    v2.fire = 1U;
    v2.flags = VISION_HOST_FLAG_FIRE_EDGE;
    v2.fire_req_id = 9U;
    now = 1200U;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(target.mode == VISION_COMMAND_FIRE && target.fire_req_id == 9U && target.fire_req_id_valid);
    assert(!vision_host_ff_active);
    assert(target.yaw_rate_rad_s == 0.0f);

    /* 2026-12-19 v2 模式下 payload_len/version 损坏帧整帧丢弃，不回落 v1 解析更新目标。 */
    const uint32_t frames_before_bad = target.frame_count;
    now = 1250U;
    v2.seq = 4U;
    v2.control_active = 1U;
    v2.fire = 0U;
    v2.flags = 0U;
    v2.fire_req_id = 10U;
    v2.yaw_cmd_rad = 0.2f;
    v2.pitch_cmd_rad = 0.0f;
    v2.yaw_rate_ff_rads = 0.0f;
    v2.pitch_rate_ff_rads = 0.0f;
    make_v2_frame(v2frame, &v2, false);
    v2frame[2] = 27U;
    v2frame[17] = VISION_FRAME_FOOTER;
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == frames_before_bad);
    assert(vision_protocol_version == VISION_PROTOCOL_VERSION_2);
    make_v2_frame(v2frame, &v2, false);
    v2frame[1] = 0x03U;
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == frames_before_bad);
    now = 1270U;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == frames_before_bad + 1U);
    assert((vision_error_code & VISION_ERROR_FRAME) != 0U); /* 好帧不清除历史告警。 */

    /* 2026-12-19 断流超过 100 ms 恢复时按当前 IMU 姿态重同步，避免沿用旧目标猛甩。 */
    now = 1300U;
    v2.seq = 5U;
    v2.yaw_cmd_rad = 0.2f;
    v2.pitch_cmd_rad = -0.05f;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    const uint32_t frames_before_resume = target.frame_count;
    now = 1450U;
    vision_target_snapshot(&target);
    ins_info.control.angle_rad.yaw = 0.4f + VISION_HOST_TO_IMU_YAW_OFFSET_RAD;
    ins_info.control.angle_rad.pitch = 0.03f;
    v2.seq = 6U;
    v2.yaw_cmd_rad = 0.4f;
    v2.pitch_cmd_rad = -0.03f;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(target.frame_count == frames_before_resume + 1U);
    assert(fabsf(target.yaw_rad - (0.4f + VISION_HOST_TO_IMU_YAW_OFFSET_RAD)) < 0.0001f);
    assert(fabsf(target.pitch_rad - 0.03f) < 0.0001f);

    /* 2026-12-23 自瞄真正接管时（target_valid 0→1）内部目标从当前 IMU 姿态重新起步，不再追旧目标。 */
    vision_control.status.target_valid = true;
    ins_info.control.angle_rad.yaw = 0.8f;
    ins_info.control.angle_rad.pitch = 0.02f;
    vision_target_resync();
    vision_target_snapshot(&target);
    assert(fabsf(target.yaw_rad - 0.8f) < 0.0001f && fabsf(target.pitch_rad - 0.02f) < 0.0001f);
    assert(target.yaw_rate_rad_s == 0.0f && target.pitch_rate_rad_s == 0.0f);
    assert(!vision_host_ff_active);
    /* 重同步后的下一帧仍受单帧 ≤20° 跳变限制，主机前馈重新生效。 */
    v2.seq = 7U;
    v2.flags = VISION_HOST_FLAG_FF_VALID;
    v2.yaw_cmd_rad = 0.8f - VISION_HOST_TO_IMU_YAW_OFFSET_RAD + 0.5f;
    v2.pitch_cmd_rad = -(0.02f + 0.5f);
    v2.yaw_rate_ff_rads = 1.0f;
    v2.pitch_rate_ff_rads = 0.5f;
    now = 1500U;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(fabsf(target.yaw_rad - (0.8f + VISION_TARGET_MAX_STEP_RAD)) < 0.001f);
    assert(fabsf(target.pitch_rad - (0.02f + VISION_TARGET_MAX_STEP_RAD)) < 0.001f);
    assert(fabsf(target.yaw_rate_rad_s - 1.0f) < 0.0001f);
    assert(fabsf(target.pitch_rate_rad_s + 0.5f) < 0.0001f);
    assert(vision_host_ff_active);

    /* 2026-12-23 control_active=0 释放时主机前馈不阶跃清零，而是按 10 ms 线性衰减到 0。 */
    for (now = 1501U; now <= 1509U; ++now)
    {
        vision_target_snapshot(&target);
    }
    assert(fabsf(target.yaw_rate_rad_s - 1.0f) < 0.0001f && vision_host_ff_active);
    now = 1510U;
    v2.seq = 8U;
    v2.control_active = 0U;
    v2.fire = 0U;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(target.mode == VISION_COMMAND_RELEASE);
    assert(!vision_host_ff_active);
    assert(vision_control.status.ff_decay_active);
    assert(fabsf(target.yaw_rate_rad_s - 0.7f) < 0.001f);
    assert(fabsf(target.pitch_rate_rad_s + 0.3f) < 0.001f);
    vision_target_snapshot(&target);
    assert(fabsf(target.yaw_rate_rad_s - 0.4f) < 0.001f);
    vision_target_snapshot(&target);
    assert(fabsf(target.yaw_rate_rad_s - 0.1f) < 0.001f);
    vision_target_snapshot(&target);
    assert(target.yaw_rate_rad_s == 0.0f && target.pitch_rate_rad_s == 0.0f);
    assert(!vision_control.status.ff_decay_active);

    /* 2026-12-25 速度前馈失效且目标反向时，只消除反向轴的旧速度。 */
    v2.control_active = 1U;
    v2.flags = VISION_HOST_FLAG_FF_VALID;
    v2.yaw_cmd_rad = 0.8f - VISION_HOST_TO_IMU_YAW_OFFSET_RAD;
    v2.pitch_cmd_rad = -0.02f;
    v2.yaw_rate_ff_rads = 3.0f;
    v2.pitch_rate_ff_rads = 2.0f;
    now = 1520U;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    for (; now < 1530U; ++now)
    {
        vision_target_snapshot(&target);
    }
    assert(target.yaw_rate_rad_s == 3.0f && target.pitch_rate_rad_s == -2.0f);
    v2.flags = 0U;
    v2.yaw_cmd_rad -= 0.03f;
    v2.pitch_cmd_rad += 0.02f;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    printf("Reversal: yaw %.2f rad/s, pitch %.2f rad/s\n", target.yaw_rate_rad_s, target.pitch_rate_rad_s);
    fflush(stdout);
    assert(target.yaw_rate_rad_s == 0.0f);
    assert(fabsf(target.pitch_rate_rad_s + 1.8f) < 0.001f);
    ++now;
    v2.pitch_cmd_rad -= 0.03f;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(target.pitch_rate_rad_s == 0.0f);

    assert(!vision_control.status.ff_decay_active);

    /* 跨过 +π 时保持正向衰减，反向跨回时清除旧速度。 */
    ins_info.control.angle_rad.yaw = 3.13f;
    vision_target_resync();
    v2.flags = VISION_HOST_FLAG_FF_VALID;
    v2.yaw_cmd_rad = 3.13f - VISION_HOST_TO_IMU_YAW_OFFSET_RAD;
    v2.pitch_rate_ff_rads = 0.0f;
    now = 1540U;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    v2.flags = 0U;
    v2.yaw_cmd_rad += 0.03f;
    ++now;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(target.yaw_rad < -3.0f && fabsf(target.yaw_rate_rad_s - 2.7f) < 0.001f);
    v2.yaw_cmd_rad -= 0.03f;
    ++now;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(target.yaw_rad > 3.0f && target.yaw_rate_rad_s == 0.0f);

    /* 有效的新反向速度必须保留。 */
    v2.flags = VISION_HOST_FLAG_FF_VALID;
    v2.yaw_rate_ff_rads = -1.5f;
    v2.yaw_cmd_rad -= 0.02f;
    ++now;
    make_v2_frame(v2frame, &v2, false);
    vision_frame_receive(v2frame, sizeof(v2frame));
    vision_target_snapshot(&target);
    assert(target.yaw_rate_rad_s == -1.5f && vision_host_ff_active);

    /* 2026-12-19 v2 长时间无有效帧后允许切回 v1，保持回滚兼容。 */
    const uint32_t frames_before_v1_fallback = target.frame_count;
    now = 1700U;
    make_frame(frame, 1U, 0U, 0.3f, -0.02f);
    vision_frame_receive(frame, sizeof(frame));
    vision_target_snapshot(&target);
    assert(vision_protocol_version == VISION_PROTOCOL_VERSION_1);
    assert(target.frame_count == frames_before_v1_fallback + 1U);
    assert(fabsf(target.yaw_rad - (0.3f + VISION_HOST_TO_IMU_YAW_OFFSET_RAD)) < 0.0001f);
    assert(fabsf(target.pitch_rad - 0.02f) < 0.0001f);

    puts("Vision A5/5A: v1/v2 frame recovery, CRC, host FF and 90-byte uplink passed");
    return 0;
}
