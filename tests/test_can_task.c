#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include "cmsis_os.h"
#include "board_can_vectors.h"

#define osKernelSysTick test_kernel_tick
#define osDelay test_delay
#define osDelayUntil test_delay_until
uint32_t test_kernel_tick(void);
void test_delay(uint32_t ms);
void test_delay_until(uint32_t *previous, uint32_t period);
#include "../User/App/Task/can_task.c"

ControlInfo control_info;
Remote_Info_Typedef remote_ctrl;
ShootControl shoot_control;
uint32_t test_primask;
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;
DM_Motor_Info_Typedef DM_Pitch_Motor, DM_Yaw_Motor, DM_Fold_Motor;
CAN_TxFrame_TypeDef Pitch_TxFrame, Yaw_TxFrame;
static uint32_t now, start, command_times[3];
static unsigned cycle, commands, yaw_frames, pitch_frames, pitch_enables, shoot_frames;
static unsigned fold_queries, fold_enables, fold_positions, fold_zero_torques, fold_disables;
static unsigned fold_brake_torques;
volatile CanDiagnostics can_diagnostics[2];
static bool fold_tx_fail;
static bool drop_first_remote;
static jmp_buf done;
static uint8_t expected_yaw_data[8];
static uint8_t yaw_relock_request;
static unsigned yaw_status_received;
static unsigned yaw_reference_frames;
static bool expected_manual_yaw_reference;
static uint32_t free_can_mailboxes;
static bool lower_yaw_ready;
static float last_pitch_torque;

void gimbal_yaw_relock_receive(uint8_t sequence) { yaw_relock_request = sequence; }
void gimbal_lower_yaw_status_receive(bool ready) { lower_yaw_ready = ready; ++yaw_status_received; }

uint32_t HAL_GetTick(void) { return now; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *hcan)
{
    assert(hcan == &hcan1);
    return free_can_mailboxes;
}
uint32_t test_kernel_tick(void) { return now; }

void control_get_output(ControlOutput *output)
{
    *output = (ControlOutput) { .pitch.torque_nm = 2.0f,
                               .yaw.target_deg = -12.5f, .yaw.angle_deg = 12.25f,
                               .yaw.gyro_rad_s = -0.5f, .yaw.active = true, .pitch.active = true,
                               .remote_input = remote_ctrl };
}

void test_delay(uint32_t ms)
{
    assert(ms == 600U && cycle == 0U);
    now += ms;
    start = now;
}

void test_delay_until(uint32_t *previous, uint32_t period)
{
    assert(period == 1U && *previous == (uint32_t)(start + cycle));
    assert(control_info.gimbal.pitch.output.torque_nm == 8.0f);
    *previous += period;
    now = *previous;
    if (++cycle == 12U) longjmp(done, 1);
    if (cycle >= 6U) {
        remote_ctrl.received_frame = true;
    }
}

void USER_CAN_TxMessage(CAN_TxFrame_TypeDef *frame)
{
    if (frame == &Yaw_To_Chassis_TxFrame) {
        assert(frame->hcan == &hcan1 && frame->header.StdId == 0x311U);
        assert(frame->header.IDE == CAN_ID_STD && frame->header.RTR == CAN_RTR_DATA && frame->header.DLC == 8U);
        assert(memcmp(frame->Data, expected_yaw_data, 8) == 0);
        ++yaw_frames;
    } else if (frame == &Yaw_Reference_TxFrame) {
        const uint8_t expected[8] = {0xFB, 0x1E, 0xFA, 0x24,
                                    expected_manual_yaw_reference ? 0xFE : 0x01,
                                    expected_manual_yaw_reference ? 0xD4 : 0x2C,
                                    0x08, expected_manual_yaw_reference ? 0x01 : 0x00};
        assert(frame->hcan == &hcan1 && frame->header.StdId == 0x313U && frame->header.DLC == 8U);
        assert(memcmp(frame->Data, expected, sizeof(expected)) == 0);
        ++yaw_reference_frames;
    } else if (frame == &Shoot_TxFrame) {
        assert(frame->hcan == &hcan2 && frame->header.StdId == 0x200U);
        assert(frame->header.IDE == CAN_ID_STD && frame->header.RTR == CAN_RTR_DATA && frame->header.DLC == 8U);
        for (unsigned i = 0; i < 8U; ++i)
            assert(frame->Data[i] == 0U);
        ++shoot_frames;
    } else {
        assert(frame == &Send2Chassis_TxFrame && commands < 3U);
        assert(frame->hcan == &hcan1 && frame->header.StdId == 0x310U);
        assert(frame->header.IDE == CAN_ID_STD && frame->header.RTR == CAN_RTR_DATA && frame->header.DLC == 8U);
        assert(frame->Data[6] == (cycle < 6U ? 0xAF : 0xBF));
        assert(yaw_frames == cycle); /* 0x310 在当拍 0x311 之前入队。 */
        if (drop_first_remote && cycle == 0U) {
            ++can_diagnostics[0].tx_failed;
            return;
        }
        ++can_diagnostics[0].tx_queued;
        command_times[commands++] = now;
    }
}

void DM_Motor_CAN_TxMessage(CAN_TxFrame_TypeDef *frame, DM_Motor_Info_Typedef *motor,
                          float p, float v, float kp, float kd, float torque)
{
    if (motor == &DM_Fold_Motor)
    {
        if (fold_tx_fail) return;
        ++can_diagnostics[0].tx_queued;
        assert(frame == &Fold_TxFrame && v == 0.0f);
        if (p == 0.0f)
        {
            assert(kp == 0.0f && kd == 0.0f);
            if (torque == 0.0f)
                ++fold_zero_torques;
            else
            {
                assert(torque == 1.5f);
                ++fold_brake_torques;
            }
        }
        else
        {
            assert(p == 0.25f && kp == 17.0f && kd == 0.6f && torque == 0.0f);
            ++fold_positions;
        }
        return;
    }
    assert(frame == &Pitch_TxFrame && motor == &DM_Pitch_Motor);
    assert(torque == 2.0f || torque == 0.0f);
    last_pitch_torque = torque;
    ++pitch_frames;
}

void DM_Motor_Request_Status(CAN_TxFrame_TypeDef *frame, const DM_Motor_Info_Typedef *motor)
{
    assert(frame == &Fold_TxFrame && frame->hcan == &hcan1 && motor == &DM_Fold_Motor);
    ++fold_queries;
    ++can_diagnostics[0].tx_queued;
}

void DM_Motor_Command(CAN_TxFrame_TypeDef *frame, DM_Motor_Info_Typedef *motor, uint8_t command)
{
    if (motor == &DM_Pitch_Motor)
    {
        assert(frame == &Pitch_TxFrame && command == Motor_Enable);
        ++pitch_enables;
        return;
    }
    assert(frame == &Fold_TxFrame && motor == &DM_Fold_Motor);
    if (fold_tx_fail) return;
    ++can_diagnostics[0].tx_queued;
    if (command == Motor_Enable)
        ++fold_enables;
    else
    {
        assert(command == Motor_Disable);
        ++fold_disables;
    }
}

static void run(uint32_t initial_ms)
{
    now = initial_ms;
    cycle = commands = yaw_frames = pitch_frames = shoot_frames = 0;
    DM_Pitch_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    fold_queries = 0;
    control_info.gimbal.pitch.output.torque_nm = 8.0f;
    remote_ctrl.received_frame = false;
    remote_ctrl.rc.s[0] = remote_ctrl.rc.s[1] = 3U;
    if (setjmp(done) == 0) can_task(NULL);
    assert(pitch_frames == 12U && commands == 3U && yaw_frames == 12U && shoot_frames == 12U);
    assert(fold_queries == 1U);
    for (unsigned i = 0; i < 3U; ++i)
        assert(command_times[i] == (uint32_t)(start + (drop_first_remote ? 1U : 0U) + 5U*i));
}

/* 2026-11-20 检查 Pitch 在展开请求后从失能切换到力矩帧。 */
static void test_pitch(void)
{
    pitch_frames = pitch_enables = 0;
    DM_Pitch_Motor.Data.State = DM_MOTOR_STATE_DISABLED;
    DM_Pitch_Motor.Data.feedback_count = 0U;
    can_send_pitch_output(&(ControlOutput){ 0 });
    assert(pitch_enables == 0U && pitch_frames == 1U);
    assert(pitch_output_status == PITCH_OUTPUT_MODE_OFF);
    can_send_pitch_output(&(ControlOutput){ .pitch.active = true, .pitch.torque_nm = 2.0f });
    assert(pitch_enables == 1U && pitch_frames == 1U);
    assert(pitch_output_status == PITCH_OUTPUT_ENABLE_REQUESTED);
    DM_Pitch_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    can_send_pitch_output(&(ControlOutput){ .pitch.active = true, .pitch.torque_nm = 2.0f });
    assert(pitch_enables == 1U && pitch_frames == 2U);
    assert(pitch_output_status == PITCH_OUTPUT_FEEDBACK_STALE);

    DM_Pitch_Motor.Data.feedback_count = 1U;
    DM_Pitch_Motor.Data.last_update_ms = now;
    can_send_pitch_output(&(ControlOutput){ .pitch.active = true, .pitch.relock_pending = true });
    assert(pitch_output_status == PITCH_OUTPUT_WAIT_RELOCK);
    can_send_pitch_output(&(ControlOutput){ .pitch.active = true, .pitch.torque_nm = 2.0f });
    assert(pitch_output_status == PITCH_OUTPUT_READY);

    DM_Pitch_Motor.Data.State = 2U;
    can_send_pitch_output(&(ControlOutput){ .pitch.active = true, .pitch.torque_nm = 2.0f });
    assert(pitch_output_status == PITCH_OUTPUT_MOTOR_NOT_READY);
    assert(pitch_enables == 1U && pitch_frames == 5U);
}

/* 2026-12-14 检查发送前反馈超时的精确边界、时间回绕和临界区恢复。 */
static void test_pitch_feedback_timeout(void)
{
    const uint32_t saved_now = now;
    const uint32_t starts[] = {500U, UINT32_MAX - 49U};
    DM_Pitch_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    DM_Pitch_Motor.Data.feedback_count = 1U;
    for (unsigned i = 0; i < sizeof(starts) / sizeof(starts[0]); ++i)
    {
        DM_Pitch_Motor.Data.last_update_ms = starts[i];
        now = starts[i] + PITCH_MOTOR_FEEDBACK_TIMEOUT_MS - 1U;
        test_primask = i;
        can_send_pitch_output(&(ControlOutput){ .pitch.active = true, .pitch.torque_nm = 2.0f });
        assert(pitch_output_status == PITCH_OUTPUT_READY && last_pitch_torque == 2.0f);
        assert(test_primask == i);
        ++now;
        can_send_pitch_output(&(ControlOutput){ .pitch.active = true, .pitch.torque_nm = 2.0f });
        assert(pitch_output_status == PITCH_OUTPUT_FEEDBACK_STALE && last_pitch_torque == 0.0f);
        assert(test_primask == i);
    }
    now = saved_now;
    test_primask = 0U;
}

/* 2026-11-24 检查位置帧、双环制动力矩帧、零力矩帧和 OFF 查询。 */
static void test_fold(void)
{
    fold_queries = 0;
    can_send_fold_output(&(FoldOutput){ .mode = FOLD_OUTPUT_ENABLE });
    can_send_fold_output(&(FoldOutput){ .mode = FOLD_OUTPUT_POSITION, .position_rad = 0.25f, .kp = 17.0f, .kd = 0.6f });
    can_send_fold_output(&(FoldOutput){ .mode = FOLD_OUTPUT_TORQUE, .velocity_rad_s = -0.1f, .torque_nm = 1.5f });
    can_send_fold_output(&(FoldOutput){ .mode = FOLD_OUTPUT_ZERO_TORQUE });
    can_send_fold_output(&(FoldOutput){ .mode = FOLD_OUTPUT_IDLE });
    can_send_fold_output(&(FoldOutput){ .mode = FOLD_OUTPUT_IDLE });
    assert(fold_enables == 1U && fold_positions == 1U && fold_zero_torques == 1U);
    assert(fold_brake_torques == 1U);
    assert(fold_disables == 1U && fold_queries == 1U);
    assert(can_send_fold_output(&(FoldOutput){ .mode = FOLD_OUTPUT_ENABLE }));
    fold_tx_fail = true;
    assert(!can_send_fold_output(&(FoldOutput){ .mode = FOLD_OUTPUT_IDLE }));
    fold_tx_fail = false;
    assert(can_send_fold_output(&(FoldOutput){ .mode = FOLD_OUTPUT_IDLE }));
    assert(fold_disables == 2U); /* 失能入队失败后必须重试，而不是改发查询。 */
}

/* 2026-11-18 检查 0x310 的字节顺序和首次有效帧标记。 */
static void test_packet(void)
{
    uint8_t packet[8];
    can_remote_frame_encode(packet, &remote_ctrl);
    assert((packet[6] & 0x10U) == 0U);

    remote_ctrl = (Remote_Info_Typedef) {
        .rc = { .ch = { -330, 0, 0, 660 }, .s = { 3, 3 } },
        .received_frame = true,
        .frame_sequence = 1,
    };
    can_remote_frame_encode(packet, &remote_ctrl);
    assert(memcmp(packet, board_can_remote_sample, sizeof(packet)) == 0);
    now += 100U;
    can_remote_frame_encode(packet, &remote_ctrl);
    assert(memcmp(packet, board_can_remote_sample, sizeof(packet)) == 0);
}

/* 2026-11-21 验证板间角度回绕、角速度量程、关闭和非有限值的编码。 */
static void test_yaw_packet(void)
{
    const uint8_t wrapped[8] = {0, 100, 0xFF, 0x9C, 0x7F, 0xFF, 1, 0};
    memcpy(expected_yaw_data, wrapped, 8);
    ControlOutput output = { .yaw.target_deg = 361.0f, .yaw.angle_deg = -361.0f,
                             .yaw.gyro_rad_s = 40.0f, .yaw.active = true };
    can_send_yaw_input(&output);
    output.yaw.active = false;
    output.yaw.imu_stale = true;
    expected_yaw_data[6] = 5U;
    output.yaw.active = true;
    can_send_yaw_input(&output);
    output.yaw.imu_stale = false;
    output.yaw.active = false;
    expected_yaw_data[6] = 0;
    can_send_yaw_input(&output);
    output.yaw.active = true;
    output.yaw.angle_deg = NAN;
    memset(expected_yaw_data, 0, 8);
    can_send_yaw_input(&output);
}

/* 2026-12-11 核对视觉 Yaw 扩展帧编码及邮箱忙时的退让。 */
static void test_yaw_reference_packet(void)
{
    ControlOutput output = {
        .yaw.target_deg = -12.5f, .yaw.angle_deg = 12.25f, .yaw.gyro_rad_s = -0.5f,
        .yaw.active = true, .yaw.vision = true, .yaw.reference_tag = 0x08,
        .yaw.rate_rad_s = -1.5f, .yaw.accel_rad_s2 = 3.0f,
    };
    memcpy(expected_yaw_data, board_can_yaw_sample, sizeof(expected_yaw_data));
    expected_yaw_data[6] = 0x0B;
    can_send_yaw_input(&output);
    can_send_yaw_reference(&output);
    assert(yaw_reference_frames == 0U);
    free_can_mailboxes = 1U;
    can_send_yaw_reference(&output);
    assert(yaw_reference_frames == 1U);

    output.yaw.reference_tag = 0U;
    expected_yaw_data[6] = 0x03;
    can_send_yaw_input(&output);
    can_send_yaw_reference(&output);
    assert(yaw_reference_frames == 1U);

    output.yaw.vision = false;
    output.yaw.accel_rad_s2 = -3.0f;
    output.yaw.reference_tag = BOARD_CAN_YAW_MANUAL_REFERENCE_TAG;
    expected_yaw_data[6] = BOARD_CAN_YAW_ACTIVE | BOARD_CAN_YAW_MANUAL_REFERENCE_TAG;
    expected_manual_yaw_reference = true;
    can_send_yaw_input(&output);
    can_send_yaw_reference(&output);
    assert(yaw_reference_frames == 2U);
    expected_manual_yaw_reference = false;
}

int main(void)
{
    memcpy(expected_yaw_data, board_can_yaw_sample, sizeof(expected_yaw_data));
    uint8_t relock_frame[8];
    memcpy(relock_frame, board_can_relock_sample, sizeof(relock_frame));
    can1_dispatch_rx(YAW_INPUT_CAN_ID, relock_frame);
    assert(yaw_relock_request == 0U);
    can1_dispatch_rx(0x312U, relock_frame);
    assert(yaw_relock_request == 7U && yaw_status_received == 0U);
    relock_frame[0] = 0U;
    relock_frame[BOARD_CAN_YAW_READY_OFFSET] = BOARD_CAN_YAW_READY_VALID | BOARD_CAN_YAW_READY;
    can1_dispatch_rx(0x312U, relock_frame);
    assert(yaw_relock_request == 7U && lower_yaw_ready && yaw_status_received == 1U);
    relock_frame[BOARD_CAN_YAW_READY_OFFSET] = BOARD_CAN_YAW_READY_VALID;
    can1_dispatch_rx(YAW_RELOCK_CAN_ID, relock_frame);
    assert(!lower_yaw_ready && yaw_status_received == 2U);

    /* 0x314 下板转发 Yaw 电机 float 位置，字节 4-7 保留。 */
    uint8_t yaw_motor_frame[BOARD_CAN_FRAME_SIZE] = {0};
    const float yaw_position = -1.25f;
    uint32_t position_bits;
    memcpy(&position_bits, &yaw_position, sizeof(position_bits));
    yaw_motor_frame[0] = (uint8_t) (position_bits >> 24);
    yaw_motor_frame[1] = (uint8_t) (position_bits >> 16);
    yaw_motor_frame[2] = (uint8_t) (position_bits >> 8);
    yaw_motor_frame[3] = (uint8_t) position_bits;
    DM_Yaw_Motor.Data.Position_Rad = 0.0f;
    DM_Yaw_Motor.Data.last_update_ms = 0U;
    DM_Yaw_Motor.Data.Initlized = false;
    DM_Yaw_Motor.Data.feedback_count = 0U;
    now = 456U;
    can1_dispatch_rx(YAW_MOTOR_CAN_ID, yaw_motor_frame);
    assert(DM_Yaw_Motor.Data.Position_Rad == yaw_position);
    assert(DM_Yaw_Motor.Data.last_update_ms == 456U && DM_Yaw_Motor.Data.Initlized);
    assert(DM_Yaw_Motor.Data.feedback_count == 1U);
    /* 非有限值整帧丢弃，保留上一帧数据。 */
    yaw_motor_frame[0] = 0x7FU;
    yaw_motor_frame[1] = 0xC0U;
    yaw_motor_frame[2] = 0x00U;
    yaw_motor_frame[3] = 0x00U;
    now = 457U;
    can1_dispatch_rx(YAW_MOTOR_CAN_ID, yaw_motor_frame);
    assert(DM_Yaw_Motor.Data.Position_Rad == yaw_position);
    assert(DM_Yaw_Motor.Data.last_update_ms == 456U && DM_Yaw_Motor.Data.feedback_count == 1U);

    test_packet();
    run(0);
    run(UINT32_MAX - 605U);
    drop_first_remote = true;
    run(0);
    test_pitch();
    test_pitch_feedback_timeout();
    test_fold();
    test_yaw_packet();
    test_yaw_reference_packet();
    puts("CAN: signed packing, 1/5 ms scheduling, no shared-output writes and tick wrap passed");
}
