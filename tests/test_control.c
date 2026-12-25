#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "ins_task.h"
#include "motor.h"
#include "pid.h"
#include "config.h"
#include "control_test.h"
#include "pitch_test.h"
#include "../User/App/Task/control_task.c"

InsInfo ins_info;
Remote_Info_Typedef remote_ctrl;
VT13_Info_TypeDef VT13_Info;
DM_Motor_Info_Typedef DM_Pitch_Motor = { .Param_Range.P_MAX = 3.14159f, .Param_Range.T_MAX = 10.0f };
DM_Motor_Info_Typedef DM_Fold_Motor;
uint32_t test_primask;
void Usart_Justfloat_Transmit(float a,float b,float c) { (void)a;(void)b;(void)c; }
static uint32_t test_now_ms;
VisionControl vision_control;
static VisionTarget test_vision_target;
/* 2026-12-07 为控制测试提供同一帧视觉快照，收帧本身由 vision_protocol 测试覆盖。 */
void vision_target_snapshot(VisionTarget *target) { *target = test_vision_target; }
/* 2026-12-23 真实重同步在 vision_task 测试中覆盖，控制层测试不编译该源文件。 */
void vision_target_resync(void) {}
uint32_t HAL_GetTick(void) { return test_now_ms; }
void LASER_TURN_ON(void) {}
void LASER_TURN_OFF(void) {}

/* 2026-11-24 测试用零点位置换算，与 motor.c 的 DM_Motor_Position_From_Zero 一致。 */
float DM_Motor_Position_From_Zero(const DM_Motor_Info_Typedef *motor, float zero_rad)
{
    const float p_max = motor->Param_Range.P_MAX;
    float position_rad = motor->Data.Position_Rad - zero_rad;
    if (position_rad < -p_max) position_rad += 2.0f * p_max;
    else if (position_rad > p_max) position_rad -= 2.0f * p_max;
    return position_rad;
}

void shoot_control_init(void) {}
static ShootRequest test_shoot_request;
/* 2026-12-16 捕获真实控制层生成的发射请求，单独核对请求与许可。 */
void shoot_control_update(const ShootRequest *request, uint32_t now_ms)
{
    test_shoot_request = *request;
    (void)now_ms;
}

/* 2026-12-18 根据发射输出总开关验证手动、视觉和失效条件映射。 */
static void test_shoot_request_mapping(void)
{
    const VisionControl saved_vision = vision_control;
    ControlInfo control = { 0 };
    control.mode.vehicle = VEHICLE_FOLLOW_EXTENDED;
    control.remote.source = CONTROL_REMOTE_SOURCE_DR16;
    control.remote.snapshot.rc.ch[4] = 66;
    control.remote.snapshot.rc.s[1] = VEHICLE_SWITCH_UP;
#if SHOOT_OUTPUT_DISABLED
    control_shoot_output_update(&control);
    assert(test_shoot_request.source == SHOOT_SOURCE_NONE);
    assert(!test_shoot_request.enabled && !test_shoot_request.run_permit && !test_shoot_request.fire_request);
    assert(test_shoot_request.operator_authorized);
    control.remote.snapshot.rc_lost = true;
    control_shoot_output_update(&control);
    assert(!test_shoot_request.operator_authorized && !test_shoot_request.run_permit);
    control.remote.snapshot.rc_lost = false;
    control.gimbal.pitch.status.mode = GIMBAL_PITCH_VISION;
    vision_control.sample.mode = VISION_COMMAND_FIRE;
    vision_control.status.run_permit = true;
    control_shoot_output_update(&control);
    assert(test_shoot_request.source == SHOOT_SOURCE_NONE);
    assert(!test_shoot_request.enabled && !test_shoot_request.run_permit && !test_shoot_request.fire_request);
    control.remote.keyboard.friction_disabled = true;
    control_shoot_output_update(&control);
    assert(!test_shoot_request.enabled && !test_shoot_request.run_permit);
#else
    control_shoot_output_update(&control);
    assert(test_shoot_request.source == SHOOT_SOURCE_MANUAL);
    assert(test_shoot_request.enabled && test_shoot_request.run_permit && test_shoot_request.fire_request);
    control.remote.snapshot.rc_lost = true;
    control_shoot_output_update(&control);
    assert(!test_shoot_request.run_permit && test_shoot_request.fire_request);
    control.remote.snapshot.rc_lost = false;
    control.gimbal.pitch.status.mode = GIMBAL_PITCH_VISION;
    vision_control.sample.mode = VISION_COMMAND_TRACK;
    vision_control.status.run_permit = true;
    vision_control.status.fire_requested = false;
    control_shoot_output_update(&control);
    assert(test_shoot_request.source == SHOOT_SOURCE_VISION);
    assert(test_shoot_request.run_permit && !test_shoot_request.fire_request);
    vision_control.sample.mode = VISION_COMMAND_FIRE;
    vision_control.status.fire_requested = true;
    control_shoot_output_update(&control);
    assert(test_shoot_request.run_permit && test_shoot_request.fire_request);
    /* 2026-12-19 主机 fire=1 但扳机未按时不发射，仍透传 ID 供 last_fire_ack_id 回报。 */
    vision_control.sample.fire_req_id_valid = true;
    vision_control.sample.fire_req_id = 5U;
    vision_control.status.online = true;
    control.remote.snapshot.rc.ch[4] = 0;
    control_shoot_output_update(&control);
    assert(test_shoot_request.source == SHOOT_SOURCE_VISION);
    assert(test_shoot_request.host_fire_request && test_shoot_request.fire_req_id_valid);
    assert(!test_shoot_request.fire_request && test_shoot_request.fire_req_id == 5U);
    control.remote.snapshot.rc.ch[4] = 66;
    vision_control.status.run_permit = false;
    vision_control.status.fire_requested = false;
    control_shoot_output_update(&control);
    assert(!test_shoot_request.run_permit && !test_shoot_request.fire_request);
    control.remote.keyboard.friction_disabled = true;
    control_shoot_output_update(&control);
    assert(!test_shoot_request.enabled && !test_shoot_request.run_permit);
    control.remote.keyboard.friction_disabled = false;
#endif
    control.mode.vehicle = VEHICLE_OFF;
    control_shoot_output_update(&control);
    assert(!test_shoot_request.enabled && !test_shoot_request.operator_authorized);
    vision_control = saved_vision;
}

/* 2026-12-06 按固件顺序更新反馈、目标和输出。 */
static void test_gimbal_control_cycle(GimbalInfo *gimbal, ControlMode mode)
{
    const GimbalFeedback feedback = gimbal_measure_update(gimbal);
    gimbal_target_update(gimbal, mode, &remote_ctrl, &feedback);
    gimbal_output_update(gimbal, &feedback);
}

/* 2026-11-26 普通动作测试提供连续新反馈，到位判定另以真实单帧调用验证。 */
static void test_gimbal_mode_update(GimbalInfo *gimbal, VehicleMode mode)
{
    ++DM_Fold_Motor.Data.feedback_count;
    gimbal_mode_update(gimbal, mode);
    while (gimbal->fold.status.settled_samples > 0U && gimbal->fold.status.settled_samples < 3U)
    {
        ++DM_Fold_Motor.Data.feedback_count;
        gimbal_mode_update(gimbal, mode);
    }
}

static void select_modes(void)
{
    control_mode_update(&control_info);
    test_gimbal_mode_update(&control_info.gimbal, control_info.mode.vehicle);
}

/* 2026-12-10 验证 DR16 优先、图传接管和图传停更时板间序号不变。 */
static void test_remote_source_switch(void)
{
    vision_control = (VisionControl){0};
    ControlInfo control = { 0 };
    test_now_ms = 100U;
    VT13_Info = (VT13_Info_TypeDef) { .received_frame = true, .last_update_ms = 100U,
                                      .frame_sequence = 7U };
    remote_ctrl = (Remote_Info_Typedef) { .received_frame = true, .frame_sequence = 7U,
                                          .rc.s = { VEHICLE_SWITCH_MID, VEHICLE_SWITCH_MID } };
    control_mode_update(&control);
    assert(control.remote.source == CONTROL_REMOTE_SOURCE_DR16 && !control.remote.vt13.armed);
    assert(control.mode.vehicle == VEHICLE_FOLLOW_FOLDED && control.remote.snapshot.frame_sequence == 1U);

    remote_ctrl.rc.s[0] = VEHICLE_SWITCH_DOWN;
    remote_ctrl.rc.s[1] = VEHICLE_SWITCH_DOWN;
    remote_ctrl.frame_sequence++;
    control_mode_update(&control);
    assert(control.remote.source == CONTROL_REMOTE_SOURCE_DR16 && control.mode.vehicle == VEHICLE_OFF);

    remote_ctrl.rc_lost = true;
    VT13_Info.frame_sequence = remote_ctrl.frame_sequence;
    VT13_Info.Key.Set.W = 1;
    VT13_Info.RC.Right = 1U;
    control_mode_update(&control);
    assert(control.remote.source == CONTROL_REMOTE_SOURCE_VT13 && !control.remote.vt13.armed);
    assert(control.mode.vehicle == VEHICLE_OFF && control.remote.snapshot.frame_sequence == 3U);
    control_mode_update(&control);
    assert(control.remote.snapshot.frame_sequence == 3U);

    VT13_Info.Key.Set.W = 0;
    VT13_Info.frame_sequence++;
    control_mode_update(&control);
    assert(!control.remote.vt13.armed && control.mode.vehicle == VEHICLE_OFF);
    assert(control.remote.snapshot.frame_sequence == 4U);

    VT13_Info.RC.Right = 0U;
    VT13_Info.frame_sequence++;
    control_mode_update(&control);
    assert(!control.remote.vt13.armed && control.mode.vehicle == VEHICLE_OFF);
    VT13_Info.RC.Right = 1U;
    VT13_Info.frame_sequence++;
    control_mode_update(&control);
    assert(control.remote.vt13.armed && control.mode.vehicle == VEHICLE_STATIONARY_FOLDED);
    assert(control.remote.snapshot.frame_sequence == 6U);

    test_now_ms += 1000U;
    control_mode_update(&control);
    assert(control.remote.vt13.armed && control.mode.vehicle == VEHICLE_STATIONARY_FOLDED);
    assert(control.remote.snapshot.frame_sequence == 6U);

    remote_ctrl.rc_lost = false;
    remote_ctrl.frame_sequence = VT13_Info.frame_sequence;
    control_mode_update(&control);
    assert(control.remote.source == CONTROL_REMOTE_SOURCE_DR16 && !control.remote.vt13.armed);
    assert(control.remote.snapshot.frame_sequence == 7U);

    remote_ctrl.rc_lost = true;
    control_mode_update(&control);
    assert(control.remote.source == CONTROL_REMOTE_SOURCE_VT13 && control.mode.vehicle == VEHICLE_OFF);
    assert(!control.remote.vt13.armed && control.remote.snapshot.frame_sequence == 8U);

    remote_ctrl = (Remote_Info_Typedef) { 0 };
    VT13_Info = (VT13_Info_TypeDef) { 0 };
    control_mode_update(&control);
    assert(control.remote.source == CONTROL_REMOTE_SOURCE_NONE && control.mode.vehicle == VEHICLE_OFF);
    test_now_ms = 0U;
}

/* 2026-12-10 验证 VT13 的模式映射、轴顺序及暂停后须重新使能。 */
static void test_vt13_remote_input(void)
{
    vision_control = (VisionControl){0};
    VT13_Info_TypeDef input = {
        .RC = { .Channel = { 10, 20, 30, 40 } },
        .received_frame = true,
        .frame_sequence = 7U,
    };
    ControlInfo control = { 0 };
    Remote_Info_Typedef remote = control_vt13_input_update(&control.remote, &input);
    assert(!control.remote.vt13.armed && remote.rc.ch[0] == 0);
    assert(vehicle_mode_select(remote.rc.s[0], remote.rc.s[1]).vehicle_mode == VEHICLE_OFF);

    VT13_Info_TypeDef enable_input = input;
    enable_input.RC.Switch = 1U;
    remote = control_vt13_input_update(&control.remote, &enable_input);
    assert(!control.remote.vt13.armed && vehicle_mode_select(remote.rc.s[0], remote.rc.s[1]).vehicle_mode == VEHICLE_OFF);
    enable_input.RC.Right = 1U;
    enable_input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &enable_input);
    assert(control.remote.vt13.armed && vehicle_mode_select(remote.rc.s[0], remote.rc.s[1]).vehicle_mode == VEHICLE_FOLLOW_FOLDED);
    assert(remote.rc.ch[0] == 10 && remote.rc.ch[1] == 20);
    assert(remote.rc.ch[2] == 40 && remote.rc.ch[3] == 30);
    const VehicleMode expected[][2] = {
        { VEHICLE_STATIONARY_FOLDED, VEHICLE_STATIONARY_FOLDED },
        { VEHICLE_FOLLOW_FOLDED, VEHICLE_FOLLOW_EXTENDED },
        { VEHICLE_FOLLOW_EXTENDED, VEHICLE_SPIN_EXTENDED },
    };
    for (uint8_t mode = 0U; mode < 3U; ++mode)
    {
        for (uint8_t left = 0U; left < 2U; ++left)
        {
            input.RC.Switch = mode;
            input.RC.Left = left;
            remote = control_vt13_input_update(&control.remote, &input);
            const VehicleModeSelection selected = vehicle_mode_select(remote.rc.s[0], remote.rc.s[1]);
            assert(selected.vehicle_mode == expected[mode][left]);
            /* 2026-12-23 VT13 按住左键的 N 档映射左上右中，随表格改为自瞄。 */
            assert(selected.vision_requested == (mode == 1U && left == 1U));
            assert(remote.received_frame && !remote.rc_lost && remote.frame_sequence == 7U);
            assert(remote.rc.ch[0] == 10 && remote.rc.ch[1] == 20);
            assert(remote.rc.ch[2] == 40 && remote.rc.ch[3] == 30 && remote.rc.ch[4] == 0);
        }
    }

    input.RC.Stop = 1U;
    input.RC.Right = 1U;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(!control.remote.vt13.armed && remote.received_frame && remote.rc.ch[0] == 0);
    assert(vehicle_mode_select(remote.rc.s[0], remote.rc.s[1]).vehicle_mode == VEHICLE_OFF);
    input.RC.Stop = 0U;
    input.RC.Left = 0U;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(!control.remote.vt13.armed && remote.received_frame && remote.rc.ch[1] == 0);
    assert(vehicle_mode_select(remote.rc.s[0], remote.rc.s[1]).vehicle_mode == VEHICLE_OFF);

    enable_input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &enable_input);
    assert(!control.remote.vt13.armed && vehicle_mode_select(remote.rc.s[0], remote.rc.s[1]).vehicle_mode == VEHICLE_OFF);

    enable_input.RC.Right = 0U;
    enable_input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &enable_input);
    assert(!control.remote.vt13.armed && vehicle_mode_select(remote.rc.s[0], remote.rc.s[1]).vehicle_mode == VEHICLE_OFF);
    enable_input.RC.Right = 1U;
    enable_input.RC.Left = 1U;
    enable_input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &enable_input);
    assert(!control.remote.vt13.armed);
    enable_input.RC.Left = 0U;
    enable_input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &enable_input);
    assert(!control.remote.vt13.armed);
    enable_input.RC.Right = 0U;
    enable_input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &enable_input);
    assert(!control.remote.vt13.armed);
    enable_input.RC.Right = 1U;
    enable_input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &enable_input);
    assert(control.remote.vt13.armed && vehicle_mode_select(remote.rc.s[0], remote.rc.s[1]).vehicle_mode == VEHICLE_FOLLOW_FOLDED);
    input.RC.Channel[0] = 701;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(!control.remote.vt13.armed && remote.rc.ch[0] == 0);
    assert(vehicle_mode_select(remote.rc.s[0], remote.rc.s[1]).vehicle_mode == VEHICLE_OFF);
}

/* 2026-12-07 验证鼠标持续发射、松键停止和暂停后须释放发射键。 */
static void test_vt13_shoot_input(void)
{
    vision_control = (VisionControl){0};
    ControlInfo control = { 0 };
    VT13_Info_TypeDef input = {
        .RC.Switch = 2U, .Mouse.Press_L = 1U,
        .received_frame = true, .frame_sequence = 1U,
    };
    Remote_Info_Typedef remote = control_vt13_input_update(&control.remote, &input);
    assert(!control.remote.vt13.armed && remote.rc.ch[4] == 0);
    input.Mouse.Press_L = 0U;
    input.RC.Right = 1U;
    input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(control.remote.vt13.armed && remote.rc.ch[4] == 0);
    input.Mouse.Press_L = 1U;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(remote.rc.ch[4] == 660 && remote.mouse.press_l);
    remote = control_vt13_input_update(&control.remote, &input);
    assert(remote.rc.ch[4] == 660);
    input.Mouse.Press_L = 0U;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(remote.rc.ch[4] == 0);
    input.RC.Stop = 1U;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(!control.remote.vt13.armed && remote.rc.ch[4] == 0);
    input.RC.Stop = 0U;
    input.Mouse.Press_L = 1U;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(!control.remote.vt13.armed && remote.rc.ch[4] == 0);
}

/* 2026-12-07 验证按键方向与每帧鼠标增量只消费一次。 */
static void test_vt13_keyboard_mouse(void)
{
    vision_control = (VisionControl){0};
    ControlInfo control = { 0 };
    VT13_Info_TypeDef input = {
        .RC.Switch = 2U,
        .Key.Set.W = 1U,
        .Mouse = { .X = 30, .Y = -20 },
        .received_frame = true,
        .frame_sequence = 254U,
    };
    Remote_Info_Typedef remote = control_vt13_input_update(&control.remote, &input);
    assert(!control.remote.vt13.armed && remote.rc.ch[3] == 0 && remote.mouse.x == 0);

    input.Key.V = 0U;
    input.frame_sequence = 255U;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(!control.remote.vt13.armed && remote.mouse.x == 0);

    input.RC.Right = 1U;
    input.frame_sequence = 0U;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(control.remote.vt13.armed && remote.mouse.x == 0);

    input.Key.Set.W = 1U;
    input.Key.Set.A = 1U;
    input.frame_sequence = 1U;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(remote.rc.ch[2] == 440 && remote.rc.ch[3] == -440);
    assert(remote.mouse.x == 30 && remote.mouse.y == -20);

    GimbalInfo gimbal = { .pitch.status.mode = GIMBAL_PITCH_MANUAL, .yaw.status.active = true };
    gimbal_control_init(&gimbal);
    const GimbalFeedback feedback = { .pitch_head_down_rad = PITCH_ENCODER_HEAD_DOWN_RAD };
    gimbal_target_update(&gimbal, CONTROL_KEYBOARD, &remote, &feedback);
    assert(fabsf(gimbal.yaw.target.angle_deg + 30.0f * GIMBAL_MOUSE_DEG_PER_COUNT) < 0.00001f);
    assert(fabsf(gimbal.pitch.target.angle_deg - 20.0f * GIMBAL_MOUSE_DEG_PER_COUNT) < 0.00001f);

    remote = control_vt13_input_update(&control.remote, &input);
    assert(remote.rc.ch[2] == 440 && remote.rc.ch[3] == -440);
    assert(remote.mouse.x == 0 && remote.mouse.y == 0);

    input.Key.Set.CTRL = 1U;
    input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(remote.rc.ch[2] == 220 && remote.rc.ch[3] == -220);

    input.Key.Set.S = 1U;
    input.Key.Set.D = 1U;
    input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(remote.rc.ch[2] == 0 && remote.rc.ch[3] == 0);

    remote = control_vt13_input_update(&control.remote, &input);
    assert(control.remote.vt13.armed && remote.received_frame && remote.mouse.x == 0);

    input.Key.Set.W = 0U;
    input.Key.Set.A = 0U;
    input.Key.Set.CTRL = 0U;
    input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(remote.rc.ch[2] == -440 && remote.rc.ch[3] == 440);

    input.Key.Set.S = 0U;
    input.Key.Set.D = 0U;
    input.Key.Set.CTRL = 1U;
    input.RC.Channel[2] = -190;
    input.RC.Channel[3] = 330;
    input.frame_sequence++;
    remote = control_vt13_input_update(&control.remote, &input);
    assert(remote.rc.ch[2] == 330 && remote.rc.ch[3] == -190);
}

/* 2026-12-10 为两种输入源提交一帧相同键鼠动作。 */
static void keyboard_frame(ControlInfo *control, bool vt13, uint16_t keys, bool aim, int16_t mouse_x)
{
    if (vt13)
    {
        VT13_Info.Key.V = keys;
        VT13_Info.Mouse.Press_R = aim;
        VT13_Info.Mouse.X = mouse_x;
        VT13_Info.frame_sequence++;
    }
    else
    {
        remote_ctrl.key.v = keys;
        remote_ctrl.mouse.press_r = aim;
        remote_ctrl.mouse.x = mouse_x;
        remote_ctrl.frame_sequence++;
    }
    control_mode_update(control);
}

/* 2026-12-10 两条实际入口验证键位一致、切换按下沿、自瞄恢复、失能恢复和鼠标单次消费。 */
static void test_shared_keyboard(void)
{
    vision_control = (VisionControl){0};
    for (unsigned source = 0; source < 2; ++source)
    {
        const bool vt13 = source != 0;
        ControlInfo control = { 0 };
        remote_ctrl = (Remote_Info_Typedef){ .received_frame = !vt13, .rc_lost = vt13,
                                           .rc.s = { VEHICLE_SWITCH_UP, VEHICLE_SWITCH_MID } };
        VT13_Info = (VT13_Info_TypeDef){ .received_frame = vt13, .RC.Switch = 2U };
        keyboard_frame(&control, vt13, 0, false, 0);
        if (vt13)
        {
            VT13_Info.RC.Right = 1;
            keyboard_frame(&control, vt13, 0, false, 0);
            VT13_Info.RC.Right = 0;
        }
        assert(control.mode.vehicle == VEHICLE_FOLLOW_EXTENDED);
        keyboard_frame(&control, vt13, CONTROL_KEY_W, false, 50);
        assert(control.remote.snapshot.rc.ch[3] == -440);
        assert(control.mode.input == CONTROL_KEYBOARD && control.remote.snapshot.mouse.x == 50);
        control_mode_update(&control);
        assert(control.remote.snapshot.mouse.x == 0);
        keyboard_frame(&control, vt13, CONTROL_KEY_W | CONTROL_KEY_SHIFT, false, 0);
        assert(control.remote.snapshot.rc.ch[3] == -660);
        keyboard_frame(&control, vt13, CONTROL_KEY_W | CONTROL_KEY_SHIFT | CONTROL_KEY_CTRL, false, 0);
        assert(control.remote.snapshot.rc.ch[3] == -220);
        keyboard_frame(&control, vt13, CONTROL_KEY_F, false, 0);
        assert(control.mode.vehicle == VEHICLE_SPIN_EXTENDED);
        keyboard_frame(&control, vt13, CONTROL_KEY_F, false, 0);
        assert(control.mode.vehicle == VEHICLE_SPIN_EXTENDED);
        keyboard_frame(&control, vt13, CONTROL_KEY_C, false, 0);
        assert(control.mode.vehicle == VEHICLE_FOLLOW_FOLDED);
        keyboard_frame(&control, vt13, 0, true, 0);
        assert(control.mode.vehicle == VEHICLE_STATIONARY_FOLDED);
        assert(vision_control.status.requested);
        keyboard_frame(&control, vt13, 0, false, 0);
        assert(control.mode.vehicle == VEHICLE_FOLLOW_FOLDED);
        keyboard_frame(&control, vt13, CONTROL_KEY_C, false, 0);
        assert(control.mode.vehicle == VEHICLE_SPIN_EXTENDED);
        keyboard_frame(&control, vt13, CONTROL_KEY_G, true, 0);
        assert(control.mode.vehicle == VEHICLE_STATIONARY_EXTENDED && control.remote.keyboard.friction_disabled);
        keyboard_frame(&control, vt13, CONTROL_KEY_G, true, 0);
        assert(control.remote.keyboard.friction_disabled);
        keyboard_frame(&control, vt13, 0, false, 0);
        keyboard_frame(&control, vt13, CONTROL_KEY_G, false, 0);
        assert(!control.remote.keyboard.friction_disabled && control.mode.vehicle == VEHICLE_SPIN_EXTENDED);
        keyboard_frame(&control, vt13, CONTROL_KEY_X, true, 0);
        assert(control.mode.vehicle == VEHICLE_OFF && control.remote.snapshot.rc.ch[4] == 0);
        keyboard_frame(&control, vt13, 0, false, 0);
        assert(control.mode.vehicle == VEHICLE_OFF);
        if (vt13)
        {
            VT13_Info.RC.Right = 1;
        }
        else
        {
            remote_ctrl.rc.s[0] = remote_ctrl.rc.s[1] = VEHICLE_SWITCH_DOWN;
            keyboard_frame(&control, vt13, 0, false, 0);
            remote_ctrl.rc.s[0] = VEHICLE_SWITCH_UP;
            remote_ctrl.rc.s[1] = VEHICLE_SWITCH_MID;
        }
        keyboard_frame(&control, vt13, 0, false, 0);
        assert(control.mode.vehicle == VEHICLE_FOLLOW_EXTENDED);
        /* 实体关闭档优先于自瞄和模式键。 */
        if (vt13) VT13_Info.RC.Stop = 1;
        else remote_ctrl.rc.s[0] = remote_ctrl.rc.s[1] = VEHICLE_SWITCH_DOWN;
        keyboard_frame(&control, vt13, CONTROL_KEY_F | CONTROL_KEY_C, true, 0);
        assert(control.mode.vehicle == VEHICLE_OFF);
    }
    /* 输入源切换不继承旧的旋转/折叠/G 状态，新源按住的切换键不算新按下。 */
    ControlInfo control = { 0 };
    remote_ctrl = (Remote_Info_Typedef){ .received_frame = true,
                                       .rc.s = { VEHICLE_SWITCH_UP, VEHICLE_SWITCH_MID } };
    VT13_Info = (VT13_Info_TypeDef){ .received_frame = true, .RC.Switch = 2U };
    keyboard_frame(&control, false, 0, false, 0);
    keyboard_frame(&control, false, CONTROL_KEY_F | CONTROL_KEY_G, false, 0);
    assert(control.remote.keyboard.spin && control.remote.keyboard.friction_disabled);
    remote_ctrl.rc_lost = true;
    keyboard_frame(&control, true, 0, false, 0);
    VT13_Info.RC.Right = 1;
    keyboard_frame(&control, true, 0, false, 0);
    assert(control.mode.vehicle == VEHICLE_FOLLOW_EXTENDED && !control.remote.keyboard.friction_disabled);
    remote_ctrl.rc_lost = false;
    keyboard_frame(&control, false, CONTROL_KEY_F | CONTROL_KEY_G, false, 40);
    assert(control.mode.vehicle == VEHICLE_FOLLOW_EXTENDED && !control.remote.keyboard.friction_disabled);
    assert(control.remote.snapshot.mouse.x == 0 && !control.remote.vt13.armed);
    keyboard_frame(&control, false, 0, false, 0);
    keyboard_frame(&control, false, CONTROL_KEY_F, false, 0);
    assert(control.mode.vehicle == VEHICLE_SPIN_EXTENDED);
    remote_ctrl = (Remote_Info_Typedef){ 0 };
    VT13_Info = (VT13_Info_TypeDef){ 0 };
}

/* 2026-11-24 验证纯 MIT 的运行和末段速度、反向起步及 Pitch 切换。 */
static void test_fold_retraction(void)
{
    vision_control = (VisionControl){0};
    GimbalInfo gimbal = {
        .pitch.status.mode = GIMBAL_PITCH_MANUAL,
        .fold.status.state = GIMBAL_DEPLOY_EXTENDED,
        .fold.output = { .mode = FOLD_OUTPUT_POSITION, .position_rad = FOLD_EXTENDED_POS_RAD },
        .pitch.target.angle_deg = -2.0f,
    };
    gimbal_control_init(&gimbal);
    DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    DM_Fold_Motor.Data.Position_Rad = FOLD_EXTENDED_POS_RAD;
    DM_Fold_Motor.Data.Velocity_RadPS = -2.0f * FOLD_SETTLED_SPEED_RAD_S;
    DM_Pitch_Motor.Data.Position_Rad = PITCH_ENCODER_CENTER_RAD;
    ins_info.control.angle_deg.pitch = PITCH_FOLDED_IMU_LEVEL_DEG - 10.0f;
    const float pitch_target = PITCH_FOLDED_IMU_LEVEL_DEG - PITCH_EXTENDED_IMU_LEVEL_DEG;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.pitch.status.mode == GIMBAL_PITCH_MANUAL && gimbal.fold.status.state == GIMBAL_DEPLOY_RETRACTING);
    assert(gimbal.pitch.target.angle_deg == pitch_target);
    remote_ctrl.rc.ch[1] = 0;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.output.torque_nm > 0.0f);
    remote_ctrl.rc.ch[1] = 660;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg < pitch_target);
    remote_ctrl.rc.ch[1] = 0;
    const float adjusted_pitch_target = gimbal.pitch.target.angle_deg;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.pitch.target.angle_deg == adjusted_pitch_target);
    assert(fabsf(gimbal.pitch.measure.position_rad) < 0.000001f);
    assert(gimbal.fold.output.mode == FOLD_OUTPUT_POSITION);
    const float run_step = fold_motion_param.run_speed_rad_s * 0.001f;
    const float end_step = fold_motion_param.retract_end_speed_rad_s * 0.001f;
    assert(gimbal.fold.target.position_rad == FOLD_RETRACTED_POS_RAD);
    assert(gimbal.fold.measure.position_rad == DM_Fold_Motor.Data.Position_Rad);
    assert(gimbal.fold.target.error_rad == gimbal.fold.target.position_rad - gimbal.fold.measure.position_rad);
    assert(fabsf(gimbal.fold.output.position_rad - (FOLD_EXTENDED_POS_RAD - 2.0f * run_step)) < 0.000001f);
    assert(gimbal.fold.output.kp == fold_mit_param.kp && gimbal.fold.output.kd == fold_mit_param.kd);

    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD + 0.10f;
    gimbal.fold.output.position_rad = DM_Fold_Motor.Data.Position_Rad;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.fold.status.state == GIMBAL_DEPLOY_RETRACTING && gimbal.fold.output.mode == FOLD_OUTPUT_POSITION);
    const float remaining = fabsf(DM_Fold_Motor.Data.Position_Rad - FOLD_RETRACTED_POS_RAD);
    const float end_blend = 1.0f - remaining / fold_motion_param.retract_slow_distance_rad;
    const float expected_kd = fold_mit_param.kd + (fold_mit_param.retract_end_kd - fold_mit_param.kd) * end_blend;
    assert(fabsf(gimbal.fold.output.kd - expected_kd) < 0.000001f);
    assert(fabsf(gimbal.fold.output.position_rad -
                 (DM_Fold_Motor.Data.Position_Rad - end_step)) < 0.000001f);

    const float previous_target = gimbal.fold.output.position_rad;
    DM_Fold_Motor.Data.Position_Rad -= 0.01f;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(fabsf(gimbal.fold.output.position_rad -
                 (previous_target - end_step)) < 0.000001f);

    DM_Fold_Motor.Data.Position_Rad = -0.932f;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.fold.status.state == GIMBAL_DEPLOY_RETRACTING && gimbal.pitch.status.mode == GIMBAL_PITCH_MANUAL);
    DM_Fold_Motor.Data.Velocity_RadPS = 0.0f;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.fold.status.state == GIMBAL_DEPLOY_FOLDED && gimbal.fold.output.mode == FOLD_OUTPUT_ZERO_TORQUE);
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.status.mode == GIMBAL_PITCH_MANUAL);

    /* 2026-12-01 折叠到位后保持原目标，允许摇杆调整，并持续发布 Pitch 使能。 */
    assert(gimbal.pitch.target.angle_deg == adjusted_pitch_target);
    remote_ctrl.rc.ch[1] = 660;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg < adjusted_pitch_target);
    remote_ctrl.rc.ch[1] = 0;
    const float folded_target = gimbal.pitch.target.angle_deg;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.status.mode == GIMBAL_PITCH_MANUAL && gimbal.pitch.target.angle_deg == folded_target);
    control_info.gimbal = gimbal;
    ControlOutput folded_output;
    control_get_output(&folded_output);
    assert(folded_output.pitch.active);

    /* 折叠水平位前仍有低头行程，到边界后停止累加目标。 */
    DM_Pitch_Motor.Data.Position_Rad = PITCH_ENCODER_CENTER_RAD +
        PITCH_ENCODER_FOLDED_HEAD_DOWN_RAD - 0.05f - 2.0f * PITCH_ENCODER_CENTER_RAD;
    remote_ctrl.rc.ch[1] = -660;
    for (unsigned cycle = 0; cycle < 20; ++cycle)
    {
        test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    }
    const float folded_limit_target = gimbal.pitch.measure.angle_deg + 0.05f * RadiansToDegrees;
    assert(fabsf(gimbal.pitch.target.angle_deg - folded_limit_target) < 0.001f);
    assert(gimbal.pitch.output.torque_nm > 0.0f);
    DM_Pitch_Motor.Data.Position_Rad += 0.051f;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg == gimbal.pitch.measure.angle_deg);
    assert(gimbal.pitch.output.torque_nm <= 0.0f);
    remote_ctrl.rc.ch[1] = 0;

    DM_Fold_Motor.Data.Position_Rad += 2.0f * FOLD_POSITION_TOL_RAD;
    test_gimbal_mode_update(&gimbal, VEHICLE_SPIN_FOLDED);
    assert(gimbal.fold.status.state == GIMBAL_DEPLOY_FOLDED && gimbal.fold.output.mode == FOLD_OUTPUT_ZERO_TORQUE);
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_EXTENDED);
    assert(gimbal.fold.status.state == GIMBAL_DEPLOY_EXTENDING && gimbal.fold.output.mode == FOLD_OUTPUT_POSITION);
    assert(fabsf(gimbal.fold.output.position_rad -
                 (DM_Fold_Motor.Data.Position_Rad + run_step)) < 0.000001f);
}

/* 2026-11-24 验证 Fold 双环的速度目标、超速反向制动和模式切换。 */
static void test_fold_cascade(void)
{
    vision_control = (VisionControl){0};
    GimbalInfo gimbal = { 0 };
    gimbal_control_init(&gimbal);
    fold_control_mode = FOLD_CONTROL_CASCADE;
    DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    DM_Fold_Motor.Param_Range.T_MAX = 28.0f;
    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD;
    DM_Fold_Motor.Data.Velocity_RadPS = 0.0f;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_EXTENDED);
    assert(gimbal.fold.output.mode == FOLD_OUTPUT_TORQUE);
    assert(gimbal.fold.output.velocity_rad_s == fold_motion_param.run_speed_rad_s);
    assert(gimbal.fold.output.torque_nm == fold_cascade_param.torque_limit_nm);

    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD + 0.10f;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.fold.output.velocity_rad_s == -fold_motion_param.retract_end_speed_rad_s);
    assert(gimbal.fold.output.torque_nm < 0.0f);
    DM_Fold_Motor.Data.Velocity_RadPS = -0.5f;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.fold.output.torque_nm == fold_cascade_param.torque_limit_nm);

    DM_Fold_Motor.Data.Position_Rad = -0.932f;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.fold.status.state == GIMBAL_DEPLOY_RETRACTING);
    assert(gimbal.fold.output.velocity_rad_s == 0.0f && gimbal.fold.output.torque_nm > 0.0f);
    DM_Fold_Motor.Data.Velocity_RadPS = 0.0f;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.fold.status.state == GIMBAL_DEPLOY_FOLDED);
    assert(gimbal.fold.output.mode == FOLD_OUTPUT_ZERO_TORQUE && gimbal.fold.output.torque_nm == 0.0f);

    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_EXTENDED);
    assert(gimbal.fold.output.mode == FOLD_OUTPUT_TORQUE);
    fold_control_mode = FOLD_CONTROL_MIT;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_EXTENDED);
    assert(gimbal.fold.output.mode == FOLD_OUTPUT_POSITION && gimbal.fold.output.torque_nm == 0.0f);
}

/* 2026-11-21 验证折叠和展开切换时，Yaw 仍按惯性测量单元（IMU）保持目标。 */
static void test_yaw_follow(void)
{
    vision_control = (VisionControl){0};
    GimbalInfo gimbal = { 0 };
    gimbal_control_init(&gimbal);
    DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD;
    ins_info.control.angle_deg.yaw = 179.9f;
    remote_ctrl.rc.ch[0] = -660;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    for (unsigned i = 0U; i < 10U; ++i)
    {
        test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    }
    assert(gimbal.pitch.status.mode == GIMBAL_PITCH_MANUAL);
    assert(gimbal.yaw.target.angle_deg < -179.0f && gimbal.yaw.target.error_deg > 0.0f && gimbal.yaw.target.error_deg < 1.0f);

    const float heading = gimbal.yaw.target.angle_deg;
    remote_ctrl.rc.ch[0] = 5;
    ins_info.control.angle_deg.yaw = 174.0f;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_EXTENDED);
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.status.mode == GIMBAL_PITCH_HOLD && gimbal.yaw.target.angle_deg == heading);
    assert(gimbal.yaw.status.active && gimbal.yaw.target.error_deg > 0.0f);

    test_gimbal_mode_update(&gimbal, VEHICLE_SPIN_FOLDED);
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.yaw.target.angle_deg == heading && gimbal.yaw.status.active);

    remote_ctrl.rc.ch[0] = -660;
    test_gimbal_mode_update(&gimbal, VEHICLE_STATIONARY_EXTENDED);
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    const float stationary_heading = gimbal.yaw.target.angle_deg;
    assert(gimbal.yaw.status.active && stationary_heading > heading);

    remote_ctrl.rc.ch[0] = 0;
    test_gimbal_mode_update(&gimbal, VEHICLE_STATIONARY_FOLDED);
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.yaw.status.active && gimbal.yaw.target.angle_deg == stationary_heading);

    test_gimbal_mode_update(&gimbal, VEHICLE_OFF);
    test_gimbal_control_cycle(&gimbal, CONTROL_OFF);
    assert(!gimbal.yaw.status.active);
    ins_info.control.angle_deg.yaw = 0.0f;
    remote_ctrl.rc.ch[0] = 0;
}

/* 2026-11-24 验证 Pitch 摇杆中位保持及收回最后到位区的低头限位。 */
static void test_pitch_stick_and_retract_limit(void)
{
    vision_control = (VisionControl){0};
    GimbalInfo gimbal = { .pitch.status.mode = GIMBAL_PITCH_MANUAL, .fold.status.state = GIMBAL_DEPLOY_EXTENDED };
    gimbal_control_init(&gimbal);
    ins_info.control.angle_deg.pitch = PITCH_EXTENDED_IMU_LEVEL_DEG;
    ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_PITCH] = 0.0f;
    DM_Pitch_Motor.Data.Position_Rad = PITCH_ENCODER_CENTER_RAD;
    remote_ctrl.rc.ch[1] = PITCH_STICK_DEADBAND;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    remote_ctrl.rc.ch[1] = -PITCH_STICK_DEADBAND;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg == 0.0f);
    remote_ctrl.rc.ch[1] = PITCH_STICK_DEADBAND + 1;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg < 0.0f);

    gimbal_control_init(&gimbal);
    gimbal.pitch.feedforward.folded_gravity_nm = 0.0f;
    DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD + 2.0f * FOLD_RETRACT_POSITION_TOL_RAD;
    DM_Pitch_Motor.Data.Position_Rad = -2.013f;
    remote_ctrl.rc.ch[1] = -660;
    gimbal.fold.status.state = GIMBAL_DEPLOY_RETRACTING;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    /* 2026-11-26 尚未进入收回到位容差时，水平保持也允许向折叠侧修正。 */
    assert(gimbal.pitch.target.angle_deg > 0.0f && gimbal.pitch.output.torque_nm > 0.0f);

    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD + 0.5f * FOLD_RETRACT_POSITION_TOL_RAD;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg > 0.0f && gimbal.pitch.output.torque_nm > 0.0f);

    const float held_pitch_target = gimbal.pitch.target.angle_deg;
    DM_Pitch_Motor.Data.Position_Rad = -2.010f;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg == held_pitch_target && gimbal.pitch.output.torque_nm <= 0.0f);

    gimbal_control_init(&gimbal);
    gimbal.pitch.feedforward.folded_gravity_nm = PITCH_GRAVITY_FF_DEFAULT_NM;
    ins_info.control.angle_deg.pitch = -9.24f;
    gimbal.pitch.target.angle_deg = PITCH_FOLDED_IMU_LEVEL_DEG - PITCH_EXTENDED_IMU_LEVEL_DEG;
    DM_Pitch_Motor.Data.Position_Rad = -2.153f;
    DM_Fold_Motor.Data.Position_Rad = -0.915f;
    remote_ctrl.rc.ch[1] = 0;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg == PITCH_FOLDED_IMU_LEVEL_DEG - PITCH_EXTENDED_IMU_LEVEL_DEG);
    assert(gimbal.pitch.manual.rate.Output > 0.0f && gimbal.pitch.output.torque_nm > 0.0f);
    ins_info.control.angle_deg.pitch = -11.0f;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg == PITCH_FOLDED_IMU_LEVEL_DEG - PITCH_EXTENDED_IMU_LEVEL_DEG);
    assert(gimbal.pitch.output.torque_nm > 0.0f);
    ins_info.control.angle_deg.pitch = PITCH_EXTENDED_IMU_LEVEL_DEG;
}

/* 2026-11-26 单帧停稳或重复读取旧帧不能结束收回，连续三帧才允许零力矩。 */
static void test_fold_settled_feedback(void)
{
    vision_control = (VisionControl){0};
    GimbalInfo gimbal = { .fold.status.state = GIMBAL_DEPLOY_RETRACTING };
    gimbal_control_init(&gimbal);
    DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD;
    DM_Fold_Motor.Data.Velocity_RadPS = 0.0f;
    ++DM_Fold_Motor.Data.feedback_count;
    gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.fold.status.settled_samples == 1U);
    for (unsigned i = 0; i < 10U; ++i)
        gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.fold.status.settled_samples == 1U && gimbal.fold.status.state == GIMBAL_DEPLOY_RETRACTING);
    DM_Fold_Motor.Data.Velocity_RadPS = 1.0f;
    ++DM_Fold_Motor.Data.feedback_count;
    gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(gimbal.fold.status.settled_samples == 0U);
    DM_Fold_Motor.Data.Velocity_RadPS = 0.0f;
    for (unsigned i = 0; i < 3U; ++i)
    {
        ++DM_Fold_Motor.Data.feedback_count;
        gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_FOLDED);
        assert((gimbal.fold.status.state == GIMBAL_DEPLOY_FOLDED) == (i == 2U));
    }
}

/* 2026-11-26 验证第三模式双向加减速、零终速、卡住限差以及 OFF 后重新起步。 */
static void test_fold_profile(void)
{
    vision_control = (VisionControl){0};
    fold_control_mode = FOLD_CONTROL_MIT_PROFILE;
    for (unsigned retract = 0; retract < 2U; ++retract)
    {
        GimbalInfo gimbal = { 0 };
        gimbal_control_init(&gimbal);
        const float start = retract ? FOLD_EXTENDED_POS_RAD : FOLD_RETRACTED_POS_RAD;
        const float goal = retract ? FOLD_RETRACTED_POS_RAD : FOLD_EXTENDED_POS_RAD;
        const float direction = retract ? -1.0f : 1.0f;
        float position = start, velocity = 0.0f, peak = 0.0f;
        bool decelerated = false, arrived = false;
        bool extended_at_full_speed = false;
        for (unsigned tick = 0; tick < 1000U; ++tick)
        {
            DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
            DM_Fold_Motor.Data.Position_Rad = position;
            DM_Fold_Motor.Data.Velocity_RadPS = velocity;
            ++DM_Fold_Motor.Data.feedback_count;
            gimbal_mode_update(&gimbal, retract ? VEHICLE_FOLLOW_FOLDED : VEHICLE_FOLLOW_EXTENDED);
            const float next_velocity = gimbal.fold.output.velocity_rad_s;
            assert(direction * (gimbal.fold.output.position_rad - position) >= -1e-5f);
            assert(direction * (goal - gimbal.fold.output.position_rad) >= -1e-5f);
            assert(fabsf(next_velocity) <= fold_profile_param.max_speed_rad_s + 1e-5f);
            if (retract || gimbal.fold.output.position_rad < goal)
            {
                assert(fabsf(next_velocity - velocity) <= fold_profile_param.acceleration_rad_s2 * 0.001f + 1e-4f);
            }
            if (!retract && goal - position < 0.05f && gimbal.fold.output.position_rad < goal)
            {
                assert(next_velocity >= fold_profile_param.max_speed_rad_s - 0.05f);
                extended_at_full_speed = true;
            }
            peak = fmaxf(peak, fabsf(next_velocity));
            decelerated |= fabsf(next_velocity) + 1e-4f < fabsf(velocity);
            position = gimbal.fold.output.position_rad;
            velocity = next_velocity;
            if (gimbal.fold.status.state == (retract ? GIMBAL_DEPLOY_FOLDED : GIMBAL_DEPLOY_EXTENDED))
            {
                assert(fabsf(goal - position) < 1e-5f && velocity == 0.0f);
                arrived = true;
                break;
            }
        }
        assert(arrived && decelerated && peak > 3.0f);
        assert(retract || extended_at_full_speed);
    }
    GimbalInfo stalled = { 0 };
    gimbal_control_init(&stalled);

    GimbalInfo fast_retract = { 0 };
    gimbal_control_init(&fast_retract);

    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD + 0.25f;
    DM_Fold_Motor.Data.Velocity_RadPS = -2.6f;
    for (unsigned tick = 0; tick < 200U; ++tick)
    {
        ++DM_Fold_Motor.Data.feedback_count;
        gimbal_mode_update(&fast_retract, VEHICLE_FOLLOW_FOLDED);
        assert(fast_retract.fold.output.kp == 0.0f && fast_retract.fold.output.torque_nm == 0.0f);
        assert(fast_retract.fold.output.mit_velocity_rad_s < 0.0f &&
               fast_retract.fold.output.mit_velocity_rad_s > DM_Fold_Motor.Data.Velocity_RadPS);
        assert(fast_retract.fold.status.state == GIMBAL_DEPLOY_RETRACTING);
    }
    const float remaining[] = { 0.10f, 0.05f, 0.025f, 0.005f, 0.0f };
    float last_speed = -fast_retract.fold.output.mit_velocity_rad_s;
    for (unsigned i = 0; i < sizeof(remaining) / sizeof(remaining[0]); ++i)
    {
        DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD + remaining[i];
        ++DM_Fold_Motor.Data.feedback_count;
        gimbal_mode_update(&fast_retract, VEHICLE_FOLLOW_FOLDED);
        const float speed = -fast_retract.fold.output.mit_velocity_rad_s;
        assert(speed >= 0.0f && speed < last_speed);
        if (i == 0U)
            assert(speed > 1.0f);
        last_speed = speed;
    }
    assert(last_speed == 0.0f);
    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD;
    DM_Fold_Motor.Data.Velocity_RadPS = 0.0f;
    for (unsigned tick = 0; tick < 2000U; ++tick)
    {
        ++DM_Fold_Motor.Data.feedback_count;
        gimbal_mode_update(&stalled, VEHICLE_FOLLOW_EXTENDED);
        assert(stalled.fold.output.position_rad - DM_Fold_Motor.Data.Position_Rad <=
               FOLD_PROFILE_EXTEND_ERROR_MAX_RAD + 1e-6f);
        if (tick == 200U)
        {
            assert(stalled.fold.output.velocity_rad_s > 3.0f);
            assert(stalled.fold.output.position_rad - DM_Fold_Motor.Data.Position_Rad > FOLD_POSITION_ERROR_MAX_RAD);
        }
        assert(stalled.fold.status.state == GIMBAL_DEPLOY_EXTENDING);
    }
    gimbal_mode_update(&stalled, VEHICLE_OFF);
    assert(stalled.fold.output.mode == FOLD_OUTPUT_IDLE && !stalled.fold.status.profile_active);
    gimbal_mode_update(&stalled, VEHICLE_FOLLOW_EXTENDED);
    assert(stalled.fold.output.position_rad - DM_Fold_Motor.Data.Position_Rad < 0.001f);
    /* 运动中反向、失能恢复和从模式 0 切回模式 2，都从当前反馈重新规划。 */
    DM_Fold_Motor.Data.Position_Rad = 0.0f;
    DM_Fold_Motor.Data.Velocity_RadPS = 0.5f;
    gimbal_mode_update(&stalled, VEHICLE_FOLLOW_FOLDED);
    assert(stalled.fold.output.position_rad < 0.0f && stalled.fold.output.position_rad > -0.001f);
    DM_Fold_Motor.Data.State = DM_MOTOR_STATE_DISABLED;
    gimbal_mode_update(&stalled, VEHICLE_FOLLOW_EXTENDED);
    assert(!stalled.fold.status.profile_active && stalled.fold.output.mode == FOLD_OUTPUT_ENABLE);
    DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    gimbal_mode_update(&stalled, VEHICLE_FOLLOW_EXTENDED);
    assert(stalled.fold.status.profile_active && stalled.fold.output.position_rad < 0.001f);
    fold_control_mode = FOLD_CONTROL_MIT;
    gimbal_mode_update(&stalled, VEHICLE_FOLLOW_EXTENDED);
    assert(!stalled.fold.status.profile_active);
    fold_control_mode = FOLD_CONTROL_MIT_PROFILE;
    gimbal_mode_update(&stalled, VEHICLE_FOLLOW_EXTENDED);
    assert(stalled.fold.status.profile_active && stalled.fold.output.position_rad < 0.001f);
    fold_control_mode = FOLD_CONTROL_MIT;
}

extern volatile uint32_t pitch_debug_request;
extern volatile uint32_t pitch_debug_sample_count;

/* 2026-12-02 从通用试车入口推进一拍，模拟新鲜遥控帧和姿态样本。 */
static bool test_pitch_tick(ControlInfo *control, uint32_t now_ms, uint8_t right)
{
    ++remote_ctrl.frame_sequence;
    ins_info.last_update_ms = now_ms;
    return control_test_state_update(control, 1U, right, now_ms);
}

/* 2026-12-02 验证试车调度、原 Watch 请求、阶段和阶跃采样。 */
static void test_pitch_debug_sequence(void)
{
    vision_control = (VisionControl){0};
    ControlInfo control = { 0 };
    remote_ctrl.received_frame = true;
    ins_info.valid = true;

    control_test_selected = CONTROL_TEST_COUNT;
    control_test_command = CONTROL_TEST_START;
    assert(!test_pitch_tick(&control, 1000U, 2U));
    assert(control_test_command == CONTROL_TEST_NO_COMMAND);

    control_test_selected = CONTROL_TEST_PITCH;
    control_test_option = PITCH_TEST_HOLD;
    control_test_command = CONTROL_TEST_START;
    assert(!test_pitch_tick(&control, 1001U, 1U));
    assert(control_test_active == CONTROL_TEST_NONE);

    pitch_debug_request = 3U;
    assert(test_pitch_tick(&control, 1002U, 2U));
    assert(control_test_active == CONTROL_TEST_PITCH && pitch_debug_request == 0U);
    assert(control.mode.vehicle == VEHICLE_STATIONARY_EXTENDED);
    control_test_capture(&control, 1002U);
    control_test_capture(&control, 1003U);
    assert(pitch_debug_sample_count == 1U);

    control.gimbal.fold.status.state = GIMBAL_DEPLOY_EXTENDED;
    assert(test_pitch_tick(&control, 1003U, 2U));
    control_test_command = CONTROL_TEST_START;
    assert(test_pitch_tick(&control, 4003U, 2U));
    assert(control.mode.vehicle == VEHICLE_SPIN_EXTENDED && pitch_test_is_spinning());
    const float level_deg = PITCH_FOLDED_IMU_LEVEL_DEG - PITCH_EXTENDED_IMU_LEVEL_DEG;
    control_test_apply_target(&control, 5003U);
    assert(control.gimbal.pitch.target.angle_deg == level_deg - 8.0f);
    control_test_apply_target(&control, 7003U);
    assert(control.gimbal.pitch.target.angle_deg == level_deg + 8.0f);
    control_test_capture(&control, 7003U);
    assert(pitch_debug_sample_count == 2U);

    assert(test_pitch_tick(&control, 10003U, 2U));
    assert(control.mode.vehicle == VEHICLE_STATIONARY_EXTENDED && !pitch_test_is_spinning());
    assert(test_pitch_tick(&control, 11003U, 2U));
    assert(control.mode.vehicle == VEHICLE_STATIONARY_FOLDED);
    control.gimbal.fold.status.state = GIMBAL_DEPLOY_FOLDED;
    assert(!test_pitch_tick(&control, 11004U, 2U));
    assert(control_test_active == CONTROL_TEST_NONE);
    control_test_capture(&control, 11004U);
    assert(pitch_debug_sample_count == 2U);

    control_test_command = CONTROL_TEST_START;
    assert(test_pitch_tick(&control, 11005U, 2U));
    assert(pitch_debug_sample_count == 0U);
    control_test_selected = CONTROL_TEST_NONE;
    control_test_command = CONTROL_TEST_STOP;
    assert(!test_pitch_tick(&control, 11006U, 2U));
    assert(control_test_active == CONTROL_TEST_NONE);

    pitch_debug_request = 1U;
    assert(test_pitch_tick(&control, 11007U, 2U));
    pitch_debug_request = 2U;
    assert(!test_pitch_tick(&control, 11008U, 2U));
    pitch_debug_request = 1U;
    assert(test_pitch_tick(&control, 11009U, 2U));
    assert(!test_pitch_tick(&control, 11010U, 1U));
    assert(control_test_active == CONTROL_TEST_NONE);
}

/* 2026-12-04 验证独立掉电后锁住重连时的位置，再恢复手动输入。 */
static void test_motor_relock(void)
{
    vision_control = (VisionControl){0};
    GimbalInfo gimbal = { .pitch.status.mode = GIMBAL_PITCH_MANUAL, .yaw.status.active = true };
    gimbal_control_init(&gimbal);
    test_now_ms = 120U;
    DM_Pitch_Motor.Data.feedback_count = 1U;
    DM_Pitch_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    DM_Pitch_Motor.Data.last_update_ms = 10U;
    DM_Pitch_Motor.Data.Position_Rad = PITCH_ENCODER_CENTER_RAD;
    gimbal.pitch.target.angle_deg = 20.0f;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.status.relock_pending && gimbal.pitch.output.torque_nm == 0.0f);

    DM_Pitch_Motor.Data.last_update_ms = test_now_ms;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.status.relock_pending && gimbal.pitch.output.torque_nm == 0.0f);
    ins_info.valid = true;
    ins_info.last_update_ms = test_now_ms;
    ins_info.control.angle_deg.pitch = PITCH_EXTENDED_IMU_LEVEL_DEG + 5.0f;
    ins_info.control.angle_deg.yaw = 35.0f;
    remote_ctrl.rc.ch[1] = 660;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(!gimbal.pitch.status.relock_pending);
    assert(gimbal.pitch.target.angle_deg == 5.0f);
    assert(gimbal.pitch.target.reference_rate_rad_s == 0.0f);
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg < 5.0f);

    gimbal.yaw.target.angle_deg = 70.0f;
    gimbal_yaw_relock_receive(7U);
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.yaw.relock.ack == 7U && gimbal.yaw.relock.hold);
    assert(gimbal.yaw.target.angle_deg == 35.0f);
    ins_info.control.angle_deg.yaw = gimbal.yaw.measure.angle_deg = 36.0f;
    gimbal_yaw_relock_receive(7U);
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.yaw.target.angle_deg == 35.0f);
    test_now_ms += 60U;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(!gimbal.yaw.relock.hold);
    remote_ctrl.mouse.x = 20;
    test_gimbal_control_cycle(&gimbal, CONTROL_KEYBOARD);
    assert(gimbal.yaw.target.angle_deg < 35.0f);
}

/* 2026-12-07 验证展开门控、两轴视觉接管、丢目标人工接管及模式切换衔接。 */
static void test_auto_aim(void)
{
    vision_control = (VisionControl){0};
    fold_control_mode = FOLD_CONTROL_MIT;
    test_now_ms = 500U;
    ins_info.valid = true;
    ins_info.last_update_ms = test_now_ms;
    ins_info.control.angle_deg.pitch = PITCH_EXTENDED_IMU_LEVEL_DEG;
    ins_info.control.angle_deg.yaw = 179.0f;
    DM_Pitch_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    DM_Pitch_Motor.Data.feedback_count = 1U;
    DM_Pitch_Motor.Data.last_update_ms = test_now_ms;
    DM_Pitch_Motor.Data.Position_Rad = PITCH_ENCODER_CENTER_RAD;
    DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD;
    vision_control = (VisionControl){ .status.requested = true };
    GimbalInfo gimbal = {0};
    gimbal_control_init(&gimbal);
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_EXTENDED);
    assert(gimbal.pitch.status.mode == GIMBAL_PITCH_HOLD);
    test_vision_target = (VisionTarget){
        .received = true, .mode = VISION_COMMAND_TRACK,
        .pitch_rad = 0.1f, .yaw_rad = -179.0f * DegreesToRadians,
        .pitch_rate_rad_s = 0.25f, .pitch_accel_rad_s2 = 0.5f,
        .last_update_ms = test_now_ms, .frame_count = 1U,
    };
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(!vision_control.status.target_valid);
    DM_Fold_Motor.Data.Position_Rad = FOLD_EXTENDED_POS_RAD;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_EXTENDED);
    assert(gimbal.pitch.status.mode == GIMBAL_PITCH_VISION);
    remote_ctrl.rc.ch[0] = 660;
    remote_ctrl.rc.ch[1] = 660;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(vision_control.status.online && vision_control.status.target_valid && !vision_control.status.fire_requested && !vision_control.status.run_permit);
    assert(fabsf(gimbal.pitch.target.angle_deg - 0.1f * RadiansToDegrees) < 0.001f);
    assert(fabsf(gimbal.yaw.target.angle_deg + 179.0f) < 0.001f);
    assert(fabsf(gimbal.yaw.target.error_deg - 2.0f) < 0.001f);
    const float tracked_pitch = gimbal.pitch.target.angle_deg;
    const float tracked_yaw = gimbal.yaw.target.angle_deg;
    /* 同一帧反复使用采用赋值，摇杆不会叠加到视觉目标上。 */
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg == tracked_pitch && gimbal.yaw.target.angle_deg == tracked_yaw);
    assert(fabsf(gimbal.pitch.vision.rate.Target - gimbal.pitch.vision.angle.Output - 0.25f) < 0.001f);
    assert(gimbal.pitch.target.accel_rad_s2 == 0.5f);
    assert(gimbal.pitch.output.accel_ff_nm == 0.0f); /* 未标定时默认关闭。 */
    gimbal.pitch.feedforward.inertia_kg_m2 = 0.02f; /* 仅用于测试，非实车标定值。 */
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(fabsf(gimbal.pitch.output.accel_ff_nm - 0.01f) < 0.00001f);
    test_vision_target.mode = VISION_COMMAND_FIRE;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(vision_control.status.target_valid && !gimbal.yaw.status.lower_online && !vision_control.status.fire_requested && !vision_control.status.run_permit);
    gimbal_lower_yaw_status_receive(false);
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.yaw.status.lower_online && !gimbal.yaw.status.lower_ready && !vision_control.status.fire_requested && !vision_control.status.run_permit);
    gimbal_lower_yaw_status_receive(true);
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(vision_control.status.run_permit && vision_control.status.fire_requested);
    test_vision_target.mode = VISION_COMMAND_TRACK;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(vision_control.status.run_permit && !vision_control.status.fire_requested);
    test_vision_target.mode = VISION_COMMAND_FIRE;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    control_info.gimbal = gimbal;
    control_info.mode.input = CONTROL_REMOTE;
    ControlOutput output;
    control_get_output(&output);
    assert(output.yaw.vision && output.yaw.active && output.pitch.active);
    assert(output.yaw.target_deg == tracked_yaw);

    /* 2026-12-08 仅测试停火互锁：Pitch 未就绪、重锁当拍和 Yaw 保持均不能传递开火请求。 */
    GimbalInfo blocked = gimbal;
    GimbalFeedback fire_feedback = { .pitch_motor_ready = false, .now_ms = test_now_ms };
    /* 2026-12-14 退出控制时保留原始开火回包，同时撤销目标和开火许可。 */
    gimbal_target_update(&blocked, CONTROL_OFF, &remote_ctrl, &fire_feedback);
    assert(vision_control.sample.mode == VISION_COMMAND_FIRE);
    assert(!vision_control.status.target_valid && !vision_control.status.fire_requested && !vision_control.status.run_permit);
    gimbal_target_update(&blocked, CONTROL_REMOTE, &remote_ctrl, &fire_feedback);
    assert(vision_control.status.target_valid && !vision_control.status.fire_requested && !vision_control.status.run_permit);
    blocked = gimbal;
    blocked.pitch.status.relock_pending = true;
    fire_feedback.pitch_motor_ready = true;
    gimbal_target_update(&blocked, CONTROL_REMOTE, &remote_ctrl, &fire_feedback);
    assert(!vision_control.status.fire_requested && !vision_control.status.run_permit);
    blocked = gimbal;
    gimbal_yaw_relock_receive(17U);
    gimbal_target_update(&blocked, CONTROL_REMOTE, &remote_ctrl, &fire_feedback);
    assert(blocked.yaw.relock.hold && !vision_control.status.fire_requested && !vision_control.status.run_permit);
    gimbal_yaw_relock_receive(0U);

    /* 2026-12-18 目标与开火均为 100 ms 收帧时限：到达时限即失效，刷新一帧后重新许可。 */
    blocked = gimbal;
    test_vision_target.mode = VISION_COMMAND_FIRE;
    test_now_ms = 500U + VISION_FIRE_TIMEOUT_MS;
    ins_info.last_update_ms = DM_Pitch_Motor.Data.last_update_ms = test_now_ms;
    gimbal_lower_yaw_status_receive(true);
    gimbal_target_update(&blocked, CONTROL_REMOTE, &remote_ctrl, &fire_feedback);
    assert(!vision_control.status.online && !vision_control.status.target_valid &&
           !vision_control.status.fire_requested && !vision_control.status.run_permit);
    blocked = gimbal;
    test_vision_target.last_update_ms = test_now_ms;
    gimbal_target_update(&blocked, CONTROL_REMOTE, &remote_ctrl, &fire_feedback);
    assert(vision_control.status.online && vision_control.status.target_valid &&
           vision_control.status.run_permit && vision_control.status.fire_requested);
    test_now_ms += BOARD_CAN_YAW_READY_TIMEOUT_MS;
    test_vision_target.last_update_ms = test_now_ms;
    gimbal_target_update(&blocked, CONTROL_REMOTE, &remote_ctrl, &fire_feedback);
    assert(vision_control.status.target_valid && !blocked.yaw.status.lower_online && !vision_control.status.fire_requested && !vision_control.status.run_permit);
    test_vision_target.mode = VISION_COMMAND_TRACK;
    test_vision_target.last_update_ms = 500U;
    test_now_ms = 500U;
    ins_info.last_update_ms = DM_Pitch_Motor.Data.last_update_ms = test_now_ms;

    test_vision_target.mode = VISION_COMMAND_RELEASE;
    remote_ctrl.rc.ch[0] = remote_ctrl.rc.ch[1] = 0;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(vision_control.status.online && !vision_control.status.target_valid && !vision_control.status.fire_requested && !vision_control.status.run_permit);
    assert(gimbal.pitch.output.accel_ff_nm == 0.0f);
    /* 2026-12-18 释放后视觉目标无效，Pitch 切回手动 PID 环。 */
    assert(gimbal.pitch.manual.rate.Target == gimbal.pitch.manual.angle.Output);
    assert(gimbal.pitch.target.angle_deg == tracked_pitch && gimbal.yaw.target.angle_deg == tracked_yaw);
    remote_ctrl.rc.ch[0] = remote_ctrl.rc.ch[1] = 100;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg < tracked_pitch && gimbal.yaw.target.angle_deg < tracked_yaw);
    assert(gimbal.pitch.status.mode == GIMBAL_PITCH_VISION);

    test_vision_target.mode = VISION_COMMAND_TRACK;
    remote_ctrl.rc.ch[0] = remote_ctrl.rc.ch[1] = 0;
    test_now_ms = 500U + VISION_TARGET_TIMEOUT_MS - 1U;
    ins_info.last_update_ms = DM_Pitch_Motor.Data.last_update_ms = test_now_ms;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(vision_control.status.target_valid);
    ++test_now_ms;
    ins_info.last_update_ms = DM_Pitch_Motor.Data.last_update_ms = test_now_ms;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(!vision_control.status.online && !vision_control.status.target_valid && gimbal.pitch.status.mode == GIMBAL_PITCH_VISION);
    assert(gimbal.pitch.output.accel_ff_nm == 0.0f);
    /* 2026-12-18 100 ms 超时后同样切回手动 PID 环。 */
    assert(gimbal.pitch.manual.rate.Target == gimbal.pitch.manual.angle.Output);
    assert(gimbal.pitch.target.angle_deg == tracked_pitch && gimbal.yaw.target.angle_deg == tracked_yaw);

    /* 手动退出自瞄不更换当前目标，两套 Pitch PID 的历史状态清除。 */
    gimbal.pitch.vision.angle.Output = 3.0f;
    gimbal.pitch.manual.angle.Output = 2.0f;
    vision_control.status.requested = false;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_EXTENDED);
    assert(gimbal.pitch.status.mode == GIMBAL_PITCH_MANUAL);
    assert(gimbal.pitch.target.angle_deg == tracked_pitch && gimbal.yaw.target.angle_deg == tracked_yaw);
    assert(gimbal.pitch.vision.angle.Output == 0 && gimbal.pitch.manual.angle.Output == 0);

    /* tick 回绕后，完整且未超时的回包仍可接管。 */
    vision_control.status.requested = true;
    test_gimbal_mode_update(&gimbal, VEHICLE_FOLLOW_EXTENDED);
    test_now_ms = 5U;
    ins_info.last_update_ms = DM_Pitch_Motor.Data.last_update_ms = test_now_ms;
    test_vision_target.last_update_ms = UINT32_MAX - 10U;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(vision_control.status.target_valid);
    /* 反馈采样之后收到新回包，接收时间比反馈时间新一拍也不能误判超时。 */
    const GimbalFeedback feedback = gimbal_measure_update(&gimbal);
    ++test_now_ms;
    test_vision_target.last_update_ms = test_now_ms;
    gimbal_target_update(&gimbal, CONTROL_REMOTE, &remote_ctrl, &feedback);
    assert(vision_control.status.online && vision_control.status.target_valid);
    /* 低头限位应截掉向外的参考速度，但应允许向内退出。 */
    gimbal.pitch.measure.position_rad = feedback.pitch_head_down_rad;
    test_vision_target.pitch_rad = (gimbal.pitch.measure.angle_deg + PITCH_EXTENDED_IMU_LEVEL_DEG) * DegreesToRadians - 0.05f;
    gimbal_target_update(&gimbal, CONTROL_REMOTE, &remote_ctrl, &feedback);
    assert(gimbal.pitch.target.reference_rate_rad_s == 0.0f);
    assert(gimbal.pitch.target.accel_rad_s2 == 0.0f);
    gimbal_output_update(&gimbal, &feedback);
    assert(gimbal.pitch.output.accel_ff_nm == 0.0f);
    test_vision_target.pitch_rate_rad_s = -100.0f;
    test_vision_target.pitch_accel_rad_s2 = -0.5f;
    gimbal_target_update(&gimbal, CONTROL_REMOTE, &remote_ctrl, &feedback);
    gimbal_output_update(&gimbal, &feedback);
    assert(gimbal.pitch.target.reference_rate_rad_s == -100.0f);
    assert(fabsf(gimbal.pitch.output.accel_ff_nm + 0.01f) < 0.00001f);
    assert(gimbal.pitch.vision.rate.Target == -gimbal.pitch.vision.angle.param.limit_output);
    assert(gimbal.pitch.target.rate_rad_s == gimbal.pitch.vision.rate.Target);
    assert(gimbal.pitch.target.error_deg == gimbal.pitch.vision.angle.Err[0]);
    test_vision_target.received = false;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(!vision_control.status.online && !vision_control.status.target_valid);
    test_gimbal_mode_update(&gimbal, VEHICLE_OFF);
    test_gimbal_control_cycle(&gimbal, CONTROL_OFF);
    assert(gimbal.pitch.status.mode == GIMBAL_PITCH_OFF && !vision_control.status.target_valid && gimbal.pitch.output.torque_nm == 0);
    assert(gimbal.pitch.output.accel_ff_nm == 0.0f);

    /* 2026-12-08 折叠到位后也可接管两轴；收回途中、释放目标和断流时不接管。 */
    test_now_ms = 4000U;
    ins_info.last_update_ms = DM_Pitch_Motor.Data.last_update_ms = test_now_ms;
    DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD + 0.2f;
    GimbalInfo folded_aim = {
        .fold.status.state = GIMBAL_DEPLOY_EXTENDED,
    };
    vision_control = (VisionControl){ .status.requested = true };
    gimbal_control_init(&folded_aim);

    test_vision_target = (VisionTarget){
        .received = true, .mode = VISION_COMMAND_TRACK, .last_update_ms = test_now_ms,
        .pitch_rad = 0.1f, .yaw_rad = 0.2f,
    };
    test_gimbal_mode_update(&folded_aim, VEHICLE_STATIONARY_FOLDED);
    test_gimbal_control_cycle(&folded_aim, CONTROL_REMOTE);
    assert(folded_aim.fold.status.state == GIMBAL_DEPLOY_RETRACTING && !vision_control.status.target_valid);
    DM_Fold_Motor.Data.Position_Rad = FOLD_RETRACTED_POS_RAD;
    test_gimbal_mode_update(&folded_aim, VEHICLE_STATIONARY_FOLDED);
    test_gimbal_control_cycle(&folded_aim, CONTROL_REMOTE);
    assert(folded_aim.fold.status.state == GIMBAL_DEPLOY_FOLDED && folded_aim.pitch.status.mode == GIMBAL_PITCH_VISION);
    assert(vision_control.status.target_valid && folded_aim.yaw.status.active);
    assert(fabsf(folded_aim.pitch.target.angle_deg - 0.1f * RadiansToDegrees) < 0.001f);
    assert(fabsf(folded_aim.yaw.target.angle_deg - 0.2f * RadiansToDegrees) < 0.001f);
    assert(gimbal_measure_update(&folded_aim).pitch_head_down_rad == PITCH_ENCODER_FOLDED_HEAD_DOWN_RAD);
    test_vision_target.mode = VISION_COMMAND_RELEASE;
    test_gimbal_control_cycle(&folded_aim, CONTROL_REMOTE);
    assert(!vision_control.status.target_valid);
    test_vision_target.mode = VISION_COMMAND_TRACK;
    test_now_ms += VISION_TARGET_TIMEOUT_MS;
    ins_info.last_update_ms = DM_Pitch_Motor.Data.last_update_ms = test_now_ms;
    test_gimbal_control_cycle(&folded_aim, CONTROL_REMOTE);
    assert(!vision_control.status.target_valid && folded_aim.pitch.status.mode == GIMBAL_PITCH_VISION);

    /* 2026-12-08 隔离 PID 验证加速度力矩求和、双向饱和与最终编码器保护。 */
    GimbalInfo accel_gimbal = {
        .pitch.status.mode = GIMBAL_PITCH_VISION, .fold.status.state = GIMBAL_DEPLOY_EXTENDED,
        .pitch.target.accel_rad_s2 = 0.5f,
    };
    vision_control.status.target_valid = true;
    gimbal_control_init(&accel_gimbal);

    accel_gimbal.pitch.vision.rate.param.kp = accel_gimbal.pitch.vision.rate.param.ki = 0.0f;
    accel_gimbal.pitch.feedforward.inertia_kg_m2 = 0.02f;
    gimbal_output_update(&accel_gimbal, &feedback);
    assert(fabsf(accel_gimbal.pitch.output.torque_nm -
                 (-PITCH_EXTENDED_GRAVITY_COS_DEFAULT_NM + 0.01f)) < 0.00001f);
    const float accel_limit = accel_gimbal.pitch.vision.rate.param.limit_output;
    for (int sign = -1; sign <= 1; sign += 2)
    {
        accel_gimbal.pitch.measure.position_rad = 0.0f;
        accel_gimbal.pitch.target.accel_rad_s2 = sign * 1000.0f;
        gimbal_output_update(&accel_gimbal, &feedback);
        assert(fabsf(accel_gimbal.pitch.output.torque_nm - sign * accel_limit) < 0.00001f);
        accel_gimbal.pitch.measure.position_rad = sign < 0 ? PITCH_ENCODER_HEAD_UP_RAD : feedback.pitch_head_down_rad;
        gimbal_output_update(&accel_gimbal, &feedback);
        assert(accel_gimbal.pitch.output.torque_nm == 0.0f);
    }
    accel_gimbal.pitch.measure.position_rad = 0.0f;
    accel_gimbal.pitch.status.mode = GIMBAL_PITCH_MANUAL;
    gimbal_output_update(&accel_gimbal, &feedback);
    assert(accel_gimbal.pitch.output.accel_ff_nm == 0.0f);
    assert(fabsf(accel_gimbal.pitch.output.torque_nm + PITCH_EXTENDED_GRAVITY_COS_DEFAULT_NM) < 0.00001f);
    accel_gimbal.pitch.feedforward.inertia_kg_m2 = PITCH_INERTIA_FF_DEFAULT_KG_M2;

    /* 2026-12-23 释放后主机前馈的 30 ms 衰减尾：Pitch 手动环与 Yaw 手动参考继续收到残余值。 */
    vision_control = (VisionControl){ 0 };
    test_vision_target = (VisionTarget){
        .received = true, .mode = VISION_COMMAND_RELEASE, .last_update_ms = test_now_ms,
        .frame_count = 20U, .pitch_rate_rad_s = 0.8f, .yaw_rate_rad_s = 0.4f,
    };
    vision_control.status.ff_decay_active = true;
    GimbalInfo tail = { 0 };
    gimbal_control_init(&tail);
    tail.pitch.status.mode = GIMBAL_PITCH_VISION;
    tail.fold.status.state = GIMBAL_DEPLOY_EXTENDED;
    remote_ctrl.rc.ch[0] = remote_ctrl.rc.ch[1] = 0;
    const GimbalFeedback tail_feedback = {
        .pitch_head_down_rad = PITCH_ENCODER_HEAD_DOWN_RAD, .now_ms = test_now_ms, .pitch_motor_ready = true,
    };
    gimbal_target_update(&tail, CONTROL_REMOTE, &remote_ctrl, &tail_feedback);
    assert(!vision_control.status.target_valid);
    assert(tail.pitch.target.reference_rate_rad_s == 0.8f);
    gimbal_output_update(&tail, &tail_feedback);
    assert(fabsf(tail.pitch.manual.rate.Target - 0.8f) < 0.001f);
    puts("Auto aim: deployment, tracking, manual fallback, timeout and transitions passed");
}

/* 2026-12-11 验证每根 Pitch 独立持有 PID、前馈和输出，更新或切模不影响其他对象。 */
static void test_pitch_ownership(void)
{
    vision_control = (VisionControl){0};
    GimbalInfo first = { .pitch.status.mode = GIMBAL_PITCH_MANUAL, .pitch.target.angle_deg = 1.0f };
    GimbalInfo second = first;
    gimbal_control_init(&first);
    gimbal_control_init(&second);
    assert(first.pitch.target.angle_deg == 1.0f && second.pitch.target.angle_deg == 1.0f);
    first.pitch.feedforward.folded_gravity_nm = 0.0f;
    second.pitch.feedforward.folded_gravity_nm = 0.0f;
    first.pitch.manual.angle.param.kd = second.pitch.manual.angle.param.kd = 0.0f;
    first.pitch.manual.rate.param.ki = second.pitch.manual.rate.param.ki = 0.0f;
    first.pitch.manual.rate.param.kp = 0.2f;
    second.pitch.manual.rate.param.kp = 0.8f;
    const GimbalFeedback feedback = { .pitch_head_down_rad = PITCH_ENCODER_HEAD_DOWN_RAD };
    gimbal_output_update(&first, &feedback);
    const float first_torque = first.pitch.output.torque_nm;
    assert(first_torque > 0.0f && second.pitch.output.torque_nm == 0.0f);
    gimbal_output_update(&second, &feedback);
    assert(fabsf(second.pitch.output.torque_nm - first_torque * 4.0f) < 0.00001f);
    assert(first.pitch.output.torque_nm == first_torque && first.pitch.manual.rate.param.kp == 0.2f);
    first.pitch.vision.angle.Output = 3.0f;
    second.pitch.vision.angle.Output = 4.0f;
    second.pitch.status.mode = GIMBAL_PITCH_VISION;
    gimbal_mode_update(&second, VEHICLE_OFF);
    assert(second.pitch.vision.angle.Output == 0.0f && first.pitch.vision.angle.Output == 3.0f);
}

/* 2026-12-11 检查 Yaw 视觉轨迹快照及重锁和丢目标时撤销前馈。 */
/* 2026-12-25 验证 Pitch 速度环 10.5 Hz 陷波：10.5 Hz 衰减约 -12 dB、低频通带接近 1，关闭开关后直通。 */
static void test_pitch_rate_notch(void)
{
    const float freqs[3] = { 1.5f, 10.5f, 10.5f };
    for (unsigned index = 0U; index < 3U; ++index)
    {
        GimbalInfo gimbal = { 0 };
        gimbal.pitch.status.mode = GIMBAL_PITCH_MANUAL;
        gimbal_control_init(&gimbal);
        gimbal.pitch.feedforward.folded_gravity_nm = 0.0f;
        gimbal.pitch.manual.angle.param.kp = 0.0f;
        gimbal.pitch.manual.angle.param.ki = 0.0f;
        gimbal.pitch.manual.angle.param.kd = 0.0f;
        gimbal.pitch.manual.rate.param.kp = 1.0f;
        gimbal.pitch.manual.rate.param.ki = 0.0f;
        gimbal.pitch.manual.rate.param.kd = 0.0f;
        gimbal.pitch.manual.rate.param.limit_output = 20.0f;
        if (index == 2U)
        {
            gimbal.pitch.rate_notch.enabled = false;
        }
        assert(gimbal.pitch.rate_notch.enabled == (index != 2U));

        GimbalFeedback feedback = { .pitch_head_down_rad = PITCH_ENCODER_HEAD_DOWN_RAD };
        const float omega = 2.0f * 3.14159265358979323846f * freqs[index] / 1000.0f;
        float sum_sin = 0.0f;
        float sum_cos = 0.0f;
        for (unsigned n = 0U; n < 6000U; ++n)
        {
            /* 速度环 measure=-sin，使速度环比例输出为 +sin。 */
            gimbal.pitch.measure.rate_rad_s = -sinf(omega * (float) n);
            gimbal_output_update(&gimbal, &feedback);
            const float torque = gimbal.pitch.output.torque_nm;
            if (n >= 3000U)
            {
                sum_sin += torque * sinf(omega * (float) n);
                sum_cos += torque * cosf(omega * (float) n);
            }
        }
        const float gain = sqrtf(powf(2.0f * sum_sin / 3000.0f, 2.0f) + powf(2.0f * sum_cos / 3000.0f, 2.0f));
        if (index == 0U || index == 2U)
        {
            assert(fabsf(gain - 1.0f) < 0.02f);
        }
        else
        {
            assert(fabsf(gain - 0.251f) < 0.02f);
        }
    }
}

static void test_yaw_reference_snapshot(void)
{
    vision_control = (VisionControl){0};
    ControlOutput output;
    control_info.mode.input = CONTROL_REMOTE;
    control_info.gimbal.pitch.status.mode = GIMBAL_PITCH_VISION;
    vision_control.status.target_valid = true;
    vision_control.sample.yaw_rate_rad_s = -1.5f;
    vision_control.sample.yaw_accel_rad_s2 = 3.0f;
    vision_control.sample.frame_count = 4U;
    control_get_output(&output);
    assert(output.yaw.vision && output.yaw.reference_tag == 0x48U);
    assert(output.yaw.rate_rad_s == -1.5f && output.yaw.accel_rad_s2 == 3.0f);
    control_info.gimbal.yaw.relock.hold = true;
    control_get_output(&output);
    assert(!output.yaw.vision && output.yaw.reference_tag == 0U);
    assert(output.yaw.rate_rad_s == 0.0f && output.yaw.accel_rad_s2 == 0.0f);
    control_info.gimbal.yaw.relock.hold = false;
    vision_control.status.target_valid = false;
    control_get_output(&output);
    /* 2026-12-18 视觉目标无效时下板切回手动环，不再保持视觉 PID 分支。 */
    assert(!output.yaw.vision && output.yaw.reference_tag == 0U);

    /* 2026-12-23 释放后的 30 ms 衰减尾仍经手动参考 0x313 送出，正常通过 0x08 标记配对。 */
    vision_control = (VisionControl){ 0 };
    vision_control.status.ff_decay_active = true;
    vision_control.sample.yaw_rate_rad_s = 0.5f;
    vision_control.sample.yaw_accel_rad_s2 = 0.25f;
    control_info.gimbal.pitch.status.mode = GIMBAL_PITCH_VISION;
    control_info.gimbal.yaw.status.manual_reference = true;
    control_info.gimbal.yaw.relock.hold = false;
    control_info.gimbal.yaw.target.manual_rate_deg_s = 0.0f;
    control_info.gimbal.yaw.target.manual_accel_rad_s2 = 0.0f;
    control_get_output(&output);
    assert(!output.yaw.vision && output.yaw.reference_tag == BOARD_CAN_YAW_MANUAL_REFERENCE_TAG);
    assert(fabsf(output.yaw.rate_rad_s - 0.5f) < 0.001f && fabsf(output.yaw.accel_rad_s2 - 0.25f) < 0.001f);
    vision_control.status.ff_decay_active = false;
    control_get_output(&output);
    assert(output.yaw.reference_tag == BOARD_CAN_YAW_MANUAL_REFERENCE_TAG && output.yaw.rate_rad_s == 0.0f);
}

/* 2026-12-13 验证手动满杆起步、回中锁角及上下板共用的目标速度。 */
static void test_manual_yaw_trajectory(void)
{
    vision_control = (VisionControl){0};
    const InsInfo saved_ins = ins_info;
    const ControlInfo saved_control = control_info;
    const Remote_Info_Typedef saved_remote = remote_ctrl;
    GimbalInfo *const gimbal = &control_info.gimbal;
    *gimbal = (GimbalInfo) { 0 };
    gimbal_control_init(gimbal);
    control_info.mode.input = CONTROL_REMOTE;
    ins_info.control.angle_deg.yaw = 0.0f;
    test_gimbal_mode_update(gimbal, VEHICLE_FOLLOW_FOLDED);
    remote_ctrl.rc.ch[0] = 660;
    test_gimbal_control_cycle(gimbal, CONTROL_REMOTE);
    ControlOutput output;
    control_get_output(&output);
    assert(fabsf(output.yaw.accel_rad_s2 + YAW_MANUAL_ACCEL_DEG_S2 * DegreesToRadians) < 0.001f);
    for (unsigned i = 1U; i < 60U; ++i)
    {
        test_gimbal_control_cycle(gimbal, CONTROL_REMOTE);
    }
    assert(fabsf(gimbal->yaw.target.manual_rate_deg_s + 210.0f) < 0.001f);
    assert(fabsf(gimbal->yaw.target.angle_deg + 6.3f) < 0.001f);
    control_get_output(&output);
    assert(!output.yaw.vision && output.yaw.reference_tag == BOARD_CAN_YAW_MANUAL_REFERENCE_TAG);
    assert(fabsf(output.yaw.rate_rad_s + 210.0f * DegreesToRadians) < 0.001f);
    test_gimbal_control_cycle(gimbal, CONTROL_REMOTE);
    control_get_output(&output);
    assert(output.yaw.accel_rad_s2 == 0.0f);
    const float last_target_deg = gimbal->yaw.target.angle_deg;
    remote_ctrl.rc.ch[0] = 0;
    test_gimbal_control_cycle(gimbal, CONTROL_REMOTE);
    assert(gimbal->yaw.target.manual_rate_deg_s == 0.0f);
    assert(gimbal->yaw.target.angle_deg == last_target_deg);
    control_get_output(&output);
    assert(output.yaw.rate_rad_s == 0.0f && output.yaw.accel_rad_s2 == 0.0f);
    remote_ctrl = saved_remote;
    control_info = saved_control;
    ins_info = saved_ins;
}

int main(int argc, char **argv)
{
    test_shoot_request_mapping();
    test_pitch_ownership();
    test_pitch_rate_notch();
    test_shared_keyboard();
    test_remote_source_switch();
    test_vt13_remote_input();
    test_vt13_keyboard_mouse();
    test_vt13_shoot_input();
    if (argc == 2 && strcmp(argv[1], "auto_aim") == 0)
    {
        test_auto_aim();
        test_yaw_reference_snapshot();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "motor_relock") == 0)
    {
        test_motor_relock();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "pitch_test") == 0)
    {
        test_pitch_debug_sequence();
        test_manual_yaw_trajectory();
        return 0;
    }
    /* 左右拨杆按 1、2、3 排列，对照 remote_control_guide.md 检查九种组合。 */
    static const VehicleMode expected[3][3] = {
        { VEHICLE_SPIN_EXTENDED, VEHICLE_STATIONARY_EXTENDED, VEHICLE_FOLLOW_EXTENDED },
        { VEHICLE_STATIONARY_EXTENDED, VEHICLE_OFF, VEHICLE_STATIONARY_FOLDED },
        { VEHICLE_FOLLOW_EXTENDED, VEHICLE_STATIONARY_FOLDED, VEHICLE_FOLLOW_FOLDED },
    };
    ControlOutput output;
    control_get_output(&output);
    assert(output.pitch.torque_nm == 0);
    assert(control_info.mode.input == CONTROL_OFF);
    assert(control_info.mode.vehicle == VEHICLE_OFF);
    const VehicleModeSelection invalid = vehicle_mode_select(0U, 0U);
    assert(invalid.vehicle_mode == VEHICLE_OFF);
    assert(!invalid.vision_requested);
    remote_ctrl.rc.s[0] = 1U;
    remote_ctrl.rc.s[1] = 2U;
    remote_ctrl.received_frame = true;
    control_test_command = CONTROL_TEST_START;
    pitch_debug_request = 1U;
    control_mode_update(&control_info);
    control_get_output(&output);
    assert(control_info.mode.input == CONTROL_REMOTE && control_info.mode.vehicle == VEHICLE_STATIONARY_EXTENDED);
    assert(vision_control.status.requested);
    assert(!output.yaw.vision);
    assert(control_test_command == CONTROL_TEST_START && pitch_debug_request == 1U);
    control_test_command = CONTROL_TEST_NO_COMMAND;
    pitch_debug_request = 0U;
    gimbal_control_init(&control_info.gimbal);
    shoot_control_init();
    const float default_pitch_limit = pitch_pid_defaults.manual.rate.limit_output;
    assert(control_info.gimbal.pitch.manual.rate.param.limit_output == default_pitch_limit);
    control_info.gimbal.pitch.manual.rate.param.limit_output *= 0.5f;
    assert(pitch_pid_defaults.manual.rate.limit_output == default_pitch_limit);
    gimbal_control_init(&control_info.gimbal);
    assert(control_info.gimbal.pitch.manual.rate.param.limit_output == default_pitch_limit);
    assert(fold_control_mode == FOLD_CONTROL_DEFAULT);
    test_fold_profile();
    test_fold_settled_feedback();
    test_fold_cascade();
    test_yaw_follow();
    test_fold_retraction();
    test_pitch_stick_and_retract_limit();
    DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    remote_ctrl.mouse.press_r = 0;
    for (uint8_t left = 1; left <= 3; ++left)
    {
        for (uint8_t right = 1; right <= 3; ++right)
        {
            ControlInfo control = {
                .mode.input = CONTROL_REMOTE,
                .gimbal = { .pitch.status.mode = GIMBAL_PITCH_MANUAL, .pitch.output.torque_nm = 0.3f },
            };
            gimbal_control_init(&control.gimbal);
            remote_ctrl.rc.s[0] = left;
            remote_ctrl.rc.s[1] = right;
            const VehicleMode expected_mode = expected[left - 1][right - 1];
            const bool folded = expected_mode == VEHICLE_SPIN_FOLDED ||
                                expected_mode == VEHICLE_FOLLOW_FOLDED ||
                                expected_mode == VEHICLE_STATIONARY_FOLDED;
            DM_Fold_Motor.Data.Position_Rad = folded ? FOLD_RETRACTED_POS_RAD : FOLD_EXTENDED_POS_RAD;
            control_mode_update(&control);
            if (left == 2U && right != 2U)
            {
                DM_Fold_Motor.Data.State = DM_MOTOR_STATE_DISABLED;
                test_gimbal_mode_update(&control.gimbal, control.mode.vehicle);
                assert(control.gimbal.fold.output.mode == FOLD_OUTPUT_ENABLE);
                assert(control.gimbal.pitch.status.mode == (right == 1U ? GIMBAL_PITCH_HOLD : GIMBAL_PITCH_MANUAL));
                assert(control.gimbal.fold.status.state == (right == 1U ? GIMBAL_DEPLOY_EXTENDING : GIMBAL_DEPLOY_RETRACTING));
                DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
            }
            test_gimbal_mode_update(&control.gimbal, control.mode.vehicle);
            assert(control.gimbal.yaw.status.active == (control.mode.vehicle != VEHICLE_OFF));
            assert(control.mode.vehicle == expected[left - 1][right - 1]);
            const bool vision_requested = control.mode.vehicle != VEHICLE_OFF &&
                (right == VEHICLE_SWITCH_DOWN ||
                 (left == VEHICLE_SWITCH_UP && right == VEHICLE_SWITCH_MID)); /* 2026-12-23 左上右中改为自瞄跟随。 */
            assert(vision_control.status.requested == vision_requested);
            if (control.mode.vehicle == VEHICLE_OFF)
            {
                assert(control.mode.input == CONTROL_OFF);
                assert(control.gimbal.pitch.status.mode == GIMBAL_PITCH_OFF);
            }
            else
            {
                assert(control.mode.input == CONTROL_REMOTE);
                assert(control.gimbal.pitch.status.mode == (vision_requested ? GIMBAL_PITCH_VISION : GIMBAL_PITCH_MANUAL));
                assert(control.gimbal.fold.status.state == (folded ? GIMBAL_DEPLOY_FOLDED : GIMBAL_DEPLOY_EXTENDED));
                assert(control.gimbal.fold.output.mode == (folded ? FOLD_OUTPUT_ZERO_TORQUE : FOLD_OUTPUT_POSITION));
                if (right == VEHICLE_SWITCH_DOWN)
                {
                    /* 2026-12-08 右下两个原地档均可手动调 Yaw；展开自瞄无回包时也接受摇杆。 */
                    test_vision_target.received = false;
                    remote_ctrl.rc.ch[0] = 100;
                    const float yaw_before = control.gimbal.yaw.target.angle_deg;
                    test_gimbal_control_cycle(&control.gimbal, control.mode.input);
                    assert(control.gimbal.yaw.target.angle_deg < yaw_before);
                    remote_ctrl.rc.ch[0] = 0;
                }
            }
            if (control.gimbal.pitch.status.mode == GIMBAL_PITCH_OFF)
            {
                test_gimbal_control_cycle(&control.gimbal, control.mode.input);
                assert(control.gimbal.pitch.output.torque_nm == 0.0f);
            }
        }
    }
    DM_Fold_Motor.Data.State = 0;
    test_gimbal_mode_update(&control_info.gimbal, VEHICLE_FOLLOW_FOLDED);
    assert(control_info.gimbal.fold.output.mode == FOLD_OUTPUT_ENABLE);
    assert(control_info.gimbal.pitch.status.mode == GIMBAL_PITCH_MANUAL);
    remote_ctrl.mouse.press_r = 0;
    remote_ctrl.rc.s[0] = 3;
    remote_ctrl.rc.s[1] = 1;
    const float folded_level_target = PITCH_FOLDED_IMU_LEVEL_DEG - PITCH_EXTENDED_IMU_LEVEL_DEG;
    ins_info.control.angle_deg.pitch = PITCH_FOLDED_IMU_LEVEL_DEG + 2.0f;
    DM_Fold_Motor.Data.Position_Rad = -0.9531f;
    DM_Fold_Motor.Data.State = 0;
    select_modes();
    assert(control_info.gimbal.fold.status.state == GIMBAL_DEPLOY_EXTENDING);
    assert(control_info.gimbal.pitch.status.mode == GIMBAL_PITCH_HOLD);
    assert(control_info.gimbal.pitch.target.angle_deg == folded_level_target);
    assert(control_info.gimbal.fold.output.mode == FOLD_OUTPUT_ENABLE);
    DM_Pitch_Motor.Data.Position_Rad = PITCH_ENCODER_CENTER_RAD;
    ins_info.control.angle_deg.pitch += 2.0f;
    remote_ctrl.rc.ch[1] = 660;
    test_gimbal_control_cycle(&control_info.gimbal, control_info.mode.input);
    assert(control_info.gimbal.pitch.target.angle_deg == folded_level_target);
    assert(control_info.gimbal.pitch.manual.angle.Output < 0.0f);
    assert(control_info.gimbal.pitch.output.torque_nm < 0.0f);
    remote_ctrl.rc.ch[1] = 0;
    DM_Fold_Motor.Data.State = DM_MOTOR_STATE_ENABLED;
    select_modes();
    assert(control_info.gimbal.fold.output.mode == FOLD_OUTPUT_POSITION);
    assert(fabsf(control_info.gimbal.fold.output.position_rad -
                 (DM_Fold_Motor.Data.Position_Rad + fold_motion_param.run_speed_rad_s * 0.001f)) < 0.000001f);
    assert(control_info.gimbal.pitch.status.mode == GIMBAL_PITCH_HOLD);
    assert(control_info.gimbal.pitch.target.angle_deg == folded_level_target);

    /* 折叠水平角处仍然持续给抬头方向的重力补偿。 */
    gimbal_control_init(&control_info.gimbal);
    ins_info.control.angle_deg.pitch = PITCH_FOLDED_IMU_LEVEL_DEG;
    const float hold_gravity = PITCH_GRAVITY_FF_DEFAULT_NM * cosf(folded_level_target * DegreesToRadians);
    for (unsigned cycle = 0; cycle < 2; ++cycle)
    {
        test_gimbal_control_cycle(&control_info.gimbal, control_info.mode.input);
        assert(fabsf(control_info.gimbal.pitch.output.torque_nm + hold_gravity) < 0.001f);
    }
    ins_info.control.angle_deg.pitch += 2.0f;

    DM_Fold_Motor.Data.Velocity_RadPS = 2.0f * FOLD_SETTLED_SPEED_RAD_S;
    DM_Fold_Motor.Data.Position_Rad = FOLD_EXTENDED_POS_RAD;
    select_modes();
    assert(control_info.gimbal.fold.status.state == GIMBAL_DEPLOY_EXTENDING);
    DM_Fold_Motor.Data.Velocity_RadPS = 0.0f;
    select_modes();
    assert(control_info.gimbal.pitch.status.mode == GIMBAL_PITCH_MANUAL);
    assert(control_info.gimbal.pitch.target.angle_deg == folded_level_target);

    /* 从稳态单独检查速度环和总力矩限幅。 */
    gimbal_control_init(&control_info.gimbal);
    DM_Pitch_Motor.Data.Position_Rad = PITCH_ENCODER_CENTER_RAD;
    ins_info.control.angle_deg.pitch = PITCH_FOLDED_IMU_LEVEL_DEG;
    ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_PITCH] = 10.0f; /* 确保当前速度环参数下仍触发限幅。 */
    test_gimbal_control_cycle(&control_info.gimbal, control_info.mode.input);
    const float previous_pitch = control_info.gimbal.pitch.output.torque_nm;
    assert(control_info.gimbal.pitch.measure.angle_deg == folded_level_target);
    assert(previous_pitch == -control_info.gimbal.pitch.manual.rate.param.limit_output);
    /* A malformed calculation preserves the last valid command, rather than encoding NaN. */
    control_info.gimbal.pitch.manual.rate.param.kp = NAN;
    test_gimbal_control_cycle(&control_info.gimbal, control_info.mode.input);
    assert(control_info.gimbal.pitch.output.torque_nm == previous_pitch);
    assert(control_info.gimbal.pitch.status.mode == GIMBAL_PITCH_MANUAL);
    /* 双下让上板退出遥控，清除输出和 PID 状态。 */
    remote_ctrl.rc.s[0] = VEHICLE_SWITCH_DOWN;
    remote_ctrl.rc.s[1] = VEHICLE_SWITCH_DOWN;
    select_modes();
    test_gimbal_control_cycle(&control_info.gimbal, control_info.mode.input);
    assert(control_info.gimbal.pitch.status.mode == GIMBAL_PITCH_OFF);
    assert(control_info.gimbal.pitch.output.torque_nm == 0);
    assert(control_info.gimbal.pitch.manual.rate.Output == 0);

    /* A valid command can re-enable the selected modes. */
    remote_ctrl.rc.s[0] = 3U;
    remote_ctrl.rc.s[1] = 1U;
    select_modes();
    assert(control_info.gimbal.pitch.status.mode == GIMBAL_PITCH_MANUAL);

    /* With both PID errors at zero, gravity compensation still produces head-up torque. */
    ins_info.control.angle_deg.pitch = PITCH_EXTENDED_IMU_LEVEL_DEG;
    ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_PITCH] = 0.0f;
    GimbalInfo gravity = { .pitch.status.mode = GIMBAL_PITCH_MANUAL };
    gimbal_control_init(&gravity);
    test_gimbal_control_cycle(&gravity, CONTROL_REMOTE);
    assert(fabsf(gravity.pitch.output.torque_nm + PITCH_GRAVITY_FF_DEFAULT_NM) < 0.001f);

    ins_info.control.angle_deg.pitch = PITCH_EXTENDED_IMU_LEVEL_DEG + 30.0f;
    gravity = (GimbalInfo){
        .pitch.status.mode = GIMBAL_PITCH_VISION,
        .pitch.target.angle_deg = 30.0f,
    };
    gimbal_control_init(&gravity);
    const bool saved_target_valid = vision_control.status.target_valid;
    vision_control.status.target_valid = true;
    const GimbalFeedback vision_gravity_feedback = gimbal_measure_update(&gravity);
    gimbal_output_update(&gravity, &vision_gravity_feedback);
    const float vision_gravity = fminf(0.8660254f * PITCH_GRAVITY_FF_DEFAULT_NM, gravity.pitch.vision.rate.param.limit_output);
    assert(fabsf(gravity.pitch.output.torque_nm + vision_gravity) < 0.001f);
    gravity.pitch.vision.rate.param.limit_output = 0.1f;
    gimbal_output_update(&gravity, &vision_gravity_feedback);
    assert(gravity.pitch.output.torque_nm == -gravity.pitch.vision.rate.param.limit_output);
    vision_control.status.target_valid = saved_target_valid;
    ins_info.control.angle_deg.pitch = PITCH_EXTENDED_IMU_LEVEL_DEG;

    /* 展开后抬头侧补偿更大，零角差时也成立。 */
    gravity = (GimbalInfo){ .pitch.status.mode = GIMBAL_PITCH_MANUAL, .fold.status.state = GIMBAL_DEPLOY_EXTENDED };
    gimbal_control_init(&gravity);
    const GimbalFeedback gravity_feedback = { .pitch_head_down_rad = PITCH_ENCODER_HEAD_DOWN_RAD };
    gravity.pitch.measure.angle_deg = gravity.pitch.target.angle_deg = -15.0f;
    gimbal_output_update(&gravity, &gravity_feedback);
    const float nose_up_nm = gravity.pitch.output.torque_nm;
    gravity.pitch.measure.angle_deg = gravity.pitch.target.angle_deg = 15.0f;
    gimbal_output_update(&gravity, &gravity_feedback);
    assert(nose_up_nm < -PITCH_EXTENDED_GRAVITY_COS_DEFAULT_NM);
    assert(gravity.pitch.output.torque_nm > -PITCH_EXTENDED_GRAVITY_COS_DEFAULT_NM &&
           gravity.pitch.output.torque_nm < 0.0f);

    /* Pitch can move on both sides of the encoder wrap and retreat from either limit. */
    ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_PITCH] = 0.0f;
    const float encoder_max = DM_Pitch_Motor.Param_Range.P_MAX;
    const float encoder_period = 2.0f * encoder_max;
    const float positions[] = {
        encoder_max - 0.01f,
        -encoder_max + 0.01f,
        remainderf(PITCH_ENCODER_CENTER_RAD + PITCH_ENCODER_HEAD_UP_RAD - 0.02f, encoder_period),
        remainderf(PITCH_ENCODER_CENTER_RAD + PITCH_ENCODER_HEAD_DOWN_RAD + 0.02f, encoder_period),
    };
    const bool allowed[][2] = { { true, true }, { true, true }, { false, true }, { true, false } };
    for (unsigned i = 0; i < 4; ++i)
    {
        DM_Pitch_Motor.Data.Position_Rad = positions[i];
        for (unsigned direction = 0; direction < 2; ++direction)
        {
                    GimbalInfo gimbal = { .pitch.status.mode = GIMBAL_PITCH_MANUAL };
            gimbal_control_init(&gimbal);
            gimbal.pitch.feedforward.folded_gravity_nm = 0.0f;

            remote_ctrl.rc.ch[1] = direction == 0 ? 660 : -660;
            test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
            const float torque = direction == 0 ? -gimbal.pitch.output.torque_nm : gimbal.pitch.output.torque_nm;
            assert(allowed[i][direction] ? torque > 0.0f : torque <= 0.0f);
        }
    }

    /* Each soft limit cuts outward torque only at the boundary and permits inward recovery. */
    for (unsigned boundary = 0; boundary < 2; ++boundary)
    {
            const float outward = boundary == 0 ? -1.0f : 1.0f;
        const float endpoint = boundary == 0 ? PITCH_ENCODER_HEAD_UP_RAD : PITCH_ENCODER_HEAD_DOWN_RAD;
        const float encoder_period = 2.0f * PITCH_ENCODER_CENTER_RAD;
        GimbalInfo at_limit = { .pitch.status.mode = GIMBAL_PITCH_MANUAL, .pitch.target.angle_deg = outward * 60.0f };
        gimbal_control_init(&at_limit);
        at_limit.pitch.rate_notch.enabled = false; /* 限位纯代数力矩测试关闭陷波，陷波由专项用例覆盖。 */
        at_limit.pitch.feedforward.folded_gravity_nm = 0.0f;

        at_limit.pitch.manual.angle.param.kp = 3.0f;
        at_limit.pitch.manual.rate.param.kp = 10.0f; /* 限位测试主动制造饱和，不依赖实车调参。 */
        const float torque_limit = at_limit.pitch.manual.rate.param.limit_output;
        remote_ctrl.rc.ch[1] = boundary == 0 ? 660 : -660;
        DM_Pitch_Motor.Data.Position_Rad = remainderf(PITCH_ENCODER_CENTER_RAD + endpoint - outward * 0.02f,
                                                  encoder_period);
        test_gimbal_control_cycle(&at_limit, CONTROL_REMOTE);
        assert(fabsf(at_limit.pitch.output.torque_nm - outward * torque_limit) < 0.001f);
        DM_Pitch_Motor.Data.Position_Rad = remainderf(PITCH_ENCODER_CENTER_RAD + endpoint + outward * 0.001f,
                                                  encoder_period);
        test_gimbal_control_cycle(&at_limit, CONTROL_REMOTE);
        assert(outward * at_limit.pitch.output.torque_nm <= 0.0f);
        remote_ctrl.rc.ch[1] = -remote_ctrl.rc.ch[1];
        test_gimbal_control_cycle(&at_limit, CONTROL_REMOTE);
        assert(outward * at_limit.pitch.output.torque_nm < 0.0f);
    }

    /* Repeated stick input may use the remaining travel but cannot accumulate beyond it. */
    DM_Pitch_Motor.Data.Position_Rad = PITCH_ENCODER_CENTER_RAD;
    remote_ctrl.rc.ch[1] = 660;
    GimbalInfo gimbal = { .pitch.status.mode = GIMBAL_PITCH_MANUAL };
    gimbal_control_init(&gimbal);
    gimbal.pitch.feedforward.folded_gravity_nm = 0.0f;

    for (unsigned cycle = 0; cycle < 1000; ++cycle)
    {
        test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    }
    const float head_up_target = PITCH_ENCODER_HEAD_UP_TARGET_RAD * RadiansToDegrees;
    assert(fabsf(gimbal.pitch.target.angle_deg - head_up_target) < 0.001f);
    remote_ctrl.rc.ch[1] = -660;
    test_gimbal_control_cycle(&gimbal, CONTROL_REMOTE);
    assert(gimbal.pitch.target.angle_deg > head_up_target);
    gimbal.pitch.feedforward.folded_gravity_nm = PITCH_GRAVITY_FF_DEFAULT_NM;

    /* 2026-11-26 直接读取控制结果，局部副本不随后续状态修改而变化。 */
    control_info.gimbal.pitch.output.torque_nm = 1.5f;
    control_info.gimbal.yaw.target.angle_deg = -12.5f;
    control_info.gimbal.yaw.measure.angle_deg = 12.25f;
    control_info.gimbal.yaw.measure.rate_rad_s = -0.5f;
    control_info.gimbal.yaw.status.active = true;
    control_info.mode.input = CONTROL_REMOTE;
    control_info.gimbal.fold.output = (FoldOutput){ .mode = FOLD_OUTPUT_POSITION, .position_rad = 1.0f };
    control_get_output(&output);
    control_info.gimbal.fold.output.mode = FOLD_OUTPUT_IDLE;
    control_info.gimbal.yaw.target.angle_deg = 0.0f;
    assert(output.pitch.torque_nm == 1.5f);
    assert(output.fold.mode == FOLD_OUTPUT_POSITION && output.fold.position_rad == 1.0f);
    assert(output.yaw.target_deg == -12.5f && output.yaw.angle_deg == 12.25f);
    assert(output.yaw.gyro_rad_s == -0.5f && output.yaw.active && !output.yaw.vision);
    control_get_output(&output);
    assert(output.fold.mode == FOLD_OUTPUT_IDLE && output.yaw.target_deg == 0.0f);
    ins_info.valid = true;
    ins_info.last_update_ms = UINT32_MAX - 48U; /* 当前 tick=0，跨回绕相差 49 ms。 */
    control_get_output(&output);
    assert(!output.yaw.imu_stale);
    ins_info.last_update_ms = UINT32_MAX - 49U;
    control_get_output(&output);
    assert(output.yaw.imu_stale && output.yaw.active);
    test_primask = 1;
    control_get_output(&output);
    assert(output.pitch.torque_nm == 1.5f && test_primask == 1);
    puts("Control: manual OFF, invalid-value hold and coherent command snapshots passed");
}
