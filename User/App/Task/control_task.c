/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : control_task.c
  * @brief          : Control task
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
#include "control_task.h"
#include "gimbal_control.h"
#include "shoot_control.h"
#include "main.h"
#include "remote_control.h"
#include "ins_task.h"
#include "bsp_gpio.h"
#include "image_transmission.h"
#include "board_can_protocol.h"

/* 2026-12-10 DR16 与 VT13 共用键盘位图；计数保持在现有板间协议范围内。 */
enum
{
    CONTROL_KEY_W = 1U << 0, CONTROL_KEY_S = 1U << 1,
    CONTROL_KEY_A = 1U << 2, CONTROL_KEY_D = 1U << 3,
    CONTROL_KEY_SHIFT = 1U << 4, CONTROL_KEY_CTRL = 1U << 5,
    CONTROL_KEY_F = 1U << 9, CONTROL_KEY_G = 1U << 10,
    CONTROL_KEY_X = 1U << 12, CONTROL_KEY_C = 1U << 13,
    CONTROL_MOVE_KEYS = CONTROL_KEY_W | CONTROL_KEY_S | CONTROL_KEY_A | CONTROL_KEY_D,
};
#define CONTROL_MOVE_NORMAL 440
#define CONTROL_MOVE_FAST 660
#define CONTROL_MOVE_SLOW 220
#define CONTROL_SHOOT_COMMAND 660
#define CONTROL_SHOOT_TRIGGER_THRESHOLD 66

/* 2026-12-10 共用键盘平移和鼠标发射映射，Ctrl 慢速优先于 Shift 加速。 */
static void control_keyboard_axes_update(Remote_Info_Typedef *remote)
{
    const uint16_t keys = remote->key.v;
    if ((keys & CONTROL_MOVE_KEYS) != 0U)
    {
        int16_t speed = CONTROL_MOVE_NORMAL;
        if ((keys & CONTROL_KEY_CTRL) != 0U)
        {
            speed = CONTROL_MOVE_SLOW;
        }
        else if ((keys & CONTROL_KEY_SHIFT) != 0U)
        {
            speed = CONTROL_MOVE_FAST;
        }
        remote->rc.ch[2] = (((keys & CONTROL_KEY_A) != 0U) - ((keys & CONTROL_KEY_D) != 0U)) * speed;
        remote->rc.ch[3] = (((keys & CONTROL_KEY_S) != 0U) - ((keys & CONTROL_KEY_W) != 0U)) * speed;
    }
    if (remote->mouse.press_l)
    {
        remote->rc.ch[4] = CONTROL_SHOOT_COMMAND;
    }
}

/* Private variables ---------------------------------------------------------*/

ControlInfo control_info = {
    .mode.input = CONTROL_OFF,
    .mode.vehicle = VEHICLE_OFF,
};
/* Private function prototypes -----------------------------------------------*/
static void control_mode_update(ControlInfo *control);

/* 2026-12-16 控制层统一生成发射请求与运行许可，发射模块不重复判断视觉超时和重锁。 */
static void control_shoot_output_update(const ControlInfo *control)
{
    const Remote_Info_Typedef *remote = &control->remote.snapshot;
    const VehicleMode mode = control->mode.vehicle;
    const bool vision_active = control->gimbal.pitch.status.mode == GIMBAL_PITCH_VISION;
    const bool manual_enabled = !vision_active && remote->rc.s[1] != VEHICLE_SWITCH_DOWN &&
        (mode == VEHICLE_FOLLOW_EXTENDED || mode == VEHICLE_FOLLOW_FOLDED ||
         mode == VEHICLE_SPIN_EXTENDED || mode == VEHICLE_STATIONARY_EXTENDED);
    /* 2026-12-18 标定期间所有模式关闭发射输出（摩擦轮和拨弹），避免误转伤人。 */
    const bool enabled = (SHOOT_OUTPUT_DISABLED == 0U) && !control->remote.keyboard.friction_disabled &&
        mode != VEHICLE_OFF && (vision_active || manual_enabled);
    const bool pressed = remote->rc.ch[4] >= CONTROL_SHOOT_TRIGGER_THRESHOLD;
    const ShootSource source = !enabled ? SHOOT_SOURCE_NONE :
        (vision_active ? SHOOT_SOURCE_VISION : SHOOT_SOURCE_MANUAL);
    const ShootRequest request = {
        .vehicle_mode = mode,
        .remote_source = control->remote.source,
        .source = source,
        .enabled = enabled,
        .operator_authorized = !remote->rc_lost && mode != VEHICLE_OFF && pressed,
        /* 2026-12-18 发射必须遥控器扳机与上位机 fire 请求同时有效；视觉侧使用已过看门狗/互锁的 fire_requested。 */
        .fire_request = pressed && (source == SHOOT_SOURCE_MANUAL ||
            (source == SHOOT_SOURCE_VISION && vision_control.status.fire_requested)),
        /* 2026-12-19 主机 fire=1 即使因扳机未按或互锁被拒绝，也透传给发射模块回报 last_fire_ack_id。 */
        .host_fire_request = source == SHOOT_SOURCE_VISION && vision_control.status.online &&
            vision_control.sample.fire_req_id_valid && vision_control.sample.mode == VISION_COMMAND_FIRE,
        .run_permit = enabled && !remote->rc_lost &&
            (!vision_active || vision_control.status.run_permit),
        /* 2026-12-18 v2 协议把 fire_req_id 透传给发射去重模块，v1 路径保持原电平逻辑。 */
        .fire_req_id_valid = source == SHOOT_SOURCE_VISION && vision_control.sample.fire_req_id_valid,
        .fire_req_id = vision_control.sample.fire_req_id,
    };
    shoot_control_update(&request, HAL_GetTick());
}

/* USER CODE BEGIN Header_Control_Task */
/**
* @brief Control task entry.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Control_Task */

/* 2026-11-26 控制任务：初始化后依次更新模式、姿态和控制输出。 */
void control_task(void *argument)
{
    /* USER CODE BEGIN control_task */
    gimbal_control_init(&control_info.gimbal);
    shoot_control_init();

    TickType_t last_wake = osKernelSysTick();

    /* Infinite loop */
    for (;;)
    {
        control_mode_update(&control_info);

        if ((control_info.mode.input == CONTROL_REMOTE || control_info.mode.input == CONTROL_KEYBOARD) &&
            control_info.mode.vehicle != VEHICLE_STATIONARY_EXTENDED &&
            control_info.mode.vehicle != VEHICLE_STATIONARY_FOLDED)
        {
            LASER_TURN_ON();
        }
        else
        {
            LASER_TURN_OFF();
        }

        GimbalInfo *const gimbal = &control_info.gimbal;
        gimbal_mode_update(gimbal, control_info.mode.vehicle);
        const GimbalFeedback feedback = gimbal_measure_update(gimbal);
        gimbal_target_update(gimbal, control_info.mode.input, &control_info.remote.snapshot, &feedback);
        gimbal_output_update(gimbal, &feedback);

        /* 按整车模式、拨杆和本周期视觉请求更新发射控制。 */
        control_shoot_output_update(&control_info);

        osDelayUntil(&last_wake, 1);
    }
    /* USER CODE END control_task */
}

/* 2026-12-11 读取控制结果并标记同一视觉样本的 Yaw 角度和导数；控制任务优先于 CAN 且计算中不阻塞，短临界区保证复制完整。 */
void control_get_output(ControlOutput *output)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    const GimbalInfo *gimbal = &control_info.gimbal;
    const uint8_t reference_sequence = (uint8_t) (vision_control.sample.frame_count % 15U + 1U);
    const bool reference_valid = vision_control.status.target_valid && !gimbal->yaw.relock.hold;
    const bool manual_reference = gimbal->yaw.status.manual_reference && !gimbal->yaw.relock.hold;
    /* 2026-12-23 释放控制后 v2 主机前馈仍按快照线性衰减 ≤30 ms，经手动分支的 0x313 参考继续送出。 */
    const bool decay_reference = !reference_valid && !gimbal->yaw.relock.hold &&
        gimbal->pitch.status.mode == GIMBAL_PITCH_VISION && vision_control.status.ff_decay_active;
    *output = (ControlOutput) {
        .pitch = {
            .torque_nm = gimbal->pitch.output.torque_nm,
            .active = gimbal->pitch.status.mode != GIMBAL_PITCH_OFF,
            .relock_pending = gimbal->pitch.status.relock_pending,
        },
        .yaw = {
            .target_deg = gimbal->yaw.target.angle_deg,
            .rate_rad_s = reference_valid ? vision_control.sample.yaw_rate_rad_s :
                          decay_reference ? vision_control.sample.yaw_rate_rad_s :
                          (manual_reference ? gimbal->yaw.target.manual_rate_deg_s * DegreesToRadians : 0.0f),
            .accel_rad_s2 = reference_valid ? vision_control.sample.yaw_accel_rad_s2 :
                            decay_reference ? vision_control.sample.yaw_accel_rad_s2 :
                            (manual_reference ? gimbal->yaw.target.manual_accel_rad_s2 : 0.0f),
            .reference_tag = reference_valid ? (uint8_t) (((reference_sequence & 3U) << 3) | ((reference_sequence & 12U) << 4)) :
                (manual_reference || decay_reference ? BOARD_CAN_YAW_MANUAL_REFERENCE_TAG : 0U),
            .angle_deg = gimbal->yaw.measure.angle_deg,
            .gyro_rad_s = gimbal->yaw.measure.rate_rad_s,
            .active = control_info.mode.input != CONTROL_OFF &&
                      (gimbal->yaw.status.active || gimbal->pitch.status.mode == GIMBAL_PITCH_VISION),
            .vision = gimbal->pitch.status.mode == GIMBAL_PITCH_VISION && vision_control.status.target_valid &&
                      !gimbal->yaw.relock.hold && !manual_reference,
            .relock_ack = gimbal->yaw.relock.ack,
            .relock_hold = gimbal->yaw.relock.hold,
            .imu_stale = !ins_is_fresh(&ins_info, HAL_GetTick()),
        },
        .fold = gimbal->fold.output,
        .remote_input = control_info.remote.snapshot,
    };
    __set_PRIMASK(key);
}

/* 2026-12-10 图传默认失能，右自定义键使能，暂停键撤销使能。 */
static Remote_Info_Typedef control_vt13_input_update(ControlRemoteState *state, const VT13_Info_TypeDef *input)
{
    const bool new_frame = input->frame_sequence != state->vt13.frame_sequence;
    state->vt13.frame_sequence = input->frame_sequence;
    Remote_Info_Typedef remote = {
        .rc.s = { VEHICLE_SWITCH_DOWN, VEHICLE_SWITCH_DOWN },
        .rc_lost = !input->received_frame,
        .received_frame = input->received_frame,
        .frame_sequence = input->frame_sequence,
    };
    if (!input->received_frame || input->RC.Stop || input->RC.Switch > 2U)
    {
        state->vt13.armed = false;
        state->vt13.enable_key_released = false;
        return remote;
    }
    const bool was_armed = state->vt13.armed;
    const uint16_t keys = input->Key.V;
    const bool keyboard_move = (keys & CONTROL_MOVE_KEYS) != 0U;
    const bool keys_released = !input->RC.Left && !keyboard_move && !input->Mouse.Press_L &&
                               !input->Mouse.Press_R && (keys & (CONTROL_KEY_X | CONTROL_KEY_F | CONTROL_KEY_C | CONTROL_KEY_G)) == 0U;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        const int16_t stick = input->RC.Channel[i];
        if (stick < -BOARD_CAN_REMOTE_STICK_MAX || stick > BOARD_CAN_REMOTE_STICK_MAX)
        {
            state->vt13.armed = false;
            state->vt13.enable_key_released = false;
            return remote;
        }
    }
    const bool enable_pressed = new_frame && input->RC.Right && state->vt13.enable_key_released;
    state->vt13.enable_key_released = !input->RC.Right;
    if (!was_armed && !(enable_pressed && keys_released))
    {
        return remote;
    }
    state->vt13.armed = true;

    /* 左自定义键将 N 档改为跟随展开、S 档改为小陀螺展开。 */
    remote.rc.s[0] = input->RC.Switch == 0U ? VEHICLE_SWITCH_DOWN :
                     input->RC.Left ? VEHICLE_SWITCH_UP : VEHICLE_SWITCH_MID;
    remote.rc.s[1] = input->RC.Switch == 2U ? VEHICLE_SWITCH_UP : VEHICLE_SWITCH_MID;
    remote.rc.ch[0] = input->RC.Channel[0];
    remote.rc.ch[1] = input->RC.Channel[1];
    remote.rc.ch[2] = input->RC.Channel[3]; /* 左水平。 */
    remote.rc.ch[3] = input->RC.Channel[2]; /* 左竖直。 */
    remote.key.v = keys;
    remote.mouse.press_r = input->Mouse.Press_R != 0U;
    remote.mouse.press_l = input->Mouse.Press_L != 0U;
    control_keyboard_axes_update(&remote);
    if (was_armed && new_frame)
    {
        remote.mouse.x = input->Mouse.X;
        remote.mouse.y = input->Mouse.Y;
    }
    return remote;
}

/* 2026-12-10 共用键鼠模式：F/C/G 按下沿切换，右键临时原地自瞄，X 锁存失能。 */
static void control_keyboard_mode_update(ControlRemoteState *state, Remote_Info_Typedef *remote,
                                         bool source_changed, bool new_frame)
{
    const uint16_t keys = remote->key.v;
    const uint8_t switches = remote->rc.s[0] | (remote->rc.s[1] << 2);
    const VehicleModeSelection base = vehicle_mode_select(remote->rc.s[0], remote->rc.s[1]);
    if (source_changed)
    {
        state->keyboard.last_keys = keys;
        state->keyboard.stopped = false;
    }
    const uint16_t pressed = new_frame ? keys & ~state->keyboard.last_keys : 0U;
    if (new_frame)
    {
        state->keyboard.last_keys = keys;
    }
    if (source_changed || switches != state->keyboard.switches || base.vehicle_mode == VEHICLE_OFF)
    {
        state->keyboard.switches = switches;
        state->keyboard.override = false;
        state->keyboard.spin = base.vehicle_mode == VEHICLE_SPIN_EXTENDED;
        state->keyboard.folded = base.vehicle_mode == VEHICLE_FOLLOW_FOLDED ||
                                   base.vehicle_mode == VEHICLE_STATIONARY_FOLDED;
        state->keyboard.stationary = base.vehicle_mode == VEHICLE_STATIONARY_EXTENDED ||
                                       base.vehicle_mode == VEHICLE_STATIONARY_FOLDED;
        state->keyboard.friction_disabled = false;
    }
    if ((keys & CONTROL_KEY_X) != 0U)
    {
        state->keyboard.stopped = true;
        state->vt13.armed = false;
        state->vt13.enable_key_released = false;
    }
    else if (base.vehicle_mode == VEHICLE_OFF)
    {
        /* 实体失能档或未使能图传清除 X 锁存，之后仍须手柄恢复工作档。 */
        state->keyboard.stopped = false;
    }
    if (base.vehicle_mode != VEHICLE_OFF && !state->keyboard.stopped)
    {
        if ((pressed & CONTROL_KEY_F) != 0U)
        {
            state->keyboard.override = true;
            state->keyboard.spin = !state->keyboard.spin;
            state->keyboard.stationary = false;
        }
        if ((pressed & CONTROL_KEY_C) != 0U)
        {
            state->keyboard.override = true;
            state->keyboard.folded = !state->keyboard.folded;
        }
        if ((pressed & CONTROL_KEY_G) != 0U)
        {
            state->keyboard.friction_disabled = !state->keyboard.friction_disabled;
        }
        if (state->keyboard.override)
        {
            /* 折叠时保持跟随，展开后恢复先前的小陀螺选择。 */
            remote->rc.s[0] = state->keyboard.stationary ? VEHICLE_SWITCH_DOWN :
                              state->keyboard.folded ? VEHICLE_SWITCH_MID : VEHICLE_SWITCH_UP;
            remote->rc.s[1] = state->keyboard.folded ? VEHICLE_SWITCH_MID :
                              (state->keyboard.stationary || state->keyboard.spin) ? VEHICLE_SWITCH_UP : VEHICLE_SWITCH_MID;
        }
        if (remote->mouse.press_r)
        {
            remote->rc.s[0] = state->keyboard.folded ? VEHICLE_SWITCH_MID : VEHICLE_SWITCH_UP;
            remote->rc.s[1] = VEHICLE_SWITCH_DOWN;
        }
    }
    if (state->keyboard.stopped)
    {
        remote->rc.s[0] = VEHICLE_SWITCH_DOWN;
        remote->rc.s[1] = VEHICLE_SWITCH_DOWN;
        remote->rc.ch[4] = 0;
    }
}

/* 2026-12-10 DR16 在线优先，掉线后用 VT13 图传，给板间 CAN（控制器局域网）统一编号。 */
static void control_mode_update(ControlInfo *control)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    Remote_Info_Typedef remote = remote_ctrl;
    const VT13_Info_TypeDef vt13 = VT13_Info;
    __set_PRIMASK(key);

    ControlRemoteSource source = CONTROL_REMOTE_SOURCE_DR16;
    if (remote.received_frame && !remote.rc_lost)
    {
        control->remote.vt13.armed = false;
        control->remote.vt13.enable_key_released = false;
    }
    else
    {
        remote = control_vt13_input_update(&control->remote, &vt13);
        source = remote.received_frame ? CONTROL_REMOTE_SOURCE_VT13 : CONTROL_REMOTE_SOURCE_NONE;
    }

    const bool source_changed = source != control->remote.source;
    const bool new_frame = remote.received_frame &&
                           (source_changed || remote.frame_sequence != control->remote.source_frame_sequence);
    if (source == CONTROL_REMOTE_SOURCE_DR16)
    {
        control_keyboard_axes_update(&remote);
        if (!new_frame || source_changed)
        {
            remote.mouse.x = remote.mouse.y = 0;
        }
    }
    control_keyboard_mode_update(&control->remote, &remote, source_changed, new_frame);

    /* 输入源的序号用于识别新样本，板间序号由 F407 统一分配。 */
    const uint8_t board_sequence = control->remote.snapshot.frame_sequence;
    control->remote.source = source;
    control->remote.source_frame_sequence = remote.frame_sequence;
    remote.frame_sequence = board_sequence + (new_frame ? 1U : 0U);
    control->remote.snapshot = remote;

    const VehicleModeSelection selected = vehicle_mode_select(remote.rc.s[0], remote.rc.s[1]);
    control->mode.vehicle = selected.vehicle_mode;
    vision_control.status.requested = selected.vision_requested;
    const bool mouse_moved = remote.mouse.x != 0 || remote.mouse.y != 0;
    control->mode.input = control->mode.vehicle == VEHICLE_OFF ? CONTROL_OFF :
                            mouse_moved ? CONTROL_KEYBOARD : CONTROL_REMOTE;
}
