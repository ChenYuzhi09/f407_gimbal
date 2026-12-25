#include "gimbal_control.h"
#include "gimbal_behaviour.h"

#include "clamp.h"
#include "board_can_protocol.h"
#include "config.h"
#include "ins_task.h"
#include "motor.h"
#include "remote_control.h"
#include "main.h"

#include <math.h>

#define YAW_RELOCK_HOLD_MS 60U

static volatile uint8_t yaw_relock_request;
static volatile uint32_t yaw_relock_rx_ms;

typedef struct
{
    uint32_t last_rx_ms;
    bool received;
    bool ready;
} LowerYawStatus;

static volatile LowerYawStatus lower_yaw_status;

volatile FoldMitParameter fold_mit_param;
volatile FoldControlMode fold_control_mode = FOLD_CONTROL_DEFAULT;
volatile FoldCascadeParameter fold_cascade_param;
volatile FoldMotionParameter fold_motion_param;
volatile FoldProfileParameter fold_profile_param;

/* 2026-12-25 清空 Pitch 速度环陷波历史。 */
static void pitch_rate_notch_reset(PitchRateNotch *notch)
{
    notch->x1 = 0.0f;
    notch->x2 = 0.0f;
    notch->y1 = 0.0f;
    notch->y2 = 0.0f;
}

/* 2026-12-25 按预畸变双线性变换初始化 Pitch 10.5 Hz 二阶陷波系数。 */
static void pitch_rate_notch_config(PitchRateNotch *notch)
{
    const float k = tanf(3.14159265358979323846f * PITCH_RATE_NOTCH_FREQ_HZ / PITCH_RATE_NOTCH_SAMPLE_HZ);
    const float k2 = k * k;
    const float pole_zeta = 1.0f / (2.0f * PITCH_RATE_NOTCH_Q);
    const float zero_zeta = pole_zeta * powf(10.0f, PITCH_RATE_NOTCH_DEPTH_DB / 20.0f);
    const float a0 = 1.0f + 2.0f * pole_zeta * k + k2;
    *notch = (PitchRateNotch) {
        .enabled = PITCH_RATE_NOTCH_ENABLE != 0U,
        .b0 = (1.0f + 2.0f * zero_zeta * k + k2) / a0,
        .b1 = 2.0f * (k2 - 1.0f) / a0,
        .b2 = (1.0f - 2.0f * zero_zeta * k + k2) / a0,
        .a1 = 2.0f * (k2 - 1.0f) / a0,
        .a2 = (1.0f - 2.0f * pole_zeta * k + k2) / a0,
    };
}

/* 2026-12-25 单拍陷波更新；关闭时直通并清历史。 */
static float pitch_rate_notch_update(PitchRateNotch *notch, float input)
{
    if (!notch->enabled)
    {
        pitch_rate_notch_reset(notch);
        return input;
    }
    const float output = notch->b0 * input + notch->b1 * notch->x1 + notch->b2 * notch->x2
                         - notch->a1 * notch->y1 - notch->a2 * notch->y2;
    notch->x2 = notch->x1;
    notch->x1 = input;
    notch->y2 = notch->y1;
    notch->y1 = output;
    return output;
}

/* 2026-12-11 初始化指定云台的 Pitch PID（比例积分微分）和前馈参数，保持目标及反馈。 */
void gimbal_control_init(GimbalInfo *gimbal)
{
    PID_InitWithParam(&gimbal->pitch.vision.angle, PID_POSITION, &pitch_pid_defaults.vision.angle);
    PID_InitWithParam(&gimbal->pitch.manual.angle, PID_POSITION, &pitch_pid_defaults.manual.angle);
    PID_InitWithParam(&gimbal->pitch.vision.rate, PID_POSITION, &pitch_pid_defaults.vision.rate);
    PID_InitWithParam(&gimbal->pitch.manual.rate, PID_POSITION, &pitch_pid_defaults.manual.rate);
    pitch_rate_notch_config(&gimbal->pitch.rate_notch);
    gimbal->pitch.feedforward.folded_gravity_nm = PITCH_GRAVITY_FF_DEFAULT_NM;
    gimbal->pitch.feedforward.extended_gravity_cos_nm = PITCH_EXTENDED_GRAVITY_COS_DEFAULT_NM;
    gimbal->pitch.feedforward.extended_gravity_sin_nm = PITCH_EXTENDED_GRAVITY_SIN_DEFAULT_NM;
    gimbal->pitch.feedforward.inertia_kg_m2 = PITCH_INERTIA_FF_DEFAULT_KG_M2;
    fold_mit_param = fold_mit_defaults;
    fold_cascade_param = fold_cascade_defaults;
    fold_motion_param = fold_motion_defaults;
    fold_profile_param = fold_profile_defaults;
}

/* 2026-11-26 MIT（驱动器位置与速度控制）轨迹模式，收回时提前减速进入末段。 */
static void gimbal_fold_profile_update(FoldControl *fold, float position, float goal,
                                      bool retract, bool restart)
{
    TrajectoryLimiter *profile = &fold->profile;
    const FoldProfileParameter param = fold_profile_param;
    if (!fold->status.profile_active || restart)
    {
        if (!trajectory_limiter_init(profile, param.max_speed_rad_s, param.acceleration_rad_s2) ||
            !trajectory_limiter_reset_at(profile, position))
        {
            return;
        }
        fold->status.profile_active = true;
    }
    const float brake_distance = param.max_speed_rad_s * param.max_speed_rad_s /
                                 (2.0f * param.acceleration_rad_s2);
    const float profile_goal = retract ? goal : goal + brake_distance;
    if (!trajectory_limiter_set_max_vel(profile, param.max_speed_rad_s) ||
        !trajectory_limiter_set_max_accel(profile, param.acceleration_rad_s2) ||
        !trajectory_limiter_set_target(profile, profile_goal))
    {
        return;
    }
    const float profile_position = trajectory_limiter_update(profile, 0.001f);
    if (!isfinite(profile_position))
    {
        return;
    }
    /* 展开把规划制动段放在端点之后，实际位置指令仍止于展开端。 */
    const float profile_velocity = trajectory_limiter_current_velocity(profile);
    const float planned = retract ? profile_position :
        fminf(profile_position + profile_velocity * FOLD_PROFILE_EXTEND_LOOKAHEAD_S, goal);
    const float positive_error_limit = retract ? FOLD_POSITION_ERROR_MAX_RAD : FOLD_PROFILE_EXTEND_ERROR_MAX_RAD;
    const float command = clamp_float(planned, position - FOLD_POSITION_ERROR_MAX_RAD,
                                position + positive_error_limit);
    const float remaining = fabsf(goal - position);
    const float near_end = clamp_float(1.0f - remaining / brake_distance, 0.0f, 1.0f);
    const float running_kd = retract ? fold_mit_param.kd : param.extend_kd;
    float kd = running_kd + (fold_mit_param.retract_end_kd - running_kd) * near_end;
    float kp = fold_mit_param.kp;
    float mit_velocity = 0.0f;
    if (retract)
    {
        /* 收回从 0.65 到 0.40 rad 渐进切到驱动器速度环，避免位置环与间歇制动力矩互相拉扯。 */
        const float blend = clamp_float((0.65f - remaining) / 0.25f, 0.0f, 1.0f);
        const float distance = fmaxf(position - goal, 0.0f);
        /* 远端按制动距离限速，近端速度逐渐与剩余距离成正比，使减速度趋近零。 */
        const float landing_distance = fmaxf(param.retract_landing_distance_rad, 0.001f);
        const float approach_speed = distance * sqrtf(2.0f * param.retract_brake_decel_rad_s2 /
                                                      (distance + landing_distance));
        const float speed = fminf(param.max_speed_rad_s, approach_speed);
        kp *= 1.0f - blend;
        kd += (param.retract_approach_kd - kd) * blend;
        mit_velocity = -speed * blend;
    }
    fold->output = (FoldOutput) {
        .mode = FOLD_OUTPUT_POSITION,
        .position_rad = command,
        .velocity_rad_s = !retract && profile_position >= goal ? 0.0f : profile_velocity,
        .kp = kp,
        .kd = kd,
        .mit_velocity_rad_s = mit_velocity,
    };
}

/* 2026-11-26 更新云台惯性测量单元（IMU）的角度和角速度反馈。 */
static void gimbal_imu_measure_update(GimbalInfo *gimbal)
{
    gimbal->pitch.measure.angle_deg = ins_info.control.angle_deg.pitch - PITCH_EXTENDED_IMU_LEVEL_DEG;
    gimbal->yaw.measure.angle_deg   = ins_info.control.angle_deg.yaw;
    gimbal->pitch.measure.rate_rad_s  = ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_PITCH];
    gimbal->yaw.measure.rate_rad_s    = ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_YAW];
}

/* 2026-11-24 计算两种 Fold 模式共用的运行和收回减速速度。 */
static float gimbal_fold_speed_limit(const FoldMotionParameter *motion, float remaining, bool retract)
{
    const float run_speed = fmaxf(motion->run_speed_rad_s, 0.0f);
    if (!retract || remaining >= motion->retract_slow_distance_rad)
    {
        return run_speed;
    }

    const float end_speed = clamp_float(motion->retract_end_speed_rad_s, 0.0f, run_speed);
    const float end_distance = fmaxf(motion->retract_end_distance_rad, 0.0f);
    if (remaining <= end_distance)
    {
        return end_speed;
    }

    const float ratio = (remaining - end_distance) / (motion->retract_slow_distance_rad - end_distance);
    return end_speed + (run_speed - end_speed) * ratio;
}

/* 2026-11-24 生成驱动器 MIT 位置指令，每 1 ms 推进一步，收回时过渡到设定的末段阻尼。 */
static void gimbal_fold_mit_update(FoldOutput *fold, float position, float goal, float speed,
                                   float remaining, float slow_distance, bool retract, bool direction_changed)
{
    const float step = speed * 0.001f;
    const float target = fold->mode == FOLD_OUTPUT_POSITION && !direction_changed ?
                         clamp_float(fold->position_rad, position - FOLD_POSITION_ERROR_MAX_RAD,
                                     position + FOLD_POSITION_ERROR_MAX_RAD) : position;
    const float next = target < goal ? fminf(target + step, goal) : fmaxf(target - step, goal);
    fold->position_rad = clamp_float(next, position - FOLD_POSITION_ERROR_MAX_RAD,
                                    position + FOLD_POSITION_ERROR_MAX_RAD);
    fold->mode = FOLD_OUTPUT_POSITION;
    const float kd = fold_mit_param.kd;
    fold->kp = fold_mit_param.kp;
    fold->kd = kd;
    if (retract && remaining < slow_distance)
    {
        fold->kd += (fold_mit_param.retract_end_kd - kd) * (1.0f - remaining / slow_distance);
    }
}

/* 2026-11-24 位置外环给目标速度，速度内环按实测速度给限幅力矩。 */
static void gimbal_fold_cascade_update(FoldOutput *fold, float goal, float position_error,
                                       float velocity, float speed_limit, bool retract)
{
    const FoldCascadeParameter param = fold_cascade_param;
    const float goal_velocity = retract && fabsf(position_error) <= FOLD_RETRACT_POSITION_TOL_RAD ?
                                0.0f : clamp_float(param.position_kp * position_error, -speed_limit, speed_limit);
    const float torque_limit = fminf(param.torque_limit_nm, DM_Fold_Motor.Param_Range.T_MAX);
    *fold = (FoldOutput) {
        .mode = FOLD_OUTPUT_TORQUE,
        .position_rad = goal,
        .velocity_rad_s = goal_velocity,
        .torque_nm = clamp_float(param.speed_kp * (goal_velocity - velocity), -torque_limit, torque_limit),
    };
}

/* 2026-12-05 计算折叠轴运动输出，并用连续三帧新反馈确认到位。 */
static bool gimbal_fold_move(FoldControl *fold, FoldControlMode mode, bool retract,
                             bool direction_changed, bool new_feedback)
{
    const float position = fold->measure.position_rad;
    const float velocity = fold->measure.velocity_rad_s;
    const float goal = fold->target.position_rad;
    const float position_error = fold->target.error_rad;
    const float remaining = fabsf(position_error);
    const float position_tolerance = retract ? FOLD_RETRACT_POSITION_TOL_RAD : FOLD_POSITION_TOL_RAD;
    float settled_speed = FOLD_SETTLED_SPEED_RAD_S;
    bool profile_arrived = true;

    if (mode == FOLD_CONTROL_MIT_PROFILE)
    {
        gimbal_fold_profile_update(fold, position, goal, retract, direction_changed);
        if (retract)
        {
            settled_speed = FOLD_PROFILE_RETRACT_SETTLED_SPEED_RAD_S;
        }
        profile_arrived = fold->status.profile_active &&
            (retract ? trajectory_limiter_is_at_target(&fold->profile, 1e-5f) :
                       trajectory_limiter_current_position(&fold->profile) >= goal);
    }
    else
    {
        const FoldMotionParameter motion = fold_motion_param;
        const float speed_limit = gimbal_fold_speed_limit(&motion, remaining, retract);
        if (mode == FOLD_CONTROL_MIT)
        {
            gimbal_fold_mit_update(&fold->output, position, goal, speed_limit, remaining,
                                   motion.retract_slow_distance_rad, retract, direction_changed);
        }
        else
        {
            gimbal_fold_cascade_update(&fold->output, goal, position_error, velocity, speed_limit, retract);
        }
    }

    const bool settled = remaining <= position_tolerance && fabsf(velocity) <= settled_speed && profile_arrived;
    if (!settled)
    {
        fold->status.settled_samples = 0U;
    }
    else if (new_feedback && fold->status.settled_samples < 3U)
    {
        ++fold->status.settled_samples;
    }
    return fold->status.settled_samples >= 3U;
}

/* 2026-12-06 根据动作请求与反馈推进折叠状态，并更新本周期指令。 */
static void gimbal_fold_state_update(FoldControl *fold, GimbalFoldRequest request, bool was_retracting)
{
    const bool retract = request == GIMBAL_FOLD_REQUEST_RETRACT;
    const bool direction_changed = retract != was_retracting;
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const DM_Motor_GeneralInfo_Typedef feedback = DM_Fold_Motor.Data;
    __set_PRIMASK(key);
    const FoldControlMode mode = fold_control_mode;
    const bool fold_requested = request != GIMBAL_FOLD_REQUEST_OFF;
    const bool motor_enabled = feedback.State == DM_MOTOR_STATE_ENABLED;
    const bool can_move = fold_requested && motor_enabled;
    fold->measure.position_rad = feedback.Position_Rad;
    fold->measure.velocity_rad_s = feedback.Velocity_RadPS;
    const float endpoint_rad = retract ? FOLD_RETRACTED_POS_RAD : FOLD_EXTENDED_POS_RAD;
    fold->target.position_rad = fold_requested ? endpoint_rad : fold->measure.position_rad;
    fold->target.error_rad = fold->target.position_rad - fold->measure.position_rad;

    const bool new_feedback = feedback.feedback_count != fold->status.last_feedback_count;
    fold->status.last_feedback_count = feedback.feedback_count;
    if (!can_move || mode != FOLD_CONTROL_MIT_PROFILE)
    {
        fold->status.profile_active = false;
    }
    /* 换向或停止运动后，之前的到位样本不能用于确认当前目标。 */
    if (!can_move || direction_changed)
    {
        fold->status.settled_samples = 0U;
    }

    const GimbalDeployState moving_state = retract ? GIMBAL_DEPLOY_RETRACTING : GIMBAL_DEPLOY_EXTENDING;
    if (!fold_requested)
    {
        fold->status.state = GIMBAL_DEPLOY_OFF;
        fold->output.mode = FOLD_OUTPUT_IDLE;
    }
    else if (retract && fold->status.state == GIMBAL_DEPLOY_FOLDED)
    {
        fold->output.mode = motor_enabled ? FOLD_OUTPUT_ZERO_TORQUE : FOLD_OUTPUT_ENABLE;
    }
    else if (!motor_enabled)
    {
        fold->status.state = moving_state;
        fold->output.mode = FOLD_OUTPUT_ENABLE;
    }
    else if (!gimbal_fold_move(fold, mode, retract, direction_changed, new_feedback))
    {
        fold->status.state = moving_state;
    }
    else if (retract)
    {
        fold->status.state = GIMBAL_DEPLOY_FOLDED;
        fold->output.mode = FOLD_OUTPUT_ZERO_TORQUE;
    }
    else
    {
        /* 展开到位后继续使用本拍计算出的保持输出。 */
        fold->status.state = GIMBAL_DEPLOY_EXTENDED;
    }

    if (fold->output.mode != FOLD_OUTPUT_TORQUE &&
        !(mode == FOLD_CONTROL_MIT_PROFILE && fold->output.mode == FOLD_OUTPUT_POSITION))
    {
        fold->output.velocity_rad_s = 0.0f;
        fold->output.mit_velocity_rad_s = 0.0f;
        fold->output.torque_nm = 0.0f;
    }
}

/* 2026-12-06 在 Pitch 模式切换或开始收回时衔接目标角。 */
static void gimbal_pitch_target_transit(GimbalInfo *gimbal, GimbalPitchMode previous_mode,
                                       bool was_retracting)
{
    const float folded_level_deg = PITCH_FOLDED_IMU_LEVEL_DEG - PITCH_EXTENDED_IMU_LEVEL_DEG;
    if (gimbal->pitch.status.mode == GIMBAL_PITCH_HOLD)
    {
        if (previous_mode != GIMBAL_PITCH_HOLD)
        {
            gimbal->pitch.target.angle_deg = folded_level_deg;
        }
        return;
    }
    if (gimbal->pitch.status.mode == GIMBAL_PITCH_OFF)
    {
        return;
    }

    if (gimbal->fold.status.state == GIMBAL_DEPLOY_RETRACTING && !was_retracting)
    {
        gimbal->pitch.target.angle_deg = folded_level_deg;
    }
    else if (previous_mode == GIMBAL_PITCH_OFF)
    {
        gimbal_imu_measure_update(gimbal);
        gimbal->pitch.target.angle_deg = gimbal->pitch.measure.angle_deg;
    }
}

/* 2026-12-14 清除 Pitch 的手动和视觉双环历史。 */
static void gimbal_pitch_pid_reset(PitchAxisState *axis)
{
    PID_Reset(&axis->manual.angle);
    PID_Reset(&axis->manual.rate);
    PID_Reset(&axis->vision.angle);
    PID_Reset(&axis->vision.rate);
    pitch_rate_notch_reset(&axis->rate_notch);
}

/* 2026-12-06 选择云台模式，衔接目标并在切换控制分支时重置双环。 */
void gimbal_mode_update(GimbalInfo *gimbal, VehicleMode vehicle_mode)
{
    const GimbalPitchMode previous_pitch_mode = gimbal->pitch.status.mode;
    const bool was_retracting = gimbal->fold.status.state == GIMBAL_DEPLOY_RETRACTING ||
                                gimbal->fold.status.state == GIMBAL_DEPLOY_FOLDED;
    const bool was_yaw_active = gimbal->yaw.status.active;
    gimbal->yaw.status.active = vehicle_mode != VEHICLE_OFF;
    gimbal_fold_state_update(&gimbal->fold, gimbal_fold_mode_select(vehicle_mode), was_retracting);

    const GimbalPitchMode pitch_mode = gimbal_pitch_mode_select(gimbal->fold.status.state, vision_control.status.requested);
    gimbal->pitch.status.mode = pitch_mode;
    if (pitch_mode != previous_pitch_mode &&
        (pitch_mode == GIMBAL_PITCH_OFF || pitch_mode == GIMBAL_PITCH_VISION || previous_pitch_mode == GIMBAL_PITCH_VISION))
    {
        gimbal_pitch_pid_reset(&gimbal->pitch);
    }
    if (gimbal->yaw.status.active && !was_yaw_active)
    {
        gimbal->yaw.target.angle_deg = ins_info.control.angle_deg.yaw;
    }
    gimbal_pitch_target_transit(gimbal, previous_pitch_mode, was_retracting);
}

/* 2026-11-26 应用手动或视觉输入，并按编码器剩余行程限制 Pitch 目标。 */
static void gimbal_pitch_apply_input(GimbalInfo *gimbal, ControlMode mode, const Remote_Info_Typedef *remote,
                                     float head_down_rad)
{
    /* 展开保持期间沿用已设置的目标，跳过遥控和视觉输入。 */
    if (gimbal->pitch.status.mode == GIMBAL_PITCH_HOLD)
    {
        return;
    }
    if (gimbal->pitch.status.mode == GIMBAL_PITCH_OFF)
    {
        /* 关闭时保持原始惯导角供观察。 */
        gimbal->pitch.target.angle_deg = ins_info.control.angle_deg.pitch;
        return;
    }

    const float last_pitch = gimbal->pitch.target.angle_deg;
    if (mode == CONTROL_OFF)
    {
        gimbal->pitch.target.angle_deg = gimbal->pitch.measure.angle_deg;
    }
    else if (vision_control.status.target_valid)
    {
        /* SP 绝对 Pitch 与上行姿态使用同一轴；在控制入口转为调平后的角度。 */
        gimbal->pitch.target.angle_deg = vision_control.sample.pitch_rad * RadiansToDegrees - PITCH_EXTENDED_IMU_LEVEL_DEG;
    }
    else if (mode == CONTROL_REMOTE)
    {
        const int16_t stick = remote->rc.ch[1];
        if (stick < -PITCH_STICK_DEADBAND || stick > PITCH_STICK_DEADBAND)
        {
            gimbal->pitch.target.angle_deg -= stick * 0.0004f;
        }
    }
    else if (mode == CONTROL_KEYBOARD)
    {
        gimbal->pitch.target.angle_deg -= remote->mouse.y * GIMBAL_MOUSE_DEG_PER_COUNT;
    }

    /* 从实测角度出发，用编码器剩余行程限制目标，防止摇杆持续累加。 */
    const float pitch_position_rad = gimbal->pitch.measure.position_rad;
    float pitch_min = gimbal->pitch.measure.angle_deg +
                      fminf(0.0f, PITCH_ENCODER_HEAD_UP_TARGET_RAD - pitch_position_rad) * RadiansToDegrees;
    float pitch_max = gimbal->pitch.measure.angle_deg +
                      fmaxf(0.0f, head_down_rad - pitch_position_rad) * RadiansToDegrees;
    if (gimbal->fold.status.state == GIMBAL_DEPLOY_RETRACTING && gimbal->pitch.status.mode == GIMBAL_PITCH_MANUAL)
    {
        /* Fold 在动时保留 IMU 目标，新的摇杆指令仍不能继续往越限方向累加。 */
        pitch_min = fminf(pitch_min, last_pitch);
        pitch_max = fmaxf(pitch_max, last_pitch);
    }
    gimbal->pitch.target.angle_deg = clamp_float(gimbal->pitch.target.angle_deg, pitch_min, pitch_max);

    /* 2026-12-23 v2 主机前馈失效/释放后，快照仍在 ≤30 ms 内线性衰减；残余值继续送入速度环。 */
    if ((gimbal->pitch.status.mode == GIMBAL_PITCH_VISION) && mode != CONTROL_OFF &&
        (vision_control.status.target_valid || vision_control.status.ff_decay_active))
    {
        const float rate = vision_control.sample.pitch_rate_rad_s;
        const float accel = vision_control.sample.pitch_accel_rad_s2;
        const bool at_min = pitch_position_rad <= PITCH_ENCODER_HEAD_UP_TARGET_RAD || gimbal->pitch.target.angle_deg <= pitch_min;
        const bool at_max = pitch_position_rad >= head_down_rad || gimbal->pitch.target.angle_deg >= pitch_max;
        gimbal->pitch.target.reference_rate_rad_s = (at_min && rate < 0.0f) || (at_max && rate > 0.0f) ? 0.0f : rate;
        gimbal->pitch.target.accel_rad_s2 = (at_min && accel < 0.0f) || (at_max && accel > 0.0f) ? 0.0f : accel;
    }
}

/* 2026-12-04 决定本周期 Pitch 目标，重锁完成时清除双环历史。 */
static void gimbal_pitch_target_update(GimbalInfo *gimbal, ControlMode mode, const Remote_Info_Typedef *remote,
                                       const GimbalFeedback *feedback)
{
    gimbal->pitch.target.reference_rate_rad_s = 0.0f;
    gimbal->pitch.target.accel_rad_s2 = 0.0f;
    if (!gimbal->pitch.status.relock_pending)
    {
        gimbal_pitch_apply_input(gimbal, mode, remote, feedback->pitch_head_down_rad);
        return;
    }

    const bool can_relock = feedback->pitch_motor_ready && gimbal->pitch.status.mode != GIMBAL_PITCH_OFF &&
                            ins_info.valid && (uint32_t)(feedback->now_ms - ins_info.last_update_ms) < 50U &&
                            isfinite(gimbal->pitch.measure.position_rad) && isfinite(gimbal->pitch.measure.angle_deg);
    if (!can_relock)
    {
        gimbal->pitch.target.angle_deg = ins_info.control.angle_deg.pitch;
        return;
    }

    gimbal->pitch.target.angle_deg = gimbal->pitch.measure.angle_deg;
    gimbal->pitch.status.relock_pending = false;
    gimbal_pitch_pid_reset(&gimbal->pitch);
}

/* 2026-12-04 CAN 接收中断记录下板请求序号和时刻。 */
void gimbal_yaw_relock_receive(uint8_t sequence)
{
    yaw_relock_request = sequence;
    yaw_relock_rx_ms = HAL_GetTick();
}

/* 2026-12-09 在接收中断保存下板 Yaw 就绪状态和收帧时间。 */
void gimbal_lower_yaw_status_receive(bool ready)
{
    lower_yaw_status = (LowerYawStatus) { .last_rx_ms = HAL_GetTick(), .received = true, .ready = ready };
}

/* 2026-12-04 用云台惯性测量单元（IMU）实测角度锁定重连时的航向。 */
static void gimbal_yaw_relock_state_update(GimbalInfo *gimbal, uint32_t now)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    if ((uint32_t)(HAL_GetTick() - yaw_relock_rx_ms) >= YAW_RELOCK_HOLD_MS)
    {
        yaw_relock_request = 0U;
    }
    const uint8_t request = yaw_relock_request;
    __set_PRIMASK(key);

    gimbal->yaw.relock.hold = request != 0U;
    if (!gimbal->yaw.relock.hold)
    {
        return;
    }
    if (request != gimbal->yaw.relock.ack && ins_is_fresh(&ins_info, now) && isfinite(gimbal->yaw.measure.angle_deg))
    {
        gimbal->yaw.relock.angle_deg = gimbal->yaw.measure.angle_deg;
        gimbal->yaw.relock.ack = request;
    }
    if (request == gimbal->yaw.relock.ack)
    {
        const float target = gimbal->yaw.relock.angle_deg;
        gimbal->yaw.target.angle_deg = target;
        gimbal->yaw.target.error_deg = remainderf(target - gimbal->yaw.measure.angle_deg, 360.0f);
    }
}

/* 2026-12-13 更新上板 Yaw 目标，右杆回中时锁定角度并撤销速度参考。 */
static void gimbal_yaw_apply_input(GimbalInfo *gimbal, ControlMode mode, const Remote_Info_Typedef *remote)
{
    gimbal->yaw.target.manual_accel_rad_s2 = 0.0f;
    gimbal->yaw.status.manual_reference = mode == CONTROL_REMOTE && gimbal->yaw.status.active &&
                                   !vision_control.status.target_valid && !gimbal->yaw.relock.hold;
    if (!gimbal->yaw.status.manual_reference)
    {
        gimbal->yaw.target.manual_rate_deg_s = 0.0f;
    }
    if (gimbal->yaw.relock.hold)
    {
        return;
    }
    if (mode == CONTROL_OFF || (!gimbal->yaw.status.active && gimbal->pitch.status.mode != GIMBAL_PITCH_VISION))
    {
        gimbal->yaw.target.error_deg = 0.0f;
        return;
    }

    if (vision_control.status.target_valid)
    {
        gimbal->yaw.target.angle_deg = remainderf(vision_control.sample.yaw_rad, 360.0f * DegreesToRadians) * RadiansToDegrees;
    }
    else if (gimbal->yaw.status.manual_reference)
    {
        const float dt_s = 0.001f;
        const int16_t stick = remote->rc.ch[0];
        if (stick >= -YAW_STICK_DEADBAND && stick <= YAW_STICK_DEADBAND)
        {
            /* 松杆的目标是最后指令航向，停止推进参考角，由下板速度反馈制动。 */
            gimbal->yaw.target.manual_rate_deg_s = 0.0f;
        }
        else
        {
            const float request = clamp_float(-(float)stick * (1.0f / 660.0f), -1.0f, 1.0f);
            const float rate_deg_s = gimbal->yaw.target.manual_rate_deg_s;
            const float step_deg_s = YAW_MANUAL_ACCEL_DEG_S2 * dt_s;
            const float delta_rate_deg_s = clamp_float(request * YAW_MANUAL_MAX_DEG_S - rate_deg_s,
                                                       -step_deg_s, step_deg_s);
            gimbal->yaw.target.manual_rate_deg_s += delta_rate_deg_s;
            gimbal->yaw.target.manual_accel_rad_s2 = delta_rate_deg_s * (DegreesToRadians / dt_s);
            gimbal->yaw.target.angle_deg += 0.5f * (rate_deg_s + gimbal->yaw.target.manual_rate_deg_s) * dt_s;
        }
    }
    else if (mode == CONTROL_KEYBOARD)
    {
        gimbal->yaw.target.angle_deg -= remote->mouse.x * GIMBAL_MOUSE_DEG_PER_COUNT;
    }

    const float target = remainderf(gimbal->yaw.target.angle_deg, 360.0f);
    gimbal->yaw.target.angle_deg = target;
    gimbal->yaw.target.error_deg = remainderf(target - gimbal->yaw.measure.angle_deg, 360.0f);
}

/* 2026-12-04 上板更新 Yaw 目标和重连锁定，下板使用目标与 IMU 反馈运行 Yaw 双环。 */
static void gimbal_yaw_target_update(GimbalInfo *gimbal, ControlMode mode, const Remote_Info_Typedef *remote)
{
    gimbal_yaw_relock_state_update(gimbal, HAL_GetTick());
    gimbal_yaw_apply_input(gimbal, mode, remote);
}

/* 2026-11-24 运行 Pitch 的 IMU 双环，在编码器限位处截断朝外力矩。 */
static void gimbal_pitch_output_update(GimbalInfo *gimbal, float head_down_rad)
{
    PitchAxisState *const axis = &gimbal->pitch;
    if (axis->status.mode == GIMBAL_PITCH_OFF || axis->status.relock_pending)
    {
        pitch_rate_notch_reset(&axis->rate_notch);
        axis->output.feedback_nm = 0.0f;
        axis->output.gravity_ff_nm = 0.0f;
        axis->output.accel_ff_nm = 0.0f;
        axis->target.rate_rad_s = 0.0f;
        axis->target.error_deg = 0.0f;
        axis->output.torque_nm = 0.0f;
        return;
    }

    const bool vision = axis->status.mode == GIMBAL_PITCH_VISION;
    const bool vision_reference = vision && vision_control.status.target_valid;
    /* 2026-12-18 释放或 100 ms 超时后视觉目标无效，Pitch 切回手动 PID 环平滑接管。 */
    PitchPidLoops *loops = vision_reference ? &axis->vision : &axis->manual;
    axis->target.error_deg = axis->target.angle_deg - axis->measure.angle_deg;
    PID_Calculate(&loops->angle, axis->target.angle_deg, axis->measure.angle_deg);
    const float limit_rad_s = loops->angle.param.limit_output;
    const float reference_rate_rad_s = (vision && (vision_reference || vision_control.status.ff_decay_active)) ?
        axis->target.reference_rate_rad_s : 0.0f;
    axis->target.rate_rad_s = clamp_float(loops->angle.Output + reference_rate_rad_s, -limit_rad_s, limit_rad_s);
    PID_Calculate(&loops->rate, axis->target.rate_rad_s, axis->measure.rate_rad_s);
    /* 以水平为零，用实测角度补偿重力。负力矩为抬头方向。 */
    const float pitch_position_rad = axis->measure.position_rad;
    const float pitch_angle_rad = axis->measure.angle_deg * DegreesToRadians;
    axis->output.feedback_nm = pitch_rate_notch_update(&axis->rate_notch, loops->rate.Output);
    const float cos_pitch = cosf(pitch_angle_rad);
    float gravity_nm = -axis->feedforward.folded_gravity_nm * cos_pitch;
    if (gimbal->fold.status.state == GIMBAL_DEPLOY_EXTENDED)
    {
        /* 展开时抬头侧需要更多静态力矩，用正弦项补偿两侧差异。 */
        gravity_nm = -axis->feedforward.extended_gravity_cos_nm * cos_pitch +
                     axis->feedforward.extended_gravity_sin_nm * sinf(pitch_angle_rad);
    }
    const bool head_down_blocked = gimbal->fold.status.state == GIMBAL_DEPLOY_RETRACTING &&
                                   pitch_position_rad >= head_down_rad &&
                                   axis->target.error_deg > loops->angle.param.deadband;
    axis->output.gravity_ff_nm = head_down_blocked ? 0.0f : gravity_nm;
    /* 2026-12-08 视觉目标角加速度 rad/s² 乘等效惯量，直接补偿加减速力矩。 */
    axis->output.accel_ff_nm = vision_reference ? axis->feedforward.inertia_kg_m2 * axis->target.accel_rad_s2 : 0.0f;
    const float pitch = axis->output.feedback_nm + axis->output.gravity_ff_nm +
                        axis->output.accel_ff_nm;
    /* 计算结果无效时沿用上一拍力矩，之后仍执行限幅和编码器软限位。 */
    if (isfinite(pitch) && loops->angle.ERRORHandler.Status == PID_ERROR_NONE &&
        loops->rate.ERRORHandler.Status == PID_ERROR_NONE)
    {
        axis->output.torque_nm = pitch;
    }
    /* 前馈相加后，复用当前速度环的输出限幅。 */
    const float limit = fminf(DM_Pitch_Motor.Param_Range.T_MAX, loops->rate.param.limit_output);
    axis->output.torque_nm = clamp_float(axis->output.torque_nm, -limit, limit);
    if ((pitch_position_rad <= PITCH_ENCODER_HEAD_UP_RAD && axis->output.torque_nm < 0.0f) ||
        (pitch_position_rad >= head_down_rad && axis->output.torque_nm > 0.0f))
    {
        axis->output.torque_nm = 0.0f;
    }
}

/* 2026-12-06 读取云台反馈，确定本周期 Pitch 的低头限位和电机状态。 */
GimbalFeedback gimbal_measure_update(GimbalInfo *gimbal)
{
    /* 同一临界区读取位置、驱动状态和反馈时间。 */
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const float pitch_position_rad = DM_Motor_Position_From_Zero(&DM_Pitch_Motor, PITCH_ENCODER_CENTER_RAD);
    const DmMotorFeedbackStatus pitch_feedback = dm_motor_feedback_snapshot(&DM_Pitch_Motor, PITCH_MOTOR_FEEDBACK_TIMEOUT_MS);
    __set_PRIMASK(key);
    /* 收回时及折叠到位后，均允许 Pitch 低头到折叠水平位。 */
    const bool use_folded_limit = (gimbal->fold.status.state == GIMBAL_DEPLOY_RETRACTING &&
                                   DM_Fold_Motor.Data.State == DM_MOTOR_STATE_ENABLED) ||
                                  gimbal->fold.status.state == GIMBAL_DEPLOY_FOLDED;
    const float head_down_rad = use_folded_limit ? PITCH_ENCODER_FOLDED_HEAD_DOWN_RAD : PITCH_ENCODER_HEAD_DOWN_RAD;
    gimbal_imu_measure_update(gimbal);
    gimbal->pitch.measure.position_rad = pitch_position_rad;
    const uint32_t now = HAL_GetTick();
    if (!pitch_feedback.ready && pitch_feedback.received)
    {
        gimbal->pitch.status.relock_pending = true;
    }

    return (GimbalFeedback) {
        .pitch_head_down_rad = head_down_rad,
        .now_ms = now,
        .pitch_motor_ready = pitch_feedback.ready,
    };
}

/* 2026-12-07 读取同帧视觉目标并选择输入，保持电机重连目标锁定的优先级。 */
void gimbal_target_update(GimbalInfo *gimbal, ControlMode mode, const Remote_Info_Typedef *remote,
                          const GimbalFeedback *feedback)
{
    vision_target_snapshot(&vision_control.sample);
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    const LowerYawStatus yaw_status = lower_yaw_status;
    __set_PRIMASK(key);
    /* 收帧中断可能发生在反馈采样之后，超时比较使用快照读取后的时间。 */
    const uint32_t now = HAL_GetTick();
    gimbal->yaw.status.lower_online = yaw_status.received &&
        (uint32_t) (now - yaw_status.last_rx_ms) < BOARD_CAN_YAW_READY_TIMEOUT_MS;
    gimbal->yaw.status.lower_ready = gimbal->yaw.status.lower_online && yaw_status.ready;
    const uint32_t since_frame_ms = (uint32_t)(now - vision_control.sample.last_update_ms);
    vision_control.status.online = vision_control.sample.received && since_frame_ms < VISION_TARGET_TIMEOUT_MS;
    vision_control.status.target_valid = mode != CONTROL_OFF && gimbal->pitch.status.mode == GIMBAL_PITCH_VISION &&
        vision_control.status.online && vision_control.sample.mode != VISION_COMMAND_RELEASE;
    /* 2026-12-23 自瞄真正接管的上升沿才重同步；手动期间主机持续下发目标不再影响切入那一刻。 */
    const bool aim_rising = vision_control.status.target_valid && !vision_control.status.aim_active;
    vision_control.status.aim_active = vision_control.status.target_valid;
    if (aim_rising)
    {
        vision_target_resync();
    }
    const bool pitch_relocking = gimbal->pitch.status.relock_pending;
    gimbal_pitch_target_update(gimbal, mode, remote, feedback);
    gimbal_yaw_target_update(gimbal, mode, remote);
    /* 2026-12-08 重锁及未就绪期间只保留跟踪，不将视觉请求传给拨弹；重锁完成当拍仍停火。
       开火另用更短的收帧时限，接管可沿用较旧的目标角。 */
    vision_control.status.run_permit = vision_control.status.target_valid &&
        since_frame_ms < VISION_FIRE_TIMEOUT_MS && feedback->pitch_motor_ready && gimbal->yaw.status.lower_ready &&
        !pitch_relocking && !gimbal->yaw.relock.hold;
    vision_control.status.fire_requested = vision_control.status.run_permit &&
        vision_control.sample.mode == VISION_COMMAND_FIRE;
}

/* 2026-12-06 根据本周期目标和反馈计算 Pitch 闭环输出。 */
void gimbal_output_update(GimbalInfo *gimbal, const GimbalFeedback *feedback)
{
    gimbal_pitch_output_update(gimbal, feedback->pitch_head_down_rad);
}
