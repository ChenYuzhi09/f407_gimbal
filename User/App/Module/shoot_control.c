#include "shoot_control.h"
#include "config.h"
#include "clamp.h"

#include <math.h>
#include <string.h>

/* 2026-11-23 C 板 CAN2 发射机构：ID1~3 摩擦轮，ID4 拨弹。 */
#ifndef SHOOT_FRICTION_RPM
#define SHOOT_FRICTION_RPM        8500.0f
#endif
#define SHOOT_FRICTION_STOP_RPM   1000.0f
#define SHOOT_FRICTION_BRAKE_KP   0.5f
#define SHOOT_FRICTION_BRAKE_LIMIT 2000.0f
#define SHOOT_FEEDER_GEAR_RATIO   36.0f
#define SHOOT_FEEDER_POCKETS      8.0f
#define SHOOT_FEEDER_RPM_PER_HZ   (60.0f * SHOOT_FEEDER_GEAR_RATIO / SHOOT_FEEDER_POCKETS)
/* 2026-12-16 负载检测及保持试验初值；比例按 8500 RPM 对应约 300 / 100 RPM。 */
#define SHOOT_LOAD_DIP_RATIO      (300.0f / 8500.0f)
#define SHOOT_LOAD_REARM_RATIO    (100.0f / 8500.0f)
#define SHOOT_FEEDER_STOP_WINDOW_MS 15U
/* 2026-12-18 按 v2 20Hz 单发测试评估，保持窗收至 65ms；仅完成已接受的一发拨弹。 */
#define SHOOT_FEEDER_HOLD_TIMEOUT_MS 65U
#define SHOOT_FEEDER_POCKET_ANGLE_DEG 45.0f
#define SHOOT_FIRE_HISTORY_SIZE 16U
#define SHOOT_FIRE_DEDUP_WINDOW_MS 500U
#define SHOOT_FEEDBACK_TIMEOUT_MS 50U
#define SHOOT_FRICTION_READY_ERROR_RATIO 0.10f /* 达速判定：带方向误差不超过目标的 10%。 */
#define SHOOT_FRICTION_READY_CONFIRM_MS 50U /* 三轮首次连续达速 50 ms 后锁定拨弹许可，之后掉速不撤销。 */

_Static_assert((unsigned) SHOOT_MOTOR_COUNT == C610_MOTOR_NUM, "发射电机数量与电机对象不一致");
_Static_assert(SHOOT_FRICTION_MOTOR_NUM + 1U == C610_MOTOR_NUM, "摩擦轮与拨弹数量应等于电机对象总数");

/* 电机坐标方向：实测反转时把对应项改成 -1。 */
static const float shoot_direction[C610_MOTOR_NUM] = {
    [SHOOT_FRICTION_1] = 1.0f,
    [SHOOT_FRICTION_2] = 1.0f,
    [SHOOT_FRICTION_3] = 1.0f,
    [SHOOT_FEEDER]   = - 1.0f,
};

/* 2026-11-27 Watch 可调目标弹频，单位为弹位/秒；540 转子 RPM 对应 2 Hz。 */
/* 2026-12-18 默认弹频拉到 20Hz（拨弹电机目标 5400 RPM）。 */
volatile float shoot_feeder_rate_hz = 20.0f;
/* 2026-12-19 默认开启短保持窗口：fire 脉冲回落后继续拨弹 65 ms 完成单发，重复 ID 不续期。 */
volatile bool shoot_feeder_hold_enabled = true;

ShootControl shoot_control;
FeederJam shoot_feeder_jam;
volatile ShootTiming shoot_timing;
/* 非 v2（v1/手动）电平触发上升沿，用于记录实际拨弹开始时刻。 */
static bool shoot_trigger_prev;

typedef enum
{
    FRICTION_RELEASED = 0,
    FRICTION_RUNNING,
    FRICTION_BRAKING,
} FrictionState;

static FrictionState friction_state[SHOOT_FRICTION_MOTOR_NUM];

/* 当前运行周期的来源和有效正向负载历史；独立于全局诊断事件。 */
static struct
{
    ShootSource source;
    ControlRemoteSource remote_source;
    VehicleMode vehicle_mode;
    uint32_t hold_since_ms;
    uint32_t last_load_ms;
    bool load_seen;
} feeder_cycle;

/* 2026-12-18 v2 fire_req_id 去重历史和拨弹角度累计，独立于往返全局诊断状态。 */
static struct
{
    struct
    {
        uint16_t id;
        uint32_t seen_ms;
        bool valid;
    } history[SHOOT_FIRE_HISTORY_SIZE];
    uint8_t next_slot;
    float last_feeder_angle_deg;
    float feeder_angle_accum_deg;
    bool angle_valid;
} fire_id_state;

typedef struct
{
    float feeder_current;
    float feeder_angle;
    bool friction_online;
    bool friction_at_speed;
} ShootFeedback;

/* 2026-12-14 每周期快照四路反馈并统一计算在线状态，避免各控制分支重复读取。 */
static ShootFeedback shoot_measure_update(uint32_t now_ms)
{
    ShootFeedback feedback = { .friction_online = true, .friction_at_speed = true };
    uint32_t updated_ms[C610_MOTOR_NUM];
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
    {
        shoot_control.measure.friction_rpm[i] = Shoot_Friction_Motor[i].Data.Velocity;
        updated_ms[i] = Shoot_Friction_Motor[i].Data.last_update_ms;
    }
    shoot_control.measure.feeder_rpm = Shoot_Feeder_Motor.Data.Velocity;
    updated_ms[SHOOT_FEEDER] = Shoot_Feeder_Motor.Data.last_update_ms;
    feedback.feeder_current = Shoot_Feeder_Motor.Data.Current;
    feedback.feeder_angle = Shoot_Feeder_Motor.Data.Angle;
    __set_PRIMASK(key);
    shoot_control.measure.friction_average_rpm = 0.0f;
    shoot_control.measure.feeder_angle_deg = feedback.feeder_angle * shoot_direction[SHOOT_FEEDER];
    for (unsigned i = 0; i < C610_MOTOR_NUM; ++i)
    {
        shoot_control.measure.online[i] = updated_ms[i] != 0U &&
            (uint32_t)(now_ms - updated_ms[i]) < SHOOT_FEEDBACK_TIMEOUT_MS;
        if (i < SHOOT_FRICTION_MOTOR_NUM)
        {
            shoot_control.measure.friction_average_rpm +=
                shoot_control.measure.friction_rpm[i] * shoot_direction[i] / SHOOT_FRICTION_MOTOR_NUM;
            const float target = SHOOT_FRICTION_RPM * shoot_direction[i];
            feedback.friction_online = feedback.friction_online && shoot_control.measure.online[i] && fabsf(target) > 0.0f;
            feedback.friction_at_speed = feedback.friction_at_speed &&
                fabsf(shoot_control.measure.friction_rpm[i] - target) <= fabsf(target) * SHOOT_FRICTION_READY_ERROR_RATIO;
        }
    }
    shoot_control.measure.feeder_rate_hz = shoot_control.measure.online[SHOOT_FEEDER] ?
        fabsf(shoot_control.measure.feeder_rpm) / SHOOT_FEEDER_RPM_PER_HZ : 0.0f;
    return feedback;
}

/* 2026-11-23 初始化四路发射速度环，清空状态。 */
void shoot_control_init(void)
{
    memset(&shoot_control, 0, sizeof(shoot_control));
    feeder_jam_init(&shoot_feeder_jam);
    memset(friction_state, 0, sizeof(friction_state));
    memset(&feeder_cycle, 0, sizeof(feeder_cycle));
    memset(&fire_id_state, 0, sizeof(fire_id_state));
    memset((void *) &shoot_timing, 0, sizeof(shoot_timing));
    shoot_trigger_prev = false;
    shoot_feeder_hold_enabled = true;
    for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
    {
        PID_InitWithParam(&shoot_control.speed_pid[i], PID_POSITION, &shoot_friction_pid_defaults[i]);
    }


    PID_InitWithParam(&shoot_control.speed_pid[SHOOT_FEEDER], PID_POSITION, &shoot_feeder_pid_defaults);
}

/* 2026-11-28 更新摩擦轮速度环；失能时制动至低速，再释放电流。 */
static void shoot_friction_update(bool enabled)
{
    for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
    {
        const float measured_rpm = shoot_control.measure.friction_rpm[i];
        shoot_control.target.friction_rpm[i] = enabled ? SHOOT_FRICTION_RPM : 0.0f;

        if (!shoot_control.measure.online[i])
        {
            PID_Reset(&shoot_control.speed_pid[i]);
            friction_state[i] = FRICTION_RELEASED;
            shoot_control.output.send_value[i] = 0;
            continue;
        }

        if (!enabled)
        {
            if (friction_state[i] == FRICTION_RUNNING)
            {
                PID_Reset(&shoot_control.speed_pid[i]);
                friction_state[i] = FRICTION_BRAKING;
            }
            if (fabsf(measured_rpm) <= SHOOT_FRICTION_STOP_RPM)
            {
                friction_state[i] = FRICTION_RELEASED;
            }

            /* 直接使用电机原始转速，制动电流始终与转向相反。 */
            shoot_control.output.send_value[i] = friction_state[i] == FRICTION_BRAKING ?
                (int16_t) clamp_float(-SHOOT_FRICTION_BRAKE_KP * measured_rpm,
                    -SHOOT_FRICTION_BRAKE_LIMIT, SHOOT_FRICTION_BRAKE_LIMIT) : 0;
            continue;
        }

        friction_state[i] = FRICTION_RUNNING;
        const float output = PID_Calculate(&shoot_control.speed_pid[i],
            shoot_control.target.friction_rpm[i] * shoot_direction[i], measured_rpm);
        shoot_control.output.send_value[i] = isfinite(output) ? (int16_t) output : 0;
    }
}

/* 2026-12-09 三轮在线且首次连续 50 ms 达速后锁定拨弹许可；连发掉速不撤销，反馈掉线或退出自瞄时清除。 */
static void shoot_friction_ready_update(bool enabled, const ShootFeedback *feedback, uint32_t now_ms)
{
    if (!enabled || !feedback->friction_online)
    {
        shoot_control.status.friction_timing = false;
        shoot_control.status.friction_ready = false;
        return;
    }
    /* 已锁定后不再复核转速误差，发弹瞬间掉速不打断连发。 */
    if (shoot_control.status.friction_ready)
    {
        return;
    }

    if (!feedback->friction_at_speed)
    {
        shoot_control.status.friction_timing = false;
        return;
    }
    if (!shoot_control.status.friction_timing)
    {
        shoot_control.status.friction_timing = true;
        shoot_control.status.friction_ready_since_ms = now_ms;
    }
    shoot_control.status.friction_ready =
        (uint32_t) (now_ms - shoot_control.status.friction_ready_since_ms) >= SHOOT_FRICTION_READY_CONFIRM_MS;
}

/* 2026-12-16 三轮转速迟滞检测负载事件；即使保持关闭，也发布次数、时刻和输出轴角度。 */
static void shoot_feeder_load_event_update(bool enabled, uint32_t now_ms)
{
    shoot_control.status.load_event = false;
    if (!enabled)
    {
        shoot_control.status.load_armed = false;
        return;
    }

    const float average = shoot_control.measure.friction_average_rpm;
    if (average >= SHOOT_FRICTION_RPM * (1.0f - SHOOT_LOAD_REARM_RATIO))
    {
        shoot_control.status.load_armed = true;
    }
    else if (shoot_control.status.load_armed &&
             average <= SHOOT_FRICTION_RPM * (1.0f - SHOOT_LOAD_DIP_RATIO))
    {
        shoot_control.status.load_armed = false;
        shoot_control.status.load_event = true;
        ++shoot_control.status.load_count;
        shoot_control.status.last_load_ms = now_ms;
        shoot_control.measure.last_load_angle_deg = shoot_control.measure.feeder_angle_deg;
        /* 2026-12-19 记录弹丸通过摩擦轮的负载事件及相对开火指令/拨弹起动的延迟。 */
        shoot_timing.load_event_ms = now_ms;
        if (shoot_timing.trigger_valid && !shoot_timing.load_valid)
        {
            shoot_timing.load_valid = true;
            shoot_timing.trigger_to_load_ms = now_ms - shoot_timing.trigger_ms;
            if (shoot_timing.fire_cmd_valid)
            {
                shoot_timing.fire_to_load_ms = now_ms - shoot_timing.fire_cmd_ms;
            }
        }
    }
}

/* 2026-12-16 推进空闲、运行和松手后保持；许可与来源变化优先取消，启动当拍不消费旧事件。 */
static void shoot_feeder_cycle_state_update(const ShootRequest *request, bool load_event,
                                            bool jam_recovering, uint32_t now_ms)
{
    const bool source_changed = shoot_control.status.feeder_state != SHOOT_FEEDER_IDLE &&
        (request->source != feeder_cycle.source || request->remote_source != feeder_cycle.remote_source ||
         request->vehicle_mode != feeder_cycle.vehicle_mode);
    if (!shoot_control.status.run_permit || source_changed ||
        (jam_recovering && !shoot_control.status.trigger))
    {
        shoot_control.status.feeder_state = SHOOT_FEEDER_IDLE;
        feeder_cycle.load_seen = false;
        return;
    }

    if (shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE)
    {
        if (shoot_control.status.trigger)
        {
            feeder_cycle.source = request->source;
            feeder_cycle.remote_source = request->remote_source;
            feeder_cycle.vehicle_mode = request->vehicle_mode;
            feeder_cycle.load_seen = false;
            shoot_control.status.feeder_state = SHOOT_FEEDER_RUN;
        }
        return;
    }

    if (load_event)
    {
        feeder_cycle.load_seen = true;
        feeder_cycle.last_load_ms = now_ms;
    }
    if (shoot_control.status.trigger)
    {
        if (shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD)
        {
            feeder_cycle.load_seen = false;
        }
        shoot_control.status.feeder_state = SHOOT_FEEDER_RUN;
        return;
    }

    /* 2026-12-19 保持窗口内负载事件只记录，不提前结束窗口；由 65 ms 超时或下一次新 ID 控制。 */
    if (!shoot_feeder_hold_enabled)
    {
        shoot_control.status.feeder_state = SHOOT_FEEDER_IDLE;
        return;
    }
    if (shoot_control.status.feeder_state == SHOOT_FEEDER_RUN)
    {
        shoot_control.status.feeder_state = SHOOT_FEEDER_HOLD;
        feeder_cycle.hold_since_ms = now_ms;
    }
    if ((uint32_t) (now_ms - feeder_cycle.hold_since_ms) >= SHOOT_FEEDER_HOLD_TIMEOUT_MS)
    {
        shoot_control.status.feeder_state = SHOOT_FEEDER_IDLE;
    }
}

/* 2026-12-18 检查 fire_req_id 是否在近期去重窗口内已接受过。 */
static bool shoot_fire_id_seen(uint16_t id, uint32_t now_ms)
{
    for (unsigned i = 0; i < SHOOT_FIRE_HISTORY_SIZE; ++i)
    {
        if (fire_id_state.history[i].valid &&
            fire_id_state.history[i].id == id &&
            (uint32_t) (now_ms - fire_id_state.history[i].seen_ms) < SHOOT_FIRE_DEDUP_WINDOW_MS)
        {
            return true;
        }
    }
    return false;
}

/* 2026-12-18 记录已接受的 fire_req_id，环形覆盖最旧槽位。 */
static void shoot_fire_id_record(uint16_t id, uint32_t now_ms)
{
    unsigned slot = fire_id_state.next_slot % SHOOT_FIRE_HISTORY_SIZE;
    for (unsigned i = 0; i < SHOOT_FIRE_HISTORY_SIZE; ++i)
    {
        const unsigned candidate = (fire_id_state.next_slot + i) % SHOOT_FIRE_HISTORY_SIZE;
        if (!fire_id_state.history[candidate].valid ||
            (uint32_t) (now_ms - fire_id_state.history[candidate].seen_ms) >= SHOOT_FIRE_DEDUP_WINDOW_MS)
        {
            slot = candidate;
            break;
        }
    }
    fire_id_state.history[slot].id = id;
    fire_id_state.history[slot].seen_ms = now_ms;
    fire_id_state.history[slot].valid = true;
    fire_id_state.next_slot = (uint8_t) ((slot + 1U) % SHOOT_FIRE_HISTORY_SIZE);
}

/* 2026-12-19 开始一次新拨弹的计时；由 v2 新 ID 接受或 v1/手动上升沿调用。 */
static void shoot_timing_reset_shot(void)
{
    shoot_timing.trigger_valid = false;
    shoot_timing.complete_valid = false;
    shoot_timing.load_valid = false;
    shoot_timing.trigger_ms = 0U;
    shoot_timing.feeder_complete_ms = 0U;
    shoot_timing.load_event_ms = 0U;
    shoot_timing.fire_to_trigger_ms = 0U;
    shoot_timing.trigger_to_complete_ms = 0U;
    shoot_timing.trigger_to_load_ms = 0U;
    shoot_timing.fire_to_load_ms = 0U;
}

/* 2026-12-19 v2 单发去重：同一 ID 只接受一次；主机 fire=1 即使因扳机未按/互锁被拒绝也回报 ack。 */
static bool shoot_fire_id_process(const ShootRequest *request, bool run_permit, uint32_t now_ms)
{
    if (!request->fire_req_id_valid || !request->host_fire_request)
    {
        return false;
    }
    const uint16_t id = request->fire_req_id;
    if (!shoot_timing.fire_cmd_valid || shoot_timing.fire_req_id != id ||
        (uint32_t) (now_ms - shoot_timing.fire_cmd_ms) > SHOOT_FIRE_DEDUP_WINDOW_MS)
    {
        shoot_timing.fire_req_id = id;
        shoot_timing.fire_cmd_valid = true;
        shoot_timing.fire_cmd_ms = now_ms;
    }
    shoot_control.status.last_fire_ack_id = id;
    if (!request->fire_request)
    {
        return false;
    }
    if (shoot_fire_id_seen(id, now_ms))
    {
        return false;
    }
    if (!run_permit)
    {
        return false;
    }
    shoot_timing_reset_shot();
    shoot_timing.trigger_valid = true;
    shoot_timing.trigger_ms = now_ms;
    shoot_timing.fire_to_trigger_ms = now_ms - shoot_timing.fire_cmd_ms;
    shoot_fire_id_record(id, now_ms);
    return true;
}

/* 2026-12-18 按拨弹输出轴累计单向 45° 判断完成一次拨弹动作并累加发弹计数。 */
static void shoot_feeder_shot_count_update(bool counting, uint32_t now_ms)
{
    const float angle_deg = shoot_control.measure.feeder_angle_deg;
    if (!counting || !shoot_control.measure.online[SHOOT_FEEDER] || !isfinite(angle_deg))
    {
        fire_id_state.angle_valid = false;
        fire_id_state.feeder_angle_accum_deg = 0.0f;
        return;
    }
    if (!fire_id_state.angle_valid)
    {
        fire_id_state.last_feeder_angle_deg = angle_deg;
        fire_id_state.angle_valid = true;
        return;
    }
    const float delta = remainderf(angle_deg - fire_id_state.last_feeder_angle_deg, 360.0f);
    fire_id_state.last_feeder_angle_deg = angle_deg;
    if (delta > 0.0f)
    {
        fire_id_state.feeder_angle_accum_deg += delta;
        while (fire_id_state.feeder_angle_accum_deg >= SHOOT_FEEDER_POCKET_ANGLE_DEG)
        {
            fire_id_state.feeder_angle_accum_deg -= SHOOT_FEEDER_POCKET_ANGLE_DEG;
            ++shoot_control.status.shots_fired_count;
            if (!shoot_timing.complete_valid)
            {
                shoot_timing.feeder_complete_ms = now_ms;
                shoot_timing.complete_valid = true;
                if (shoot_timing.trigger_valid)
                {
                    shoot_timing.trigger_to_complete_ms = now_ms - shoot_timing.trigger_ms;
                }
            }
        }
    }
}

/* 2026-11-27 更新拨弹反馈、拨轮触发目标和速度环电流。 */
static void shoot_feeder_update(const ShootRequest *request, const ShootFeedback *feedback, uint32_t now_ms)
{
    const float measured_rpm = shoot_control.measure.feeder_rpm;
    const bool active = request->enabled && shoot_control.measure.online[SHOOT_FEEDER];

    const float requested_rpm = shoot_feeder_rate_hz * SHOOT_FEEDER_RPM_PER_HZ;
    const bool rate_valid = isfinite(requested_rpm) && requested_rpm > 0.0f;
    const bool jam_recovering = shoot_feeder_jam.status.state != FEEDER_JAM_IDLE &&
        shoot_feeder_jam.status.state != FEEDER_JAM_FORWARD;
    shoot_control.status.run_permit = active && request->run_permit && rate_valid &&
        feedback->friction_online &&
        (request->source != SHOOT_SOURCE_VISION || shoot_control.status.friction_ready);
    if (request->fire_req_id_valid)
    {
        /* v2：只在首次接受新 fire_req_id 的本周期产生拨弹触发脉冲。 */
        shoot_control.status.trigger = shoot_fire_id_process(request, shoot_control.status.run_permit, now_ms);
    }
    else
    {
        shoot_control.status.trigger = request->fire_request && shoot_control.status.run_permit;
    }
    /* 2026-12-19 v1/手动电平触发也记录拨弹启动时刻，便于无 v2 ID 时测延迟。 */
    if (!request->fire_req_id_valid && shoot_control.status.trigger && !shoot_trigger_prev)
    {
        shoot_timing.fire_req_id = 0U;
        shoot_timing.fire_cmd_valid = false;
        shoot_timing.fire_cmd_ms = 0U;
        shoot_timing_reset_shot();
        shoot_timing.trigger_valid = true;
        shoot_timing.trigger_ms = now_ms;
    }
    shoot_trigger_prev = shoot_control.status.trigger;
    const bool load_event = shoot_control.status.load_event && !jam_recovering &&
        shoot_control.measure.feeder_rpm * shoot_direction[SHOOT_FEEDER] > 0.0f;
    shoot_feeder_cycle_state_update(request, load_event, jam_recovering, now_ms);
    const float feeder_request = shoot_control.status.feeder_state != SHOOT_FEEDER_IDLE ? requested_rpm : 0.0f;
    const float previous_target_rpm = shoot_control.target.feeder_rpm;
    float target_rpm = feeder_jam_update(&shoot_feeder_jam, feeder_request,
        measured_rpm * shoot_direction[SHOOT_FEEDER],
        feedback->feeder_current,
        shoot_control.measure.feeder_angle_deg, now_ms);
    /* 保持期间刚进入解卡，也在本周期撤销保持，不等待下一拍或保持超时。 */
    if (shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD &&
        shoot_feeder_jam.status.state != FEEDER_JAM_FORWARD)
    {
        shoot_control.status.feeder_state = SHOOT_FEEDER_IDLE;
        target_rpm = feeder_jam_update(&shoot_feeder_jam, 0.0f,
            measured_rpm * shoot_direction[SHOOT_FEEDER], feedback->feeder_current,
            shoot_control.measure.feeder_angle_deg, now_ms);
    }
    shoot_control.target.feeder_rpm = target_rpm;
    shoot_control.target.feeder_rate_hz = target_rpm / SHOOT_FEEDER_RPM_PER_HZ;
    shoot_control.status.feeder_ready = shoot_control.measure.online[SHOOT_FEEDER] && !jam_recovering;
    shoot_feeder_shot_count_update(shoot_control.status.run_permit &&
        shoot_control.status.feeder_state != SHOOT_FEEDER_IDLE, now_ms);

    if (!active)
    {
        PID_Reset(&shoot_control.speed_pid[SHOOT_FEEDER]);
        shoot_control.output.send_value[SHOOT_FEEDER] = 0;
        return;
    }

    /* 2026-12-02 指令换向、起停时清理 PID；进入实际退弹阶段保持同向积分。 */
    if ((previous_target_rpm > 0.0f) != (target_rpm > 0.0f) ||
        (previous_target_rpm < 0.0f) != (target_rpm < 0.0f))
    {
        PID_Reset(&shoot_control.speed_pid[SHOOT_FEEDER]);
    }
    const float output = PID_Calculate(&shoot_control.speed_pid[SHOOT_FEEDER],
        target_rpm * shoot_direction[SHOOT_FEEDER], measured_rpm);
    /* 2026-12-08 退弹及退弹后制动限流 5000；恢复正转和正常拨弹沿用 10000。 */
    const bool retreating = shoot_feeder_jam.status.state == FEEDER_JAM_REVERSING ||
        shoot_feeder_jam.status.state == FEEDER_JAM_REVERSE || shoot_feeder_jam.status.state == FEEDER_JAM_BRAKING;
    const float current_limit = retreating ? 5000.0f : 10000.0f;
    shoot_control.output.send_value[SHOOT_FEEDER] = isfinite(output) ?
        (int16_t) clamp_float(output, -current_limit, current_limit) : 0;
}

/* 2026-12-16 使用控制层快照更新反馈、负载检测、拨弹状态与输出；保持开关默认关闭。 */
void shoot_control_update(const ShootRequest *request, uint32_t now_ms)
{
    shoot_control.status.enabled = request->enabled;
    shoot_control.status.source = request->source;
    shoot_control.status.fire_request = request->fire_request;
    shoot_control.status.operator_authorized = request->operator_authorized;
    const ShootFeedback feedback = shoot_measure_update(now_ms);
    shoot_friction_update(request->enabled);
    shoot_friction_ready_update(request->enabled && request->source == SHOOT_SOURCE_VISION, &feedback, now_ms);
    const bool jam_recovering = shoot_feeder_jam.status.state != FEEDER_JAM_IDLE &&
        shoot_feeder_jam.status.state != FEEDER_JAM_FORWARD;
    shoot_feeder_load_event_update(request->enabled && feedback.friction_online && !jam_recovering, now_ms);
    shoot_feeder_update(request, &feedback, now_ms);
}
