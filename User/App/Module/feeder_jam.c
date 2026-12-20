#include "feeder_jam.h"

#include <math.h>
#include <string.h>

/* 2026-12-02 高负载初值待实测：换向与退弹分别计时，电流单位为协议原始值。 */
#define FEEDER_JAM_SETTLE_MS          10U
#define FEEDER_JAM_FORWARD_CONFIRM_MS 100U
#define FEEDER_JAM_REVERSE_CONFIRM_MS 40U
#define FEEDER_JAM_CURRENT_THRESHOLD  9000.0f
#define FEEDER_JAM_REVERSE_CURRENT_THRESHOLD 4500.0f /* 反转指令限幅为 5000。 */
#define FEEDER_JAM_FORWARD_PROGRESS_DEG 2.0f
#define FEEDER_JAM_DIRECTION_RPM      30.0f
#define FEEDER_JAM_DIRECTION_TIMEOUT_MS 120U
#define FEEDER_JAM_LOW_SPEED_RATIO    0.15f
#define FEEDER_JAM_REVERSE_RPM        5000.0f
#define FEEDER_JAM_RETREAT_DEG        (360.0f / 8.0f / 2.0f) /* 半个弹位：22.5°。 */
#define FEEDER_JAM_REVERSE_DECEL_RPM_S 80000.0f /* 退弹末端减速度初值，待带弹验证。 */
#define FEEDER_JAM_ROTOR_RPM_PER_DEG_S 6.0f /* 36:1 减速：输出轴 1°/s 对应转子 6 RPM。 */
#define FEEDER_JAM_RESUME_RPM         150.0f /* 实测低于此转速即可恢复，不增加固定等待。 */
#define FEEDER_JAM_RECOVER_RPM_MS     108.0f /* 约 50 ms 恢复至 5400 RPM。 */
#define FEEDER_JAM_REVERSE_TIMEOUT_MS 180U
#define FEEDER_JAM_RECOVERY_MS        100U

/* 2026-12-01 初始化独立拨弹卡弹状态，不依赖电机驱动或 PID。 */
void feeder_jam_init(FeederJam *jam)
{
    memset(jam, 0, sizeof(*jam));
}

/* 2026-12-02 切换阶段并重新计时，清理低速窗口和正向位移累计。 */
static void feeder_jam_enter(FeederJam *jam, FeederJamState state, uint32_t now_ms)
{
    jam->status.state = state;
    jam->status.state_since_ms = now_ms;
    jam->status.block_timing = false;
    jam->status.blocked_ms = 0U;
    jam->status.recovery_timing = false;
    jam->measure.forward_progress_deg = 0.0f;
}

/* 2026-12-02 根据有方向的转速、负载和输出轴位移检测堵转；RPM 为每分钟转数。 */
float feeder_jam_update(FeederJam *jam, float requested_rpm, float measured_rpm,
    float measured_current, float output_angle_deg, uint32_t now_ms)
{
    jam->measure.rpm = measured_rpm;
    jam->measure.current_raw = measured_current;
    float step_deg = output_angle_deg - jam->measure.last_angle_deg;
    if (step_deg > 180.0f) step_deg -= 360.0f;
    if (step_deg < -180.0f) step_deg += 360.0f;
    jam->measure.last_angle_deg = output_angle_deg;
    if (!isfinite(requested_rpm) || requested_rpm <= 0.0f)
    {
        feeder_jam_enter(jam, FEEDER_JAM_IDLE, now_ms);
        jam->status.consecutive_reversals = 0U;
        jam->status.repeated_jam = false;
        jam->measure.retreat_deg = 0.0f;
        return 0.0f;
    }
    if (jam->status.state == FEEDER_JAM_IDLE)
    {
        feeder_jam_enter(jam, FEEDER_JAM_FORWARD, now_ms);
        step_deg = 0.0f;
    }

    /* 2026-12-08 退弹后先制动至低速，再按实际经过时间恢复正转目标。 */
    if (jam->status.state == FEEDER_JAM_BRAKING)
    {
        jam->measure.retreat_deg -= step_deg;
        if (fabsf(measured_rpm) <= FEEDER_JAM_RESUME_RPM)
        {
            feeder_jam_enter(jam, FEEDER_JAM_RECOVERING, now_ms);
        }
        return 0.0f;
    }
    if (jam->status.state == FEEDER_JAM_RECOVERING)
    {
        const float ramp_rpm = (float) (uint32_t) (now_ms - jam->status.state_since_ms) * FEEDER_JAM_RECOVER_RPM_MS;
        const float target_rpm = fminf(requested_rpm, ramp_rpm);
        if (target_rpm >= requested_rpm)
        {
            feeder_jam_enter(jam, FEEDER_JAM_FORWARD, now_ms);
        }
        return target_rpm;
    }

    const float reverse_rpm = fminf(requested_rpm, FEEDER_JAM_REVERSE_RPM);
    const float active_rpm = jam->status.state == FEEDER_JAM_FORWARD ? requested_rpm : reverse_rpm;
    const bool reversing = jam->status.state == FEEDER_JAM_REVERSE;
    const float directed_rpm = reversing ? -measured_rpm : measured_rpm;
    const float current_threshold = reversing ? FEEDER_JAM_REVERSE_CURRENT_THRESHOLD : FEEDER_JAM_CURRENT_THRESHOLD;
    const bool blocked = directed_rpm < active_rpm * FEEDER_JAM_LOW_SPEED_RATIO &&
        fabsf(measured_current) >= current_threshold;
    if (jam->status.state != FEEDER_JAM_REVERSING &&
        (uint32_t) (now_ms - jam->status.state_since_ms) >= FEEDER_JAM_SETTLE_MS && blocked)
    {
        if (!jam->status.block_timing)
        {
            jam->status.block_timing = true;
            jam->status.blocked_since_ms = now_ms;
            jam->measure.forward_progress_deg = 0.0f;
        }
        else if (!reversing)
        {
            jam->measure.forward_progress_deg += step_deg;
            if (jam->measure.forward_progress_deg >= FEEDER_JAM_FORWARD_PROGRESS_DEG)
            {
                jam->status.blocked_since_ms = now_ms;
                jam->measure.forward_progress_deg = 0.0f;
            }
        }
        jam->status.blocked_ms = (uint32_t) (now_ms - jam->status.blocked_since_ms);
    }
    else
    {
        jam->status.block_timing = false;
        jam->status.blocked_ms = 0U;
        jam->measure.forward_progress_deg = 0.0f;
    }
    const uint32_t confirm_ms = reversing ? FEEDER_JAM_REVERSE_CONFIRM_MS : FEEDER_JAM_FORWARD_CONFIRM_MS;
    const bool confirmed = jam->status.block_timing && jam->status.blocked_ms >= confirm_ms;

    if (jam->status.state == FEEDER_JAM_FORWARD)
    {
        if (confirmed)
        {
            jam->status.last_reason = FEEDER_JAM_FORWARD_BLOCKED;
            jam->measure.reverse_start_deg = output_angle_deg;
            jam->measure.retreat_deg = 0.0f;
            ++jam->status.consecutive_reversals;
            jam->status.repeated_jam = jam->status.consecutive_reversals >= 4U;
            feeder_jam_enter(jam, FEEDER_JAM_REVERSING, now_ms);
        }
        else if (measured_rpm >= requested_rpm * 0.8f)
        {
            if (!jam->status.recovery_timing)
            {
                jam->status.recovery_timing = true;
                jam->status.recovered_since_ms = now_ms;
            }
            if ((uint32_t) (now_ms - jam->status.recovered_since_ms) >= FEEDER_JAM_RECOVERY_MS)
            {
                jam->status.consecutive_reversals = 0U;
                jam->status.repeated_jam = false;
            }
        }
        else
        {
            jam->status.recovery_timing = false;
        }
    }
    else
    {
        jam->measure.retreat_deg -= step_deg;
        const bool changing_direction = jam->status.state == FEEDER_JAM_REVERSING;
        const bool done = jam->measure.retreat_deg >= FEEDER_JAM_RETREAT_DEG;
        const uint32_t timeout_ms = changing_direction ? FEEDER_JAM_DIRECTION_TIMEOUT_MS : FEEDER_JAM_REVERSE_TIMEOUT_MS;
        const bool timeout = (uint32_t) (now_ms - jam->status.state_since_ms) >= timeout_ms;
        if (done || confirmed || timeout)
        {
            jam->status.last_reason = done ? FEEDER_JAM_RETREAT_DONE :
                (confirmed ? FEEDER_JAM_REVERSE_BLOCKED :
                    (changing_direction ? FEEDER_JAM_DIRECTION_TIMEOUT : FEEDER_JAM_REVERSE_TIMEOUT));
            feeder_jam_enter(jam, FEEDER_JAM_BRAKING, now_ms);
        }
        else if (changing_direction && measured_rpm <= -fminf(reverse_rpm, FEEDER_JAM_DIRECTION_RPM))
        {
            feeder_jam_enter(jam, FEEDER_JAM_REVERSE, now_ms);
        }
    }
    /* 2026-12-08 按剩余退弹角度限制反转速度，v²=2as，减小退够角度时的残余速度。 */
    if (jam->status.state == FEEDER_JAM_FORWARD)
    {
        return requested_rpm;
    }
    if (jam->status.state == FEEDER_JAM_BRAKING)
    {
        return 0.0f;
    }
    const float remaining_deg = fmaxf(0.0f, FEEDER_JAM_RETREAT_DEG - jam->measure.retreat_deg);
    const float end_speed_rpm = sqrtf(2.0f * FEEDER_JAM_ROTOR_RPM_PER_DEG_S *
                                     FEEDER_JAM_REVERSE_DECEL_RPM_S * remaining_deg);
    return -fminf(reverse_rpm, end_speed_rpm);
}
