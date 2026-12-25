#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "shoot_control.h"

DJI_Motor_Info_Typedef Shoot_Friction_Motor[SHOOT_FRICTION_MOTOR_NUM];
DJI_Motor_Info_Typedef Shoot_Feeder_Motor;
uint32_t test_primask;

/* 2026-11-23 测试用反馈：只写速度、时刻和初始化标志。 */
static void set_feedback(unsigned index, int16_t rpm, uint32_t updated_ms)
{
    DJI_Motor_Info_Typedef *motor = index == (unsigned) SHOOT_FEEDER ? &Shoot_Feeder_Motor
                                                                     : &Shoot_Friction_Motor[index];
    motor->Data.Velocity = rpm;
    motor->Data.last_update_ms = updated_ms;
    motor->Data.Initlized = true;
}

static void set_all_online(uint32_t updated_ms)
{
    for (unsigned i = 0; i < C610_MOTOR_NUM; ++i)
    {
        set_feedback(i, 0, updated_ms);
    }
}

static void check_zero(void)
{
    for (unsigned i = 0; i < C610_MOTOR_NUM; ++i)
    {
        assert(shoot_control.output.send_value[i] == 0);
    }
}

/* 2026-12-16 为既有回归用例构造控制层快照；实际控制层映射由 test_control 单独覆盖。 */
static void test_shoot_input(VehicleMode mode, const Remote_Info_Typedef *remote,
                             bool vision_active, bool vision_fire, bool friction_enabled, uint32_t now_ms)
{
    const bool manual = !vision_active && remote != NULL && remote->rc.s[1] != VEHICLE_SWITCH_DOWN &&
        (mode == VEHICLE_FOLLOW_EXTENDED || mode == VEHICLE_FOLLOW_FOLDED ||
         mode == VEHICLE_SPIN_EXTENDED || mode == VEHICLE_STATIONARY_EXTENDED);
    const bool enabled = friction_enabled && mode != VEHICLE_OFF && (vision_active || manual);
    const bool pressed = remote != NULL && remote->rc.ch[4] >= 66;
    const bool online = remote != NULL && !remote->rc_lost;
    const ShootRequest request = {
        .vehicle_mode = mode,
        .remote_source = CONTROL_REMOTE_SOURCE_DR16,
        .source = !enabled ? SHOOT_SOURCE_NONE : (vision_active ? SHOOT_SOURCE_VISION : SHOOT_SOURCE_MANUAL),
        .enabled = enabled,
        .operator_authorized = online && mode != VEHICLE_OFF && pressed,
        .fire_request = pressed && (!vision_active || vision_fire),
        .run_permit = enabled && online,
    };
    shoot_control_update(&request, now_ms);
}

/* 2026-12-08 手动发射用例统一按未进入自瞄处理。 */
static void shoot_update(VehicleMode vehicle_mode, const Remote_Info_Typedef *remote, uint32_t now_ms)
{
    test_shoot_input(vehicle_mode, remote, false, false, true, now_ms);
}

/* 2026-12-16 同步注入带方向的轮速和拨弹反馈；输出轴角沿用 motor.c 的减速及回绕换算。 */
static void test_cycle_feedback(uint32_t now_ms, int16_t friction_rpm, int16_t feeder_rpm)
{
    for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
        set_feedback(i, friction_rpm, now_ms);
    set_feedback(SHOOT_FEEDER, feeder_rpm, now_ms);
    Shoot_Feeder_Motor.Data.Current = 0;
}

/* 2026-12-16 为状态机测试建立干净的控制请求，不依赖遥控映射。 */
static ShootRequest test_cycle_init(bool hold_enabled)
{
    shoot_control_init();
    memset(Shoot_Friction_Motor, 0, sizeof(Shoot_Friction_Motor));
    memset(&Shoot_Feeder_Motor, 0, sizeof(Shoot_Feeder_Motor));
    shoot_feeder_rate_hz = 10.0f;
    shoot_feeder_hold_enabled = hold_enabled;
    return (ShootRequest) {
        .vehicle_mode = VEHICLE_FOLLOW_EXTENDED,
        .remote_source = CONTROL_REMOTE_SOURCE_DR16,
        .source = SHOOT_SOURCE_MANUAL,
        .enabled = true,
        .operator_authorized = true,
        .fire_request = true,
        .run_permit = true,
    };
}

/* 2026-12-16 验证默认只观察、迟滞单次计数、停拨弹后的负载记录及离线复位。 */
static void test_load_observation(void)
{
    ShootRequest request = test_cycle_init(false);
    assert(!shoot_feeder_hold_enabled);
    test_cycle_feedback(1000U, 7000, -2700);
    shoot_control_update(&request, 1000U);
    assert(shoot_control.status.load_armed);
    Shoot_Feeder_Motor.Data.Angle = -22.5f;
    test_cycle_feedback(1001U, 6600, -2700);
    shoot_control_update(&request, 1001U);
    assert(shoot_control.status.load_event && shoot_control.status.load_count == 1U);
    assert(shoot_control.status.last_load_ms == 1001U);
    assert(shoot_control.measure.last_load_angle_deg == 22.5f);
    /* 2026-12-19 非 v2 触发上升沿 1000 ms，负载事件 1001 ms，延迟可被记录。 */
    assert(shoot_timing.trigger_valid && shoot_timing.load_valid);
    assert(shoot_timing.trigger_ms == 1000U && shoot_timing.load_event_ms == 1001U);
    assert(shoot_timing.trigger_to_load_ms == 1U);
    test_cycle_feedback(1002U, 6600, -2700);
    shoot_control_update(&request, 1002U);
    assert(!shoot_control.status.load_event && shoot_control.status.load_count == 1U);
    test_cycle_feedback(1003U, 7000, -2700);
    shoot_control_update(&request, 1003U);
    request.fire_request = false;
    test_cycle_feedback(1004U, 7000, -2700);
    shoot_control_update(&request, 1004U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);
    assert(shoot_control.target.feeder_rpm == 0.0f);
    test_cycle_feedback(1005U, 6600, 0);
    shoot_control_update(&request, 1005U);
    assert(shoot_control.status.load_count == 2U);
    assert(shoot_control.target.feeder_rpm == 0.0f);
    Shoot_Friction_Motor[0].Data.last_update_ms = 0U;
    shoot_control_update(&request, 1006U);
    assert(!shoot_control.status.load_armed && !shoot_control.status.load_event);
    test_cycle_feedback(1007U, 6600, 0);
    shoot_control_update(&request, 1007U);
    assert(shoot_control.status.load_count == 2U);
}

/* 2026-12-16 验证 RUN/HOLD/IDLE、启动当拍旧事件隔离、近期事件及再次按下后的计时。 */
static void test_feeder_hold_cycle(void)
{
    ShootRequest request = test_cycle_init(true);
    test_cycle_feedback(2000U, 7000, -2700);
    shoot_control_update(&request, 2000U);
    request.fire_request = false;
    test_cycle_feedback(2001U, 7000, -2700);
    shoot_control_update(&request, 2001U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD && !shoot_control.status.trigger);
    assert(shoot_control.target.feeder_rpm == 2700.0f);
    test_cycle_feedback(2002U, 6600, -2700);
    shoot_control_update(&request, 2002U);
    assert(shoot_control.status.load_event);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD);
    assert(shoot_control.target.feeder_rpm == 2700.0f);
    test_cycle_feedback(2010U, 7000, 0);
    shoot_control_update(&request, 2010U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD);
    request.fire_request = true;
    test_cycle_feedback(2011U, 6600, -2700);
    shoot_control_update(&request, 2011U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_RUN);
    request.fire_request = false;
    test_cycle_feedback(2012U, 6600, -2700);
    shoot_control_update(&request, 2012U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD);
    request.fire_request = true;
    test_cycle_feedback(2013U, 6600, -2700);
    shoot_control_update(&request, 2013U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_RUN);
    request.fire_request = false;
    test_cycle_feedback(2014U, 6600, -2700);
    shoot_control_update(&request, 2014U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD);
    /* 65ms 保持窗口：64ms 仍在保持，65ms 后回空闲。 */
    test_cycle_feedback(2078U, 7000, 0);
    shoot_control_update(&request, 2078U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD);
    test_cycle_feedback(2079U, 7000, 0);
    shoot_control_update(&request, 2079U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);
    request.fire_request = true;
    test_cycle_feedback(2500U, 7000, -2700);
    shoot_control_update(&request, 2500U);
    test_cycle_feedback(2501U, 6600, -2700);
    shoot_control_update(&request, 2501U);
    request.fire_request = false;
    test_cycle_feedback(2502U, 7000, -2700);
    shoot_control_update(&request, 2502U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD);
    assert(shoot_control.target.feeder_rpm == 2700.0f);
}

/* 2026-12-16 各失效条件都优先于保持，来源变化后本周期不能被有效请求重新启动。 */
static void test_feeder_hold_cancel(void)
{
    for (unsigned scenario = 0; scenario < 11U; ++scenario)
    {
        ShootRequest request = test_cycle_init(true);
        request.source = SHOOT_SOURCE_VISION;
        test_cycle_feedback(3000U, 7000, -2700);
        shoot_control_update(&request, 3000U);
        test_cycle_feedback(3050U, 7000, -2700);
        shoot_control_update(&request, 3050U);
        request.fire_request = false;
        test_cycle_feedback(3051U, 7000, -2700);
        shoot_control_update(&request, 3051U);
        assert(shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD);
        test_cycle_feedback(3052U, 7000, -2700);
        switch (scenario)
        {
            case 0: request.run_permit = false; request.fire_request = true; break;
            case 1: request.source = SHOOT_SOURCE_MANUAL; request.fire_request = true; break;
            case 2: request.remote_source = CONTROL_REMOTE_SOURCE_VT13; request.fire_request = true; break;
            case 3: request.vehicle_mode = VEHICLE_FOLLOW_FOLDED; request.fire_request = true; break;
            case 4: shoot_feeder_rate_hz = 0.0f; request.fire_request = true; break;
            case 5: shoot_feeder_rate_hz = NAN; request.fire_request = true; break;
            case 6: Shoot_Friction_Motor[0].Data.last_update_ms = 0U; break;
            case 7: Shoot_Feeder_Motor.Data.last_update_ms = 0U; break;
            case 8: request.enabled = false; break;
            case 9: shoot_feeder_hold_enabled = false; break;
            case 10: shoot_feeder_jam.status.state = FEEDER_JAM_REVERSE; break;
        }
        shoot_control_update(&request, 3052U);
        assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);
        assert(shoot_control.target.feeder_rpm == 0.0f);
    }
}

/* 2026-12-16 保持超时使用无符号差值；保持中刚发生堵转也在同周期取消。 */
static void test_feeder_hold_wrap_and_jam(void)
{
    ShootRequest request = test_cycle_init(true);
    test_cycle_feedback(UINT32_MAX - 20U, 7000, -2700);
    shoot_control_update(&request, UINT32_MAX - 20U);
    request.fire_request = false;
    test_cycle_feedback(UINT32_MAX - 10U, 7000, 0);
    shoot_control_update(&request, UINT32_MAX - 10U);
    test_cycle_feedback(53U, 7000, 0);
    shoot_control_update(&request, 53U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD);
    test_cycle_feedback(54U, 7000, 0);
    shoot_control_update(&request, 54U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);

    request = test_cycle_init(true);
    const uint32_t times[] = { 4000U, 4010U, 4109U, 4110U };
    for (unsigned i = 0; i < 4U; ++i)
    {
        test_cycle_feedback(times[i], 7000, 0);
        Shoot_Feeder_Motor.Data.Current = -9000;
        request.fire_request = i != 3U;
        shoot_control_update(&request, times[i]);
    }
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);
    assert(shoot_feeder_jam.status.state == FEEDER_JAM_IDLE);
    assert(shoot_control.target.feeder_rpm == 0.0f);
}

/* 2026-12-18 验证 v2 fire_req_id 严格单发去重、保持窗不被重复帧续期及拨弹角度计数。 */
static void test_fire_id_dedup(void)
{
    ShootRequest request = test_cycle_init(true);
    request.fire_req_id_valid = true;
    request.host_fire_request = true;
    request.fire_req_id = 1U;
    test_cycle_feedback(6000U, 7000, -2700);
    Shoot_Feeder_Motor.Data.Angle = 0.0f;
    shoot_control_update(&request, 6000U);
    assert(shoot_control.status.trigger);
    assert(shoot_control.status.last_fire_ack_id == 1U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_RUN);
    assert(shoot_timing.fire_cmd_valid && shoot_timing.trigger_valid);
    assert(shoot_timing.fire_req_id == 1U && shoot_timing.fire_cmd_ms == 6000U);
    assert(shoot_timing.trigger_ms == 6000U && shoot_timing.fire_to_trigger_ms == 0U);
    test_cycle_feedback(6001U, 7000, -2700);
    Shoot_Feeder_Motor.Data.Angle = -22.5f;
    shoot_control_update(&request, 6001U);
    assert(!shoot_control.status.trigger);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_HOLD);
    test_cycle_feedback(6002U, 7000, -2700);
    Shoot_Feeder_Motor.Data.Angle = -45.0f;
    shoot_control_update(&request, 6002U);
    assert(shoot_control.status.shots_fired_count == 1U);
    assert(shoot_control.status.feeder_ready);
    assert(shoot_timing.complete_valid && shoot_timing.feeder_complete_ms == 6002U);
    assert(shoot_timing.trigger_to_complete_ms == 2U);

    /* 单槽到 45° 即停（6002ms 已完成），同一 fire_req_id 一直重复也不再次触发；新 ID 才可再次拨弹。 */
    test_cycle_feedback(6065U, 7000, 0);
    shoot_control_update(&request, 6065U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);
    assert(!shoot_control.status.trigger);
    test_cycle_feedback(6066U, 7000, 0);
    shoot_control_update(&request, 6066U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);
    assert(shoot_control.target.feeder_rpm == 0.0f);
    test_cycle_feedback(6070U, 7000, -2700);
    request.fire_req_id = 2U;
    shoot_control_update(&request, 6070U);
    assert(shoot_control.status.trigger && shoot_control.status.last_fire_ack_id == 2U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_RUN);

    /* 已接受过的旧 ID 在去重窗口内再次到达不能触发。 */
    test_cycle_feedback(6071U, 7000, -2700);
    request.fire_req_id = 1U;
    shoot_control_update(&request, 6071U);
    assert(!shoot_control.status.trigger);

    /* 2026-12-19 遥控器扳机未按：不拨弹但 last_fire_ack_id 仍回报；条件满足后同 ID 可接受。 */
    request = test_cycle_init(true);
    request.fire_req_id_valid = true;
    request.host_fire_request = true;
    request.fire_request = false;
    request.operator_authorized = false; /* 扳机未按：授权为假。 */
    request.fire_req_id = 3U;
    test_cycle_feedback(7000U, 7000, -2700);
    shoot_control_update(&request, 7000U);
    assert(shoot_control.status.last_fire_ack_id == 3U);
    assert(!shoot_control.status.trigger);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);
    assert(shoot_control.status.pending_fire_count == 1U);
    assert(shoot_timing.fire_cmd_valid && shoot_timing.fire_req_id == 3U);
    assert(shoot_timing.fire_cmd_ms == 7000U && !shoot_timing.trigger_valid);
    request.fire_request = true;
    request.operator_authorized = true;
    test_cycle_feedback(7001U, 7000, -2700);
    shoot_control_update(&request, 7001U);
    assert(shoot_control.status.last_fire_ack_id == 3U);
    assert(shoot_control.status.trigger);
    assert(shoot_control.status.last_dispatched_fire_id == 3U && shoot_control.status.pending_fire_count == 0U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_RUN);
    assert(shoot_timing.trigger_valid && shoot_timing.trigger_ms == 7001U);
    assert(shoot_timing.fire_to_trigger_ms == 1U);

    /* 2026-12-19 fire_req_id uint16 回绕：0xFFFF -> 0x0000 视为新 ID 并 ACK；两连发依次转出两槽，旧 ID 重复仍被去重。 */
    request = test_cycle_init(true);
    request.fire_req_id_valid = true;
    request.host_fire_request = true;
    request.fire_req_id = 0xFFFFU;
    test_cycle_feedback(8000U, 7000, -2700);
    shoot_control_update(&request, 8000U);
    assert(shoot_control.status.trigger && shoot_control.status.last_fire_ack_id == 0xFFFFU);
    const uint16_t wrap_shots0 = shoot_control.status.shots_fired_count;
    request.fire_req_id = 0U;
    test_cycle_feedback(8001U, 7000, -2700);
    shoot_control_update(&request, 8001U);
    assert(shoot_control.status.last_fire_ack_id == 0U && shoot_control.status.pending_fire_count == 1U);
    assert(shoot_control.status.last_dispatched_fire_id == 0xFFFFU); /* 第 2 发排队等第 1 槽转完。 */
    request.fire_req_id = 0xFFFFU;
    test_cycle_feedback(8002U, 7000, -2700);
    shoot_control_update(&request, 8002U);
    assert(!shoot_control.status.trigger && shoot_control.status.pending_fire_count == 1U); /* 旧 ID 不入队。 */

    /* 第 1 槽推进到 45° 时无缝衔接 ID=0 开始第 2 槽，两槽全部完成累计 +2 发。 */
    bool saw_second_dispatch = false;
    for (unsigned step = 1U; step <= 8U; ++step)
    {
        test_cycle_feedback(8002U + step * 10U, 7000, -2700);
        Shoot_Feeder_Motor.Data.Angle = -11.25f * (float) step;
        shoot_control_update(&request, 8002U + step * 10U);
        if (shoot_control.status.last_dispatched_fire_id == 0U && shoot_control.status.trigger)
        {
            saw_second_dispatch = true;
        }
    }
    assert(saw_second_dispatch);
    assert(shoot_control.status.shots_fired_count == wrap_shots0 + 2U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE && shoot_control.status.pending_fire_count == 0U);
}

/* 2026-12-25 v2 10 ms 脉冲遇到短暂许可中断时进入挂起队列，许可恢复后执行一次且只执行一次。 */
static void test_v2_pending_pulse_bridge(void)
{
    ShootRequest request = test_cycle_init(true);
    request.fire_req_id_valid = true;
    request.fire_req_id = 10U;
    request.host_fire_request = true;
    request.fire_request = false; /* 主机脉冲在 10 ms 后回落，验证不依赖 fire 持续为高。 */
    request.run_permit = false;

    for (uint32_t now = 10000U; now <= 10020U; now += 10U)
    {
        test_cycle_feedback(now, 7000, 0);
        shoot_control_update(&request, now);
        assert(shoot_control.status.last_fire_ack_id == 10U);
        assert(!shoot_control.status.trigger);
        assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);
        assert(shoot_control.status.pending_fire_count == 1U); /* 重复帧不会重复入队。 */
    }
    /* 第 30 ms 许可恢复，fire 脉冲早已结束（fire_request=false），但挂起的 ID 仍执行一次。 */
    request.run_permit = true;
    test_cycle_feedback(10030U, 7000, 0);
    shoot_control_update(&request, 10030U);
    assert(shoot_control.status.trigger);
    assert(shoot_control.status.last_dispatched_fire_id == 10U && shoot_control.status.pending_fire_count == 0U);

    /* 去重窗口内继续重复 ID=10，绝不二次触发。 */
    request.fire_request = true;
    test_cycle_feedback(10031U, 7000, 0);
    shoot_control_update(&request, 10031U);
    assert(!shoot_control.status.trigger);

    /* 净推进 45° 完成单发并精确计 1 发，之后立即停转不空转超调。 */
    uint16_t before_shots = shoot_control.status.shots_fired_count;
    for (unsigned step = 1U; step <= 4U; ++step)
    {
        test_cycle_feedback(10030U + step * 10U, 7000, -2700);
        Shoot_Feeder_Motor.Data.Angle = -11.25f * (float) step; /* 正向 = 原角 × direction(-1)。 */
        shoot_control_update(&request, 10030U + step * 10U);
    }
    assert(shoot_control.status.shots_fired_count == before_shots + 1U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);
    assert(shoot_control.target.feeder_rpm == 0.0f);
}

/* 2026-12-25 验证净角度计数扣除反转回退、保留跨停顿时零头，以及卡滞超时不空计数也不死磕同 ID。 */
static void test_v2_net_angle_and_timeout(void)
{
    ShootRequest request = test_cycle_init(true);
    request.fire_req_id_valid = true;
    request.host_fire_request = true;
    request.fire_request = true;
    request.fire_req_id = 20U;
    test_cycle_feedback(20000U, 7000, -2700);
    shoot_control_update(&request, 20000U);
    assert(shoot_control.status.trigger && shoot_control.status.last_dispatched_fire_id == 20U);

    /* 正向 20°（raw Angle=-20）后反向滑回 15°（raw Angle=-5），净进度应回到 +5°，不能计发。 */
    uint16_t shots0 = shoot_control.status.shots_fired_count;
    test_cycle_feedback(20010U, 7000, -2700);
    Shoot_Feeder_Motor.Data.Angle = -20.0f;
    shoot_control_update(&request, 20010U);
    test_cycle_feedback(20020U, 7000, -2700);
    Shoot_Feeder_Motor.Data.Angle = -5.0f;
    shoot_control_update(&request, 20020U);
    assert(fabsf(shoot_control.status.active_shot_progress_deg - 5.0f) < 0.01f);
    assert(shoot_control.status.shots_fired_count == shots0);

    /* 再正向推进 40°，净总进度达到 45°：只计 1 发并停机。 */
    test_cycle_feedback(20030U, 7000, -2700);
    Shoot_Feeder_Motor.Data.Angle = -45.0f;
    shoot_control_update(&request, 20030U);
    assert(shoot_control.status.shots_fired_count == shots0 + 1U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);

    /* 卡滞测试：ID=21 完全无角度进展且无电流堵转（jam 不触发），65 ms 后报未完成并停止，不重复硬磨。 */
    request.fire_req_id = 21U;
    test_cycle_feedback(20100U, 7000, 0);
    shoot_control_update(&request, 20100U);
    assert(shoot_control.status.trigger && shoot_control.status.last_dispatched_fire_id == 21U);
    uint32_t incomplete0 = shoot_control.status.incomplete_shot_count;
    for (uint32_t now = 20101U; now <= 20164U; ++now)
    {
        test_cycle_feedback(now, 7000, 0);
        shoot_control_update(&request, now);
        assert(shoot_control.status.feeder_state != SHOOT_FEEDER_IDLE); /* 仍在有效拨弹窗内尝试。 */
    }
    test_cycle_feedback(20165U, 7000, 0);
    shoot_control_update(&request, 20165U);
    assert(shoot_control.status.incomplete_shot_count == incomplete0 + 1U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE && shoot_control.status.shots_fired_count == shots0 + 1U);
    request.fire_req_id = 21U;
    test_cycle_feedback(20180U, 7000, 0);
    shoot_control_update(&request, 20180U);
    assert(!shoot_control.status.trigger && shoot_control.status.last_dispatched_fire_id == 21U);

    /* 超时未获授权的请求到期作废：TTL Watch 可调（默认 50 ms），边界前保留、到期即弃且补按扳机不补发。 */
    assert(shoot_pending_ttl_ms == 50U);
    uint32_t dropped0 = shoot_control.status.dropped_fire_count;
    request.operator_authorized = false;
    request.fire_req_id = 22U;
    request.host_fire_request = true;
    test_cycle_feedback(20200U, 7000, 0);
    shoot_control_update(&request, 20200U);
    assert(shoot_control.status.pending_fire_count == 1U);
    request.host_fire_request = false;
    request.fire_request = false;
    test_cycle_feedback(20249U, 7000, 0); /* TTL=50 ms，第 49 ms 仍未过期。 */
    shoot_control_update(&request, 20249U);
    assert(shoot_control.status.pending_fire_count == 1U && !shoot_control.status.trigger);
    test_cycle_feedback(20250U, 7000, 0); /* 第 50 ms 到期作废。 */
    shoot_control_update(&request, 20250U);
    assert(shoot_control.status.pending_fire_count == 0U && shoot_control.status.dropped_fire_count == dropped0 + 1U);
    request.operator_authorized = true;
    request.fire_request = true;
    test_cycle_feedback(20251U, 7000, 0);
    shoot_control_update(&request, 20251U);
    assert(!shoot_control.status.trigger && shoot_control.status.last_dispatched_fire_id == 21U);

    /* Watch 改写 TTL 为 35 ms 后按新 TTL 到期。 */
    shoot_pending_ttl_ms = 35U;
    request.operator_authorized = false;
    request.fire_req_id = 23U;
    request.host_fire_request = true;
    request.fire_request = true;
    test_cycle_feedback(20260U, 7000, 0);
    shoot_control_update(&request, 20260U);
    request.host_fire_request = false;
    request.fire_request = false;
    test_cycle_feedback(20294U, 7000, 0);
    shoot_control_update(&request, 20294U);
    assert(shoot_control.status.pending_fire_count == 1U);
    test_cycle_feedback(20295U, 7000, 0);
    shoot_control_update(&request, 20295U);
    assert(shoot_control.status.pending_fire_count == 0U);
}

/* 2026-12-25 验证 v2 单发进入解卡后，1 ms 触发脉冲结束与 65 ms 单发窗都不会中途撤销解卡；松扳机立即取消。 */
static void test_v2_jam_recovery_not_aborted(void)
{
    ShootRequest request = test_cycle_init(true);
    request.fire_req_id_valid = true;
    request.host_fire_request = true;
    request.fire_request = true;
    request.fire_req_id = 30U;
    test_cycle_feedback(30000U, 7000, -2700);
    shoot_control_update(&request, 30000U);
    assert(shoot_control.status.trigger);

    /* 主机 fire 脉冲结束；模拟处于持续解卡反转阶段 90 ms（超过 65 ms 单发窗）。 */
    request.fire_request = false;
    request.host_fire_request = false;
    uint32_t incomplete0 = shoot_control.status.incomplete_shot_count;
    for (uint32_t now = 30001U; now <= 30090U; ++now)
    {
        shoot_feeder_jam.status.state = FEEDER_JAM_REVERSING;
        shoot_feeder_jam.status.state_since_ms = now; /* 保持在 REVERSING 不退弹角度超时。 */
        test_cycle_feedback(now, 7000, -3000);
        shoot_control_update(&request, now);
        assert(shoot_control.status.feeder_state != SHOOT_FEEDER_IDLE);
        assert(shoot_control.target.feeder_rpm < 0.0f); /* 反转退弹目标保持。 */
    }
    assert(shoot_control.status.incomplete_shot_count == incomplete0);

    /* 操作手松开扳机（授权撤销）：立即停转取消解卡与所有挂起。 */
    request.operator_authorized = false;
    test_cycle_feedback(30091U, 7000, -3000);
    shoot_control_update(&request, 30091U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);
    assert(shoot_control.target.feeder_rpm == 0.0f && shoot_control.status.pending_fire_count == 0U);
}

int main(void)
{
    Remote_Info_Typedef remote = { 0 };
    shoot_control_init();
    shoot_feeder_hold_enabled = false;
    shoot_feeder_rate_hz = 20.0f;

    /* 整车 OFF 和小陀螺折叠档：四路零输出。 */
    shoot_update(VEHICLE_OFF, &remote, 100U);
    assert(!shoot_control.status.enabled);
    check_zero();
    set_all_online(100U);
    shoot_update(VEHICLE_SPIN_FOLDED, &remote, 100U);
    check_zero();

    /* 展开档待机：三个摩擦轮闭环，拨弹不动。 */
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 100U);
    assert(shoot_control.status.enabled);
    for (unsigned i = 0; i < 3U; ++i)
    {
        assert(shoot_control.output.send_value[i] > 0);
        assert(shoot_control.output.send_value[i] <= 10000);
    }
    assert(shoot_control.output.send_value[SHOOT_FEEDER] == 0);

    /* 左拨轮超过阈值：拨弹闭环。 */
    remote.rc.ch[4] = 66;
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 101U);
    assert(shoot_control.status.trigger);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] < 0);

    /* 2026-11-28 左中右中：摩擦轮和拨弹目标与展开档一致。 */
    remote.rc.s[0] = 3U;
    remote.rc.s[1] = 3U;
    const float extended_rpm = shoot_control.target.friction_rpm[0];
    const float extended_feeder_rpm = shoot_control.target.feeder_rpm;
    shoot_update(VEHICLE_FOLLOW_FOLDED, &remote, 101U);
    assert(shoot_control.status.feeder_state == SHOOT_FEEDER_IDLE);
    assert(shoot_control.target.feeder_rpm == 0.0f);
    shoot_update(VEHICLE_FOLLOW_FOLDED, &remote, 101U);
    assert(shoot_control.status.enabled);
    for (unsigned i = 0; i < 3U; ++i)
    {
        assert(shoot_control.target.friction_rpm[i] == extended_rpm);
        assert(shoot_control.output.send_value[i] > 0);
    }
    assert(shoot_control.target.feeder_rpm == extended_feeder_rpm);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] != 0);
    /* 保持同一折叠模式及拨轮输入，右下关闭拨弹并制动摩擦轮。 */
    remote.rc.s[1] = 2U;
    set_feedback(SHOOT_FRICTION_1, 5000, 101U);
    shoot_update(VEHICLE_FOLLOW_FOLDED, &remote, 101U);
    assert(!shoot_control.status.enabled && !shoot_control.status.trigger);
    assert(shoot_control.target.feeder_rpm == 0.0f && shoot_control.output.send_value[SHOOT_FEEDER] == 0);
    for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
    {
        assert(shoot_control.target.friction_rpm[i] == 0.0f);
    }
    assert(shoot_control.output.send_value[SHOOT_FRICTION_1] < 0);
    set_feedback(SHOOT_FRICTION_1, 0, 101U);
    shoot_update(VEHICLE_FOLLOW_FOLDED, &remote, 101U);
    check_zero();
    remote.rc.s[1] = 3U;
    remote.rc.ch[4] = 0;
    shoot_update(VEHICLE_FOLLOW_FOLDED, &remote, 101U);
    assert(!shoot_control.status.trigger);
    assert(shoot_control.target.feeder_rpm == 0.0f);
    assert(shoot_control.output.send_value[SHOOT_FRICTION_1] > 0);
    remote.rc.ch[4] = 66;

    /* 拨弹离线：该路归零，摩擦轮继续。 */
    Shoot_Feeder_Motor.Data.last_update_ms = 0U;
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 102U);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] == 0);
    assert(shoot_control.output.send_value[SHOOT_FRICTION_1] > 0);

    /* 摩擦轮离线：只有该路归零。 */
    Shoot_Friction_Motor[SHOOT_FRICTION_1].Data.last_update_ms = 0U;
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 103U);
    assert(shoot_control.output.send_value[SHOOT_FRICTION_1] == 0);
    assert(shoot_control.output.send_value[SHOOT_FRICTION_2] > 0);

    /* 切回失能：输出和 PID 积分归零。 */
    shoot_update(VEHICLE_SPIN_FOLDED, &remote, 104U);
    check_zero();
    for (unsigned i = 0; i < C610_MOTOR_NUM; ++i)
    {
        assert(shoot_control.speed_pid[i].Integral == 0.0f);
        assert(shoot_control.speed_pid[i].Output == 0.0f);
    }

    /* 2026-11-28 失能制动：正反转都减速，边界释放，离线不制动。 */
    set_all_online(105U);
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 105U);
    set_feedback(SHOOT_FRICTION_1, 5000, 105U);
    set_feedback(SHOOT_FRICTION_2, -5000, 105U);
    set_feedback(SHOOT_FRICTION_3, 1000, 105U);
    shoot_control.speed_pid[0].Integral = 5000.0f;
    shoot_control.speed_pid[1].Integral = -5000.0f;
    shoot_update(VEHICLE_OFF, &remote, 105U);
    assert(shoot_control.output.send_value[0] < 0);
    assert(shoot_control.output.send_value[1] > 0);
    assert(shoot_control.output.send_value[2] == 0);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] == 0);
    for (unsigned i = 0; i < 3U; ++i)
    {
        assert(shoot_control.target.friction_rpm[i] == 0.0f);
        assert(abs(shoot_control.output.send_value[i]) <= 2000);
    }
    set_feedback(SHOOT_FRICTION_1, -1000, 106U);
    set_feedback(SHOOT_FRICTION_2, 0, 106U);
    set_feedback(SHOOT_FRICTION_3, 5000, 55U);
    shoot_update(VEHICLE_OFF, &remote, 106U);
    check_zero();
    for (unsigned i = 0; i < C610_MOTOR_NUM; ++i)
    {
        assert(shoot_control.speed_pid[i].Integral == 0.0f);
        assert(shoot_control.speed_pid[i].Output == 0.0f);
    }
    set_all_online(107U);
    /* 释放后速度回升或离线恢复，均不重新制动。 */
    set_feedback(SHOOT_FRICTION_1, 3000, 107U);
    set_feedback(SHOOT_FRICTION_3, 5000, 107U);
    shoot_update(VEHICLE_OFF, &remote, 107U);
    check_zero();
    set_all_online(107U);
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 107U);
    assert(shoot_control.output.send_value[0] > 0);
    set_feedback(SHOOT_FRICTION_1, 2000, 108U);
    shoot_update(VEHICLE_OFF, &remote, 108U);
    assert(shoot_control.output.send_value[0] == -1000);
    assert(shoot_control.speed_pid[0].Integral == 0.0f);
    assert(shoot_control.speed_pid[0].Output == 0.0f);

    /* 2026-11-27 在线修改弹频，验证转子 RPM 换算、负向反馈和异常调参。 */
    set_all_online(110U);
    shoot_feeder_rate_hz = 5.0f;
    set_feedback(SHOOT_FEEDER, -1350, 110U);
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 110U);
    assert(shoot_control.target.feeder_rpm == 1350.0f);
    assert(shoot_control.target.feeder_rate_hz == 5.0f);
    assert(shoot_control.measure.feeder_rate_hz == 5.0f);
    shoot_feeder_rate_hz = NAN;
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 110U);
    assert(shoot_control.target.feeder_rpm == 0.0f);
    shoot_feeder_rate_hz = -1.0f;
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 110U);
    assert(shoot_control.target.feeder_rpm == 0.0f);
    shoot_feeder_rate_hz = 2.0f;
    remote.rc.ch[4] = 0;
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 110U);
    assert(shoot_control.target.feeder_rate_hz == 0.0f);

    /* 2026-12-01 真实速度环接入卡弹模块，验证机械方向、反转限流和退出。 */
    shoot_control_init();
    shoot_feeder_hold_enabled = false;
    shoot_feeder_rate_hz = 20.0f;
    remote.rc.ch[4] = 66;
    set_all_online(200U);
    Shoot_Feeder_Motor.Data.Current = -9000;
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 200U);
    set_all_online(210U);
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 210U);
    set_all_online(309U);
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 309U);
    assert(shoot_feeder_jam.status.state == FEEDER_JAM_FORWARD);
    set_all_online(310U);
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 310U);
    assert(shoot_feeder_jam.status.state == FEEDER_JAM_REVERSING);
    assert(shoot_control.target.feeder_rpm < 0.0f && shoot_control.target.feeder_rpm >= -5000.0f);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] > 0);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] <= 5000);
    /* 2026-12-02 实际反向后进入退弹阶段，同向阶段切换不清除 PID 积分。 */
    set_all_online(311U);
    set_feedback(SHOOT_FEEDER, 1000, 311U);
    shoot_control.speed_pid[SHOOT_FEEDER].Integral = 1000.0f;
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 311U);
    assert(shoot_feeder_jam.status.state == FEEDER_JAM_REVERSE);
    assert(shoot_control.speed_pid[SHOOT_FEEDER].Integral > 1000.0f);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] <= 5000);
    /* 原始电机角度增加，对应拨弹坐标反退。 */
    Shoot_Feeder_Motor.Data.Angle = 22.5f;
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 312U);
    assert(shoot_feeder_jam.status.state == FEEDER_JAM_BRAKING);
    assert(shoot_control.target.feeder_rpm == 0.0f);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] < 0);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] >= -5000);
    set_feedback(SHOOT_FEEDER, 0, 313U);
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 313U);
    assert(shoot_feeder_jam.status.state == FEEDER_JAM_RECOVERING);
    set_all_online(314U);
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 314U);
    assert(shoot_control.target.feeder_rpm == 108.0f);
    Shoot_Feeder_Motor.Data.last_update_ms = 0U;
    shoot_update(VEHICLE_FOLLOW_EXTENDED, &remote, 315U);
    assert(shoot_feeder_jam.status.state == FEEDER_JAM_IDLE);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] == 0);

    /* 2026-12-08 自瞄接管：摩擦轮待机，拨弹只跟随开火请求，退出后沿用制动。 */
    shoot_control_init();
    shoot_feeder_hold_enabled = false;
    set_all_online(400U);
    remote.rc.ch[4] = 66;
    test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, false, true, 400U);
    assert(shoot_control.status.enabled && !shoot_control.status.trigger);
    for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
    {
        assert(shoot_control.target.friction_rpm[i] == 7000.0f);
        assert(shoot_control.output.send_value[i] > 0);
    }
    assert(shoot_control.target.feeder_rpm == 0.0f);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] == 0);

    /* 2026-12-08 刚收到开火请求但三轮未达速，保持停火。 */
    set_all_online(401U);
    test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, true, true, 401U);
    assert(!shoot_control.status.trigger && !shoot_control.status.friction_ready);
    for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
        set_feedback(i, 7000, 402U);
    set_feedback(SHOOT_FEEDER, 0, 402U);
    test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, true, true, 402U);
    assert(!shoot_control.status.trigger);
    for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
        set_feedback(i, 7000, 451U);
    set_feedback(SHOOT_FEEDER, 0, 451U);
    test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, true, true, 451U);
    assert(!shoot_control.status.trigger);
    test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, true, true, 452U);
    assert(shoot_control.status.trigger);
    assert(shoot_control.target.feeder_rpm > 0.0f);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] < 0);

    /* 2026-12-08 松开拨轮只撤销拨弹，保留待机；遥控离线、双下和空指针也不能授权。 */
    remote.rc.ch[4] = 0;
    test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, true, true, 453U);
    assert(shoot_control.status.enabled && !shoot_control.status.trigger);
    assert(shoot_control.target.feeder_rpm == 0 && shoot_control.status.friction_ready);
    remote.rc.ch[4] = 66;
    remote.rc_lost = true;
    test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, true, true, 454U);
    assert(!shoot_control.status.trigger && !shoot_control.status.operator_authorized);
    remote.rc_lost = false;
    remote.rc.s[0] = remote.rc.s[1] = VEHICLE_SWITCH_DOWN;
    test_shoot_input(VEHICLE_OFF, &remote, true, true, true, 455U);
    assert(!shoot_control.status.trigger && !shoot_control.status.enabled);
    remote.rc.s[0] = VEHICLE_SWITCH_MID;

    /* 2026-12-08 任一路离线、欠速、超速或反向都撤销达速；故障恢复必须重新计时。 */
    for (unsigned wheel = 0; wheel < SHOOT_FRICTION_MOTOR_NUM; ++wheel)
    {
        const uint32_t start = 500U + wheel * 100U;
        for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
            set_feedback(i, 7000, start);
        set_feedback(SHOOT_FEEDER, 0, start);
        test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, true, true, start);
        for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
            set_feedback(i, 7000, start + 50U);
        set_feedback(SHOOT_FEEDER, 0, start + 50U);
        test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, true, true, start + 50U);
        assert(shoot_control.status.trigger);
        Shoot_Friction_Motor[wheel].Data.last_update_ms = 0U;
        test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, true, true, start + 51U);
        assert(!shoot_control.status.trigger && !shoot_control.status.friction_ready);
        const int16_t bad_rpm[] = { 6000, 8000, -7000 };
        for (unsigned j = 0; j < 3; ++j)
        {
            set_feedback(wheel, bad_rpm[j], start + 52U + j);
            test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, true, true, start + 52U + j);
            assert(!shoot_control.status.trigger && !shoot_control.status.friction_ready);
        }
    }
    /* 2026-12-10 G 关闭优先于手动左键和有效视觉开火。 */
    test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, true, true, false, 799U);
    assert(!shoot_control.status.enabled && !shoot_control.status.trigger && !shoot_control.status.friction_ready);
    assert(shoot_control.target.feeder_rpm == 0.0f);
    test_shoot_input(VEHICLE_FOLLOW_EXTENDED, &remote, false, false, false, 799U);
    assert(!shoot_control.status.enabled && !shoot_control.status.trigger);
    assert(shoot_control.target.feeder_rpm == 0.0f);

    test_shoot_input(VEHICLE_STATIONARY_FOLDED, NULL, true, true, true, 800U);
    assert(!shoot_control.status.trigger && !shoot_control.status.operator_authorized);

    /* 退出自瞄所在档位后，视觉请求不再触发拨弹。 */
    set_all_online(801U);
    test_shoot_input(VEHICLE_STATIONARY_FOLDED, &remote, false, true, true, 801U);
    assert(!shoot_control.status.enabled && !shoot_control.status.trigger);
    assert(shoot_control.target.feeder_rpm == 0.0f);
    assert(shoot_control.output.send_value[SHOOT_FEEDER] == 0);

    test_load_observation();
    test_feeder_hold_cycle();
    test_feeder_hold_cancel();
    test_feeder_hold_wrap_and_jam();
    test_fire_id_dedup();
    test_v2_pending_pulse_bridge();
    test_v2_net_angle_and_timeout();
    test_v2_jam_recovery_not_aborted();
    puts("shoot_control: observation, hold, permit, source, wrap, jam and fire-id passed");
    return 0;
}
