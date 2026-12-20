#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include "feeder_jam.h"

/* 2026-12-02 模拟持续堵转，进入等待实际反向阶段。 */
static void start_reverse(FeederJam *jam, uint32_t start)
{
    feeder_jam_init(jam);
    feeder_jam_update(jam, 5400, 0, -9000, 0, start);
    feeder_jam_update(jam, 5400, 0, -9000, 0, start + 10U);
    assert(feeder_jam_update(jam, 5400, 0, -9000, 0, start + 109U) > 0);
    const float target = feeder_jam_update(jam, 5400, 0, -9000, 0, start + 110U);
    assert(target < 0 && target >= -5000);
    assert(jam->status.state == FEEDER_JAM_REVERSING);
}

/* 2026-12-02 验证缓慢推进、换向等待、独立退弹计时和带电流的反向堵转。 */
int main(void)
{
    FeederJam jam;
    start_reverse(&jam, 0);
    /* 尚在正向转动，不能当成反向已起步；低电流零速也不提前回正。 */
    feeder_jam_update(&jam, 5400, 2000, 4500, 1, 130);
    assert(jam.status.state == FEEDER_JAM_REVERSING);
    feeder_jam_update(&jam, 5400, 0, 100, 1, 200);
    assert(jam.status.state == FEEDER_JAM_REVERSING);
    feeder_jam_update(&jam, 5400, -100, 4500, 0, 220);
    assert(jam.status.state == FEEDER_JAM_REVERSE);
    feeder_jam_update(&jam, 5400, -1000, 2000, -20, 300);
    assert(jam.status.state == FEEDER_JAM_REVERSE); /* 总计已超过原 80 ms。 */
    assert(feeder_jam_update(&jam, 5400, -1000, 2000, -46, 310) == 0);
    assert(jam.status.state == FEEDER_JAM_BRAKING);
    assert(jam.status.last_reason == FEEDER_JAM_RETREAT_DONE);

    /* 高负载低速持续推进，不误判完全堵死；停止推进后仍需完整确认窗口。 */
    feeder_jam_init(&jam);
    for (uint32_t t = 0; t <= 300; t += 10)
    {
        assert(feeder_jam_update(&jam, 5400, 100, -9500, t * 0.04f, t) > 0);
    }
    assert(feeder_jam_update(&jam, 5400, 0, -9500, 12, 301) > 0);
    assert(feeder_jam_update(&jam, 5400, 0, -9500, 12, 450) < 0);

    start_reverse(&jam, 0);
    feeder_jam_update(&jam, 5400, -100, 4500, 0, 120);
    feeder_jam_update(&jam, 5400, 0, 100, 0, 130);
    feeder_jam_update(&jam, 5400, 0, 100, 0, 200);
    assert(jam.status.state == FEEDER_JAM_REVERSE && jam.status.blocked_ms == 0);
    feeder_jam_update(&jam, 5400, 0, 4500, 0, 210);
    assert(feeder_jam_update(&jam, 5400, 0, 4500, 0, 249) < 0);
    assert(feeder_jam_update(&jam, 5400, 0, 4500, 0, 250) == 0);
    assert(jam.status.state == FEEDER_JAM_BRAKING);
    assert(jam.status.last_reason == FEEDER_JAM_REVERSE_BLOCKED);

    /* 换向与退弹分别超时；错误方向的高速反馈不会伪装成正常退弹。 */
    start_reverse(&jam, 0);
    assert(feeder_jam_update(&jam, 5400, 1000, 4500, 0, 229) < 0);
    assert(feeder_jam_update(&jam, 5400, 1000, 4500, 0, 230) == 0);
    assert(jam.status.last_reason == FEEDER_JAM_DIRECTION_TIMEOUT);
    start_reverse(&jam, 0);
    feeder_jam_update(&jam, 5400, -1000, 2000, 0, 120);
    assert(feeder_jam_update(&jam, 5400, -1000, 2000, -1, 299) < 0);
    assert(feeder_jam_update(&jam, 5400, -1000, 2000, -1, 300) == 0);
    assert(jam.status.last_reason == FEEDER_JAM_REVERSE_TIMEOUT);
    start_reverse(&jam, 0);
    feeder_jam_update(&jam, 5400, -1000, 1000, 0, 120);
    feeder_jam_update(&jam, 5400, 1000, 4500, 0, 130);
    feeder_jam_update(&jam, 5400, 1000, 4500, 0, 170);
    assert(jam.status.last_reason == FEEDER_JAM_REVERSE_BLOCKED);

    /* 正向电流或低速条件中断即清零，反向运动不算正向恢复。 */
    feeder_jam_init(&jam);
    feeder_jam_update(&jam, 5400, 0, 9000, 0, 0);
    feeder_jam_update(&jam, 5400, 0, 9000, 0, 10);
    feeder_jam_update(&jam, 5400, 0, 8999, 0, 109);
    assert(!jam.status.block_timing);
    feeder_jam_update(&jam, 5400, 5400, 10000, 0, 110);
    assert(!jam.status.block_timing);

    /* 输出轴跨回绕边界仍累计净退弹角度。 */
    start_reverse(&jam, 0);
    jam.measure.last_angle_deg = -179;
    jam.measure.reverse_start_deg = -179;
    feeder_jam_update(&jam, 5400, -1500, 2000, 135, 130);
    assert(jam.status.last_reason == FEEDER_JAM_RETREAT_DONE);
    assert(jam.measure.retreat_deg == 46);

    /* 2026-12-08 半弹位退弹：末端减速，高速时只制动，低速后用 50 ms 恢复。 */
    start_reverse(&jam, 0);
    const float fast_target = feeder_jam_update(&jam, 5400, -3000, 2000, -2, 120);
    const float slow_target = feeder_jam_update(&jam, 5400, -2000, 2000, -20, 130);
    assert(jam.status.state == FEEDER_JAM_REVERSE);
    assert(fabsf(slow_target) < fabsf(fast_target));
    assert(feeder_jam_update(&jam, 5400, -1800, 2000, -22.5f, 140) == 0);
    assert(jam.status.state == FEEDER_JAM_BRAKING && jam.status.last_reason == FEEDER_JAM_RETREAT_DONE);
    assert(feeder_jam_update(&jam, 5400, -1000, 2000, -24, 145) == 0);
    assert(jam.status.state == FEEDER_JAM_BRAKING);
    assert(feeder_jam_update(&jam, 5400, -100, 2000, -25, 150) == 0);
    assert(jam.status.state == FEEDER_JAM_RECOVERING);
    assert(feeder_jam_update(&jam, 5400, 0, 0, -25, 151) == 108);
    assert(feeder_jam_update(&jam, 5400, 1500, 0, -24, 175) == 2700);
    assert(feeder_jam_update(&jam, 5400, 5000, 0, -20, 200) == 5400);
    assert(jam.status.state == FEEDER_JAM_FORWARD);

    /* 2026-12-08 恢复阶段取消立即归零，降弹频不超出新请求，时间回绕可恢复。 */
    jam.status.state = FEEDER_JAM_RECOVERING;
    jam.status.state_since_ms = UINT32_MAX - 9U;
    assert(feeder_jam_update(&jam, 5400, 0, 0, -20, 0) == 1080);
    assert(feeder_jam_update(&jam, 540, 0, 0, -20, 1) == 540);
    jam.status.state = FEEDER_JAM_RECOVERING;
    assert(feeder_jam_update(&jam, 0, 0, 0, -20, 2) == 0);
    assert(jam.status.state == FEEDER_JAM_IDLE);

    /* 毫秒回绕、连续故障提示、稳定恢复和取消请求。 */
    start_reverse(&jam, UINT32_MAX - 15U);
    assert(jam.status.consecutive_reversals == 1);
    feeder_jam_update(&jam, 5400, -1500, 2000, -46, 110);
    feeder_jam_update(&jam, 5400, 5400, 2000, 0, 120);
    feeder_jam_update(&jam, 5400, 0, 2000, 0, 121);
    feeder_jam_update(&jam, 5400, 5400, 2000, 0, 171);
    feeder_jam_update(&jam, 5400, 5400, 2000, 0, 172);
    feeder_jam_update(&jam, 5400, 5400, 2000, 0, 271);
    assert(jam.status.consecutive_reversals == 1);
    feeder_jam_update(&jam, 5400, 5400, 2000, 0, 272);
    assert(jam.status.consecutive_reversals == 0);
    feeder_jam_init(&jam);
    for (uint32_t t = 0; t <= 1400; t += 10)
        feeder_jam_update(&jam, 5400, 0, 10000, 0, t);
    assert(jam.status.repeated_jam && jam.status.consecutive_reversals >= 4);
    assert(feeder_jam_update(&jam, 0, 0, 10000, 0, 1401) == 0);
    assert(jam.status.state == FEEDER_JAM_IDLE && !jam.status.repeated_jam);
    puts("feeder_jam: progress/direction/current/retreat/timeouts/wrap passed");
    return 0;
}
