#ifndef FEEDER_JAM_H
#define FEEDER_JAM_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    FEEDER_JAM_IDLE,
    FEEDER_JAM_FORWARD,
    FEEDER_JAM_REVERSE,
    FEEDER_JAM_REVERSING, /* 已发反转指令，等待实际进入反向。 */
    FEEDER_JAM_BRAKING, /* 退弹完成或超时后，目标置零，等待实际低速。 */
    FEEDER_JAM_RECOVERING, /* 低速后爬升正转目标，避免硬换向。 */
} FeederJamState;

typedef enum
{
    FEEDER_JAM_NONE,
    FEEDER_JAM_FORWARD_BLOCKED,
    FEEDER_JAM_REVERSE_BLOCKED,
    FEEDER_JAM_RETREAT_DONE,
    FEEDER_JAM_REVERSE_TIMEOUT,
    FEEDER_JAM_DIRECTION_TIMEOUT,
} FeederJamReason;

typedef struct
{
    struct
    {
        float rpm; /* 转子 RPM，统一为拨弹坐标。 */
        float current_raw; /* 协议反馈原始值。 */
        float last_angle_deg; /* 上一拍输出轴角度，用于跨回绕累计位移。 */
        float reverse_start_deg; /* 触发反转时的输出轴角度，deg。 */
        float retreat_deg; /* 本次反转累计的退弹角度，deg。 */
        float forward_progress_deg; /* 当前低速窗口内的净正向位移，deg。 */
    } measure;
    struct
    {
        FeederJamState state; /* 正转、退弹、制动或恢复阶段。 */
        FeederJamReason last_reason; /* 最近一次状态切换原因。 */
        uint32_t state_since_ms; /* 进入当前阶段的时间，ms。 */
        uint32_t blocked_since_ms; /* 堵转检测窗口起点，ms。 */
        uint32_t blocked_ms; /* 堵转判据持续时间，ms。 */
        uint32_t recovered_since_ms; /* 连续稳定恢复的起点，ms。 */
        uint32_t consecutive_reversals; /* 稳定恢复前的连续反转次数。 */
        bool block_timing; /* 堵转检测正在计时。 */
        bool recovery_timing; /* 稳定恢复正在计时。 */
        bool repeated_jam; /* 连续反转四次仍未稳定恢复，仅提示。 */
    } status;
} FeederJam;

void feeder_jam_init(FeederJam *jam);
/* 电流为 CAN 反馈原始值；速度、输出轴角度由调用方统一为正向拨弹坐标。 */
float feeder_jam_update(FeederJam *jam, float requested_rpm, float measured_rpm,
    float measured_current, float output_angle_deg, uint32_t now_ms);

#endif
