#ifndef SHOOT_CONTROL_H
#define SHOOT_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

#include "control_task.h"
#include "remote_control.h"
#include "pid.h"
#include "motor.h"
#include "feeder_jam.h"

#ifdef __cplusplus
extern "C"
{
#endif

typedef enum
{
    SHOOT_FRICTION_1,
    SHOOT_FRICTION_2,
    SHOOT_FRICTION_3,
    SHOOT_FEEDER,
    SHOOT_MOTOR_COUNT,
} ShootMotor;

typedef enum
{
    SHOOT_SOURCE_NONE,
    SHOOT_SOURCE_MANUAL,
    SHOOT_SOURCE_VISION,
} ShootSource;

typedef enum
{
    SHOOT_FEEDER_IDLE, /* 空闲：不请求拨弹，不代表机械已经停稳。 */
    SHOOT_FEEDER_RUN,  /* 运行：开火请求有效。 */
    SHOOT_FEEDER_HOLD, /* 保持：请求已结束，限时维持拨弹。 */
} ShootFeederState;

/* 2026-12-19 开火指令到弹丸过轮延迟测量；Watch 可直接查看，单位为 MCU 毫秒时间戳 now_ms。 */
typedef struct
{
    uint16_t fire_req_id;        /* 最近一次计时的 v2 fire_req_id；手动/v1 为 0。 */
    bool fire_cmd_valid;         /* fire_cmd_ms 有效（已收到新的 v2 fire=1 请求）。 */
    bool trigger_valid;          /* trigger_ms 有效（拨弹已实际接受）。 */
    bool complete_valid;         /* feeder_complete_ms 有效（本次已拨出 45°）。 */
    bool load_valid;             /* load_event_ms 已关联到本次触发。 */
    uint32_t fire_cmd_ms;        /* 首次收到该 fire_req_id 的 fire=1 请求时刻。 */
    uint32_t trigger_ms;         /* 实际接受发射、拨弹状态进入 RUN 的时刻。 */
    uint32_t feeder_complete_ms; /* 拨弹输出轴累计 45°（shots_fired_count+1）时刻。 */
    uint32_t load_event_ms;      /* 摩擦轮负载事件（弹丸通过摩擦轮）时刻。 */
    uint32_t fire_to_trigger_ms; /* trigger_ms - fire_cmd_ms。 */
    uint32_t trigger_to_complete_ms; /* feeder_complete_ms - trigger_ms。 */
    uint32_t trigger_to_load_ms; /* load_event_ms - trigger_ms（接近出膛的 MCU 可观测延迟）。 */
    uint32_t fire_to_load_ms;    /* load_event_ms - fire_cmd_ms（收到指令到弹丸过轮）。 */
} ShootTiming;

/* 2026-12-16 控制层发布模式、请求和许可；发射模块补充本地电机反馈条件。 */
typedef struct
{
    VehicleMode vehicle_mode;
    ControlRemoteSource remote_source; /* DR16 或图传，切换时取消旧周期。 */
    ShootSource source; /* 手动或视觉，切换时取消旧周期。 */
    bool enabled; /* 整车模式与 G 键允许摩擦轮待机。 */
    bool operator_authorized; /* 输入在线、整车非失能且操作手按住发射。 */
    bool fire_request; /* 当前输入是否请求发弹，与运行许可分开。 */
    bool host_fire_request; /* v2 视觉帧 fire=1 请求（不含扳机门控），用于 ACK 回报。 */
    bool run_permit; /* 控制层模式、输入与视觉互锁均有效。 */
    bool fire_req_id_valid; /* v2 协议携带 fire_req_id，启用严格单发去重。 */
    uint16_t fire_req_id; /* v2 单发请求唯一 ID。 */
} ShootRequest;

typedef struct
{
    struct
    {
        float friction_rpm[3]; /* 摩擦轮电机转子转速，RPM，顺序对应 ID1~3。 */
        float feeder_rpm; /* 拨弹电机转子转速，RPM，尚未除以减速比。 */
        float feeder_rate_hz; /* 弹位/秒，按 36:1 减速和八槽换算。 */
    } target;
    struct
    {
        float friction_rpm[3]; /* 摩擦轮电机转子转速，RPM，顺序对应 ID1~3。 */
        float feeder_rpm; /* 拨弹电机转子转速，RPM，尚未除以减速比。 */
        float feeder_rate_hz; /* 弹位/秒，按 36:1 减速和八槽换算。 */
        float friction_average_rpm; /* 三轮按各自目标方向归一化后的平均转子 RPM。 */
        float feeder_angle_deg; /* 拨弹输出轴角度，deg，正向拨弹为正，沿用驱动回绕。 */
        float last_load_angle_deg; /* 最近一次负载事件的输出轴角度，非标定槽位。 */
        bool online[C610_MOTOR_NUM]; /* 各电机反馈是否未超时，顺序为摩擦轮1~3、拨弹。 */
    } measure;
    struct
    {
        int16_t send_value[C610_MOTOR_NUM]; /* 最终电调电流指令原始计数，不是 A，打包到 CAN2 0x200。 */
    } output;
    PID_Info_TypeDef speed_pid[C610_MOTOR_NUM]; /* 三路摩擦轮和一路拨弹速度环。 */
    struct
    {
        bool enabled; /* 整车档、视觉和摩擦轮许可共同决定是否待机。 */
        bool trigger; /* 本周期通过停火互锁后的拨弹请求。 */
        bool fire_request; /* 控制层原始发弹请求。 */
        bool run_permit; /* 控制层许可及本地电机、弹频条件均有效。 */
        ShootSource source;
        ShootFeederState feeder_state; /* IDLE / RUN / HOLD；保持开关默认关闭。 */
        bool load_armed; /* 三轮恢复到复位阈值，等待下一次掉速。 */
        bool load_event; /* 本周期的候选负载事件，不是出膛确认。 */
        uint32_t load_count; /* 候选负载事件累计次数，允许自然回绕。 */
        uint32_t last_load_ms; /* 最近一次候选负载事件的 MCU 时刻，ms。 */
        bool operator_authorized; /* 操作手持续按住拨轮授权。 */
        bool friction_ready; /* 三轮在线且首次达速锁定。 */
        bool friction_timing; /* 正在确认首次达速。 */
        uint32_t friction_ready_since_ms; /* 连续达速起点，ms。 */
        bool feeder_ready; /* 拨弹电机在线且解卡状态空闲。 */
        uint16_t last_fire_ack_id; /* 最近处理的 v2 fire_req_id（含被拒绝的，仅表示已收到处理）。 */
        uint16_t shots_fired_count; /* 按拨弹输出轴净正向累计 45° 确认的物理拨弹数。 */
        uint16_t last_dispatched_fire_id; /* 最近实际下发拨弹电机的 v2 fire_req_id，供与 ACK 对比排查吞单。 */
        uint16_t pending_fire_count; /* 当前挂起等待许可/扳机的 v2 fire_req_id 个数（有界队列）。 */
        uint32_t dropped_fire_count; /* 挂起超时或队列满丢弃的 v2 fire_req_id 累计数（超时才计，手动取消不计）。 */
        uint32_t incomplete_shot_count; /* 超过单发最长时间仍未完成一个弹位净角度的次数（机械卡滞证据）。 */
        float active_shot_progress_deg; /* 当前执行中这一发的净正向输出轴角度进度，deg，供 Watch 观察。 */
    } status;
} ShootControl;

/* Watch 调节弹位频率，默认 20 Hz；零值停止拨弹，负数或非有限值无效。 */
extern volatile float shoot_feeder_rate_hz;
/* 2026-12-18 默认开启：v1 fire 脉冲回落 / v2 单发 ID 接受后保持 65 ms 完成拨弹动作。 */
extern volatile bool shoot_feeder_hold_enabled;
/* 2026-12-25 v2 挂起请求超时 TTL（ms），默认 50，Watch 可在 35~100 ms 间现场微调。 */
extern volatile uint32_t shoot_pending_ttl_ms;
extern ShootControl shoot_control;
extern FeederJam shoot_feeder_jam;
/* 2026-12-19 延迟测量快照，供调试器 Watch 查看（不改上行协议）。 */
extern volatile ShootTiming shoot_timing;

void shoot_control_init(void);
/* request 是同一控制周期的快照；许可失效或来源切换时取消旧拨弹周期。 */
void shoot_control_update(const ShootRequest *request, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif // SHOOT_CONTROL_H
