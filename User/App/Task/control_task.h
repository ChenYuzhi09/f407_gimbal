/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : control_task.h
  * @brief          : Control task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */


/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "trajectory_limiter.h"
#include "pid.h"
#include "remote_control.h"
#include "../vehicle_mode.h"
#include "vision_task.h"

/* Exported defines -----------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
/**
 * @brief 云台控制模式，由折叠机构状态和目标来源决定。
 */
typedef enum{
	GIMBAL_PITCH_OFF,    /* Pitch 力矩关闭。 */
	GIMBAL_PITCH_MANUAL, /* 摇杆或鼠标调整目标，使用手动 PID。 */
	GIMBAL_PITCH_VISION, /* 有效视觉轨迹优先，失效时接受手动输入。 */
	GIMBAL_PITCH_HOLD, /* 等待展开到位时保持 IMU Pitch 水平角。 */
}GimbalPitchMode;

typedef enum{
	CONTROL_REMOTE,
	CONTROL_KEYBOARD,
	CONTROL_OFF,
    CONTROL_DEBUG,
}ControlMode;

typedef enum
{
    CONTROL_REMOTE_SOURCE_NONE,
    CONTROL_REMOTE_SOURCE_DR16,
    CONTROL_REMOTE_SOURCE_VT13,
} ControlRemoteSource;

typedef enum
{
    GIMBAL_DEPLOY_OFF,        /* 折叠机构关闭。 */
    GIMBAL_DEPLOY_RETRACTING, /* 正在收回，Pitch 使用收回工况的限位。 */
    GIMBAL_DEPLOY_EXTENDING,  /* 正在展开，Pitch 保持过渡目标。 */
    GIMBAL_DEPLOY_EXTENDED,   /* 展开到位，允许正常手动或视觉跟踪。 */
    GIMBAL_DEPLOY_FOLDED,     /* 折叠到位。 */
} GimbalDeployState;

typedef enum
{
    FOLD_OUTPUT_IDLE,
    FOLD_OUTPUT_ENABLE,
    FOLD_OUTPUT_ZERO_TORQUE,
    FOLD_OUTPUT_POSITION,
    FOLD_OUTPUT_TORQUE,
} FoldOutputMode;

typedef struct
{
    FoldOutputMode mode;        /* 决定 CAN 发送使能、零力矩、位置或力矩指令。 */
    float position_rad;          /* 折叠电机位置指令，rad。 */
    float kp;                    /* MIT 位置增益，N·m/rad。 */
    float kd;                    /* MIT 速度增益，N·m/(rad/s)。 */
    float velocity_rad_s;        /* 规划速度或双环速度目标，rad/s，供调试观察。 */
    float mit_velocity_rad_s;    /* 实际写入 MIT 帧的速度指令，rad/s。 */
    float torque_nm;             /* 力矩模式下的折叠电机指令，N·m。 */
} FoldOutput;

/* Pitch 串级 PID：角度环输入 deg、输出 rad/s，速度环输出 N·m。 */
typedef struct
{
    PID_Info_TypeDef angle;
    PID_Info_TypeDef rate;
} PitchPidLoops;

/* 2026-12-25 Pitch 速度环二阶陷波器（10.5 Hz），enabled 可在 Watch 中开关做对比。 */
typedef struct
{
    bool enabled;
    float b0, b1, b2;
    float a1, a2;
    float x1, x2, y1, y2;
} PitchRateNotch;

/* 2026-12-11 Pitch 轴统一拥有目标、反馈、控制器、前馈参数和输出。 */
typedef struct
{
    struct
    {
        float angle_deg;       /* 本周期角度环目标，deg。 */
        float rate_rad_s;      /* 限幅后进入速度环的目标，rad/s。 */
        float reference_rate_rad_s; /* 限位后的视觉角速度前馈，rad/s。 */
        float accel_rad_s2;    /* 限位后的视觉目标角加速度，rad/s²。 */
        float error_deg;       /* 目标角减实测角，deg。 */
    } target;
    struct
    {
        float angle_deg;       /* 扣除水平标定后的惯导实测角，deg。 */
        float rate_rad_s;      /* 映射后的陀螺角速度，rad/s。 */
        float position_rad;    /* 编码器相对参考角，rad，用于机械限位。 */
    } measure;
    PitchPidLoops manual; /* 手动及展开保持使用的参数和历史状态。 */
    PitchPidLoops vision; /* 自瞄使用；目标失效后的手动接管仍使用本分支。 */
    volatile struct
    {
        float folded_gravity_nm;       /* 折叠及过渡时的水平重力补偿，N·m。 */
        float extended_gravity_cos_nm; /* 展开时的余弦补偿系数，N·m。 */
        float extended_gravity_sin_nm; /* 展开时的正弦补偿系数，N·m。 */
        float inertia_kg_m2;           /* 加速度前馈的等效惯量，kg·m²。 */
    } feedforward;
    PitchRateNotch rate_notch; /* 速度环 PID 输出后的 10.5 Hz 陷波（不作用于重力前馈）。 */
    struct
    {
        float feedback_nm;   /* 陷波后的速度环反馈力矩，总限幅前，N·m。 */
        float gravity_ff_nm; /* 重力前馈，总限幅前，N·m。 */
        float accel_ff_nm;   /* 加速度前馈，总限幅前，N·m。 */
        float torque_nm;     /* 总限幅和编码器限位后的最终力矩，N·m。 */
    } output;
    struct
    {
        GimbalPitchMode mode; /* 当前执行的 Pitch 模式。 */
        bool relock_pending;  /* 电机重连后等待锁定实测角。 */
    } status;
} PitchAxisState;

typedef struct
{
    struct
    {
        float position_rad;    /* 展开或收回的最终位置，rad。 */
        float error_rad;       /* 最终目标减当前位置，rad。 */
    } target;
    struct
    {
        float position_rad;    /* 本周期实测编码器位置，rad。 */
        float velocity_rad_s;  /* 本周期实测编码器速度，rad/s。 */
    } measure;
    FoldOutput output;         /* 本周期发给驱动器的命令。 */
    TrajectoryLimiter profile; /* 折叠轴加减速轨迹。 */
    struct
    {
        GimbalDeployState state; /* 折叠机构阶段，供 Pitch 选择工况。 */
        uint32_t last_feedback_count; /* 上次处理的反馈计数。 */
        uint8_t settled_samples; /* 连续到位的新反馈帧数。 */
        bool profile_active; /* 当前轨迹已初始化。 */
    } status;
} FoldControl;


/* 上板生成 Yaw 目标和反馈，下板负责闭环。 */
typedef struct
{
    struct
    {
        float angle_deg; /* 发给下板的绝对航向，deg。 */
        float error_deg; /* 目标减实测的最短航向角差，deg。 */
        float manual_rate_deg_s; /* 右杆轨迹的目标角速度，deg/s。 */
        float manual_accel_rad_s2; /* 右杆轨迹的目标角加速度，rad/s²。 */
    } target;
    struct
    {
        float angle_deg; /* 云台 IMU 航向，deg。 */
        float rate_rad_s; /* 映射后的云台陀螺角速度，rad/s。 */
    } measure;
    struct
    {
        float angle_deg; /* 重锁时锁定的实测航向，deg。 */
        uint8_t ack;     /* 已应答的下板重锁请求序号。 */
        bool hold;       /* 正在保持重锁目标。 */
    } relock;
    struct
    {
        bool active;           /* 整车档允许下板运行 Yaw 闭环。 */
        bool manual_reference; /* 本周期采用右杆速度轨迹。 */
        bool lower_online;    /* 下板 Yaw 状态已收到且未超时。 */
        bool lower_ready;     /* 下板当前报告 Yaw 就绪且状态未超时。 */
    } status;
} YawAxisState;

typedef struct
{
    PitchAxisState pitch;
    YawAxisState yaw;
    FoldControl fold;
    struct
    {
        /* 模板保留字段。 */
        float target_pitch_gyro;
        float target_yaw_gyro;
        float yaw_angle_ff;
        float pitch_min;
        float pitch_max;
    } legacy;
} GimbalInfo;

/* 控制周期使用的遥控快照和各输入链路的历史。 */
typedef struct
{
    Remote_Info_Typedef snapshot; /* 统一映射后的输入，与板间发送共用。 */
    ControlRemoteSource source;   /* 本周期选中的遥控链路。 */
    uint8_t source_frame_sequence; /* 上一拍输入源的原始序号。 */
    struct
    {
        bool armed; /* 右自定义键使能，暂停或切回 DR16 时清除。 */
        bool enable_key_released; /* 已观察到使能键释放，允许下一次按下。 */
        uint8_t frame_sequence; /* 上一拍处理的图传帧序号。 */
    } vt13;
    struct
    {
        uint16_t last_keys; /* 最近一帧按键，用于识别按下沿。 */
        uint8_t switches;  /* 最近实体拨杆档位。 */
        bool override;     /* 键盘覆盖实体拨杆的动作。 */
        bool spin;
        bool folded;
        bool stationary;
        bool stopped;      /* X 锁存失能。 */
        bool friction_disabled; /* G 关闭摩擦轮。 */
    } keyboard;
} ControlRemoteState;

typedef struct
{
    struct
    {
        ControlMode input;   /* 遥控、键鼠、关闭或调试。 */
        VehicleMode vehicle; /* 由映射后的拨杆选出的整车档。 */
    } mode;
    ControlRemoteState remote;
    GimbalInfo gimbal;
} ControlInfo;

/* CAN 读取所需的控制字段，不另存共享输出副本。 */
typedef struct
{
    struct
    {
        float torque_nm; /* 最终力矩，N·m。 */
        bool active; /* Pitch 模式未关闭。 */
        bool relock_pending; /* 等待反馈恢复并锁定实测角。 */
    } pitch;
    struct
    {
        float target_deg;  /* 绝对航向目标，deg。 */
        float rate_rad_s;  /* 轨迹目标角速度，rad/s。 */
        float accel_rad_s2; /* 轨迹目标角加速度，rad/s²。 */
        float angle_deg;   /* 实测航向，deg。 */
        float gyro_rad_s;  /* 实测角速度，rad/s。 */
        uint8_t reference_tag; /* 0x311 和 0x313 的轨迹标记。 */
        uint8_t relock_ack;   /* 重锁应答序号。 */
        bool active;        /* 下板应使能 Yaw 控制。 */
        bool vision;         /* 下板采用视觉控制分支。 */
        bool relock_hold;    /* 重锁握手期间保持目标。 */
        bool imu_stale;      /* IMU 无效或超过 50 ms 未更新。 */
    } yaw;
    FoldOutput fold;
    Remote_Info_Typedef remote_input; /* 同周期遥控快照，用于板间转发。 */
} ControlOutput;

/* 直接复制当前控制结果；控制计算中不阻塞，任务优先级须高于 CAN。 */
void control_get_output(ControlOutput *output);

/* Exported variables ----------------------------------------------------------*/
extern ControlInfo control_info;
extern float forward;

void control_task(void *argument);

#endif // CONTROL_TASK_H
