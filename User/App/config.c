/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : config.c
  * @brief          : Configuare the Robot Functions 
  * @author         : 
  * @date           : 
  * @version        : v1.0
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */
#include "config.h"
#include "gimbal_control.h"
#include "ins_task.h"

/* Pitch 角度环输出 rad/s，角速度环输出 N·m。
 * control_info.gimbal.pitch.manual.angle.param
 * control_info.gimbal.pitch.manual.rate.param
 * control_info.gimbal.pitch.vision.angle.param
 * control_info.gimbal.pitch.vision.rate.param
 */
const PitchPidDefaults pitch_pid_defaults = {
    .manual = {
        /* 2026-12-18 抑制约 10.7Hz 极限环，回退到上一版稳定参数。 */
        .angle = {
            .kp = 0.6f,
            .ki = 0.0f,
            .kd = 1.0f,
            .limit_integral = 400.0f, /* Ki 为零，暂不使用角度积分。 */
            .limit_output = 40.0f,
        },
        /* 2026-12-15 积分建立速度降低十倍，保留 ±0.2 N·m 的最大静态补偿。 */
        .rate = { .kp = 0.4f, .ki = 0.004f, .limit_integral = 50.0f, .limit_output = 3.0f },
    },
    .vision = {
        /* 2026-12-25 sysid 拟合对象（J≈0.0136 kg·m²、库仑摩擦 0.14 N·m、静摩擦 0.207 N·m）整定：
         * 降低误差微分 kd 防 100 Hz 阶梯尖峰，提高内环速度环 kp 增强阻尼以克服静摩擦死区；
         * 积分上限放宽至 ±0.4 N·m 使积分自身可突破 0.207 N·m 静摩擦，手动分支保持不变。 */
        .angle = {
            .kp = 0.62f,
            .ki = 0.0f,
            .kd = 0.2f,
            .limit_integral = 400.0f,
            .limit_output = 40.0f,
        },
        .rate = { .kp = 2.0f, .ki = 0.004f, .limit_integral = 100.0f, .limit_output = 3.0f },
    },
};

/* Fold 使用达妙 MIT 位置和速度增益。
 * fold_mit_param.kp
 * fold_mit_param.kd
 * fold_mit_param.retract_end_kd
 */
const FoldMitParameter fold_mit_defaults = {
    .kp = 45.0f,
    .kd = 0.5f,
    .retract_end_kd = 0.3f,
};

/* 双环初值，位置环输出 rad/s，速度环输出 N·m。
 * fold_cascade_param.position_kp
 * fold_cascade_param.speed_kp
 * fold_cascade_param.torque_limit_nm
 */
const FoldCascadeParameter fold_cascade_defaults = {
    .position_kp = 2.0f,
    .speed_kp = 12.0f,
    .torque_limit_nm = 3.2f,
};

/* 两种模式共用运行速度和收回减速区间。 */
const FoldMotionParameter fold_motion_defaults = {
    .run_speed_rad_s = 1.8f,
    .retract_end_speed_rad_s = 0.20f,
    .retract_slow_distance_rad = 0.65f,
    .retract_end_distance_rad = 0.15f,
};

/* 2026-11-26 展开约 0.76 s；收回全速走前段，末段降速后停稳。 */
const FoldProfileParameter fold_profile_defaults = {
    .max_speed_rad_s = 4.4f,
    .acceleration_rad_s2 = 18.0f,
    .extend_kd = 0.4f,
    .retract_landing_distance_rad = 0.04f,
    .retract_brake_decel_rad_s2 = 8.0f,
    .retract_approach_kd = 1.7f,
};

/* 2026-12-02 三路摩擦轮独立 PID（比例积分微分）参数，输出为 C610 电流指令。 */
const PID_Parameter_Typedef shoot_friction_pid_defaults[3] = {
    [0] = { /* 电机 ID 1。 */
        .kp = 15.0f,
        .ki = 0.08f,
        .limit_integral = 5000.0f,
        .limit_output = 10000.0f,
    },
    [1] = { /* 电机 ID 2。 */
        .kp = 15.0f,
        .ki = 0.08f,
        .limit_integral = 5000.0f,
        .limit_output = 10000.0f,
    },
    [2] = { /* 电机 ID 3。 */
        .kp = 15.0f,
        .ki = 0.08f,
        .limit_integral = 5000.0f,
        .limit_output = 10000.0f,
    },
};

/* 2026-11-23 拨弹速度环，输出为 C610 电流指令。 */
const PID_Parameter_Typedef shoot_feeder_pid_defaults = {
    .kp = 14.0f,
    .ki = 0.1f,
    .limit_integral = 5000.0f,
    .limit_output = 10000.0f,
};

/* IMU 温控 Watch 路径 imu_temp_pid.param */
const PID_Parameter_Typedef imu_temp_pid_defaults = {
    .kp = 600.0f,
    .ki = 0.1f, /* 按约 5 ms 的温控周期累加温差。 */
    .limit_output = 2000.0f,
};
