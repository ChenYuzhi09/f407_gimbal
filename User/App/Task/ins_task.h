/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : INS_Task.h
  * @brief          : INS task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef INS_TASK_H
#define INS_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "quaternion.h"
#include "pid.h"


/* Exported types ------------------------------------------------------------*/
typedef enum
{
    INS_CALIBRATION_IDLE,
    INS_CALIBRATION_WARMING,
    INS_CALIBRATION_SAMPLING,
    INS_CALIBRATION_SUCCEEDED,
    INS_CALIBRATION_FAILED,
    INS_CALIBRATION_SAVE_FAILED,
    INS_CALIBRATION_REQUIRED,
    INS_CALIBRATION_DISABLED,
} InsCalibrationState;

typedef struct
{
    bool request; /* Watch 置 true 请求标定，由 INS 任务消费。 */
    InsCalibrationState state; /* 预热、采样、成功或失败阶段。 */
    uint32_t window_samples; /* 当前窗口样本数。 */
    uint32_t accepted_windows; /* 已通过质量检查的窗口数。 */
    uint32_t total_samples; /* 合格窗口及当前窗口的样本数。 */
    float gyro_std_rad_s[3]; /* 最近一次完整窗口的三轴标准差，rad/s。 */
    bool saved; /* 零偏保存状态，结合 state 判断本轮标定结果。 */
    float temperature_c; /* 标定流程观测的 IMU 温度，°C。 */
} InsCalibrationDebug;

/**
 * @brief 惯性导航系统（INS）的姿态、角速度和加速度。
 * 欧拉角索引见 config.h 的 IMU_ANGLE_INDEX_*，传感器轴映射见 IMU_GYRO_INDEX_* 和 IMU_ACCEL_INDEX_*。
 */
typedef struct
{
    /* 最近一次姿态更新的状态。 */
    volatile bool valid;              /* 本次惯导更新是否成功，无单位。 */
    volatile uint32_t last_update_ms; /* 最近一次成功更新的 HAL 时间戳，ms。 */

    /* 按安装轴映射的控制量。 */
    struct
    {
        /* 按安装轴映射后的控制角，rad。 */
        struct
        {
            float pitch;
            float yaw; /* 单圈航向角。 */
            float roll;
        } angle_rad;

        /* 同一组控制角，度。 */
        struct
        {
            float pitch;
            float yaw;       /* 单圈航向角。 */
            float roll;
            float yaw_total; /* 连续航向角，含累计圈数。 */
        } angle_deg;

        /* 按安装轴映射的角速度，°/s。 */
        struct
        {
            float pitch;
            float yaw;
            float roll;
        } rate_deg_s;
    } control;

    /* IMU 坐标系的姿态与传感器测量。 */
    struct
    {
        float quaternion[4]; /* 姿态四元数，顺序为 w、x、y、z。 */

        /* 标准 ZYX 欧拉角，rad。 */
        struct
        {
            float roll_x;
            float pitch_y;
            float yaw_z;
        } euler_zyx_rad;

        float gyro_rad_s[3]; /* XYZ 角速度，已扣除零偏。 */
        float accel_m_s2[3]; /* XYZ 加速度，含重力，EKF 模式经二阶低通。 */
    } imu;
} InsInfo;

/* Exported variables ---------------------------------------------------------*/
/**
  * @brief the structure that contains the information for the INS.
  */
extern InsInfo ins_info;

#define INS_FEEDBACK_TIMEOUT_MS 50U

/* 2026-12-14 判断惯性导航（INS）反馈是否有效且未超时，时间差支持回绕。 */
static inline bool ins_is_fresh(const InsInfo *info, uint32_t now_ms)
{
    return info->valid && (uint32_t)(now_ms - info->last_update_ms) < INS_FEEDBACK_TIMEOUT_MS;
}

/* 云台停稳后在 Watch 将 request 置 true，其余成员由 INS 任务更新。 */
extern volatile InsCalibrationDebug ins_calibration;


/* Exported functions prototypes ---------------------------------------------*/

void INS_Task(void *argument);

#endif //INS_TASK_H

