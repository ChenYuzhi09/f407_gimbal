/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : config.h
  * @brief          : Configuare the Robot Functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/05/21
  * @version        : v1.0
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include "pid.h"

typedef struct
{
    PID_Parameter_Typedef angle; /* Pitch 角度环默认参数：输入 deg，输出 rad/s。 */
    PID_Parameter_Typedef rate;  /* Pitch 速度环默认参数：输入 rad/s，输出 N·m。 */
} PitchPidLoopDefaults;

typedef struct
{
    PitchPidLoopDefaults manual; /* 手动及过渡保持分支的上电默认值。 */
    PitchPidLoopDefaults vision; /* 视觉分支的上电默认值；运行时调 control_info.gimbal.pitch。 */
} PitchPidDefaults;

typedef struct
{
    float kp;             /* 折叠 MIT 位置增益，N·m/rad。 */
    float kd;             /* 折叠 MIT 速度阻尼，N·m/(rad/s)。 */
    float retract_end_kd; /* 收回末端的速度阻尼，N·m/(rad/s)。 */
} FoldMitParameter;

typedef enum
{
    FOLD_CONTROL_MIT,
    FOLD_CONTROL_CASCADE,
    FOLD_CONTROL_MIT_PROFILE, /* MIT 位置控制，梯形/三角形加减速轨迹。 */
} FoldControlMode;

typedef struct
{
    float max_speed_rad_s;              /* 轨迹最大速度幅值，rad/s。 */
    float acceleration_rad_s2;          /* 加速和减速使用同一限值。 */
    float extend_kd;                    /* 展开时 MIT 速度阻尼，N·m/(rad/s)。 */
    float retract_landing_distance_rad; /* 临近收回端时平滑减小制动强度。 */
    float retract_brake_decel_rad_s2;   /* 收回接近末端时的规划减速度，rad/s²。 */
    float retract_approach_kd;          /* 收回接近末端时的速度阻尼，N·m/(rad/s)。 */
} FoldProfileParameter;

typedef struct
{
    float position_kp;     /* 折叠位置误差 rad 转速度目标 rad/s。 */
    float speed_kp;        /* 折叠速度误差 rad/s 转力矩 N·m。 */
    float torque_limit_nm; /* 折叠双环力矩的绝对上限，N·m。 */
} FoldCascadeParameter;

typedef struct
{
    float run_speed_rad_s;           /* 折叠正常移动速度幅值，rad/s。 */
    float retract_end_speed_rad_s;   /* 收回末段速度幅值，rad/s。 */
    float retract_slow_distance_rad; /* 距收回端多远开始减速，rad。 */
    float retract_end_distance_rad;  /* 距收回端多远进入末段速度，rad。 */
} FoldMotionParameter;

/* PID 上电默认参数，数值定义在 config.c。 */
#ifdef __cplusplus
extern "C"
{
#endif
extern const PitchPidDefaults      pitch_pid_defaults;
extern const FoldMitParameter      fold_mit_defaults;
extern const FoldCascadeParameter  fold_cascade_defaults;
extern const FoldMotionParameter   fold_motion_defaults;
extern const FoldProfileParameter  fold_profile_defaults;
extern const PID_Parameter_Typedef imu_temp_pid_defaults;
/* 下标 0/1/2 分别对应摩擦轮电机 ID 1/2/3。 */
extern const PID_Parameter_Typedef shoot_friction_pid_defaults[3];
extern const PID_Parameter_Typedef shoot_feeder_pid_defaults;
#ifdef __cplusplus
}
#endif

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "stdlib.h"
#include "string.h"
#include "math.h"

/* PID 参数值集中在同目录的 config.c。 */
/* General physics and mathematics constants ---------------------------------*/

/**
 * @brief the value of local gravity acceleration
 */
#define GravityAccel 9.8035f

/**
  * @brief Euler's Number
  */
#define Euler_Number 2.718281828459045f

/**
 * @brief radian system rotation degrees system , 180.f/PI
 */
#define RadiansToDegrees 57.295779513f

/**
 * @brief degrees system rotation radian system , PI/180.f
 */
#define DegreesToRadians 0.01745329251f

/* Vision reslove constants -------------------------------------------------*/

/* 2026-12-18 发射输出总开关：0=正常按模式控制，1=所有模式关闭摩擦轮和拨弹。 */
#define SHOOT_OUTPUT_DISABLED 0

/* 2026-12-18 上位机枪口坐标系到下位机 C 板 IMU 坐标系的逆变换：
 * 上位机 Yaw = 本板 Yaw - 90°，上位机 Pitch = -本板 Pitch。
 * 下行目标角需转回本板坐标系后再进入云台闭环。 */
#define VISION_HOST_TO_IMU_YAW_OFFSET_RAD 1.5707963267948966f
#define VISION_HOST_TO_IMU_PITCH_SIGN     (-1.0f)

/* 2026-12-18 上位机视觉指令 100 ms 未更新时立即退回人工控制并停止开火。 */
#define VISION_TARGET_TIMEOUT_MS 100U
/* 自动开火只接受 100 ms 内的回包，避免按陈旧目标连续拨弹。 */
#define VISION_FIRE_TIMEOUT_MS 100U

/* 2026-12-20 按主机最新规格：主机 Pitch 字段 +UP 为正（本板内部 pitch = -host_pitch），
 * 主机侧限位收紧为 -24° ~ +28°。 */
#define VISION_PITCH_HARD_MIN_RAD (-0.418879f) /* -24°，最低允许低头角（对应本板 +24°）。 */
#define VISION_PITCH_HARD_MAX_RAD 0.488692f    /* +28°，最高允许抬头角（对应本板 -28°）。 */

/* 2026-12-18 速度前馈总开关：v1 目标角差分低通；v2 改用主机解析速度前馈。 */
#define VISION_VELOCITY_FF_ENABLE 1U

/* 2026-12-18 目标角速度前馈差分限幅和一阶低通系数；低通改为 0.5/0.5 以减小前馈相位滞后。 */
#define VISION_YAW_FF_MAX_RAD_S   3.0f
#define VISION_PITCH_FF_MAX_RAD_S 2.0f
#define VISION_FF_DT_MIN_S        0.005f
#define VISION_FF_DT_MAX_S        0.05f
#define VISION_FF_KEEP            0.50f
#define VISION_FF_NEW             0.50f

/* 2026-12-19 协议 v2 主机速度前馈：断帧 20 ms 超时，10 ms 线性衰减，
 * 从最后一帧有效算起总时长不超过 30 ms；ff_active 随超时/失效条件同步清零。 */
#define VISION_HOST_FF_TIMEOUT_MS    20U
#define VISION_HOST_FF_DECAY_TIME_MS 10U
/* 2026-12-25 实车黑匣子显示 0.5 增益补偿不足、残余滞后偏大，默认改为全量 1.0（Watch 仍可在 0~1 间调）。 */
#define VISION_HOST_FF_GAIN_DEFAULT  1.0f

/* 2026-12-18 协议 v2 目标角单步跳变保护；切入瞬间先与当前 IMU 姿态同步。 */
#define VISION_TARGET_MAX_STEP_RAD 0.3491f /* 单帧最多变化约 20°。 */

/**
 * @brief  Decision Marking mode
 *         0: select the minimum yaw armor
 *         1: select the minimum distance armor
 */
#define Yaw_Distance_Decision 0

/**
 * @brief the half width of little armor
 */
#define LittleArmor_HalfWidth 0.07f

/**
 * @brief the half width of Large armor
 */
#define LargeArmor_HalfWidth 0.1175f

/* IMU 配置：每项选择一个右侧选项，改完重新编译。 */

/* 姿态解算
 * INS_ALGORITHM_VQF  六轴 VQF
 * INS_ALGORITHM_EKF  EKF
 */
#define INS_ALGORITHM_DEFAULT INS_ALGORITHM_VQF

/* 陀螺仪零偏
 * IMU_CALIBRATION_FLASH_CALIBRATE  首次或重新校准用。读取已有零偏，允许 Watch 手动校准并保存。
 * IMU_CALIBRATION_FLASH_ONLY       校准结束后使用。只读已保存的零偏，缺少记录时姿态无效。
 * IMU_CALIBRATION_FIXED_OFFSET     使用手填的本板实测零偏，需定义 IMU_FIXED_GYRO_OFFSET_{X,Y,Z}_RAD_S。
 */
#define IMU_CALIBRATION_MODE_DEFAULT IMU_CALIBRATION_FLASH_CALIBRATE

/* 选项的内部编号。 */
#define INS_ALGORITHM_EKF               1U
#define INS_ALGORITHM_VQF               2U
#define IMU_CALIBRATION_FLASH_ONLY      0U
#define IMU_CALIBRATION_FLASH_CALIBRATE 1U
#define IMU_CALIBRATION_FIXED_OFFSET    2U

/* C 板的热态噪声和温度波动采用实测门限。 */
#define IMU_CALIBRATION_SAMPLES           5000U
#define IMU_CALIBRATION_MAX_SAMPLES       15000U
#define IMU_CALIBRATION_WINDOWS           6U
#define IMU_CALIBRATION_TEMP_TOLERANCE_C  2.0f
#define IMU_CALIBRATION_TEMP_STABLE_MS    10000U
#define IMU_CALIBRATION_WARM_TIMEOUT_MS   120000U
#define IMU_CALIBRATION_SAMPLE_TIMEOUT_MS 60000U
#define IMU_CALIBRATION_MAX_GYRO_RAD_S    0.05f
#define IMU_CALIBRATION_GYRO_STD_RAD_S    0.02f
#define IMU_CALIBRATION_ACCEL_STD_M_S2    0.15f
#define IMU_CALIBRATION_ACCEL_ERROR_M_S2  1.0f

/**
 * @brief 云台俯仰取四元数解算的绕 X 轴角（数学 Roll）。
 */
#define IMU_ANGLE_INDEX_PITCH 2U
/**
 * @brief 云台偏航取四元数解算的绕 Z 轴角（数学 Yaw）。
 */
#define IMU_ANGLE_INDEX_YAW 0U
/**
 * @brief 项目中的横滚字段取四元数解算的绕 Y 轴角（数学 Pitch）。
 */
#define IMU_ANGLE_INDEX_ROLL 1U

/**
 * @brief the index of pitch gyro update
 */
#define IMU_GYRO_INDEX_PITCH 0U
/**
 * @brief the index of yaw gyro update
 */
#define IMU_GYRO_INDEX_YAW 2U
/**
 * @brief the index of roll gyro update
 */
#define IMU_GYRO_INDEX_ROLL 1U

/**
 * @brief the index of pitch accel update
 */
#define IMU_ACCEL_INDEX_PITCH 0U
/**
 * @brief the index of yaw accel update
 */
#define IMU_ACCEL_INDEX_YAW 2U
/**
 * @brief the index of roll accel update
 */
#define IMU_ACCEL_INDEX_ROLL 1U

#define YAW_STICK_DEADBAND         10      /* 右摇杆横向中位死区，单位为遥控原始计数。 */
#define YAW_MANUAL_MAX_DEG_S       210.0f  /* 遥控右杆满行程的 Yaw 目标角速度。 */
#define YAW_MANUAL_ACCEL_DEG_S2    3500.0f /* 持杆和换向的速度变化上限，起步到满速约 60 ms。 */
#define PITCH_STICK_DEADBAND       10      /* 右摇杆纵向中位死区，单位为遥控原始计数。 */
#define GIMBAL_MOUSE_DEG_PER_COUNT 0.01f   /* VT13 每帧鼠标计数对应的手动角度增量。 */

/* 折叠时用水平尺测得的 IMU 读数（°），作为展开过程的保持目标。 */
#define PITCH_FOLDED_IMU_LEVEL_DEG (-0.8607f)

/* 展开状态的 Pitch 标定。编码器以 π 为零点，低头方向为正。 */
/* 展开后云台实际水平时的 IMU 读数（°）。暂为 0，待展开实测后填写。 */
#define PITCH_EXTENDED_IMU_LEVEL_DEG 0.0f

/* 展开工况的 Pitch 零点（rad），回绕由设备层按 P_MAX 处理。 */
#define PITCH_ENCODER_CENTER_RAD 3.141593f

/* 抬头软限位（rad），相对于编码器参考角，抬头为负。 */
#define PITCH_ENCODER_HEAD_UP_RAD (-0.6f)

/* 抬头目标提前 0.01 rad 停止，给保持和制动留出余量。 */
#define PITCH_ENCODER_HEAD_UP_TARGET_RAD (-0.59f)

/* 低头软限位（rad），相对于编码器参考角，低头为正。 */
#define PITCH_ENCODER_HEAD_DOWN_RAD 0.35f

/* 收回及折叠到位后的低头软限位，取实测折叠水平编码器 -2.01093578 rad 的相对角。 */
#define PITCH_ENCODER_FOLDED_HEAD_DOWN_RAD 1.13f

/* 折叠及过渡时的水平重力前馈幅值（N·m）。 */
#define PITCH_GRAVITY_FF_DEFAULT_NM 0.62f
/* 2026-12-25 按 1 kHz sysid 收发时序闭环模型拟合真实重力负载，展开重力前馈改为 cos=0.64、sin=0.20，
 * 消除旧值（0.78/0.60）向上多托约 0.14 N·m 且在偏角侧放大至 ~0.24 N·m 的不对称偏置。 */
#define PITCH_EXTENDED_GRAVITY_COS_DEFAULT_NM 0.64f
#define PITCH_EXTENDED_GRAVITY_SIN_DEFAULT_NM 0.20f

/* 视觉加速度前馈的等效惯量（kg·m²），尚未标定，零值关闭该项。 */
#define PITCH_INERTIA_FF_DEFAULT_KG_M2 0.0f

/* 2026-12-25 Pitch 速度环 10.5 Hz 耦合模态陷波（gimbal_sysid Pitch 在 10.5 Hz 相干 0.930）。 */
#define PITCH_RATE_NOTCH_ENABLE     1U
#define PITCH_RATE_NOTCH_FREQ_HZ    10.5f
#define PITCH_RATE_NOTCH_DEPTH_DB   (-12.0f)
#define PITCH_RATE_NOTCH_Q          5.0f
#define PITCH_RATE_NOTCH_SAMPLE_HZ  1000.0f

/* 折叠轴两端角度和位置控制参数。 */
#define FOLD_CONTROL_DEFAULT                     FOLD_CONTROL_MIT_PROFILE
#define FOLD_RETRACTED_POS_RAD                   (-0.9531f) /* 折叠端实测电机位置（rad）。 */
#define FOLD_EXTENDED_POS_RAD                    1.0f       /* 展开时的电机原始位置（rad）。 */
#define FOLD_POSITION_TOL_RAD                    0.05f      /* 展开到位允许的位置误差（rad）。 */
#define FOLD_RETRACT_POSITION_TOL_RAD            0.025f     /* 收回静止实测约 -0.932 rad，距标定端约 0.021 rad。 */
#define FOLD_SETTLED_SPEED_RAD_S                 0.10f      /* 到位时允许的最大速度（rad/s）。 */
#define FOLD_PROFILE_RETRACT_SETTLED_SPEED_RAD_S 0.02f      /* 收回轨迹到零后，实速接近零才释放。 */
#define FOLD_POSITION_ERROR_MAX_RAD              0.10f      /* 用于限制位置项力矩的等效最大位置误差（rad）。 */
#define FOLD_PROFILE_EXTEND_ERROR_MAX_RAD        0.16f      /* 展开时允许更大的位置超前量。 */
#define FOLD_PROFILE_EXTEND_LOOKAHEAD_S          0.05f      /* 按规划速度前看 50 ms，起步时逐渐增加超前量。 */

#endif //ROBOT_CONFIG_H
