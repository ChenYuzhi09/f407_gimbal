/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : INS_Task.c
  * @brief          : INS task
  * @author         : GrassFan Wang
  * @date           : 205/01/22
  * @version        : v1.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "ins_config.h"
#include "ins_task.h"
#include "bsp_tim.h"
#include "bsp_dwt.h"
#include "vqf.h"
#include "bmi088.h"
#include "imu_calibration_store.h"
#include "quaternion.h"
#include "lpf.h"
#include "main.h"

#define INS_TEMP_TARGET_C 40.0f
/**
  * @brief the structure that contains the information for the INS.
  */
InsInfo ins_info;

/* 上次单圈角和累计圈数用于计算连续 Yaw。 */
static float last_yaw_deg;
static int16_t yaw_turn_count;
volatile InsCalibrationDebug ins_calibration;

static bool offsets_ready;

#if IMU_CALIBRATION_ENABLE
static struct
{
    uint32_t request_ms, sample_start_ms, stable_start_ms;
    uint32_t count, attempts;
    bool stable;
    float gyro_mean[3], gyro_m2[3], accel_mean[3], accel_m2[3], offset_sum[3];
} calibration;

/* 2026-12-12 重置当前静止采样窗口。 */
static void ins_calibration_window_reset(void)
{
    calibration.count = 0;
    memset(calibration.gyro_mean, 0, sizeof(calibration.gyro_mean));
    memset(calibration.gyro_m2, 0, sizeof(calibration.gyro_m2));
    memset(calibration.accel_mean, 0, sizeof(calibration.accel_mean));
    memset(calibration.accel_m2, 0, sizeof(calibration.accel_m2));
    ins_calibration.window_samples = 0;
}

#endif

#if INS_ALGORITHM == INS_ALGORITHM_EKF
/* Private variables ---------------------------------------------------------*/
/**
  * @brief the array that contains the data of LPF2p coefficients.
  */
static float INS_LPF2p_Alpha[3]={1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f};
/**
  * @brief the structure that contains the Information of accel LPF2p.
  */
LowPassFilter2p_Info_TypeDef INS_AcceLPF2p[3];  

/**
  * @brief the Initialize data of state transition matrix.
  */
static float QuaternionEKF_A_Data[36]={1, 0, 0, 0, 0, 0,
                                       0, 1, 0, 0, 0, 0,
                                       0, 0, 1, 0, 0, 0,
                                       0, 0, 0, 1, 0, 0,
                                       0, 0, 0, 0, 1, 0,
                                       0, 0, 0, 0, 0, 1};
/**
  * @brief the Initialize data of posteriori covariance matrix.
  */
static float QuaternionEKF_P_Data[36]= {100000, 0.1, 0.1, 0.1, 0.1, 0.1,
                                        0.1, 100000, 0.1, 0.1, 0.1, 0.1,
                                        0.1, 0.1, 100000, 0.1, 0.1, 0.1,
                                        0.1, 0.1, 0.1, 100000, 0.1, 0.1,
                                        0.1, 0.1, 0.1, 0.1, 100, 0.1,
                                        0.1, 0.1, 0.1, 0.1, 0.1, 100};
static Quaternion_Info_Typedef Quaternion_Info;
#else
VqfInfo vqf_info;
#endif

PID_Info_TypeDef imu_temp_pid;

/* Private function prototypes -----------------------------------------------*/
/**
 * @brief Initializes the INS_Task.
 */
static void INSTask_Init(void);
static void ins_temperature_stop(void);
/**
  * @brief  Control the BMI088 temperature
  */
static void BMI088_Temp_Control(float temp);

/* USER CODE BEGIN Header_INS_Task */
/**
  * @brief  Function implementing the StartINSTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_INS_Task */
/* 2026-12-12 推进热态校准。需要丢弃擦写前的采样并重置时基时返回 true。 */
static bool ins_calibration_state_update(uint32_t now_ms, bool sample_valid)
{
#if IMU_CALIBRATION_ENABLE
    const bool active = ins_calibration.state == INS_CALIBRATION_WARMING ||
                        ins_calibration.state == INS_CALIBRATION_SAMPLING;
    const bool requested = ins_calibration.request;
    ins_calibration.request = false;
    if (!sample_valid)
    {
        if (active || requested)
        {
            ins_calibration.state = INS_CALIBRATION_FAILED;
        }
        return false;
    }
    if (!active)
    {
        if (!requested)
        {
            return false;
        }
        ins_calibration = (InsCalibrationDebug){
            .state = INS_CALIBRATION_WARMING,
            .saved = ins_calibration.saved,
            .temperature_c = BMI088_Info.Temperature,
        };
        memset(&calibration, 0, sizeof(calibration));
        calibration.request_ms = now_ms;
    }
    if ((uint32_t)(now_ms - calibration.request_ms) >= IMU_CALIBRATION_WARM_TIMEOUT_MS)
    {
        ins_calibration.state = INS_CALIBRATION_FAILED;
        return false;
    }
    const bool warm = fabsf(BMI088_Info.Temperature - INS_TEMP_TARGET_C)
                      <= IMU_CALIBRATION_TEMP_TOLERANCE_C;
    if (!warm)
    {
        calibration.stable = false;
        calibration.attempts = 0;
        memset(calibration.offset_sum, 0, sizeof(calibration.offset_sum));
        ins_calibration_window_reset();
        ins_calibration.accepted_windows = 0;
        ins_calibration.total_samples = 0;
        ins_calibration.state = INS_CALIBRATION_WARMING;
        return false;
    }
    if (ins_calibration.state == INS_CALIBRATION_WARMING)
    {
        if (!calibration.stable)
        {
            calibration.stable = true;
            calibration.stable_start_ms = now_ms;
        }
        if ((uint32_t)(now_ms - calibration.stable_start_ms) < IMU_CALIBRATION_TEMP_STABLE_MS)
        {
            return false;
        }
        calibration.sample_start_ms = now_ms;
        ins_calibration.state = INS_CALIBRATION_SAMPLING;
    }
    if ((uint32_t)(now_ms - calibration.sample_start_ms) >= IMU_CALIBRATION_SAMPLE_TIMEOUT_MS
        || calibration.attempts >= IMU_CALIBRATION_MAX_SAMPLES)
    {
        ins_calibration.state = INS_CALIBRATION_FAILED;
        return false;
    }
    calibration.attempts++;
    const float gyro[3] = { BMI088_Info.Gyro[0] + BMI088_Info.Offsets_Gyro_X,
                            BMI088_Info.Gyro[1] + BMI088_Info.Offsets_Gyro_Y,
                            BMI088_Info.Gyro[2] + BMI088_Info.Offsets_Gyro_Z };
    float accel_norm2 = 0.0f;
    bool still = true;
    for (uint8_t axis = 0; axis < 3U; axis++)
    {
        still = still && isfinite(gyro[axis]) && isfinite(BMI088_Info.Accel[axis])
                && fabsf(gyro[axis]) <= IMU_CALIBRATION_MAX_GYRO_RAD_S;
        accel_norm2 += BMI088_Info.Accel[axis] * BMI088_Info.Accel[axis];
    }
    still = still && isfinite(accel_norm2)
            && fabsf(sqrtf(accel_norm2) - 9.80665f) <= IMU_CALIBRATION_ACCEL_ERROR_M_S2;
    if (!still)
    {
        ins_calibration_window_reset();
    }
    else
    {
        calibration.count++;
        for (uint8_t axis = 0; axis < 3U; axis++)
        {
            float delta = gyro[axis] - calibration.gyro_mean[axis];
            calibration.gyro_mean[axis] += delta / (float)calibration.count;
            calibration.gyro_m2[axis] += delta * (gyro[axis] - calibration.gyro_mean[axis]);
            delta = BMI088_Info.Accel[axis] - calibration.accel_mean[axis];
            calibration.accel_mean[axis] += delta / (float)calibration.count;
            calibration.accel_m2[axis] += delta * (BMI088_Info.Accel[axis] - calibration.accel_mean[axis]);
        }
        if (calibration.count >= IMU_CALIBRATION_SAMPLES)
        {
            for (uint8_t axis = 0; axis < 3U; axis++)
            {
                const float std = sqrtf(fmaxf(0.0f, calibration.gyro_m2[axis]
                                                       / (float)(calibration.count - 1U)));
                ins_calibration.gyro_std_rad_s[axis] = std;
                still = still && std <= IMU_CALIBRATION_GYRO_STD_RAD_S
                    && calibration.accel_m2[axis] / (float)(calibration.count - 1U)
                       <= IMU_CALIBRATION_ACCEL_STD_M_S2 * IMU_CALIBRATION_ACCEL_STD_M_S2;
            }
            if (still)
            {
                for (uint8_t axis = 0; axis < 3U; axis++)
                {
                    calibration.offset_sum[axis] += calibration.gyro_mean[axis];
                }
                ins_calibration.accepted_windows++;
                calibration.attempts = 0;
            }
            ins_calibration_window_reset();
        }
    }
    ins_calibration.window_samples = calibration.count;
    ins_calibration.total_samples = ins_calibration.accepted_windows
                                        * IMU_CALIBRATION_SAMPLES + calibration.count;
    if (ins_calibration.accepted_windows >= IMU_CALIBRATION_WINDOWS)
    {
        float offset[3];
        for (uint8_t axis = 0; axis < 3U; axis++)
        {
            offset[axis] = calibration.offset_sum[axis] / (float)IMU_CALIBRATION_WINDOWS;
        }
        /* 2026-12-15 单 Bank 擦写期间暂停加热，保留增量式温控 PID 的维温输出和历史。 */
        Heat_Power_Control(0);
        ins_info.valid = false;
        const bool saved = imu_calibration_store_save(offset);
        ins_calibration.request = false;
        if (saved)
        {
            BMI088_Info.Offsets_Gyro_X = offset[0];
            BMI088_Info.Offsets_Gyro_Y = offset[1];
            BMI088_Info.Offsets_Gyro_Z = offset[2];
            offsets_ready = true;
#if INS_ALGORITHM == INS_ALGORITHM_VQF
            vqf_reset_bias(&vqf_info);
#endif
            ins_calibration.saved = true;
            ins_calibration.state = INS_CALIBRATION_SUCCEEDED;
        }
        else
        {
            ins_calibration.state = INS_CALIBRATION_SAVE_FAILED;
        }
        return true;
    }
#else
    ins_calibration.request = false;
    (void)now_ms;
    (void)sample_valid;
#endif
    return false;
}

/* 2026-12-14 停止惯性测量单元（IMU）加热并清理温控比例积分微分（PID）历史。 */
static void ins_temperature_stop(void)
{
    Heat_Power_Control(0);
    imu_temp_pid.PID_Calc_Clear(&imu_temp_pid);
}

/* 2026-11-20 更新惯性导航数据并返回本次姿态采样是否有效。 */
static bool ins_update(TickType_t *tick, uint32_t *last_cycles, uint32_t *last_temp_ms)
{
    const float dt = DWT_GetDeltaT(last_cycles);
    BMI088_Info_Update(&BMI088_Info);
    const float temperature = BMI088_Info.Temperature;
    ins_calibration.temperature_c = temperature;
    const uint32_t now = HAL_GetTick();
    const bool sample_valid = BMI088_Info.valid && isfinite(temperature) && temperature < 60.0f;
#if INS_ALGORITHM == INS_ALGORITHM_VQF
    const bool solver_fault = vqf_info.fault;
#else
    const bool solver_fault = false;
#endif
    if (!sample_valid || solver_fault)
    {
        ins_calibration_state_update(now, false);
        ins_temperature_stop();
        return false;
    }
    if ((uint32_t)(now - *last_temp_ms) >= 5U)
    {
        *last_temp_ms = now;
        BMI088_Temp_Control(temperature);
    }
    if (ins_calibration_state_update(now, true))
    {
        (void)DWT_GetDeltaT(last_cycles);
        *tick = osKernelSysTick();
        return false;
    }
    /* 跳过失去连续采样的长间隔，下一周期从新的时基继续。 */
    if (!offsets_ready || !(dt > 0.0f && dt <= 0.02f))
    {
        return false;
    }

    float angles[3];
    memcpy(ins_info.imu.gyro_rad_s, BMI088_Info.Gyro, sizeof(ins_info.imu.gyro_rad_s));
#if INS_ALGORITHM == INS_ALGORITHM_VQF
    memcpy(ins_info.imu.accel_m_s2, BMI088_Info.Accel, sizeof(ins_info.imu.accel_m_s2));
    if (!vqf_update(&vqf_info, ins_info.imu.gyro_rad_s, ins_info.imu.accel_m_s2, dt))
    {
        ins_calibration_state_update(now, false);
        ins_temperature_stop();
        return false;
    }
    if (!vqf_info.ready)
    {
        return false;
    }
    const float *q = vqf_info.q;
    angles[0] = atan2f(2.0f * (q[0]*q[3] + q[1]*q[2]), 1.0f - 2.0f * (q[2]*q[2] + q[3]*q[3]));
    angles[1] = asinf(fminf(1.0f, fmaxf(-1.0f, 2.0f * (q[0]*q[2] - q[1]*q[3]))));
    angles[2] = atan2f(2.0f * (q[0]*q[1] + q[2]*q[3]), 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]));
#else
    for (unsigned i = 0; i < 3U; ++i)
    {
        ins_info.imu.accel_m_s2[i] = LowPassFilter2p_Update(&INS_AcceLPF2p[i], BMI088_Info.Accel[i]);
    }
    QuaternionEKF_Update(&Quaternion_Info, ins_info.imu.gyro_rad_s, ins_info.imu.accel_m_s2, dt);
    const float *q = Quaternion_Info.quat;
    memcpy(angles, Quaternion_Info.EulerAngle, sizeof(angles));
#endif
    if (!isfinite(angles[0]) || !isfinite(angles[1]) || !isfinite(angles[2]))
    {
        Heat_Power_Control(0);
        return false;
    }
    memcpy(ins_info.imu.quaternion, q, sizeof(ins_info.imu.quaternion));

    /* 2026-12-11 发布标准 ZYX 欧拉角，工程俯仰和横滚另按安装轴映射。 */
    ins_info.imu.euler_zyx_rad.roll_x  = angles[2];
    ins_info.imu.euler_zyx_rad.pitch_y = angles[1];
    ins_info.imu.euler_zyx_rad.yaw_z   = angles[0];

    /* 按安装轴发布工程角度，同时提供 rad 和 °。 */
    ins_info.control.angle_rad.pitch = angles[IMU_ANGLE_INDEX_PITCH];
    ins_info.control.angle_rad.yaw   = angles[IMU_ANGLE_INDEX_YAW];
    ins_info.control.angle_rad.roll  = angles[IMU_ANGLE_INDEX_ROLL];
    ins_info.control.angle_deg.pitch = ins_info.control.angle_rad.pitch * RadiansToDegrees;
    ins_info.control.angle_deg.yaw   = ins_info.control.angle_rad.yaw * RadiansToDegrees;
    ins_info.control.angle_deg.roll  = ins_info.control.angle_rad.roll * RadiansToDegrees;

    /* Update the yaw total angle */
    if (ins_info.control.angle_deg.yaw - last_yaw_deg < -180.f)
    {
        yaw_turn_count++;
    }
    else if (ins_info.control.angle_deg.yaw - last_yaw_deg > 180.f)
    {
        yaw_turn_count--;
    }
    last_yaw_deg = ins_info.control.angle_deg.yaw;

    ins_info.control.angle_deg.yaw_total = ins_info.control.angle_deg.yaw + yaw_turn_count * 360.f;

    /* Update the INS gyro in degrees */
    ins_info.control.rate_deg_s.pitch = ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_PITCH] * RadiansToDegrees;
    ins_info.control.rate_deg_s.yaw   = ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_YAW] * RadiansToDegrees;
    ins_info.control.rate_deg_s.roll  = ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_ROLL] * RadiansToDegrees;

    ins_info.last_update_ms = HAL_GetTick();
    return true;
}

void INS_Task(void *argument)
{
    /* 任务启动时初始化传感器、滤波器和温度控制。 */
    INSTask_Init();
    uint32_t last_cycles = 0;
    (void)DWT_GetDeltaT(&last_cycles);
    uint32_t last_temp_ms = HAL_GetTick() - 5U;
    for (;;)
    {
        TickType_t tick = osKernelSysTick();
        ins_info.valid = ins_update(&tick, &last_cycles, &last_temp_ms);

        /* 超时后跳过已经错过的周期，避免高优先级 INS 连续补跑。 */
        const TickType_t now = osKernelSysTick();
        if ((TickType_t)(now - tick) >= 1U)
        {
            tick = now;
        }
        osDelayUntil(&tick, 1);
    }
}
//------------------------------------------------------------------------------
/**
 * @brief Initializes the INS_Task.
 */
static void INSTask_Init(void)
{
    last_yaw_deg = 0.0f;
    yaw_turn_count = 0;
    float offset[3] = {0};
#if IMU_CALIBRATION_MODE == IMU_CALIBRATION_FIXED_OFFSET
    offset[0] = IMU_FIXED_GYRO_OFFSET_X_RAD_S;
    offset[1] = IMU_FIXED_GYRO_OFFSET_Y_RAD_S;
    offset[2] = IMU_FIXED_GYRO_OFFSET_Z_RAD_S;
    offsets_ready = fabsf(offset[0]) <= IMU_CALIBRATION_MAX_GYRO_RAD_S &&
                    fabsf(offset[1]) <= IMU_CALIBRATION_MAX_GYRO_RAD_S &&
                    fabsf(offset[2]) <= IMU_CALIBRATION_MAX_GYRO_RAD_S;
    ins_calibration = (InsCalibrationDebug){
        .state = offsets_ready ? INS_CALIBRATION_DISABLED : INS_CALIBRATION_FAILED,
    };
    if (!offsets_ready)
    {
        memset(offset, 0, sizeof(offset));
    }
#else
    offsets_ready = imu_calibration_store_load(offset);
    ins_calibration = (InsCalibrationDebug){
#if IMU_CALIBRATION_ENABLE
        .state = INS_CALIBRATION_IDLE,
#else
        .state = offsets_ready ? INS_CALIBRATION_DISABLED : INS_CALIBRATION_REQUIRED,
#endif
        .saved = offsets_ready,
    };
#endif
    BMI088_Info.Offsets_Gyro_X = offset[0];
    BMI088_Info.Offsets_Gyro_Y = offset[1];
    BMI088_Info.Offsets_Gyro_Z = offset[2];
    PID_InitWithParam(&imu_temp_pid, PID_VELOCITY, &imu_temp_pid_defaults);
#if INS_ALGORITHM == INS_ALGORITHM_VQF
    vqf_init(&vqf_info, 0.001f);
#else
    for (unsigned i = 0; i < 3U; ++i)
    {
        LowPassFilter2p_Init(&INS_AcceLPF2p[i], INS_LPF2p_Alpha);
    }
    QuaternionEKF_Init(&Quaternion_Info, 10.f, 0.001f, 1000000.f, QuaternionEKF_A_Data, QuaternionEKF_P_Data);
#endif
}
//------------------------------------------------------------------------------
/**
  * @brief  Control the BMI088 temperature
  * @param  temp  measure of the BMI088 temperature
  * @retval none
  */
static void BMI088_Temp_Control(float temp)
{
	PID_Calculate(&imu_temp_pid, INS_TEMP_TARGET_C, temp);
	
	VAL_LIMIT(imu_temp_pid.Output,0.0f,2000.0f);

	Heat_Power_Control((uint16_t)imu_temp_pid.Output);
}
//------------------------------------------------------------------------------


