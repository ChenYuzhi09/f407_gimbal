#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include "cmsis_os.h"
#include "bsp_calibration_flash.h"

#define osKernelSysTick test_kernel_tick
#define osDelayUntil test_delay_until
uint32_t test_kernel_tick(void);
void test_delay_until(uint32_t *previous, uint32_t period);
#include "../User/App/Task/ins_task.c"

BMI088_Info_Typedef BMI088_Info;
static uint32_t now, last_good;
static unsigned sample, filter_inits, heater;
static jmp_buf done;
static uint8_t flash_records[BSP_CALIBRATION_FLASH_SLOTS][40];
static bool interrupt_flash_write;

/* 2026-11-19 主机测试从内存中的双槽读取零偏记录。 */
void bsp_calibration_flash_read(unsigned slot, void *data, size_t size)
{
    assert(slot < BSP_CALIBRATION_FLASH_SLOTS && size == sizeof(flash_records[0]));
    memcpy(data, flash_records[slot], size);
}

/* 2026-11-19 模拟成功写入或写提交标记前中断。 */
bool bsp_calibration_flash_write(unsigned slot, const uint32_t *words, size_t count)
{
    assert(slot < BSP_CALIBRATION_FLASH_SLOTS && count * sizeof(*words) == sizeof(flash_records[0]));
    memset(flash_records[slot], 0xFF, sizeof(flash_records[slot]));
    memcpy(flash_records[slot], words, (count - interrupt_flash_write) * sizeof(*words));
    return !interrupt_flash_write;
}

/* 2026-11-19 为主机测试提供固定 MCU 唯一标识。 */
void bsp_calibration_flash_uid(uint32_t uid[3]) { uid[0] = 1; uid[1] = 2; uid[2] = 3; }

uint32_t HAL_GetTick(void) { return now; }
uint32_t test_kernel_tick(void) { return now; }
float DWT_GetDeltaT(uint32_t *cycles)
{
    const uint32_t elapsed = now - *cycles;
    *cycles = now;
    return (float)elapsed / 1000.0f;
}
void Heat_Power_Control(uint16_t power) { heater = power; }

void BMI088_Info_Update(BMI088_Info_Typedef *info)
{
    if (!info->Offsets_Init) return;
    info->valid = sample != 1;
    info->Temperature = sample == 3 ? 61.0f : 30.0f;
    info->Accel[2] = 9.8f;
    info->Gyro[2] = 0.01f * (float)sample;
}

#if INS_ALGORITHM == INS_ALGORITHM_EKF
void QuaternionEKF_Init(Quaternion_Info_Typedef *q, float a, float b, float r, float *A, float *P)
{
    (void)q; (void)a; (void)b; (void)r; (void)A; (void)P;
    ++filter_inits;
}

void QuaternionEKF_Update(Quaternion_Info_Typedef *q, float gyro[3], float accel[3], float dt)
{
    (void)gyro; (void)accel;
    assert(dt == 0.001f);
    q->quat[0] = 1.0f;
    q->EulerAngle[0] = sample == 6 ? NAN : 0.01f * (float)sample;
    q->EulerAngle[1] = -0.1f;
    q->EulerAngle[2] = 0.2f;
}

#endif

void test_delay_until(uint32_t *previous, uint32_t period)
{
#if INS_ALGORITHM == INS_ALGORITHM_EKF
    static const bool expected[] = { false, false, true, false, true, false, false, true };
    assert(filter_inits == 1);
#else
    static const bool expected[] = { false, false, true, false, true, false, true, true };
#endif
    assert(period == 1 && *previous == now);
    if (expected[sample])
    {
        assert(ins_info.valid && ins_info.last_update_ms == now);
        assert(isfinite(ins_info.control.angle_deg.yaw));
#if INS_ALGORITHM == INS_ALGORITHM_EKF
        assert(ins_info.imu.quaternion[0] == 1.0f);
        assert(ins_info.imu.euler_zyx_rad.roll_x == 0.2f);
        assert(ins_info.imu.euler_zyx_rad.pitch_y == -0.1f);
        assert(ins_info.imu.euler_zyx_rad.yaw_z == Quaternion_Info.EulerAngle[0]);
        assert(ins_info.control.angle_deg.pitch == 0.2f * RadiansToDegrees);
        assert(ins_info.control.angle_deg.roll == -0.1f * RadiansToDegrees);
#else
        assert(memcmp(ins_info.imu.quaternion, vqf_info.q, sizeof(ins_info.imu.quaternion)) == 0);
        assert(ins_info.imu.quaternion[0] > 0.99f && ins_info.imu.quaternion[3] > 0.0f);
        assert(ins_info.control.angle_deg.yaw > 0.0f);
        assert(fabsf(ins_info.control.angle_deg.pitch) < 1e-4f);
        assert(ins_info.imu.accel_m_s2[2] == 9.8f);
#endif
        const float imu_angles[3] = {
            ins_info.imu.euler_zyx_rad.yaw_z,
            ins_info.imu.euler_zyx_rad.pitch_y,
            ins_info.imu.euler_zyx_rad.roll_x,
        };
        assert(ins_info.control.angle_rad.pitch == imu_angles[IMU_ANGLE_INDEX_PITCH]);
        assert(ins_info.control.angle_rad.yaw == imu_angles[IMU_ANGLE_INDEX_YAW]);
        assert(ins_info.control.angle_rad.roll == imu_angles[IMU_ANGLE_INDEX_ROLL]);
        assert(ins_info.control.angle_deg.pitch == ins_info.control.angle_rad.pitch * RadiansToDegrees);
        assert(ins_info.control.angle_deg.yaw == ins_info.control.angle_rad.yaw * RadiansToDegrees);
        assert(ins_info.control.angle_deg.roll == ins_info.control.angle_rad.roll * RadiansToDegrees);
        last_good = now;
    }
    else
    {
        assert(!ins_info.valid && ins_info.last_update_ms == last_good);
    }
    if (sample == 1 || sample == 3)
    {
        assert(heater == 0 && imu_temp_pid.Output == 0.0f);
        assert(imu_temp_pid.Err[0] == 0.0f && imu_temp_pid.Err[1] == 0.0f);
    }
    now += sample == 4 ? 21U : 1U;
    if (++sample == sizeof(expected)/sizeof(expected[0])) longjmp(done, 1);
}

static void run(uint32_t initial_tick)
{
    memset(&ins_info, 0, sizeof(ins_info));
    memset(&BMI088_Info, 0, sizeof(BMI088_Info));
    now = initial_tick;
    last_good = 0;
    sample = filter_inits = heater = 0;
    BMI088_Info.Offsets_Init = true;
    BMI088_Info.valid = true;
    if (setjmp(done) == 0) INS_Task(NULL);
    assert(ins_info.valid);
}

/* 2026-11-19 验证热态静止采样、运动拒绝、重复标定和失败时保留零偏。 */
static void test_calibration(void)
{
    uint32_t tick = UINT32_MAX - 5U;
    ins_calibration.request = true;
    ins_calibration_state_update(tick, true);
    assert(ins_calibration.state == INS_CALIBRATION_WARMING && !ins_calibration.request);
    tick += IMU_CALIBRATION_TEMP_STABLE_MS;
    ins_calibration_state_update(tick, true); /* Still cold. */
    BMI088_Info.Temperature = 40.0f;
    ins_calibration_state_update(tick, true);
    BMI088_Info.Accel[2] = 9.8f;
    memset(BMI088_Info.Gyro, 0, sizeof(BMI088_Info.Gyro));
    BMI088_Info.Offsets_Gyro_Z = -0.002f;
    BMI088_Info.Gyro[2] = -0.003f;
    tick += IMU_CALIBRATION_TEMP_STABLE_MS - 1U;
    ins_calibration_state_update(tick++, true);
    assert(ins_calibration.state == INS_CALIBRATION_WARMING && ins_calibration.window_samples == 0);
    ins_calibration_state_update(tick++, true);
    assert(ins_calibration.state == INS_CALIBRATION_SAMPLING && ins_calibration.window_samples == 1);
    BMI088_Info.Gyro[2] = 0.1f;
    ins_calibration_state_update(tick++, true);
    assert(ins_calibration.window_samples == 0);
#if INS_ALGORITHM == INS_ALGORITHM_VQF
    const float yaw = vqf_info.q[3];
    vqf_info.bias[2] = 0.001f;
    vqf_info.restDetected = true;
#endif
    /* 2026-12-15 模拟稳态维温，保存只关闭 PWM，不得丢失已建立的控制器状态。 */
    imu_temp_pid.PID_Calc_Clear(&imu_temp_pid);
    imu_temp_pid.Output = 420.0f;
    BMI088_Temp_Control(40.0f);
    assert(heater == 420U);
    const PID_Info_TypeDef temperature_pid_before_save = imu_temp_pid;
    for (unsigned i = 0; i < IMU_CALIBRATION_WINDOWS * IMU_CALIBRATION_SAMPLES; ++i)
    {
        /* 模拟实板静止噪声，传感器每次更新都会重新应用原零偏。 */
        BMI088_Info.Gyro[2] = -0.003f + (i % 2U == 0 ? 0.012f : -0.012f);
        const bool complete = i + 1U == IMU_CALIBRATION_WINDOWS * IMU_CALIBRATION_SAMPLES;
        assert(ins_calibration_state_update(tick++, true) == complete);
    }
    assert(ins_calibration.state == INS_CALIBRATION_SUCCEEDED);
    assert(ins_calibration.accepted_windows == IMU_CALIBRATION_WINDOWS);
    assert(ins_calibration.total_samples == IMU_CALIBRATION_WINDOWS * IMU_CALIBRATION_SAMPLES);
    assert(ins_calibration.saved);
    assert(heater == 0U);
    assert(memcmp(&imu_temp_pid, &temperature_pid_before_save, sizeof(imu_temp_pid)) == 0);
    BMI088_Temp_Control(40.0f);
    assert(heater == 420U);
    assert(fabsf(BMI088_Info.Offsets_Gyro_Z + 0.005f) < 1e-6f);
#if INS_ALGORITHM == INS_ALGORITHM_VQF
    assert(vqf_info.bias[2] == 0.0f && !vqf_info.restDetected && vqf_info.q[3] == yaw);
#endif

    ins_calibration.request = true;
    ins_calibration_state_update(tick, true);
    ins_calibration_state_update(tick + IMU_CALIBRATION_WARM_TIMEOUT_MS, true);
    assert(ins_calibration.state == INS_CALIBRATION_FAILED);
    assert(fabsf(BMI088_Info.Offsets_Gyro_Z + 0.005f) < 1e-6f);

    ins_calibration.request = true;
    ins_calibration_state_update(tick, true);
    tick += IMU_CALIBRATION_TEMP_STABLE_MS;
    BMI088_Info.Gyro[2] = 0.002f;
    for (unsigned i = 0; i < IMU_CALIBRATION_SAMPLES; ++i)
    {
        ins_calibration_state_update(tick++, true);
    }
    assert(ins_calibration.accepted_windows == 1U);
    BMI088_Info.Temperature = 37.0f;
    ins_calibration_state_update(tick++, true);
    assert(ins_calibration.state == INS_CALIBRATION_WARMING && ins_calibration.total_samples == 0U);
    BMI088_Info.Temperature = 40.0f;
    ins_calibration_state_update(tick, true);
    tick += IMU_CALIBRATION_TEMP_STABLE_MS;
    interrupt_flash_write = true;
    for (unsigned i = 0; i < IMU_CALIBRATION_WINDOWS * IMU_CALIBRATION_SAMPLES; ++i)
    {
        ins_calibration_state_update(tick++, true);
    }
    assert(ins_calibration.state == INS_CALIBRATION_SAVE_FAILED && ins_calibration.saved);
    assert(heater == 0U && imu_temp_pid.Output == 420.0f);
    BMI088_Temp_Control(40.0f);
    assert(heater == 420U);
    assert(fabsf(BMI088_Info.Offsets_Gyro_Z + 0.005f) < 1e-6f);

    /* 启动加载，校验失败或新槽未提交时继续使用上一条。 */
    BMI088_Info.Offsets_Gyro_Z = 0.0f;
    INSTask_Init();
    assert(ins_calibration.saved && fabsf(BMI088_Info.Offsets_Gyro_Z + 0.005f) < 1e-6f);
    const float new_offset[3] = { 0.001f, 0.002f, 0.003f };
    interrupt_flash_write = false;
    assert(imu_calibration_store_save(new_offset));
    INSTask_Init();
    assert(ins_calibration.saved && BMI088_Info.Offsets_Gyro_Z == new_offset[2]);
    flash_records[1][20] ^= 1U;
    INSTask_Init();
    assert(ins_calibration.saved && fabsf(BMI088_Info.Offsets_Gyro_Z + 0.005f) < 1e-6f);
}

int main(void)
{
    memset(flash_records, 0xFF, sizeof(flash_records));
    INSTask_Init();
    assert(!offsets_ready);
    now = 100U;
    TickType_t tick = now;
    uint32_t cycles = now - 1U, last_temp_ms = now - 5U;
    BMI088_Info.Offsets_Init = true;
    assert(!ins_update(&tick, &cycles, &last_temp_ms));
    assert(heater > 0U && ins_info.last_update_ms == 0U);

    test_calibration();
    run(1000);
    run(UINT32_MAX - 3U);
    puts("INS task: retries errors, resumes valid updates, preserves timestamps and restores calibrated offsets");
}
