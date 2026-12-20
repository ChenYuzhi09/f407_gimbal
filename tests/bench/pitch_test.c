#include "pitch_test.h"

#include "config.h"
#include "gimbal_control.h"
#include "ins_task.h"
#include "motor.h"

#define PITCH_DEBUG_DEPLOY_TIMEOUT_MS 4000U
#define PITCH_DEBUG_BASELINE_MS       3000U
#define PITCH_DEBUG_SPIN_MS           6000U
#define PITCH_DEBUG_SPIN_DOWN_MS      1000U
#define PITCH_DEBUG_RETRACT_TIMEOUT_MS 4000U
#define PITCH_DEBUG_REMOTE_TIMEOUT_MS 100U
#define PITCH_DEBUG_STEP_SLOT_MS      1000U
#define PITCH_DEBUG_STEP_DEG          8.0f

typedef enum
{
    PITCH_DEBUG_IDLE,
    PITCH_DEBUG_DEPLOY,
    PITCH_DEBUG_BASELINE,
    PITCH_DEBUG_SPIN,
    PITCH_DEBUG_DONE,
    PITCH_DEBUG_STOPPED,
    PITCH_DEBUG_SPIN_DOWN,
    PITCH_DEBUG_RETRACT,
} PitchDebugPhase;

/* 写 1 定角试车，写 2 停止，写 3 阶跃试车。 */
volatile uint32_t pitch_debug_request;
volatile PitchDebugPhase pitch_debug_phase;
static uint32_t pitch_debug_phase_start_ms;
static bool pitch_debug_step_test;

#ifdef F407_PITCH_TEST
#define PITCH_DEBUG_CAPTURE_PERIOD_MS 20U
#define PITCH_DEBUG_CAPTURE_CAPACITY 1000U

typedef struct
{
    uint32_t elapsed_ms;
    uint32_t phase;
    float target_deg;
    float angle_deg;
    float gyro_rad_s;
    float pid_nm;
    float gravity_ff_nm;
    float output_nm;
    float fold_position_rad;
} PitchDebugSample;

volatile PitchDebugSample pitch_debug_samples[PITCH_DEBUG_CAPTURE_CAPACITY];
volatile uint32_t pitch_debug_sample_count;
static uint32_t pitch_debug_started_ms;
static uint32_t pitch_debug_sample_ms;
#endif

/* 2026-11-28 调试档展开、保持、旋转，停转后受控收回。 */
static bool pitch_test_mode_update(ControlInfo *control, const ControlTestInput *input)
{
    const GimbalDeployState deploy_state = control->gimbal.fold.status.state;
    const uint32_t now = input->now_ms;
    const PitchDebugPhase phase = pitch_debug_phase;
    const bool running = (phase >= PITCH_DEBUG_DEPLOY && phase <= PITCH_DEBUG_SPIN) ||
                         phase == PITCH_DEBUG_SPIN_DOWN || phase == PITCH_DEBUG_RETRACT;
    const bool start = input->command == CONTROL_TEST_START && input->option <= PITCH_TEST_STEP;
    const bool ready = input->left_switch == 1U && input->right_switch == 2U &&
                       input->remote_received && input->remote_age_ms < PITCH_DEBUG_REMOTE_TIMEOUT_MS;
    const bool imu_ready = ins_info.valid && (uint32_t)(now - ins_info.last_update_ms) < 50U;
    if (!ready || input->command == CONTROL_TEST_STOP || !imu_ready)
    {
        if (running || start)
        {
            pitch_debug_phase = PITCH_DEBUG_STOPPED;
        }
        return false;
    }
    if (!running)
    {
        if (!start)
        {
            return false;
        }
        pitch_debug_phase = PITCH_DEBUG_DEPLOY;
        pitch_debug_phase_start_ms = now;
        pitch_debug_step_test = input->option == PITCH_TEST_STEP;
#ifdef F407_PITCH_TEST
        pitch_debug_started_ms = now;
        pitch_debug_sample_count = 0U;
#endif
    }
    else
    {
        const uint32_t elapsed = now - pitch_debug_phase_start_ms;
        if (phase == PITCH_DEBUG_DEPLOY)
        {
            if (deploy_state == GIMBAL_DEPLOY_EXTENDED)
            {
                pitch_debug_phase = PITCH_DEBUG_BASELINE;
                pitch_debug_phase_start_ms = now;
            }
            else if (elapsed >= PITCH_DEBUG_DEPLOY_TIMEOUT_MS)
            {
                pitch_debug_phase = PITCH_DEBUG_STOPPED;
                return false;
            }
        }
        else if (phase == PITCH_DEBUG_RETRACT)
        {
            if (deploy_state == GIMBAL_DEPLOY_FOLDED || elapsed >= PITCH_DEBUG_RETRACT_TIMEOUT_MS)
            {
                pitch_debug_phase = deploy_state == GIMBAL_DEPLOY_FOLDED ? PITCH_DEBUG_DONE : PITCH_DEBUG_STOPPED;
                return false;
            }
        }
        else if (deploy_state != GIMBAL_DEPLOY_EXTENDED)
        {
            pitch_debug_phase = PITCH_DEBUG_STOPPED;
            return false;
        }
        else if (phase == PITCH_DEBUG_BASELINE && elapsed >= PITCH_DEBUG_BASELINE_MS)
        {
            pitch_debug_phase = PITCH_DEBUG_SPIN;
            pitch_debug_phase_start_ms = now;
        }
        else if (phase == PITCH_DEBUG_SPIN && elapsed >= PITCH_DEBUG_SPIN_MS)
        {
            pitch_debug_phase = PITCH_DEBUG_SPIN_DOWN;
            pitch_debug_phase_start_ms = now;
        }
        else if (phase == PITCH_DEBUG_SPIN_DOWN && elapsed >= PITCH_DEBUG_SPIN_DOWN_MS)
        {
            pitch_debug_phase = PITCH_DEBUG_RETRACT;
            pitch_debug_phase_start_ms = now;
        }
    }
    if (pitch_debug_phase == PITCH_DEBUG_SPIN)
    {
        control->mode.vehicle = VEHICLE_SPIN_EXTENDED;
    }
    else if (pitch_debug_phase == PITCH_DEBUG_RETRACT)
    {
        control->mode.vehicle = VEHICLE_STATIONARY_FOLDED;
    }
    else
    {
        control->mode.vehicle = VEHICLE_STATIONARY_EXTENDED;
    }
    return true;
}

/* 2026-11-29 小陀螺起转后按秒给定 Pitch 阶跃，负角抬头、正角低头。 */
static float pitch_test_offset_deg(uint32_t elapsed_ms)
{
    static const float offsets_deg[] = {0.0f, -PITCH_DEBUG_STEP_DEG, 0.0f, PITCH_DEBUG_STEP_DEG};
    const uint32_t slot = elapsed_ms / PITCH_DEBUG_STEP_SLOT_MS;
    return slot < sizeof(offsets_deg) / sizeof(offsets_deg[0]) ? offsets_deg[slot] : 0.0f;
}

/* 2026-12-02 试车起转后覆盖本拍 Pitch 目标，使用展开姿态的角度基准。 */
static void pitch_test_apply_target(ControlInfo *control, uint32_t now_ms)
{
    if (pitch_debug_step_test && pitch_debug_phase == PITCH_DEBUG_SPIN)
    {
        const float level_deg = PITCH_FOLDED_IMU_LEVEL_DEG - PITCH_EXTENDED_IMU_LEVEL_DEG;
        control->gimbal.pitch.target.angle_deg = level_deg +
            pitch_test_offset_deg(now_ms - pitch_debug_phase_start_ms);
    }
}

#ifdef F407_PITCH_TEST
/* 2026-11-29 试车期间每 20 ms 保存一帧，试车结束后由调试器读出。 */
static void pitch_test_capture(const ControlInfo *control, uint32_t now)
{
    const GimbalInfo *gimbal = &control->gimbal;
    const uint32_t count = pitch_debug_sample_count;
    if (count >= PITCH_DEBUG_CAPTURE_CAPACITY ||
        (count != 0U && now - pitch_debug_sample_ms < PITCH_DEBUG_CAPTURE_PERIOD_MS))
    {
        return;
    }

    pitch_debug_samples[count] = (PitchDebugSample) {
        .elapsed_ms = now - pitch_debug_started_ms,
        .phase = (uint32_t) pitch_debug_phase,
        .target_deg = gimbal->pitch.target.angle_deg,
        .angle_deg = gimbal->pitch.measure.angle_deg,
        .gyro_rad_s = gimbal->pitch.measure.rate_rad_s,
        .pid_nm = gimbal->pitch.output.feedback_nm,
        .gravity_ff_nm = gimbal->pitch.output.gravity_ff_nm,
        .output_nm = gimbal->pitch.output.torque_nm,
        .fold_position_rad = DM_Fold_Motor.Data.Position_Rad,
    };
    pitch_debug_sample_ms = now;
    pitch_debug_sample_count = count + 1U;
}
#endif

const ControlTest pitch_test = {
    .update = pitch_test_mode_update,
    .apply_target = pitch_test_apply_target,
#ifdef F407_PITCH_TEST
    .capture = pitch_test_capture,
#endif
};

/* 2026-12-02 旧请求值继续接受定角、停止和阶跃；由试车入口在临界区读取。 */
ControlTestCommand pitch_test_take_legacy_request(uint32_t *option)
{
    const uint32_t request = pitch_debug_request;
    pitch_debug_request = 0U;
    switch (request)
    {
    case 1U:
        *option = PITCH_TEST_HOLD;
        return CONTROL_TEST_START;
    case 2U:
        return CONTROL_TEST_STOP;
    case 3U:
        *option = PITCH_TEST_STEP;
        return CONTROL_TEST_START;
    default:
        return CONTROL_TEST_NO_COMMAND;
    }
}

/* 2026-12-02 上板通过现有板间帧报告 Pitch 试车是否已进入旋转阶段。 */
bool pitch_test_is_spinning(void)
{
    return pitch_debug_phase == PITCH_DEBUG_SPIN;
}
