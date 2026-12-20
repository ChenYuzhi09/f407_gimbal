#include "control_test.h"
#include "pitch_test.h"

#include <stddef.h>
#include "main.h"
#include "remote_control.h"

volatile ControlTestId control_test_selected = CONTROL_TEST_PITCH;
volatile uint32_t control_test_option;
volatile ControlTestCommand control_test_command;
volatile ControlTestId control_test_active;

static const ControlTest *const control_tests[CONTROL_TEST_COUNT] = {
    [CONTROL_TEST_PITCH] = &pitch_test,
};

static uint8_t remote_sequence;
static uint32_t remote_update_ms;

/* 2026-12-02 每拍消费一次请求，只运行当前试验或尝试启动一项新试验。 */
bool control_test_state_update(ControlInfo *control, uint8_t left, uint8_t right, uint32_t now_ms)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    ControlTestId selected = control_test_selected;
    ControlTestCommand command = control_test_command;
    uint32_t option = control_test_option;
    control_test_command = CONTROL_TEST_NO_COMMAND;
    uint32_t legacy_option = 0U;
    const ControlTestCommand legacy = pitch_test_take_legacy_request(&legacy_option);
    const uint8_t sequence = remote_ctrl.frame_sequence;
    const bool received = remote_ctrl.received_frame;
    __set_PRIMASK(key);

    if (sequence != remote_sequence)
    {
        remote_sequence = sequence;
        remote_update_ms = now_ms;
    }

    ControlTestId test = control_test_active;
    if (test != CONTROL_TEST_NONE)
    {
        /* 启动请求不能打断当前试验，也不会延后执行。 */
        command = command == CONTROL_TEST_STOP || (test == CONTROL_TEST_PITCH && legacy == CONTROL_TEST_STOP)
                      ? CONTROL_TEST_STOP : CONTROL_TEST_NO_COMMAND;
    }
    else
    {
        if (command == CONTROL_TEST_NO_COMMAND && legacy == CONTROL_TEST_START)
        {
            selected = CONTROL_TEST_PITCH;
            command = legacy;
            option = legacy_option;
        }
        if (command != CONTROL_TEST_START || selected <= CONTROL_TEST_NONE ||
            selected >= CONTROL_TEST_COUNT || control_tests[selected] == NULL)
        {
            return false;
        }
        test = selected;
    }

    const ControlTestInput input = {
        .command = command,
        .option = option,
        .now_ms = now_ms,
        .remote_age_ms = now_ms - remote_update_ms,
        .left_switch = left,
        .right_switch = right,
        .remote_received = received,
    };
    const bool running = control_tests[test]->update(control, &input);
    control_test_active = running ? test : CONTROL_TEST_NONE;
    return running;
}

/* 2026-12-02 正常目标生成后，给当前试验覆盖本拍目标的机会。 */
void control_test_apply_target(ControlInfo *control, uint32_t now_ms)
{
    const ControlTest *test = control_tests[control_test_active];
    if (test != NULL && test->apply_target != NULL)
    {
        test->apply_target(control, now_ms);
    }
}

/* 2026-12-02 闭环计算后，由当前试验按自身格式保存采样。 */
void control_test_capture(const ControlInfo *control, uint32_t now_ms)
{
    const ControlTest *test = control_tests[control_test_active];
    if (test != NULL && test->capture != NULL)
    {
        test->capture(control, now_ms);
    }
}
