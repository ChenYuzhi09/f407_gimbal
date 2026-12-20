#ifndef CONTROL_TEST_H
#define CONTROL_TEST_H

#include "control_task.h"

typedef enum
{
    CONTROL_TEST_NONE,
    CONTROL_TEST_PITCH,
    CONTROL_TEST_COUNT,
} ControlTestId;

typedef enum
{
    CONTROL_TEST_NO_COMMAND,
    CONTROL_TEST_START,
    CONTROL_TEST_STOP,
} ControlTestCommand;

typedef struct
{
    ControlTestCommand command;
    uint32_t option;
    uint32_t now_ms;
    uint32_t remote_age_ms;
    uint8_t left_switch;
    uint8_t right_switch;
    bool remote_received;
} ControlTestInput;

typedef struct
{
    /* 返回 true 时占用本拍控制，沿用控制任务的调试模式。 */
    bool (*update)(ControlInfo *control, const ControlTestInput *input);
    void (*apply_target)(ControlInfo *control, uint32_t now_ms);
    void (*capture)(const ControlInfo *control, uint32_t now_ms);
} ControlTest;

/* 调试器先写试验编号和选项，再写命令。停止始终作用于当前试验。 */
extern volatile ControlTestId control_test_selected;
extern volatile uint32_t control_test_option;
extern volatile ControlTestCommand control_test_command;
extern volatile ControlTestId control_test_active;

bool control_test_state_update(ControlInfo *control, uint8_t left, uint8_t right, uint32_t now_ms);
void control_test_apply_target(ControlInfo *control, uint32_t now_ms);
void control_test_capture(const ControlInfo *control, uint32_t now_ms);

#endif
