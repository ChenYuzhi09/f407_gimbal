#ifndef PITCH_TEST_H
#define PITCH_TEST_H

#include "control_test.h"

enum
{
    PITCH_TEST_HOLD,
    PITCH_TEST_STEP,
};

extern const ControlTest pitch_test;

ControlTestCommand pitch_test_take_legacy_request(uint32_t *option);
bool pitch_test_is_spinning(void);

#endif
