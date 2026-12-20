#pragma once
#include <stdint.h>
uint32_t HAL_GetTick(void);

extern uint32_t test_primask;
static inline uint32_t __get_PRIMASK(void) { return test_primask; }
static inline void __disable_irq(void) { test_primask = 1U; }
static inline void __set_PRIMASK(uint32_t key) { test_primask = key; }
