#pragma once
#include <stdint.h>
typedef uint32_t TickType_t;
static inline uint32_t osKernelSysTick(void) { return 0; }
static inline void osDelayUntil(uint32_t *t, uint32_t d) { (void)t; (void)d; }
