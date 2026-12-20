#ifndef BSP_CALIBRATION_FLASH_H
#define BSP_CALIBRATION_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BSP_CALIBRATION_FLASH_SLOTS 2U

void bsp_calibration_flash_read(unsigned slot, void *data, size_t size);
bool bsp_calibration_flash_write(unsigned slot, const uint32_t *words, size_t count);
void bsp_calibration_flash_uid(uint32_t uid[3]);

#endif
