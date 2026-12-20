#include "bsp_calibration_flash.h"
#include "main.h"
#include <string.h>

/* F407 的扇区 10、11，GCC 和 Keil 应用区止于 0x080C0000。 */
#define CALIBRATION_FLASH_BASE 0x080C0000U
#define CALIBRATION_FLASH_SECTOR_SIZE 0x20000U

/* 2026-11-19 读取一个 F407 零偏记录槽。 */
void bsp_calibration_flash_read(unsigned slot, void *data, size_t size)
{
    memcpy(data, (const void *)(uintptr_t)(CALIBRATION_FLASH_BASE + slot * CALIBRATION_FLASH_SECTOR_SIZE), size);
}

/* 2026-11-19 擦除并按顺序写入记录，最后一字为提交标记。 */
bool bsp_calibration_flash_write(unsigned slot, const uint32_t *words, size_t count)
{
    if (slot >= BSP_CALIBRATION_FLASH_SLOTS || count > CALIBRATION_FLASH_SECTOR_SIZE / sizeof(*words) ||
        HAL_FLASH_Unlock() != HAL_OK)
    {
        return false;
    }
    FLASH_EraseInitTypeDef erase = {
        .TypeErase = FLASH_TYPEERASE_SECTORS,
        .Sector = FLASH_SECTOR_10 + slot,
        .NbSectors = 1,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3,
    };
    uint32_t sector_error;
    bool ok = HAL_FLASHEx_Erase(&erase, &sector_error) == HAL_OK;
    const uint32_t address = CALIBRATION_FLASH_BASE + slot * CALIBRATION_FLASH_SECTOR_SIZE;
    for (size_t i = 0; ok && i < count; ++i)
    {
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, address + i * sizeof(*words), words[i]) == HAL_OK;
    }
    HAL_FLASH_Lock();
    FLASH_FlushCaches();
    return ok;
}

/* 2026-11-19 读取 MCU 的 UID（芯片唯一标识），绑定本板校准数据。 */
void bsp_calibration_flash_uid(uint32_t uid[3])
{
    uid[0] = HAL_GetUIDw0();
    uid[1] = HAL_GetUIDw1();
    uid[2] = HAL_GetUIDw2();
}
