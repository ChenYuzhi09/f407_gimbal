#include "imu_calibration_store.h"
#include "bsp_calibration_flash.h"
#include "crc.h"
#include <math.h>
#include <string.h>

/* F407 格式和传感器配置版本，修改陀螺量程或标定定义时更新。 */
#define IMU_RECORD_VERSION 0x46340101U
#define IMU_RECORD_COMMIT  0x53415645U

typedef struct
{
    uint32_t version;
    uint32_t sequence;
    uint32_t uid[3];
    float offset[3];
    uint32_t crc;
    uint32_t commit;
} ImuCalibrationRecord;

_Static_assert(sizeof(ImuCalibrationRecord) == 40U, "F407 calibration record layout");
_Static_assert(offsetof(ImuCalibrationRecord, commit) == 36U, "Commit must be the last Flash word");

/* 2026-11-19 计算记录的 CRC（循环冗余校验）。 */
static uint16_t record_crc(ImuCalibrationRecord *record)
{
    return get_CRC16_check_sum((uint8_t *)record, offsetof(ImuCalibrationRecord, crc), UINT16_MAX);
}

/* 2026-11-19 选出有效的最新零偏槽，校验芯片身份、记录和角速度范围。 */
static int read_latest(ImuCalibrationRecord records[BSP_CALIBRATION_FLASH_SLOTS], const uint32_t uid[3])
{
    int latest = -1;
    for (unsigned i = 0; i < BSP_CALIBRATION_FLASH_SLOTS; ++i)
    {
        ImuCalibrationRecord *record = &records[i];
        bsp_calibration_flash_read(i, record, sizeof(*record));
        if (record->commit != IMU_RECORD_COMMIT || record->version != IMU_RECORD_VERSION ||
            memcmp(record->uid, uid, sizeof(record->uid)) != 0 || record->crc != record_crc(record))
        {
            continue;
        }
        bool valid = true;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            valid = valid && isfinite(record->offset[axis]) && fabsf(record->offset[axis]) <= 0.05f;
        }
        const uint32_t delta = latest < 0 ? 1U : record->sequence - records[latest].sequence;
        if (valid && delta != 0U && delta < 0x80000000U)
        {
            latest = (int)i;
        }
    }
    return latest;
}

/* 2026-11-19 启动时加载本板最近一次有效的三轴零偏。 */
bool imu_calibration_store_load(float offset[3])
{
    ImuCalibrationRecord records[BSP_CALIBRATION_FLASH_SLOTS];
    uint32_t uid[3];
    bsp_calibration_flash_uid(uid);
    const int latest = read_latest(records, uid);
    if (latest < 0)
    {
        return false;
    }
    memcpy(offset, records[latest].offset, sizeof(records[latest].offset));
    return true;
}

/* 2026-11-19 把新零偏写到另一槽，回读确认后再报告成功。 */
bool imu_calibration_store_save(const float offset[3])
{
    ImuCalibrationRecord record = { .version = IMU_RECORD_VERSION, .commit = IMU_RECORD_COMMIT };
    ImuCalibrationRecord records[BSP_CALIBRATION_FLASH_SLOTS];
    bsp_calibration_flash_uid(record.uid);
    const int latest = read_latest(records, record.uid);
    const unsigned slot = latest == 0 ? 1U : 0U;
    record.sequence = latest < 0 ? 1U : records[latest].sequence + 1U;
    memcpy(record.offset, offset, sizeof(record.offset));
    record.crc = record_crc(&record);
    uint32_t words[sizeof(record) / sizeof(uint32_t)];
    memcpy(words, &record, sizeof(record));
    if (!bsp_calibration_flash_write(slot, words, sizeof(words) / sizeof(words[0])))
    {
        return false;
    }
    bsp_calibration_flash_read(slot, &records[slot], sizeof(record));
    return memcmp(&record, &records[slot], sizeof(record)) == 0;
}
