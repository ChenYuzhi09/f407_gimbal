#ifndef VEHICLE_MODE_H
#define VEHICLE_MODE_H

#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    VEHICLE_OFF,
    VEHICLE_FOLLOW_EXTENDED,
    VEHICLE_FOLLOW_FOLDED,
    VEHICLE_SPIN_EXTENDED,
    VEHICLE_SPIN_FOLDED,
    VEHICLE_STATIONARY_EXTENDED,
    VEHICLE_STATIONARY_FOLDED,
} VehicleMode;

typedef struct
{
    VehicleMode vehicle_mode;
    bool vision_requested;
} VehicleModeSelection;

enum
{
    VEHICLE_SWITCH_UP = 1,
    VEHICLE_SWITCH_DOWN = 2,
    VEHICLE_SWITCH_MID = 3,
};

/* 2026-12-06 两板共用车体姿态和云台目标来源请求。行列为左上/左中/左下、右上/右中/右下。 */
/* 2026-12-08 右下时左上原地展开、左中原地折叠，到位后两档均可自瞄。 */
/* 2026-12-09 左上右中改为跟随展开；VT13 按住左键的 N 档随之变为跟随展开。 */
/* 2026-12-10 拨杆原始值（上 1、中 3、下 2）先转表格下标，再查表。 */
/* 2026-12-23 左上右中改为自瞄云台跟随展开。 */
static inline uint8_t vehicle_switch_index(uint8_t value)
{
    return value == VEHICLE_SWITCH_UP ? 0U : (value == VEHICLE_SWITCH_MID ? 1U : 2U);
}

static inline VehicleModeSelection vehicle_mode_select(uint8_t left, uint8_t right)
{
    static const VehicleModeSelection modes[3][3] = {
        { /* 左上 */
            { VEHICLE_SPIN_EXTENDED, false },
            { VEHICLE_FOLLOW_EXTENDED, true },
            { VEHICLE_STATIONARY_EXTENDED, true },
        },
        { /* 左中 */
            { VEHICLE_FOLLOW_EXTENDED, false },
            { VEHICLE_FOLLOW_FOLDED, false },
            { VEHICLE_STATIONARY_FOLDED, true },
        },
        { /* 左下 */
            { VEHICLE_STATIONARY_EXTENDED, false },
            { VEHICLE_STATIONARY_FOLDED, false },
            { VEHICLE_OFF, false },
        },
    };
    if (left < VEHICLE_SWITCH_UP || left > VEHICLE_SWITCH_MID ||
        right < VEHICLE_SWITCH_UP || right > VEHICLE_SWITCH_MID)
    {
        return modes[2][2];
    }
    return modes[vehicle_switch_index(left)][vehicle_switch_index(right)];
}

#endif
