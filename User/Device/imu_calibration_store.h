#ifndef IMU_CALIBRATION_STORE_H
#define IMU_CALIBRATION_STORE_H

#include <stdbool.h>

bool imu_calibration_store_load(float offset[3]);
bool imu_calibration_store_save(const float offset[3]);

#endif
