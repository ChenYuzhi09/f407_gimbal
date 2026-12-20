#pragma once
#include <stdint.h>
/* Matrix types only: the CAN scheduling test does not execute the EKF. */
typedef struct { uint16_t numRows, numCols; float *pData; } arm_matrix_instance_f32;
typedef struct { uint16_t numRows, numCols; double *pData; } arm_matrix_instance_f64;
typedef int arm_status;
