#ifndef AXIS_REFERENCE_H
#define AXIS_REFERENCE_H

/* 同一时刻的单轴角度轨迹，正方向与该轴反馈一致。 */
typedef struct
{
    float angle_rad;     /* 采用的目标角度，rad；Pitch 已扣除水平标定并经过目标限位。 */
    float rate_rad_s;    /* 目标角速度，rad/s；Pitch 视觉有效时前馈到速度环。 */
    float accel_rad_s2;  /* 目标角加速度，rad/s²；乘等效惯量得到前馈力矩。 */
} AxisReference;

#endif
