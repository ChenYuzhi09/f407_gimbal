#ifndef GIMBAL_BEHAVIOUR_H
#define GIMBAL_BEHAVIOUR_H

#include "control_task.h"

typedef enum
{
    GIMBAL_FOLD_REQUEST_OFF,
    GIMBAL_FOLD_REQUEST_EXTEND,
    GIMBAL_FOLD_REQUEST_RETRACT,
} GimbalFoldRequest;

GimbalFoldRequest gimbal_fold_mode_select(VehicleMode vehicle_mode);
GimbalPitchMode gimbal_pitch_mode_select(GimbalDeployState deploy_state, bool vision_requested);

#endif
