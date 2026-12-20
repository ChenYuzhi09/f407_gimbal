#include "gimbal_behaviour.h"

/* 2026-12-06 根据整车模式选择折叠机构的动作请求。 */
GimbalFoldRequest gimbal_fold_mode_select(VehicleMode vehicle_mode)
{
    switch (vehicle_mode)
    {
    case VEHICLE_OFF:
        return GIMBAL_FOLD_REQUEST_OFF;
    case VEHICLE_FOLLOW_FOLDED:
    case VEHICLE_SPIN_FOLDED:
    case VEHICLE_STATIONARY_FOLDED:
        return GIMBAL_FOLD_REQUEST_RETRACT;
    default:
        return GIMBAL_FOLD_REQUEST_EXTEND;
    }
}

/* 2026-12-08 根据目标来源选择模式，展开或折叠到位后允许自瞄，运动途中保持原控制。 */
GimbalPitchMode gimbal_pitch_mode_select(GimbalDeployState deploy_state, bool vision_requested)
{
    switch (deploy_state)
    {
    case GIMBAL_DEPLOY_EXTENDING:
        return GIMBAL_PITCH_HOLD;
    case GIMBAL_DEPLOY_EXTENDED:
    case GIMBAL_DEPLOY_FOLDED:
        return vision_requested ? GIMBAL_PITCH_VISION : GIMBAL_PITCH_MANUAL;
    case GIMBAL_DEPLOY_RETRACTING:
        return GIMBAL_PITCH_MANUAL;
    default:
        return GIMBAL_PITCH_OFF;
    }
}
