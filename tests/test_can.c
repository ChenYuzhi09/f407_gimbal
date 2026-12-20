#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../User/Bsp/bsp_can.c"

CAN_HandleTypeDef hcan1, hcan2;
DJI_Motor_Info_Typedef Shoot_Friction_Motor[SHOOT_FRICTION_MOTOR_NUM] = {
    { .CANFrame.RxStdId = 0x201 },
    { .CANFrame.RxStdId = 0x202 },
    { .CANFrame.RxStdId = 0x203 },
};
DJI_Motor_Info_Typedef Shoot_Feeder_Motor = { .CANFrame.RxStdId = 0x204 };
DM_Motor_Info_Typedef DM_Yaw_Motor = { .CANFrame.RxStdId = 0x11 };
DM_Motor_Info_Typedef DM_Pitch_Motor = { .CANFrame.RxStdId = 0x12 };
DM_Motor_Info_Typedef DM_Fold_Motor = { .CANFrame.RxStdId = 0x13 };
static CAN_RxHeaderTypeDef next;
static uint8_t next_data[8];
static uint32_t tick;
static unsigned board_frame_count;
static uint32_t board_frame_id;
static uint8_t board_frame_first_byte;
void can1_dispatch_rx(uint32_t identifier, const uint8_t data[8])
{
    ++board_frame_count;
    board_frame_id = identifier;
    board_frame_first_byte = data[0];
}
static int fail, updates;
static DM_Motor_Info_Typedef *last_dm_motor;
uint32_t HAL_GetTick(void) { return tick; }
void Error_Handler(void) { assert(0); }
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h,CAN_FilterTypeDef *f) { (void)h;assert(f->SlaveStartFilterBank==14);return HAL_OK; }
int HAL_CAN_Start(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h,uint32_t n) { (void)h;(void)n;return HAL_OK; }
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h,CAN_TxHeaderTypeDef *t,uint8_t *d,uint32_t *m) { (void)h;(void)t;(void)d;(void)m;return fail; }
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h,uint32_t fifo,CAN_RxHeaderTypeDef *r,uint8_t *d) { (void)h;(void)fifo;*r=next;memcpy(d,next_data,8);return fail; }
void DM_Motor_Info_Update(uint32_t *id,uint8_t *d,DM_Motor_Info_Typedef *m) { (void)id;(void)d;last_dm_motor=m;++updates; }

/* 2026-11-23 测试用 DJI 反馈桩：只保留 CAN2 路由需要的速度和时刻。 */
void DJI_Motor_Info_Update(uint32_t *id, uint8_t *data, DJI_Motor_Info_Typedef *motor)
{
    if (*id != motor->CANFrame.RxStdId) return;
    motor->Data.Velocity = (int16_t) (((uint16_t) data[2] << 8) | data[3]);
    motor->Data.last_update_ms = tick;
    motor->Data.Initlized = true;
}

int main(void)
{
    BSP_CAN_Init();
    assert(Pitch_TxFrame.hcan == &hcan1);
    next=(CAN_RxHeaderTypeDef){.StdId=0x11,.DLC=7};
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);assert(updates==0);
    next.DLC=8;next.IDE=1;HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);assert(updates==0);
    next.IDE=0;next.RTR=1;HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);assert(updates==0);
    next.RTR=0;fail=HAL_ERROR;HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);assert(updates==0);
    fail=0;HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    assert(updates==1 && last_dm_motor==&DM_Yaw_Motor);
    next.StdId=0x12;HAL_CAN_RxFifo1MsgPendingCallback(&hcan2);
    assert(updates==1);
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    assert(updates==2 && last_dm_motor==&DM_Pitch_Motor);
    next.StdId=0x13;HAL_CAN_RxFifo1MsgPendingCallback(&hcan2);
    assert(updates==2);
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    assert(updates==3 && last_dm_motor==&DM_Fold_Motor);

    next.StdId = YAW_RELOCK_CAN_ID;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    assert(board_frame_count == 1U && board_frame_id == YAW_RELOCK_CAN_ID && board_frame_first_byte == 0U);
    next_data[0] = 7U;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    assert(board_frame_count == 2U && board_frame_id == YAW_RELOCK_CAN_ID && board_frame_first_byte == 7U && updates == 3);

    /* 2026-11-23 CAN2 0x201~0x203 更新三路摩擦轮，0x204 更新拨弹。 */
    for (unsigned i = 0; i < SHOOT_FRICTION_MOTOR_NUM; ++i)
    {
        next = (CAN_RxHeaderTypeDef){ .StdId = 0x201U + i, .DLC = 8 };
        next_data[2] = 0x01;
        next_data[3] = (uint8_t) (0x2C + i);
        tick = 100U + i;
        HAL_CAN_RxFifo1MsgPendingCallback(&hcan2);
        assert(Shoot_Friction_Motor[i].Data.Velocity == 300 + (int) i);
        assert(Shoot_Friction_Motor[i].Data.last_update_ms == tick);
        assert(Shoot_Friction_Motor[i].Data.Initlized);
    }

    next = (CAN_RxHeaderTypeDef){ .StdId = 0x204U, .DLC = 8 };
    next_data[2] = 0x01;
    next_data[3] = (uint8_t) (0x2C + SHOOT_FRICTION_MOTOR_NUM);
    tick = 100U + SHOOT_FRICTION_MOTOR_NUM;
    HAL_CAN_RxFifo1MsgPendingCallback(&hcan2);
    assert(Shoot_Feeder_Motor.Data.Velocity == 300 + (int) SHOOT_FRICTION_MOTOR_NUM);
    assert(Shoot_Feeder_Motor.Data.last_update_ms == tick);
    assert(Shoot_Feeder_Motor.Data.Initlized);

    const uint32_t last_shoot_ms = Shoot_Friction_Motor[0].Data.last_update_ms;
    next.StdId = 0x205U;
    HAL_CAN_RxFifo1MsgPendingCallback(&hcan2);
    assert(Shoot_Friction_Motor[0].Data.last_update_ms == last_shoot_ms);
    next.StdId = 0x201U;
    next.DLC = 7;
    HAL_CAN_RxFifo1MsgPendingCallback(&hcan2);
    assert(Shoot_Friction_Motor[0].Data.last_update_ms == last_shoot_ms);

    CAN_TxFrame_TypeDef frame = { .hcan = &hcan1 };
    USER_CAN_TxMessage(&frame);
    assert(can_diagnostics[0].tx_queued==1 && can_diagnostics[0].tx_failed==0);
    assert(can_diagnostics[1].tx_queued==0 && can_diagnostics[1].tx_failed==0);
    fail=HAL_ERROR;
    frame.hcan=&hcan2;
    USER_CAN_TxMessage(&frame);
    assert(can_diagnostics[0].tx_queued==1 && can_diagnostics[0].tx_failed==0);
    assert(can_diagnostics[1].tx_queued==0 && can_diagnostics[1].tx_failed==1);
    frame.hcan=&hcan1;
    USER_CAN_TxMessage(&frame);
    fail=HAL_OK;
    frame.hcan=&hcan2;
    USER_CAN_TxMessage(&frame);
    assert(can_diagnostics[0].tx_queued==1 && can_diagnostics[0].tx_failed==1);
    assert(can_diagnostics[1].tx_queued==1 && can_diagnostics[1].tx_failed==1);
    puts("CAN: feedback routing, invalid frames and per-controller TX queue counters passed");
}
