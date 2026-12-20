#ifndef BOARD_CAN_VECTORS_H
#define BOARD_CAN_VECTORS_H

#include <stdint.h>

/* 固定参考字节独立于协议常量，供两板主机测试核对。 */
/* 0x310：右横 -330、左横 0、左纵 +660、双中、有效、序号 1。 */
static const uint8_t board_can_remote_sample[8] = {0xFE, 0xB6, 0, 0, 0x02, 0x94, 0xBF, 0x01};
/* 0x311：目标 -12.5 deg、反馈 12.25 deg、角速度 -0.5 rad/s、Yaw 使能。 */
static const uint8_t board_can_yaw_sample[8] = {0xFB, 0x1E, 0x04, 0xC9, 0xFE, 0x0C, 0x01, 0};
/* 0x312：重锁请求序号 7。 */
static const uint8_t board_can_relock_sample[8] = {0x07};

#endif
