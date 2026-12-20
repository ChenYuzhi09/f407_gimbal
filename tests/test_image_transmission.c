#include <assert.h>
#include <stdint.h>

static int huart1;
static uint32_t now_ms;

/* 2026-12-07 主机测试替代串口 DMA（直接内存访问）发送。 */
static void HAL_UART_Transmit_DMA(int *uart, const uint8_t *data, uint16_t length)
{
    (void)uart;
    (void)data;
    (void)length;
}

#include "../User/Device/image_transmission.c"

/* 2026-12-07 提供图传帧更新时刻。 */
uint32_t HAL_GetTick(void) { return now_ms; }

/* 2026-12-07 生成一个指定档位和右摇杆横向值的 VT13 帧。 */
static void make_vt13_frame(uint8_t frame[VT13_FRAME_LENGTH], uint8_t mode, uint16_t channel)
{
    memset(frame, 0, VT13_FRAME_LENGTH);
    frame[0] = 0xA9U;
    frame[1] = 0x53U;
    frame[2] = (uint8_t)channel;
    frame[3] = (uint8_t)(channel >> 8);
    frame[7] = mode << 4;
    append_CRC16_check_sum(frame, VT13_FRAME_LENGTH);
}

/* 2026-12-07 验证拆帧、粘帧、坏帧恢复和旧图传数据按命令字分发。 */
int main(void)
{
    uint8_t frames[2U * VT13_FRAME_LENGTH];
    make_vt13_frame(frames, 1U, 1100U);
    make_vt13_frame(&frames[VT13_FRAME_LENGTH], 2U, 935U);
    image_transmission_rx_feed(frames, 1U);
    image_transmission_rx_feed(&frames[1], VT13_FRAME_LENGTH - 2U);
    assert(!VT13_Info.received_frame);
    now_ms = 25U;
    image_transmission_rx_feed(&frames[VT13_FRAME_LENGTH - 1U], 1U);
    assert(VT13_Info.RC.Channel[0] == 76 && VT13_Info.RC.Switch == 1U);
    assert(VT13_Info.received_frame && VT13_Info.last_update_ms == 25U && VT13_Info.frame_sequence == 1U);

    image_transmission_rx_feed(frames, sizeof(frames));
    assert(VT13_Info.RC.Channel[0] == -89 && VT13_Info.RC.Switch == 2U);
    assert(VT13_Info.frame_sequence == 3U);
    frames[VT13_FRAME_LENGTH - 1U] ^= 1U;
    now_ms = 30U;
    image_transmission_rx_feed(frames, VT13_FRAME_LENGTH);
    assert(VT13_Info.RC.Channel[0] == -89);
    assert(VT13_Info.frame_sequence == 3U && VT13_Info.last_update_ms == 25U);

    uint8_t invalid_length[] = { 0xA5U, 0xFFU, 0xFFU, 0U, 0U };
    append_CRC8_check_sum(invalid_length, sizeof(invalid_length));
    image_transmission_rx_feed(invalid_length, sizeof(invalid_length));
    make_vt13_frame(frames, 0U, 1040U);
    frames[17] = (1U << 5) | (1U << 0); /* Ctrl + W。 */
    append_CRC16_check_sum(frames, VT13_FRAME_LENGTH);
    image_transmission_rx_feed(frames, VT13_FRAME_LENGTH);
    assert(VT13_Info.RC.Channel[0] == 16 && VT13_Info.RC.Switch == 0U);
    assert(VT13_Info.Key.Set.CTRL == 1U && VT13_Info.Key.Set.W == 1U);

    uint8_t legacy[IMAGE_FRAME_OVERHEAD + 30U] = { 0xA5U, 30U, 0U, 0U, 0U, 0x02U, 0x03U, 0x5AU };
    append_CRC8_check_sum(legacy, FrameHeader_Length);
    append_CRC16_check_sum(legacy, sizeof(legacy));
    image_transmission_rx_feed(legacy, sizeof(legacy));
    assert(Image_Transmission_Info.custom_robot_data.data[0] == 0x5AU);
    assert(VT13_Info.RC.Channel[0] == 16);
    return 0;
}
