#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "remote_control.h"

uint32_t test_primask;

static void dbus(uint8_t frame[18])
{
    memset(frame,0,18);
    const unsigned ch[4]={694,1024,1024,1684};
    for(unsigned i=0;i<4;i++)for(unsigned bit=0;bit<11;bit++)
        if(ch[i] & (1U<<bit))frame[(i*11+bit)/8]|=(uint8_t)(1U<<((i*11+bit)%8));
    frame[5]|=(uint8_t)(3U<<4|1U<<6); /* 实体左上、右中。 */
    frame[17]=4; /* Wheel center 1024. */
}

int main(void)
{
    uint8_t frame[18];
    assert(remote_ctrl.rc_lost && !remote_ctrl.received_frame);
    dbus(frame);SBUS_TO_RC(frame,&remote_ctrl);
    assert(!remote_ctrl.rc_lost && remote_ctrl.online_cnt==0xFAU);
    assert(remote_ctrl.received_frame && remote_ctrl.frame_sequence==1);
    assert(remote_ctrl.rc.s[0]==1 && remote_ctrl.rc.s[1]==3);
    SBUS_TO_RC(frame,&remote_ctrl);assert(remote_ctrl.frame_sequence==2);
    for (unsigned i=0; i<200U; ++i) Remote_Message_Moniter(&remote_ctrl);
    assert(!remote_ctrl.rc_lost && remote_ctrl.online_cnt==0x32U);
    Remote_Message_Moniter(&remote_ctrl);
    assert(remote_ctrl.rc_lost && !remote_ctrl.received_frame);
    assert(remote_ctrl.online_cnt==0xFAU && remote_ctrl.frame_sequence==2);
    assert(remote_ctrl.rc.ch[0]==0 && remote_ctrl.rc.ch[3]==0);
    assert(remote_ctrl.rc.s[0]==0 && remote_ctrl.rc.s[1]==0);
    SBUS_TO_RC(frame,&remote_ctrl);
    assert(!remote_ctrl.rc_lost && remote_ctrl.received_frame);
    assert(remote_ctrl.online_cnt==0xFAU && remote_ctrl.frame_sequence==3);
    test_primask=1;
    Remote_Message_Moniter(&remote_ctrl);
    assert(test_primask==1);
    test_primask=0;
    dbus(frame);remote_ctrl.frame_sequence=255;
    SBUS_TO_RC(frame,&remote_ctrl);assert(remote_ctrl.frame_sequence==0);

    remote_dr16_rx_reset();
    dbus(frame);
    uint8_t *buffer=&SBUS_MultiRx_Buf[0][0];
    memcpy(buffer,frame,18);uint8_t sequence=remote_ctrl.frame_sequence;
    remote_dr16_rx_event(9,false);assert(remote_ctrl.frame_sequence==sequence);
    remote_dr16_rx_event(18,false);assert(remote_ctrl.frame_sequence==(uint8_t)(sequence+1));
    remote_dr16_rx_event(18,true);assert(remote_ctrl.frame_sequence==(uint8_t)(sequence+1));
    memcpy(buffer+18,frame,18);remote_dr16_rx_event(27,false);remote_dr16_rx_event(36,false);
    remote_dr16_rx_event(36,true);assert(remote_ctrl.frame_sequence==(uint8_t)(sequence+2));
    memcpy(buffer,frame,18);remote_dr16_rx_event(18,true);
    assert(remote_ctrl.frame_sequence==(uint8_t)(sequence+3));
    remote_dr16_rx_event(0,true);remote_dr16_rx_event(37,true);
    assert(remote_ctrl.frame_sequence==(uint8_t)(sequence+3));
    /* Short data ending at IDLE cannot be combined with the next DBUS sample. */
    remote_dr16_rx_reset();memset(buffer,0,5);remote_dr16_rx_event(5,true);
    memcpy(buffer+5,frame,18);remote_dr16_rx_event(23,true);
    assert(remote_ctrl.frame_sequence==(uint8_t)(sequence+4));
    memcpy(buffer+23,frame,13);remote_dr16_rx_event(36,false);
    memcpy(buffer,frame+13,5);remote_dr16_rx_event(5,true);
    assert(remote_ctrl.frame_sequence==(uint8_t)(sequence+5));
    assert(test_primask==0);
    puts("DR16 offline detection, DMA frame assembly and sequence wrap passed");
}
