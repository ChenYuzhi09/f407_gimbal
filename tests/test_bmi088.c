#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bmi088.h"
#include "bsp_spi.h"
#include "spi.h"
SPI_HandleTypeDef hspi1;
static unsigned selected, phase, addr, reading, calls, attempts, fail_count;
static int permanent_failure;
static uint8_t regs[2][128];
void BMI088_ACCEL_NS_L(void) { selected=0; phase=0; }
void BMI088_ACCEL_NS_H(void) {}
void BMI088_GYRO_NS_L(void) { selected=1; phase=0; }
void BMI088_GYRO_NS_H(void) {}
void Delay_ms(uint32_t ms) { if(ms==2) ++attempts; }
void Delay_us(uint32_t us) { (void)us; }
int HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h,uint8_t *tx,uint8_t *rx,uint16_t n,uint32_t timeout)
{
    (void)h; assert(n==1); assert(timeout==2); ++calls;
    if(permanent_failure || fail_count) { if(fail_count) --fail_count; return HAL_ERROR; }
    *rx=0;
    if(phase==0) { addr=*tx & 127; reading=(*tx & 128)!=0; ++phase; }
    else if(reading) {
        if(selected==0 && phase++==1) return HAL_OK;
        *rx=regs[selected][addr++ & 127];
    } else { regs[selected][addr & 127]=*tx; ++phase; }
    return HAL_OK;
}
static void reset(void)
{
    memset(&BMI088_Info,0,sizeof BMI088_Info);
    memset(regs,0,sizeof regs);
    regs[0][0]=BMI088_ACC_CHIP_ID_VALUE;
    regs[1][0]=BMI088_GYRO_CHIP_ID_VALUE;
    calls=attempts=fail_count=0; permanent_failure=0;
}
int main(void)
{
    reset(); BMI088_Init(); assert(BMI088_Info.valid);
    BMI088_Info_Update(&BMI088_Info); assert(BMI088_Info.valid);
    reset(); fail_count=1; BMI088_Init(); assert(BMI088_Info.valid); assert(attempts==1);
    reset(); permanent_failure=1; BMI088_Init(); assert(!BMI088_Info.valid); assert(calls==3); assert(attempts==3);
    reset(); BMI088_Init(); calls=0; permanent_failure=1;
    BMI088_Info_Update(&BMI088_Info); assert(!BMI088_Info.valid); assert(calls==1);
    permanent_failure=0; BMI088_Info_Update(&BMI088_Info); assert(BMI088_Info.valid); assert(calls>1);
    reset(); BMI088_Init(); regs[1][0]=0;
    BMI088_Info_Update(&BMI088_Info); assert(!BMI088_Info.valid);
    regs[1][0]=BMI088_GYRO_CHIP_ID_VALUE;
    BMI088_Info_Update(&BMI088_Info); assert(BMI088_Info.valid);
    puts("BMI088: bounded initialization, SPI/ID error rejection and sampling recovery passed");
}
