#include "app.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_mcu.h"
#include "main.h"
#include "bsp_tim.h"
#include "ins_task.h"
#include "vision_task.h"
#include "control_task.h"
#include "can_task.h"
#include "detect_task.h"

void startup_task_entry(void const *argument)
{
    (void)argument;
    app_start();
    vTaskDelete(NULL);
}

void app_start(void)
{
    /* Runs once inside the highest priority startup task. */
    MCU_Init();
    if (xTaskCreate(INS_Task, "ins", 256, NULL, 6, NULL) != pdPASS ||
        xTaskCreate(vision_task, "vision", 256, NULL, 5, NULL) != pdPASS ||
        xTaskCreate(control_task, "control", 256, NULL, 4, NULL) != pdPASS ||
        xTaskCreate(can_task, "can", 256, NULL, 3, NULL) != pdPASS ||
        xTaskCreate(Detect_Task, "detect", 256, NULL, 2, NULL) != pdPASS)
    {
        app_fault_stop();
    }
}

__attribute__((noreturn)) void app_fault_stop(void)
{
    __disable_irq();
    Heat_Power_Control(0);
    ins_info.valid = false;
    control_info.gimbal.pitch.output.torque_nm = 0;
    NVIC_SystemReset();
    for (;;) {}
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    app_fault_stop();
}
