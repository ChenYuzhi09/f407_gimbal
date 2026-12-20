#ifndef APP_H
#define APP_H
#ifdef __cplusplus
extern "C" {
#endif
void startup_task_entry(void const *argument);
void app_start(void);
__attribute__((noreturn)) void app_fault_stop(void);
#ifdef __cplusplus
}
#endif
#endif
