/** @file task.h @brief FOC 主机测试不创建真实任务。 */
#ifndef OD_PTZ_TEST_TASK_H
#define OD_PTZ_TEST_TASK_H

#include "freertos/FreeRTOS.h"

static inline TickType_t xTaskGetTickCount(void) { return 0; }
static inline UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t task) { (void)task; return 0; }
static inline void vTaskDelayUntil(TickType_t* last_wake, TickType_t period) {
    (void)last_wake; (void)period;
}
static inline BaseType_t xTaskCreate(TaskFunction_t task, const char* name, uint32_t stack,
                                    void* argument, UBaseType_t priority, TaskHandle_t* handle) {
    (void)task; (void)name; (void)stack; (void)argument; (void)priority;
    if (handle) { *handle = (TaskHandle_t)1; }
    return pdTRUE;
}

#endif /* OD_PTZ_TEST_TASK_H */
