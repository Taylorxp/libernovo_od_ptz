/** @file FreeRTOS.h @brief FOC 主机测试所需的最小 FreeRTOS 类型。 */
#ifndef OD_PTZ_TEST_FREERTOS_H
#define OD_PTZ_TEST_FREERTOS_H

#include <stdint.h>

typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t TickType_t;
typedef void* TaskHandle_t;
typedef void* SemaphoreHandle_t;
typedef void (*TaskFunction_t)(void*);

#define pdFALSE 0
#define pdTRUE 1
#define pdPASS 1
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))

#endif /* OD_PTZ_TEST_FREERTOS_H */
