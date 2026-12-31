/** @file semphr.h @brief FOC 主机测试互斥锁直接成功。 */
#ifndef OD_PTZ_TEST_SEMPHR_H
#define OD_PTZ_TEST_SEMPHR_H

#include "freertos/FreeRTOS.h"

static inline SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (SemaphoreHandle_t)1; }
static inline BaseType_t xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t wait) {
    (void)mutex; (void)wait; return pdTRUE;
}
static inline BaseType_t xSemaphoreGive(SemaphoreHandle_t mutex) { (void)mutex; return pdTRUE; }
static inline void vSemaphoreDelete(SemaphoreHandle_t mutex) { (void)mutex; }

#endif /* OD_PTZ_TEST_SEMPHR_H */
