/**
 * @file app_task_registry.c
 * @brief 应用任务栈高水位只读查询注册表实现。
 */

#include "app_task_registry.h"

#include <stddef.h>

static app_task_hwm_reader_t hwm_readers_[APP_TASK_COUNT];

void app_task_registry_init(void) {
    for (int i = 0; i < (int)APP_TASK_COUNT; ++i) {
        hwm_readers_[i] = NULL;
    }
}

void app_task_registry_register_hwm(app_task_id_t task_id, app_task_hwm_reader_t reader) {
    if ((int)task_id < 0 || task_id >= APP_TASK_COUNT) {
        return;
    }
    __atomic_store_n(&hwm_readers_[task_id], reader, __ATOMIC_RELEASE);
}

uint32_t app_task_registry_read_hwm(app_task_id_t task_id) {
    if ((int)task_id < 0 || task_id >= APP_TASK_COUNT) {
        return 0U;
    }
    const app_task_hwm_reader_t reader = __atomic_load_n(&hwm_readers_[task_id], __ATOMIC_ACQUIRE);
    if (reader == NULL) {
        return 0U;
    }
    return reader();
}
