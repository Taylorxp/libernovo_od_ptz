/**
 * @file app_task_registry.h
 * @brief 应用任务栈高水位只读查询注册表，解耦网络层与电机执行层依赖。
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 应用任务槽位标识，与四路应用任务一一对应。 */
typedef enum app_task_id {
    APP_TASK_FOC_CONTROL = 0, /**< 双路 FOC 1 kHz 实时控制任务。 */
    APP_TASK_BRUSHED_MOTOR,   /**< M3 YF-80 有刷闭环控制任务。 */
    APP_TASK_USB_CONSOLE,     /**< USB 文本调试控制台任务。 */
    APP_TASK_STAND_BLE,       /**< BLE v3 支架周期任务。 */
    APP_TASK_COUNT,           /**< 注册表槽位总数。 */
} app_task_id_t;

/** 读取指定任务最小剩余栈（字节）的回调函数类型。 */
typedef uint32_t (*app_task_hwm_reader_t)(void);

/**
 * @brief 清空任务高水位注册表。
 */
void app_task_registry_init(void);

/**
 * @brief 为指定任务槽位注册栈高水位读取函数。
 *
 * @param task_id 任务槽位编号。
 * @param reader 只读回调指针，可为 NULL 表示注销。
 */
void app_task_registry_register_hwm(app_task_id_t task_id, app_task_hwm_reader_t reader);

/**
 * @brief 读取指定任务的最小剩余栈空间。
 *
 * @param task_id 任务槽位编号。
 * @return 最小剩余栈（字节）；未注册或越界返回 0。
 */
uint32_t app_task_registry_read_hwm(app_task_id_t task_id);

#ifdef __cplusplus
}
#endif
