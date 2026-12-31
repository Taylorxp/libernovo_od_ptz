/**
 * @file axis_arbiter.h
 * @brief 三轴单写者控制源租约仲裁契约（零 SDK 依赖，可主机单测）。
 *
 * 用于在 USB PTZ 编排与 BLE v3 支架运控之间建立互斥所有权：
 * 同一时刻仅允许唯一活动控制源驱动三轴；STOP 抢占始终允许并立即释放租约。
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 控制源标识。 */
typedef enum axis_source {
    AXIS_SOURCE_NONE = 0,      /**< 当前无活动控制源。 */
    AXIS_SOURCE_USB_PTZ = 1,   /**< USB 文本控制台 PTZ 编排。 */
    AXIS_SOURCE_BLE_STAND = 2, /**< BLE v3 支架运动组。 */
} axis_source_t;

/** 仲裁状态（可由调用方持有或在默认静态实例上使用）。 */
typedef struct axis_arbiter {
    _Atomic uint8_t owner; /**< 当前持有控制权的 axis_source_t 值。 */
} axis_arbiter_t;

/**
 * @brief 初始化仲裁器并清零当前控制源。
 *
 * @param arbiter 仲裁器实例，非空。
 */
void axis_arbiter_init(axis_arbiter_t *arbiter);

/**
 * @brief 尝试为 source 获取或续租三轴控制权。
 *
 * 当当前无控制源或已由同一 source 持有时返回 true；由其他源持有时返回 false。
 *
 * @param arbiter 仲裁器实例，非空。
 * @param source 申请控制权的源标识。
 * @return true 表示获准执行，false 表示存在冲突或参数非法。
 */
bool axis_arbiter_try_acquire(axis_arbiter_t *arbiter, axis_source_t source);

/**
 * @brief 仅当 source 为当前持有者时释放控制权。
 *
 * @param arbiter 仲裁器实例，非空。
 * @param source 尝试释放的源标识。
 */
void axis_arbiter_release(axis_arbiter_t *arbiter, axis_source_t source);

/**
 * @brief 安全停止抢占：无条件撤销当前活动控制源。
 *
 * @param arbiter 仲裁器实例，非空。
 */
void axis_arbiter_preempt_stop(axis_arbiter_t *arbiter);

/**
 * @brief 读取当前持有控制权的源标识。
 *
 * @param arbiter 仲裁器实例，非空。
 * @return 当前控制源；指针为空时返回 AXIS_SOURCE_NONE。
 */
axis_source_t axis_arbiter_get_owner(const axis_arbiter_t *arbiter);

#ifdef __cplusplus
}
#endif
