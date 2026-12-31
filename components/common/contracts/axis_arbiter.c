/**
 * @file axis_arbiter.c
 * @brief 三轴单写者控制源租约仲裁实现。
 */

#include "axis_arbiter.h"

#include <stdatomic.h>
#include <stddef.h>

void axis_arbiter_init(axis_arbiter_t *arbiter) {
    if (arbiter == NULL) {
        return;
    }
    atomic_store_explicit(&arbiter->owner, (uint8_t)AXIS_SOURCE_NONE, memory_order_release);
}

bool axis_arbiter_try_acquire(axis_arbiter_t *arbiter, axis_source_t source) {
    if ((arbiter == NULL) || (source == AXIS_SOURCE_NONE)) {
        return false;
    }
    const uint8_t desired = (uint8_t)source;
    uint8_t expected = (uint8_t)AXIS_SOURCE_NONE;
    if (atomic_compare_exchange_strong_explicit(&arbiter->owner, &expected, desired,
                                                memory_order_acq_rel, memory_order_acquire)) {
        return true;
    }
    return expected == desired;
}

void axis_arbiter_release(axis_arbiter_t *arbiter, axis_source_t source) {
    if ((arbiter == NULL) || (source == AXIS_SOURCE_NONE)) {
        return;
    }
    uint8_t expected = (uint8_t)source;
    (void)atomic_compare_exchange_strong_explicit(&arbiter->owner, &expected, (uint8_t)AXIS_SOURCE_NONE,
                                                  memory_order_acq_rel, memory_order_acquire);
}

void axis_arbiter_preempt_stop(axis_arbiter_t *arbiter) {
    if (arbiter == NULL) {
        return;
    }
    atomic_store_explicit(&arbiter->owner, (uint8_t)AXIS_SOURCE_NONE, memory_order_release);
}

axis_source_t axis_arbiter_get_owner(const axis_arbiter_t *arbiter) {
    if (arbiter == NULL) {
        return AXIS_SOURCE_NONE;
    }
    return (axis_source_t)atomic_load_explicit(&arbiter->owner, memory_order_acquire);
}
