/**
 * @file axis_arbiter_test.c
 * @brief 主机侧验证三轴单写者租约仲裁契约（零 SDK 依赖）。
 */

#include <assert.h>
#include <stdio.h>

#include "axis_arbiter.h"

int main(void) {
    /* NULL 参数保护 */
    axis_arbiter_init(NULL);
    assert(!axis_arbiter_try_acquire(NULL, AXIS_SOURCE_USB_PTZ));
    axis_arbiter_release(NULL, AXIS_SOURCE_USB_PTZ);
    axis_arbiter_preempt_stop(NULL);
    assert(axis_arbiter_get_owner(NULL) == AXIS_SOURCE_NONE);

    axis_arbiter_t arbiter;
    axis_arbiter_init(&arbiter);
    assert(axis_arbiter_get_owner(&arbiter) == AXIS_SOURCE_NONE);

    /* 禁止获取 NONE 源 */
    assert(!axis_arbiter_try_acquire(&arbiter, AXIS_SOURCE_NONE));
    assert(axis_arbiter_get_owner(&arbiter) == AXIS_SOURCE_NONE);

    /* USB 获取、可重入续租、BLE 冲突被拒绝 */
    assert(axis_arbiter_try_acquire(&arbiter, AXIS_SOURCE_USB_PTZ));
    assert(axis_arbiter_get_owner(&arbiter) == AXIS_SOURCE_USB_PTZ);
    assert(axis_arbiter_try_acquire(&arbiter, AXIS_SOURCE_USB_PTZ));
    assert(!axis_arbiter_try_acquire(&arbiter, AXIS_SOURCE_BLE_STAND));

    /* 非持有者释放为 no-op */
    axis_arbiter_release(&arbiter, AXIS_SOURCE_NONE);
    axis_arbiter_release(&arbiter, AXIS_SOURCE_BLE_STAND);
    assert(axis_arbiter_get_owner(&arbiter) == AXIS_SOURCE_USB_PTZ);

    /* 持有者释放后允许切换为 BLE */
    axis_arbiter_release(&arbiter, AXIS_SOURCE_USB_PTZ);
    assert(axis_arbiter_get_owner(&arbiter) == AXIS_SOURCE_NONE);
    assert(axis_arbiter_try_acquire(&arbiter, AXIS_SOURCE_BLE_STAND));
    assert(!axis_arbiter_try_acquire(&arbiter, AXIS_SOURCE_USB_PTZ));

    /* STOP 抢占无条件撤销所有权 */
    axis_arbiter_preempt_stop(&arbiter);
    assert(axis_arbiter_get_owner(&arbiter) == AXIS_SOURCE_NONE);
    assert(axis_arbiter_try_acquire(&arbiter, AXIS_SOURCE_USB_PTZ));

    puts("axis_arbiter_test passed");
    return 0;
}
