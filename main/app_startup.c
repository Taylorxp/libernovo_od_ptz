/**
 * @file app_startup.c
 * @brief OD-PTZ 组合根启动编排实现：集中管理跨组件初始化顺序与任务水位注册。
 */

#include "app_startup.h"

#include "esp_err.h"

#include "app_log.h"
#include "app_task_registry.h"
#include "brushed_motor.h"
#include "firmware_version.h"
#include "foc_config.h"
#include "foc_motor.h"
#include "ptz_motion.h"
#include "serial_console.h"
#include "stand_ble.h"
#include "stand_motion.h"
#include "storage_nvs.h"

static const char *const TAG = "[app_startup]";

bool app_startup_start(void) {
    /* 1) 版本输出与存储基础设施优先就绪（移出 BLE 服务层）。 */
    const firmware_version_info_t *version = firmware_version_get();
    APP_LOGI(TAG, "od_ptz starting, fw=%s build=%sT%s commit=%s", version->firmware_id,
             version->build_date, version->build_time, version->git_commit);

    const esp_err_t nvs_err = storage_nvs_init();
    if (nvs_err != ESP_OK) {
        APP_LOGW(TAG, "storage init degraded, err=%d", (int)nvs_err);
    }

    /* 2) 安装 USB Serial/JTAG 驱动并启动文本控制台（确保后续日志走统一输出锁）。 */
    esp_err_t err = serial_console_start();
    if (err != ESP_OK) {
        APP_LOGE(TAG, "serial console start failed, err=%d", (int)err);
        return false;
    }

    /* 3) 初始化任务高水位注册表并启动三轴实时执行器。 */
    app_task_registry_init();
    for (uint8_t motor_id = 0U; motor_id < (uint8_t)FOC_MOTOR_COUNT; ++motor_id) {
        err = foc_motor_init(motor_id);
        if (err != ESP_OK) {
            APP_LOGE(TAG, "foc motor %u init failed, err=%d", (unsigned)(motor_id + 1U), (int)err);
        }
    }

    err = brushed_motor_init();
    if (err != ESP_OK) {
        APP_LOGE(TAG, "brushed motor init failed, err=%d", (int)err);
    }

    app_task_registry_register_hwm(APP_TASK_FOC_CONTROL, foc_motor_get_stack_high_water_mark);
    app_task_registry_register_hwm(APP_TASK_BRUSHED_MOTOR, brushed_motor_get_stack_high_water_mark);
    app_task_registry_register_hwm(APP_TASK_USB_CONSOLE, serial_console_get_stack_high_water_mark);

    /* 4) 初始化运控编排域与 BLE NUS v3 服务。 */
    err = ptz_motion_init();
    if (err != ESP_OK) {
        APP_LOGE(TAG, "ptz motion init failed, err=%d", (int)err);
    }

    err = stand_motion_init();
    if (err != ESP_OK) {
        APP_LOGE(TAG, "stand motion init failed, err=%d", (int)err);
    }

    err = stand_ble_start();
    if (err != ESP_OK) {
        APP_LOGE(TAG, "stand ble start failed, err=%d", (int)err);
    } else {
        app_task_registry_register_hwm(APP_TASK_STAND_BLE, stand_ble_get_stack_high_water_mark);
    }

    APP_LOGI(TAG, "od_ptz startup complete");
    return true;
}
