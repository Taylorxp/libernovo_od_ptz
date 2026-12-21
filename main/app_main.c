/**
 * @file app_main.c
 * @brief 应用入口：启动串口调试控制台与双电机 FOC 控制核心。
 */

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "app_log.h"
#include "foc_config.h"
#include "foc_motor.h"
#include "serial_console.h"

static const char* TAG = "[app_main]";

/**
 * @brief ESP-IDF 应用入口。
 *
 * 先安装 USB Serial/JTAG 驱动并启动串口调试控制台，使后续初始化日志统一走驱动路径；
 * 再依次初始化两台电机的 FOC 控制核心，每台初始化后自动执行上电对齐。
 * 任一电机初始化失败时记录错误并继续初始化其余电机，失败电机保持未激活状态。
 */
void app_main(void) {
    APP_LOGI(TAG, "od_ptz dual motor simple foc starting");

    esp_err_t err = serial_console_start();
    if (err != ESP_OK) {
        APP_LOGE(TAG, "serial console start failed, err=%d", (int)err);
        return;
    }

    for (uint8_t motor_id = 0U; motor_id < (uint8_t)FOC_MOTOR_COUNT; ++motor_id) {
        err = foc_motor_init(motor_id);
        if (err != ESP_OK) {
            APP_LOGE(TAG, "foc motor %u init failed, err=%d", (unsigned)(motor_id + 1U), (int)err);
        }
    }

    APP_LOGI(TAG, "od_ptz dual motor simple foc ready");
    /* 主任务完成初始化后不再承担控制职责，由两个独立任务持续运行。 */
    vTaskDelete(NULL);
}
