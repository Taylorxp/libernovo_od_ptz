/**
 * @file app_main.c
 * @brief 应用入口：启动串口调试控制台与双路 FOC 控制核心。
 */

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "app_log.h"
#include "brushed_motor.h"
#include "firmware_version.h"
#include "foc_config.h"
#include "foc_motor.h"
#include "ptz_motion.h"
#include "serial_console.h"
#include "stand_ble.h"
#include "stand_motion.h"

static const char* TAG = "[app_main]";

/**
 * @brief ESP-IDF 应用入口。
 *
 * 先安装 USB Serial/JTAG 驱动并启动串口调试控制台，使后续初始化日志统一走驱动路径；
 * 再按配置逐路初始化电机的 FOC 控制核心，每路初始化后独立执行上电对齐。
 * 初始化失败时记录错误，电机保持未激活状态。
 */
void app_main(void) {
    /* 上电即输出版本与构建信息，便于从串口日志直接确认烧录固件版本。 */
    const firmware_version_info_t* version = firmware_version_get();
    APP_LOGI(TAG, "od_ptz dual motor simple foc starting, fw=%s build=%sT%s commit=%s", version->firmware_id,
             version->build_date, version->build_time, version->git_commit);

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

    /* 电机 3（YF-80 有刷，TILT 轴）：初始化失败仅记录错误，不影响其余模块。 */
    err = brushed_motor_init();
    if (err != ESP_OK) {
        APP_LOGE(TAG, "brushed motor init failed, err=%d", (int)err);
    }

    /* 两路电机初始化后建立 PTZ 双轴运动编排层，统一管理 pan/tilt 协调运动。 */
    err = ptz_motion_init();
    if (err != ESP_OK) {
        APP_LOGE(TAG, "ptz motion init failed, err=%d", (int)err);
    }

    /* 初始化支架运控层（轴映射/伺服/轨迹状态与互斥锁），供 BLE 通道使用。 */
    err = stand_motion_init();
    if (err != ESP_OK) {
        APP_LOGE(TAG, "stand motion init failed, err=%d", (int)err);
    }

    /* 启动支架 BLE 通道：NUS 线协议与 0x85 反馈上报，失败不影响 USB 调试与 FOC 控制。 */
    err = stand_ble_start();
    if (err != ESP_OK) {
        APP_LOGE(TAG, "stand ble start failed, err=%d", (int)err);
    }

    APP_LOGI(TAG, "od_ptz dual motor simple foc ready");
    /* 主任务完成初始化后不再承担控制职责，由控制与控制台任务持续运行。 */
    vTaskDelete(NULL);
}
