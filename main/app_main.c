/**
 * @file app_main.c
 * @brief 固件入口：委托组合根完成分层启动，完成后释放主任务。
 */

#include "app_startup.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/**
 * @brief ESP-IDF 应用入口。
 */
void app_main(void) {
    if (!app_startup_start()) {
        return;
    }
    vTaskDelete(NULL);
}
