/**
 * @file storage_nvs.c
 * @brief 全局 NVS Flash 存储初始化实现。
 */

#include "storage_nvs.h"

#include "nvs_flash.h"

#include "app_log.h"

static const char *const TAG = "[storage_nvs]";

esp_err_t storage_nvs_init(void) {
    esp_err_t err = nvs_flash_init();
    if ((err == ESP_ERR_NVS_NO_FREE_PAGES) || (err == ESP_ERR_NVS_NEW_VERSION_FOUND)) {
        APP_LOGW(TAG, "nvs partition requires erase, err=%d", (int)err);
        err = nvs_flash_erase();
        if (err != ESP_OK) {
            APP_LOGE(TAG, "nvs erase failed, err=%d", (int)err);
            return err;
        }
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        APP_LOGW(TAG, "nvs init failed, err=%d", (int)err);
    }
    return err;
}
