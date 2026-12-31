/**
 * @file app_log_backend_esp_idf.h
 * @brief ESP-IDF 日志后端：在日志正文前附加 [函数名:行号] 位置信息。
 */

#pragma once

#include "esp_log.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_LOGE(tag, format, ...) ESP_LOGE(tag, "[%s:%d] " format, __func__, __LINE__, ##__VA_ARGS__)
#define APP_LOGW(tag, format, ...) ESP_LOGW(tag, "[%s:%d] " format, __func__, __LINE__, ##__VA_ARGS__)
#define APP_LOGI(tag, format, ...) ESP_LOGI(tag, "[%s:%d] " format, __func__, __LINE__, ##__VA_ARGS__)
#define APP_LOGD(tag, format, ...) ESP_LOGD(tag, "[%s:%d] " format, __func__, __LINE__, ##__VA_ARGS__)
#define APP_LOGV(tag, format, ...) ESP_LOGV(tag, "[%s:%d] " format, __func__, __LINE__, ##__VA_ARGS__)

#ifdef __cplusplus
}
#endif
