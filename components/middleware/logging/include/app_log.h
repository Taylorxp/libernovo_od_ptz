/**
 * @file app_log.h
 * @brief OD-PTZ 统一日志接口与平台后端适配。
 */

#pragma once

#if !defined(CONFIG_APP_LOG_BACKEND_ESP_IDF) && !defined(CONFIG_APP_LOG_BACKEND_NONE)
#define CONFIG_APP_LOG_BACKEND_ESP_IDF 1
#endif

#if defined(CONFIG_APP_LOG_BACKEND_ESP_IDF) && defined(CONFIG_APP_LOG_BACKEND_NONE)
#error "Select exactly one app_log backend"
#elif defined(CONFIG_APP_LOG_BACKEND_ESP_IDF)
#include "app_log_backend_esp_idf.h"
#elif defined(CONFIG_APP_LOG_BACKEND_NONE)
/** @brief 保留编译期格式引用，关闭日志时不执行实参。 */
static inline void app_log_discard(const char *tag, const char *format, ...) {
    (void)tag;
    (void)format;
}

#define APP_LOG_DISCARD(...)          \
    do {                              \
        if (0) {                      \
            app_log_discard(__VA_ARGS__); \
        }                             \
    } while (0)

#define APP_LOGE(...) APP_LOG_DISCARD(__VA_ARGS__)
#define APP_LOGW(...) APP_LOG_DISCARD(__VA_ARGS__)
#define APP_LOGI(...) APP_LOG_DISCARD(__VA_ARGS__)
#define APP_LOGD(...) APP_LOG_DISCARD(__VA_ARGS__)
#define APP_LOGV(...) APP_LOG_DISCARD(__VA_ARGS__)
#endif
