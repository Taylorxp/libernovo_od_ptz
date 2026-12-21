#ifndef OD_PTZ_APP_LOG_H
#define OD_PTZ_APP_LOG_H

/**
 * @file app_log.h
 * @brief 项目日志封装：统一在 ESP_LOG 前缀后附加 [函数名:行号]。
 *
 * 日志正文使用英文，模块名（tag）使用方括号标识调用模块；时间由 ESP_LOG 单调时间戳提供。
 */

#include "esp_log.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 错误级别日志，附加 [函数:行号] 前缀。 */
#define APP_LOGE(tag, format, ...) ESP_LOGE(tag, "[%s:%d] " format, __func__, __LINE__, ##__VA_ARGS__)

/* 告警级别日志，附加 [函数:行号] 前缀。 */
#define APP_LOGW(tag, format, ...) ESP_LOGW(tag, "[%s:%d] " format, __func__, __LINE__, ##__VA_ARGS__)

/* 信息级别日志，附加 [函数:行号] 前缀。 */
#define APP_LOGI(tag, format, ...) ESP_LOGI(tag, "[%s:%d] " format, __func__, __LINE__, ##__VA_ARGS__)

/* 调试级别日志，附加 [函数:行号] 前缀，默认 INFO 等级下不输出。 */
#define APP_LOGD(tag, format, ...) ESP_LOGD(tag, "[%s:%d] " format, __func__, __LINE__, ##__VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_APP_LOG_H */
