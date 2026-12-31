/** @file app_log.h @brief FOC 主机测试静默日志，保留格式参数类型检查。 */
#ifndef OD_PTZ_TEST_APP_LOG_H
#define OD_PTZ_TEST_APP_LOG_H

#include <stdio.h>

#define APP_LOGD(tag, ...) do { (void)(tag); if (0) { (void)fprintf(stderr, __VA_ARGS__); } } while (0)
#define APP_LOGI(tag, ...) do { (void)(tag); if (0) { (void)fprintf(stderr, __VA_ARGS__); } } while (0)
#define APP_LOGW(tag, ...) do { (void)(tag); if (0) { (void)fprintf(stderr, __VA_ARGS__); } } while (0)
#define APP_LOGE(tag, ...) do { (void)(tag); if (0) { (void)fprintf(stderr, __VA_ARGS__); } } while (0)

#endif /* OD_PTZ_TEST_APP_LOG_H */
