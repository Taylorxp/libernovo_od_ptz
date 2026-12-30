/** @file app_log.h @brief 主机测试只输出汇总，保留日志参数类型检查。 */
#ifndef OD_PTZ_TEST_APP_LOG_H
#define OD_PTZ_TEST_APP_LOG_H

#include <stdio.h>

#define APP_LOGD(tag, ...) do { (void)(tag); if (0) { (void)fprintf(stderr, __VA_ARGS__); } } while (0)
#define APP_LOGI(tag, ...) do { (void)(tag); (void)fprintf(stderr, __VA_ARGS__); } while (0)

#endif /* OD_PTZ_TEST_APP_LOG_H */
