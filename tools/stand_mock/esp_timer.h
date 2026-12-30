/** @file esp_timer.h @brief 测试时钟由用例手动推进。 */
#ifndef OD_PTZ_TEST_ESP_TIMER_H
#define OD_PTZ_TEST_ESP_TIMER_H

#include <stdint.h>

/** @brief 读取本次用例的单调时间。 @return 微秒。 */
int64_t esp_timer_get_time(void);

#endif /* OD_PTZ_TEST_ESP_TIMER_H */
