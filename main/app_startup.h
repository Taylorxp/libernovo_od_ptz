/**
 * @file app_startup.h
 * @brief OD-PTZ 组合根启动编排接口。
 */

#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 按底层优先顺序启动存储、控制台、三轴执行器、编排域与 BLE 服务。
 *
 * @return 核心控制台启动成功返回 true；失败返回 false 并终止后续启动。
 */
bool app_startup_start(void);

#ifdef __cplusplus
}
#endif
