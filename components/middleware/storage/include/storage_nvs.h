/**
 * @file storage_nvs.h
 * @brief 全局 NVS Flash 存储初始化端口，供组合根在启动阶段统一调用。
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化默认 NVS 分区；分区满或版本不匹配时自动擦除并重试。
 *
 * @return 成功返回 `ESP_OK`，失败返回对应错误码。
 * @note 应在启动网络/BLE 协议栈之前由组合根调用。
 */
esp_err_t storage_nvs_init(void);

#ifdef __cplusplus
}
#endif
