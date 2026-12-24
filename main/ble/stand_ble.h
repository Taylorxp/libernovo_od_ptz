#ifndef OD_PTZ_STAND_BLE_H
#define OD_PTZ_STAND_BLE_H

/**
 * @file stand_ble.h
 * @brief 支架 BLE 通道：NimBLE NUS GATT 服务、广播、写特征分发与 Notify 上报。
 *
 * 对外提供 Nordic UART Service（6E400001-...）透明串口，线协议为
 * [0xA5][cmd][len][payload][crc8] 二进制帧（见 main/stand/stand_frame.h）。
 * 本模块创建唯一 stand 周期任务：5 ms 节拍解码 RX 环形缓冲、推进运控、
 * 66 Hz 上报 0x85 反馈并冲刷通知事件；不申请动态内存。
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 启动 BLE 协议栈并创建 stand 周期任务。
 *
 * 初始化 NimBLE Host、注册 NUS GATT 服务、开始广播；失败时记录日志并返回错误码，
 * 不影响 USB 文本调试通道与 FOC 控制。
 *
 * @return 成功返回 `ESP_OK`。
 */
esp_err_t stand_ble_start(void);

/**
 * @brief 读取 stand 周期任务的栈高水位。
 *
 * @return 最小剩余栈，单位字节；任务未创建时返回 0。
 */
uint32_t stand_ble_get_stack_high_water_mark(void);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_STAND_BLE_H */
