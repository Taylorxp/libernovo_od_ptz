#ifndef OD_PTZ_SERIAL_CONSOLE_H
#define OD_PTZ_SERIAL_CONSOLE_H

/**
 * @file serial_console.h
 * @brief 串口调试控制台接口：通过 USB Serial/JTAG 接收文本命令并输出遥测数据。
 */

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 安装 USB Serial/JTAG 驱动并创建串口控制台任务。
 *
 * 控制台任务负责解析命令、执行参数修改与周期输出遥测行，同时支持 `STATS` 查询任务栈与堆内存。
 *
 * @return 成功返回 `ESP_OK`，驱动或任务创建失败返回对应错误码。
 */
esp_err_t serial_console_start(void);

/**
 * @brief 读取串口控制台任务的栈高水位。
 *
 * @return 最小剩余栈，单位字节；任务未创建时返回 0。
 */
uint32_t serial_console_get_stack_high_water_mark(void);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_SERIAL_CONSOLE_H */
