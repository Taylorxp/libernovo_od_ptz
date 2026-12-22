#ifndef OD_PTZ_AS5600_H
#define OD_PTZ_AS5600_H

/**
 * @file as5600.h
 * @brief AS5600 磁编码器实例接口：电机拥有独立 I2C 总线与编码器句柄。
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* AS5600 的 12 位原始角度分辨率，每机械圈 4096 个计数。 */
enum {
    AS5600_COUNTS_PER_REV = 4096,
};

/** 单台电机 AS5600 硬件配置。 */
typedef struct {
    int sda_gpio;           /*!< I2C SDA 引脚。 */
    int scl_gpio;           /*!< I2C SCL 引脚。 */
    int i2c_port;           /*!< I2C 控制器端口号，有效范围 0~1。 */
    uint16_t address;       /*!< AS5600 7 位地址。 */
    uint32_t speed_hz;      /*!< I2C SCL 速率，单位 Hz。 */
} as5600_config_t;

/** AS5600 编码器实例，由调用方持有。 */
typedef struct {
    i2c_master_bus_handle_t bus;    /*!< I2C 总线句柄。 */
    i2c_master_dev_handle_t device; /*!< I2C 设备句柄。 */
    bool is_initialized;            /*!< 是否已初始化。 */
} as5600_t;

/**
 * @brief 初始化一台电机的 I2C 总线与 AS5600 设备句柄。
 *
 * @param[in] config 硬件配置，非空。
 * @param[out] encoder 编码器实例，非空。
 * @return 成功返回 `ESP_OK`，参数无效或总线/设备创建失败返回对应错误码。
 */
esp_err_t as5600_init(const as5600_config_t* config, as5600_t* encoder);

/**
 * @brief 读取 AS5600 的 12 位原始角度寄存器（0x0C/0x0D）。
 *
 * @param[in] encoder 编码器实例。
 * @param[out] raw_angle 原始角度值，范围 0~4095。
 * @return 成功返回 `ESP_OK`，未初始化或通信失败返回错误码。
 */
esp_err_t as5600_read_raw_angle(as5600_t* encoder, uint16_t* raw_angle);

/**
 * @brief 读取 AS5600 状态寄存器（0x0B），用于诊断磁铁是否就位。
 *
 * @param[in] encoder 编码器实例。
 * @param[out] status 状态字节：bit5 MD 检测到磁铁、bit4 ML 磁铁太弱、bit3 MH 磁铁太强。
 * @return 成功返回 `ESP_OK`，未初始化或通信失败返回错误码。
 */
esp_err_t as5600_read_status(as5600_t* encoder, uint8_t* status);

/**
 * @brief 将 12 位原始角度换算为 [0, 2*pi) 弧度的机械角度。
 *
 * @param[in] raw_angle 原始角度值，范围 0~4095。
 * @return 机械角度（弧度）。
 */
float as5600_raw_to_radians(uint16_t raw_angle);

/**
 * @brief 计算相邻原始角度的最短有符号计数差，正确跨越一圈的零点。
 *
 * @param[in] current_angle 当前原始计数，范围 0~4095。
 * @param[in] previous_angle 上一笔原始计数，范围 0~4095。
 * @return 计数差，范围 [-2048, 2047]。
 */
int32_t as5600_angle_delta_counts(uint16_t current_angle, uint16_t previous_angle);

/**
 * @brief 释放编码器实例的 I2C 设备与总线资源，可重复调用。
 *
 * @param[in,out] encoder 编码器实例。
 */
void as5600_deinit(as5600_t* encoder);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_AS5600_H */
