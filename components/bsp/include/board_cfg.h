/**
 * @file board_cfg.h
 * @brief OD-PTZ 板级硬件引脚与控制器资源真源配置。
 */

#pragma once

#include <stdint.h>

#include "foc_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 单台 FOC 电机的板级引脚与外设控制器配置。 */
typedef struct foc_motor_hw_config {
    int phase_u_gpio;         /**< in1 相 PWM 引脚。 */
    int phase_v_gpio;         /**< in2 相 PWM 引脚。 */
    int phase_w_gpio;         /**< in3 相 PWM 引脚。 */
    int enable_gpio;          /**< 驱动使能 en 引脚，上电默认输出低电平。 */
    int sda_gpio;             /**< AS5600 I2C SDA 引脚。 */
    int scl_gpio;             /**< AS5600 I2C SCL 引脚。 */
    int mcpwm_group_id;       /**< MCPWM 组号，有效范围 0~1。 */
    int i2c_port;             /**< I2C 控制器端口号，有效范围 0~1。 */
    uint16_t encoder_address; /**< AS5600 7 位 I2C 地址。 */
} foc_motor_hw_config_t;

/** 电机硬件配置表，下标与 foc_motor_*() 的 motor_id 一致。 */
extern const foc_motor_hw_config_t g_foc_motor_hw_configs[FOC_MOTOR_COUNT];

#ifdef __cplusplus
}
#endif
