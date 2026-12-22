/**
 * @file foc_config.c
 * @brief 单电机硬件配置表定义：按电机编号提供 PWM 与 AS5600 引脚及控制器资源。
 */

#include "foc_config.h"

/*
 * 保留电机硬件引脚（按原理图确认）：
 * 电机 1：in1=GPIO16、in2=GPIO15、in3=GPIO7、en=GPIO6、SDA=GPIO5、SCL=GPIO4。
 */
const foc_motor_hw_config_t g_foc_motor_hw_configs[FOC_MOTOR_COUNT] = {
    {
        .phase_u_gpio = 16,
        .phase_v_gpio = 15,
        .phase_w_gpio = 7,
        .enable_gpio = 6,
        .sda_gpio = 5,
        .scl_gpio = 4,
        .mcpwm_group_id = 0,
        .i2c_port = 0,
        .encoder_address = 0x36,
    },
};
