#ifndef OD_PTZ_FOC_PWM_DRIVER_H
#define OD_PTZ_FOC_PWM_DRIVER_H

/**
 * @file foc_pwm_driver.h
 * @brief 三相 3PWM 驱动实例接口：每台电机拥有独立的 MCPWM 组与 PWM 资源。
 */

#include <stdbool.h>

#include "esp_err.h"
#include "driver/mcpwm_prelude.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 单台电机 3PWM 硬件配置：三相引脚、使能引脚与 MCPWM 组号。 */
typedef struct {
    int phase_u_gpio;   /*!< in1 相 PWM 引脚。 */
    int phase_v_gpio;   /*!< in2 相 PWM 引脚。 */
    int phase_w_gpio;   /*!< in3 相 PWM 引脚。 */
    int enable_gpio;    /*!< 驱动使能引脚。 */
    int mcpwm_group_id; /*!< MCPWM 组号，有效范围 0~1。 */
} foc_pwm_hw_config_t;

/** 三相占空比集合，每个成员有效范围 0.0~1.0。 */
typedef struct {
    float u; /*!< U（in1）相占空比。 */
    float v; /*!< V（in2）相占空比。 */
    float w; /*!< W（in3）相占空比。 */
} foc_pwm_duty_t;

/** PWM 驱动实例，由调用方持有，支持多台电机独立初始化。 */
typedef struct {
    mcpwm_timer_handle_t timer;           /*!< MCPWM 定时器句柄。 */
    mcpwm_oper_handle_t operators[3];     /*!< 三相操作器句柄。 */
    mcpwm_cmpr_handle_t comparators[3];   /*!< 三相比较器句柄。 */
    mcpwm_gen_handle_t generators[3];     /*!< 三相生成器句柄。 */
    int enable_gpio;                      /*!< 驱动使能引脚编号。 */
    bool is_initialized;                  /*!< 是否已初始化。 */
} foc_pwm_driver_t;

/**
 * @brief 初始化一台电机的三相 PWM 与驱动使能引脚。
 *
 * 使能引脚默认输出低电平，MCPWM 配置为 20 kHz 中心对齐 PWM，占空比初始为 0。
 * 失败时自动释放已申请资源并保持使能引脚低电平。
 *
 * @param[in] config 硬件配置，非空。
 * @param[out] driver 驱动实例，非空。
 * @return 成功返回 `ESP_OK`，参数无效或资源失败返回对应错误码。
 */
esp_err_t foc_pwm_driver_init(const foc_pwm_hw_config_t* config, foc_pwm_driver_t* driver);

/**
 * @brief 设置一台电机的三相占空比。
 *
 * @param[in,out] driver 驱动实例。
 * @param[in] duty 三相占空比，越界值会被限幅到 0.0~1.0。
 * @return 成功返回 `ESP_OK`，未初始化返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t foc_pwm_driver_set_duty(foc_pwm_driver_t* driver, const foc_pwm_duty_t* duty);

/**
 * @brief 控制驱动芯片使能引脚电平。
 *
 * @param[in,out] driver 驱动实例。
 * @param[in] is_enabled true 输出高电平使能驱动，false 输出低电平关闭驱动。
 */
void foc_pwm_driver_set_enable(foc_pwm_driver_t* driver, bool is_enabled);

/**
 * @brief 关闭驱动使能并释放该实例的 MCPWM 资源。
 *
 * 只释放本实例资源，不影响其他电机实例；可重复调用。
 *
 * @param[in,out] driver 驱动实例。
 */
void foc_pwm_driver_deinit(foc_pwm_driver_t* driver);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_FOC_PWM_DRIVER_H */
