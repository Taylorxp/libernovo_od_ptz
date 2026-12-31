/** @file foc_pwm_driver.h @brief FOC 主机测试 PWM 类型，不访问硬件。 */
#ifndef OD_PTZ_FOC_PWM_DRIVER_H
#define OD_PTZ_FOC_PWM_DRIVER_H

#include <stdbool.h>
#include "esp_err.h"

typedef struct {
    int phase_u_gpio;
    int phase_v_gpio;
    int phase_w_gpio;
    int enable_gpio;
    int mcpwm_group_id;
} foc_pwm_hw_config_t;

typedef struct {
    float u;
    float v;
    float w;
} foc_pwm_duty_t;

typedef struct {
    void* timer;
    void* operators[3];
    void* comparators[3];
    void* generators[3];
    int enable_gpio;
    bool is_initialized;
} foc_pwm_driver_t;

esp_err_t foc_pwm_driver_init(const foc_pwm_hw_config_t* config, foc_pwm_driver_t* driver);
esp_err_t foc_pwm_driver_set_duty(foc_pwm_driver_t* driver, const foc_pwm_duty_t* duty);
void foc_pwm_driver_set_enable(foc_pwm_driver_t* driver, bool is_enabled);
void foc_pwm_driver_deinit(foc_pwm_driver_t* driver);

#endif /* OD_PTZ_FOC_PWM_DRIVER_H */
