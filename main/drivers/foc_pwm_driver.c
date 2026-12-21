/**
 * @file foc_pwm_driver.c
 * @brief 三相 3PWM 驱动实例实现：单 MCPWM 定时器驱动 3 个操作器输出中心对齐 PWM。
 *
 * 每台电机实例使用独立的 MCPWM 组（group 0 / group 1）与独立引脚，
 * 比较动作配置为：计时器回零时拉高，上行计数到达比较值时拉低，下行计数到达比较值时再次拉高，
 * 从而得到占空比 = 比较值 / 峰值 的 0~100% 中心对齐波形。
 */

#include "foc_pwm_driver.h"

#include <math.h>
#include <stddef.h>

#include "driver/gpio.h"
#include "esp_err.h"

#include "app_log.h"
#include "foc_config.h"

static const char* TAG = "[foc_pwm]";

/* 按占空比计算比较值；越界值被限幅到 0~1。 */
static uint32_t prv_duty_to_compare(float duty) {
    if (!(duty > 0.0f)) {
        return 0U;
    }

    if (duty > 1.0f) {
        duty = 1.0f;
    }

    return (uint32_t)lroundf(duty * (float)FOC_MCPWM_PEAK_TICKS);
}

/* 初始化驱动使能引脚并默认拉低，避免上电时功率桥误导通。 */
static esp_err_t prv_enable_gpio_init(int enable_gpio) {
    gpio_config_t io_config = {
        .pin_bit_mask = 1ULL << enable_gpio,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    esp_err_t err = gpio_config(&io_config);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "enable gpio config failed, gpio=%d err=%d", enable_gpio, (int)err);
        return err;
    }

    err = gpio_set_level(enable_gpio, 0);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "enable gpio set low failed, gpio=%d err=%d", enable_gpio, (int)err);
        return err;
    }

    return ESP_OK;
}

/* 创建 3 个操作器、比较器与生成器，并绑定到本实例定时器。 */
static esp_err_t prv_mcpwm_channels_init(const foc_pwm_hw_config_t* config, foc_pwm_driver_t* driver) {
    const int phase_gpios[3] = {
        config->phase_u_gpio,
        config->phase_v_gpio,
        config->phase_w_gpio,
    };
    mcpwm_operator_config_t oper_config = {
        .group_id = config->mcpwm_group_id,
    };
    mcpwm_comparator_config_t cmpr_config = {
        .flags.update_cmp_on_tez = true,
    };

    for (size_t index = 0; index < 3U; ++index) {
        esp_err_t err = mcpwm_new_operator(&oper_config, &driver->operators[index]);
        if (err != ESP_OK) {
            APP_LOGE(TAG, "new operator failed, index=%u err=%d", (unsigned)index, (int)err);
            return err;
        }

        err = mcpwm_operator_connect_timer(driver->operators[index], driver->timer);
        if (err != ESP_OK) {
            APP_LOGE(TAG, "connect timer failed, index=%u err=%d", (unsigned)index, (int)err);
            return err;
        }

        err = mcpwm_new_comparator(driver->operators[index], &cmpr_config, &driver->comparators[index]);
        if (err != ESP_OK) {
            APP_LOGE(TAG, "new comparator failed, index=%u err=%d", (unsigned)index, (int)err);
            return err;
        }

        mcpwm_generator_config_t gen_config = {
            .gen_gpio_num = phase_gpios[index],
        };
        err = mcpwm_new_generator(driver->operators[index], &gen_config, &driver->generators[index]);
        if (err != ESP_OK) {
            APP_LOGE(TAG, "new generator failed, gpio=%d err=%d", phase_gpios[index], (int)err);
            return err;
        }
        /* 计时器回零拉高，比较值上行/下行控制中心对齐脉宽。 */
        err = mcpwm_generator_set_action_on_timer_event(
            driver->generators[index],
            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH));
        if (err != ESP_OK) {
            APP_LOGE(TAG, "set timer action failed, index=%u err=%d", (unsigned)index, (int)err);
            return err;
        }

        err = mcpwm_generator_set_action_on_compare_event(
            driver->generators[index],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, driver->comparators[index],
                                           MCPWM_GEN_ACTION_LOW));
        if (err != ESP_OK) {
            APP_LOGE(TAG, "set compare up action failed, index=%u err=%d", (unsigned)index, (int)err);
            return err;
        }

        err = mcpwm_generator_set_action_on_compare_event(
            driver->generators[index],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, driver->comparators[index],
                                           MCPWM_GEN_ACTION_HIGH));
        if (err != ESP_OK) {
            APP_LOGE(TAG, "set compare down action failed, index=%u err=%d", (unsigned)index, (int)err);
            return err;
        }
    }

    return ESP_OK;
}

/* 初始化一台电机的三相 PWM 驱动；失败时释放本实例资源并保持使能低电平。 */
esp_err_t foc_pwm_driver_init(const foc_pwm_hw_config_t* config, foc_pwm_driver_t* driver) {
    if ((config == NULL) || (driver == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (driver->is_initialized) {
        return ESP_OK;
    }

    /* 清零本例程字段，避免残留句柄影响失败回滚。 */
    driver->timer = NULL;
    for (size_t index = 0; index < 3U; ++index) {
        driver->operators[index] = NULL;
        driver->comparators[index] = NULL;
        driver->generators[index] = NULL;
    }
    driver->enable_gpio = config->enable_gpio;

    esp_err_t err = prv_enable_gpio_init(config->enable_gpio);
    if (err != ESP_OK) {
        return err;
    }

    mcpwm_timer_config_t timer_config = {
        .group_id = config->mcpwm_group_id,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = FOC_MCPWM_RESOLUTION_HZ,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP_DOWN,
        .period_ticks = FOC_MCPWM_PERIOD_TICKS,
    };
    err = mcpwm_new_timer(&timer_config, &driver->timer);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "new timer failed, group=%d err=%d", config->mcpwm_group_id, (int)err);
        return err;
    }

    err = prv_mcpwm_channels_init(config, driver);
    if (err != ESP_OK) {
        foc_pwm_driver_deinit(driver);
        return err;
    }

    err = mcpwm_timer_enable(driver->timer);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "timer enable failed, err=%d", (int)err);
        foc_pwm_driver_deinit(driver);
        return err;
    }

    err = mcpwm_timer_start_stop(driver->timer, MCPWM_TIMER_START_NO_STOP);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "timer start failed, err=%d", (int)err);
        foc_pwm_driver_deinit(driver);
        return err;
    }

    /* 先标记初始化完成，再将占空比清零，确保启动阶段无输出。 */
    driver->is_initialized = true;
    const foc_pwm_duty_t zero_duty = {.u = 0.0f, .v = 0.0f, .w = 0.0f};
    err = foc_pwm_driver_set_duty(driver, &zero_duty);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "initial duty failed, err=%d", (int)err);
        foc_pwm_driver_deinit(driver);
        return err;
    }

    APP_LOGI(TAG, "pwm driver initialized, group=%d freq=%dHz peak=%d en=%d", config->mcpwm_group_id,
             (int)FOC_MCPWM_PWM_FREQ_HZ, (int)FOC_MCPWM_PEAK_TICKS, config->enable_gpio);
    return ESP_OK;
}

/* 设置本实例三相占空比，比较值在 0~峰值之间限幅。 */
esp_err_t foc_pwm_driver_set_duty(foc_pwm_driver_t* driver, const foc_pwm_duty_t* duty) {
    if ((driver == NULL) || (duty == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!driver->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    const float duties[3] = {duty->u, duty->v, duty->w};
    for (size_t index = 0; index < 3U; ++index) {
        esp_err_t err = mcpwm_comparator_set_compare_value(driver->comparators[index],
                                                           prv_duty_to_compare(duties[index]));
        if (err != ESP_OK) {
            APP_LOGE(TAG, "set compare failed, index=%u err=%d", (unsigned)index, (int)err);
            return err;
        }
    }

    return ESP_OK;
}

/* 控制本实例驱动芯片使能引脚电平。 */
void foc_pwm_driver_set_enable(foc_pwm_driver_t* driver, bool is_enabled) {
    if ((driver == NULL) || (driver->enable_gpio < 0)) {
        return;
    }

    esp_err_t err = gpio_set_level(driver->enable_gpio, is_enabled ? 1U : 0U);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "set enable level failed, gpio=%d err=%d", driver->enable_gpio, (int)err);
    }
}

/* 停止定时器并按创建逆序释放本实例 MCPWM 资源。 */
void foc_pwm_driver_deinit(foc_pwm_driver_t* driver) {
    if (driver == NULL) {
        return;
    }

    if (driver->timer != NULL) {
        /* 定时器若已启动则先停止，再删除子资源。 */
        (void)mcpwm_timer_start_stop(driver->timer, MCPWM_TIMER_STOP_EMPTY);
    }

    for (size_t index = 0; index < 3U; ++index) {
        if (driver->generators[index] != NULL) {
            (void)mcpwm_del_generator(driver->generators[index]);
            driver->generators[index] = NULL;
        }

        if (driver->comparators[index] != NULL) {
            (void)mcpwm_del_comparator(driver->comparators[index]);
            driver->comparators[index] = NULL;
        }

        if (driver->operators[index] != NULL) {
            (void)mcpwm_del_operator(driver->operators[index]);
            driver->operators[index] = NULL;
        }
    }

    if (driver->timer != NULL) {
        (void)mcpwm_timer_disable(driver->timer);
        (void)mcpwm_del_timer(driver->timer);
        driver->timer = NULL;
    }

    if (driver->is_initialized) {
        APP_LOGI(TAG, "pwm driver deinitialized, en=%d", driver->enable_gpio);
    }
    /* 释放资源后保持驱动关闭，防止残留上桥导通。 */
    if (driver->enable_gpio >= 0) {
        (void)gpio_set_level(driver->enable_gpio, 0);
    }
    driver->is_initialized = false;
}
