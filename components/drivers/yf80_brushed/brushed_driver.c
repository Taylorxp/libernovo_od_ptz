/**
 * @file brushed_driver.c
 * @brief YF-80 有刷电机驱动实现：LEDC 双 PWM、EN 使能与 CURR 电流采样换算。
 */

#include "brushed_driver.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

#include "app_log.h"

static const char *const TAG = "[brushed_driver]";

/* CURR 电压到电流的线性换算：0-3.48V 对应 0-10A（YF-80 资料）。 */
#define BRUSHED_CURR_FULLSCALE_V (3.48f)
#define BRUSHED_CURR_FULLSCALE_A (10.0f)

/* 占空比硬上限：YF-80 资料要求占空比 0~97%，不能 100%。 */
#define BRUSHED_DUTY_LIMIT_PCT (97.0f)

/* LEDC 分辨率：10 位（0~1023），8 kHz 下重载频率充足。 */
enum {
    BRUSHED_LEDC_RESOLUTION_BITS = 10,
    BRUSHED_LEDC_MAX_TICKS = (1 << BRUSHED_LEDC_RESOLUTION_BITS) - 1,
    BRUSHED_ADC_CALI_SAMPLES = 16,
};

/* 把占空比百分比限幅到 0~97 并换算为 LEDC 计数。 */
static inline uint32_t prv_duty_pct_to_ticks(float duty_pct) {
    if (!isfinite(duty_pct) || (duty_pct <= 0.0f)) {
        return 0U;
    }
    if (duty_pct > BRUSHED_DUTY_LIMIT_PCT) {
        duty_pct = BRUSHED_DUTY_LIMIT_PCT;
    }
    return (uint32_t)((double)duty_pct * (double)BRUSHED_LEDC_MAX_TICKS / 100.0 + 0.5);
}

/* 配置单个 LEDC 通道到指定 GPIO。 */
static esp_err_t prv_init_ledc_channel(const brushed_hw_config_t* hw, ledc_channel_t channel, int gpio) {
    const ledc_channel_config_t ch_config = {
        .gpio_num = gpio,
        .speed_mode = hw->ledc_speed_mode,
        .channel = channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = hw->ledc_timer,
        .duty = 0,
        .hpoint = 0,
        .flags.output_invert = 0,
    };
    return ledc_channel_config(&ch_config);
}

/* 采样一次 CURR 原始值并换算为电压，单位 V；ADC 不可用返回 NAN。 */
static float prv_sample_voltage_v(brushed_driver_t* driver) {
    int raw = 0;
    const esp_err_t err = adc_oneshot_read(driver->adc_handle, driver->hw.adc_channel, &raw);
    if (err != ESP_OK) {
        return NAN;
    }
    if (driver->cali_handle != NULL) {
        int voltage_mv = 0;
        if (adc_cali_raw_to_voltage(driver->cali_handle, raw, &voltage_mv) == ESP_OK) {
            return (float)voltage_mv / 1000.0f;
        }
    }
    /* 无校准方案时按标称满量程近似；残余误差由上层零偏校准吸收。 */
    return (float)raw * 3.3f / 4095.0f;
}

esp_err_t brushed_driver_init(const brushed_hw_config_t* config, uint32_t pwm_freq_hz,
                              brushed_driver_t* driver) {
    if ((config == NULL) || (driver == NULL) || (pwm_freq_hz == 0U)) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(driver, 0, sizeof(*driver));
    driver->hw = *config;

    /* EN 引脚先落低电平（滑行态），再配置 PWM，保证上电瞬间输出关断。 */
    const gpio_config_t en_config = {
        .pin_bit_mask = 1ULL << config->enable_gpio,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&en_config);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "en gpio config failed, err=%d", (int)err);
        return err;
    }
    gpio_set_level(config->enable_gpio, 0);

    const ledc_timer_config_t timer_config = {
        .speed_mode = config->ledc_speed_mode,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = config->ledc_timer,
        .freq_hz = pwm_freq_hz,
        .clk_cfg = LEDC_AUTO_CLK,
        .deconfigure = false,
    };
    err = ledc_timer_config(&timer_config);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "ledc timer config failed, err=%d", (int)err);
        return err;
    }

    err = prv_init_ledc_channel(config, config->ledc_ch1, config->pwm1_gpio);
    if (err == ESP_OK) {
        err = prv_init_ledc_channel(config, config->ledc_ch2, config->pwm2_gpio);
    }
    if (err != ESP_OK) {
        APP_LOGE(TAG, "ledc channel config failed, err=%d", (int)err);
        return err;
    }

    /* CURR 采样：ADC oneshot + 12 dB 衰减（覆盖 3.1 V 量程，约 8.9 A 后饱和）。 */
    const adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = config->adc_unit,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    err = adc_oneshot_new_unit(&unit_config, &driver->adc_handle);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "adc unit init failed, err=%d", (int)err);
        return err;
    }

    const adc_oneshot_chan_cfg_t chan_config = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12,
    };
    err = adc_oneshot_config_channel(driver->adc_handle, config->adc_channel, &chan_config);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "adc channel config failed, err=%d", (int)err);
        adc_oneshot_del_unit(driver->adc_handle);
        driver->adc_handle = NULL;
        return err;
    }

    /* 优先创建 curve fitting 校准方案，把原始读数换算为校准电压；失败则回退标称换算。 */
    const adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = config->adc_unit,
        .chan = config->adc_channel,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_config, &driver->cali_handle) != ESP_OK) {
        driver->cali_handle = NULL;
        APP_LOGW(TAG, "adc cali scheme unavailable, fallback to nominal conversion");
    }

    driver->adc_ok = true;
    driver->current_offset_v = 0.0f;
    driver->is_initialized = true;
    /* 初始化从滑行开始，记录 EN 命令状态供 BLE 现场核对。 */
    APP_LOGI(TAG, "brushed driver ready, pwm1=%d pwm2=%d en=%d curr_adc=%d freq=%u drive=%u",
             config->pwm1_gpio, config->pwm2_gpio, config->enable_gpio,
             (int)config->adc_channel, (unsigned)pwm_freq_hz, (unsigned)driver->drive_enabled);
    return ESP_OK;
}

void brushed_driver_set_output(brushed_driver_t* driver, brushed_output_state_t state, float duty_pct) {
    if ((driver == NULL) || !driver->is_initialized) {
        return;
    }

    const uint32_t duty_ticks = prv_duty_pct_to_ticks(duty_pct);
    uint32_t ch1_ticks = 0;
    uint32_t ch2_ticks = 0;
    bool enable_level = false;

    switch (state) {
        case BRUSHED_OUTPUT_FORWARD:
            ch1_ticks = duty_ticks;
            enable_level = true;
            break;
        case BRUSHED_OUTPUT_REVERSE:
            ch2_ticks = duty_ticks;
            enable_level = true;
            break;
        case BRUSHED_OUTPUT_BRAKE:
            /* 双 PWM 为 0 且 EN=1：刹车。 */
            enable_level = true;
            break;
        case BRUSHED_OUTPUT_COAST:
        default:
            /* EN=0：滑行，PWM 状态无关（资料真值表 X）。 */
            break;
    }

    (void)ledc_set_duty(driver->hw.ledc_speed_mode, driver->hw.ledc_ch1, ch1_ticks);
    (void)ledc_set_duty(driver->hw.ledc_speed_mode, driver->hw.ledc_ch2, ch2_ticks);
    (void)ledc_update_duty(driver->hw.ledc_speed_mode, driver->hw.ledc_ch1);
    (void)ledc_update_duty(driver->hw.ledc_speed_mode, driver->hw.ledc_ch2);
    /* v3 的停止确认需要区分 EN=1 的刹车和 EN=0 的滑行，写失败时保留上次状态。 */
    if (gpio_set_level(driver->hw.enable_gpio, enable_level ? 1 : 0) == ESP_OK) {
        driver->drive_enabled = enable_level;
    }
}

float brushed_driver_read_current_a(brushed_driver_t* driver) {
    if ((driver == NULL) || !driver->is_initialized || !driver->adc_ok) {
        return 0.0f;
    }

    const float voltage_v = prv_sample_voltage_v(driver);
    if (!isfinite(voltage_v)) {
        return 0.0f;
    }
    const float effective_v = voltage_v - driver->current_offset_v;
    const float current_a = effective_v * BRUSHED_CURR_FULLSCALE_A / BRUSHED_CURR_FULLSCALE_V;
    return (current_a > 0.0f) ? current_a : 0.0f;
}

esp_err_t brushed_driver_calibrate_current_offset(brushed_driver_t* driver) {
    if ((driver == NULL) || !driver->is_initialized || !driver->adc_ok) {
        return ESP_ERR_INVALID_STATE;
    }

    /* 静止（EN=0）时多次采样取平均作为零偏。 */
    float sum_v = 0.0f;
    uint32_t valid = 0U;
    for (int i = 0; i < BRUSHED_ADC_CALI_SAMPLES; ++i) {
        const float voltage_v = prv_sample_voltage_v(driver);
        if (isfinite(voltage_v)) {
            sum_v += voltage_v;
            ++valid;
        }
    }
    if (valid == 0U) {
        return ESP_ERR_INVALID_STATE;
    }
    driver->current_offset_v = sum_v / (float)valid;
    APP_LOGI(TAG, "curr offset calibrated to %.3fV", (double)driver->current_offset_v);
    return ESP_OK;
}

void brushed_driver_deinit(brushed_driver_t* driver) {
    if ((driver == NULL) || !driver->is_initialized) {
        return;
    }

    brushed_driver_set_output(driver, BRUSHED_OUTPUT_COAST, 0.0f);
    if (driver->cali_handle != NULL) {
        (void)adc_cali_delete_scheme_curve_fitting(driver->cali_handle);
        driver->cali_handle = NULL;
    }
    if (driver->adc_handle != NULL) {
        (void)adc_oneshot_del_unit(driver->adc_handle);
        driver->adc_handle = NULL;
    }
    driver->adc_ok = false;
    driver->is_initialized = false;
}
