#ifndef OD_PTZ_BRUSHED_DRIVER_H
#define OD_PTZ_BRUSHED_DRIVER_H

/**
 * @file brushed_driver.h
 * @brief YF-80 有刷直流电机驱动实例接口：LEDC 双 PWM + EN 使能 + CURR 电流采样。
 *
 * 输出状态与 YF-80 资料真值表一一对应：
 * - EN=0：滑行（输出关断）；
 * - EN=1 且仅 PWM1 有占空比：驱动正转（当前机构低头）；
 * - EN=1 且仅 PWM2 有占空比：驱动反转（当前机构抬头）；
 * - EN=1 且双 PWM 均为 0：刹车。
 * PWM 频率落在资料推荐 5~10 kHz，占空比硬限幅 97%（资料要求不能 100%）。
 */

#include <stdbool.h>
#include <stdint.h>

#include "driver/ledc.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** YF-80 硬件配置：双 PWM 引脚、使能引脚与 CURR ADC 通道及控制器资源。 */
typedef struct {
    int pwm1_gpio;          /*!< 正转 PWM 引脚。 */
    int pwm2_gpio;          /*!< 反转 PWM 引脚。 */
    int enable_gpio;        /*!< 电机使能引脚，上电默认输出低电平（滑行）。 */
    adc_unit_t adc_unit;    /*!< CURR 采样所用 ADC 单元（ADC_UNIT_1）。 */
    adc_channel_t adc_channel; /*!< CURR 所在 ADC 通道。 */
    ledc_timer_t ledc_timer;   /*!< LEDC 定时器编号。 */
    ledc_channel_t ledc_ch1;   /*!< PWM1 通道。 */
    ledc_channel_t ledc_ch2;   /*!< PWM2 通道。 */
    ledc_mode_t ledc_speed_mode; /*!< LEDC 速度模式（S3 仅低速组）。 */
} brushed_hw_config_t;

/** 驱动输出状态，语义与 YF-80 真值表一致。 */
typedef enum {
    BRUSHED_OUTPUT_COAST = 0,   /*!< 滑行：EN=0，输出关断。 */
    BRUSHED_OUTPUT_FORWARD = 1, /*!< 驱动正转：EN=1，仅 PWM1 输出占空比（当前机构低头）。 */
    BRUSHED_OUTPUT_REVERSE = 2, /*!< 驱动反转：EN=1，仅 PWM2 输出占空比（当前机构抬头）。 */
    BRUSHED_OUTPUT_BRAKE = 3,   /*!< 刹车：EN=1，双 PWM 均为 0。 */
} brushed_output_state_t;

/** PWM 驱动实例，由调用方持有。 */
typedef struct {
    brushed_hw_config_t hw;         /*!< 硬件配置副本。 */
    adc_oneshot_unit_handle_t adc_handle; /*!< CURR ADC oneshot 句柄。 */
    adc_cali_handle_t cali_handle;  /*!< ADC 校准方案句柄，可为 NULL（回退标称换算）。 */
    bool adc_ok;                    /*!< ADC 读取是否可用。 */
    float current_offset_v;         /*!< CURR 零偏电压，单位 V。 */
    bool is_initialized;            /*!< 是否已初始化。 */
    bool drive_enabled;            /*!< 最近成功写入的 EN 电平，区分刹车与滑行。 */
} brushed_driver_t;

/**
 * @brief 初始化 YF-80 驱动：LEDC 双 PWM（默认占空比 0）、EN 低电平与 CURR ADC。
 *
 * 失败时自动释放已申请资源并保持 EN 低电平。
 *
 * @param[in] config 硬件配置，非空。
 * @param[in] pwm_freq_hz PWM 频率，单位 Hz（建议 5000~10000）。
 * @param[out] driver 驱动实例，非空。
 * @return 成功返回 `ESP_OK`，参数或资源失败返回对应错误码。
 */
esp_err_t brushed_driver_init(const brushed_hw_config_t* config, uint32_t pwm_freq_hz,
                              brushed_driver_t* driver);

/**
 * @brief 设置驱动输出状态与运行占空比。
 *
 * @param[in,out] driver 驱动实例。
 * @param[in] state 输出状态（滑行/正转/反转/刹车）。
 * @param[in] duty_pct 运行占空比，单位 %，越界值被限幅到 0~97（不能 100%）。
 */
void brushed_driver_set_output(brushed_driver_t* driver, brushed_output_state_t state, float duty_pct);

/**
 * @brief 采样 CURR 并换算电机电流。
 *
 * 按 0-3.48V ↔ 0-10A 线性换算并扣除零偏；ADC 失败或超出衰减量程时返回 0。
 *
 * @param[in,out] driver 驱动实例。
 * @return 换算后的电机电流，单位 A（负值视为 0 返回）。
 */
float brushed_driver_read_current_a(brushed_driver_t* driver);

/**
 * @brief 在静止状态下采样并写入 CURR 零偏电压。
 *
 * @param[in,out] driver 驱动实例。
 * @return 成功返回 `ESP_OK`，ADC 不可用返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t brushed_driver_calibrate_current_offset(brushed_driver_t* driver);

/**
 * @brief 关闭使能并释放驱动资源，可重复调用。
 *
 * @param[in,out] driver 驱动实例。
 */
void brushed_driver_deinit(brushed_driver_t* driver);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_BRUSHED_DRIVER_H */
