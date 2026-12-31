/**
 * @file brushed_encoder.c
 * @brief 有刷电机 3 编码器实现：PCNT 正交四倍频计数、极性翻转与零参考。
 *
 * ESP32-S3 的 4 个 PCNT unit 全部空闲（FOC 双电机走 AS5600 I2C），M3
 * 独占一个 unit：通道 0 以 ENC_A 为边沿/ENC_B 为电平，通道 1 对调，
 * 构成 4 倍频正交解码。计数到上下限时硬件自动清零，必须把上下限注册为
 * watch point 才会触发中断，由 accum_count 的 ISR 累加补偿后，
 * pcnt_unit_get_count 才返回跨限值连续的累计值。
 *
 * 集电极开漏输出：两引脚配置为输入并启用内部上拉（约 45kΩ）；满速每
 * 通道约 393Hz，上升时间裕量充足。毛刺滤波窗口 1µs，远小于最小信号
 * 半周期（约 0.3ms），也远低于编码器 100kHz 响应极限。
 */

#include "brushed_encoder.h"

#include <stddef.h>

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "app_log.h"

static const char* TAG = "[brushed_enc]";

/* 计数上下限：到达限值时硬件清零，由 accum_count 配合 watch point 事件累加补偿。 */
enum {
    BRUSHED_ENC_PCNT_LOW_LIMIT = -1024,
    BRUSHED_ENC_PCNT_HIGH_LIMIT = 1023,
    BRUSHED_ENC_GLITCH_FILTER_NS = 1000,
};

typedef struct {
    pcnt_unit_handle_t unit;     /*!< PCNT unit 句柄。 */
    pcnt_channel_handle_t chan_a; /*!< ENC_A 边沿通道。 */
    pcnt_channel_handle_t chan_b; /*!< ENC_B 边沿通道。 */
    SemaphoreHandle_t lock;      /*!< 保护 unit 访问与极性标志。 */
    bool initialized;
    bool inverted;               /*!< 极性翻转（运行时、不持久化）。 */
} brushed_encoder_context_t;

static brushed_encoder_context_t s_encoder;

/* 配置公共电平动作：高电平保持计数方向、低电平取反。 */
static esp_err_t prv_config_level_action(pcnt_channel_handle_t chan) {
    return pcnt_channel_set_level_action(chan, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                         PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
}

esp_err_t brushed_encoder_init(void) {
    if (s_encoder.initialized) {
        return ESP_OK;
    }

    s_encoder.lock = xSemaphoreCreateMutex();
    if (s_encoder.lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    pcnt_unit_config_t unit_config = {
        .low_limit = BRUSHED_ENC_PCNT_LOW_LIMIT,
        .high_limit = BRUSHED_ENC_PCNT_HIGH_LIMIT,
        .flags = {
            .accum_count = 1, /*!< 溢出自动累加，get_count 返回扩展累计值。 */
        },
    };
    esp_err_t err = pcnt_new_unit(&unit_config, &s_encoder.unit);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "pcnt unit create failed, err=%d", (int)err);
        goto init_fail;
    }

    /* 通道 0：ENC_A 边沿 + ENC_B 电平；通道 1：ENC_B 边沿 + ENC_A 电平，
     * 两通道边沿方向相反（B 通道上升沿递减），合成正交 4 倍频。 */
    pcnt_chan_config_t chan_a_config = {
        .edge_gpio_num = BRUSHED_ENCODER_A_GPIO,
        .level_gpio_num = BRUSHED_ENCODER_B_GPIO,
    };
    err = pcnt_new_channel(s_encoder.unit, &chan_a_config, &s_encoder.chan_a);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "pcnt chan A create failed, err=%d", (int)err);
        goto init_fail;
    }
    pcnt_chan_config_t chan_b_config = {
        .edge_gpio_num = BRUSHED_ENCODER_B_GPIO,
        .level_gpio_num = BRUSHED_ENCODER_A_GPIO,
    };
    err = pcnt_new_channel(s_encoder.unit, &chan_b_config, &s_encoder.chan_b);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "pcnt chan B create failed, err=%d", (int)err);
        goto init_fail;
    }

    err = prv_config_level_action(s_encoder.chan_a);
    if (err == ESP_OK) {
        /* A 通道：ENC_A 上升沿递增、下降沿递减。 */
        err = pcnt_channel_set_edge_action(s_encoder.chan_a,
                                           PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                           PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    }
    if (err != ESP_OK) {
        APP_LOGE(TAG, "pcnt chan A action failed, err=%d", (int)err);
        goto init_fail;
    }
    err = prv_config_level_action(s_encoder.chan_b);
    if (err == ESP_OK) {
        /* B 通道边沿方向与 A 相反：上升沿递减、下降沿递增。 */
        err = pcnt_channel_set_edge_action(s_encoder.chan_b,
                                           PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                           PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    }
    if (err != ESP_OK) {
        APP_LOGE(TAG, "pcnt chan B action failed, err=%d", (int)err);
        goto init_fail;
    }

    /* 集电极开漏输入：两引脚启用内部上拉（约 45kΩ）。 */
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << BRUSHED_ENCODER_A_GPIO) | (1ULL << BRUSHED_ENCODER_B_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&io_conf);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "encoder gpio config failed, err=%d", (int)err);
        goto init_fail;
    }

    const pcnt_glitch_filter_config_t filter = {
        .max_glitch_ns = BRUSHED_ENC_GLITCH_FILTER_NS,
    };
    err = pcnt_unit_set_glitch_filter(s_encoder.unit, &filter);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "pcnt glitch filter failed, err=%d", (int)err);
        goto init_fail;
    }

    /* accum_count 不会自动开启限值事件，必须显式注册上下限 watch point，
     * 否则硬件到限清零后累计值不补偿，持续同向旋转会周期性丢计数。 */
    err = pcnt_unit_add_watch_point(s_encoder.unit, BRUSHED_ENC_PCNT_HIGH_LIMIT);
    if (err == ESP_OK) {
        err = pcnt_unit_add_watch_point(s_encoder.unit, BRUSHED_ENC_PCNT_LOW_LIMIT);
    }
    if (err != ESP_OK) {
        APP_LOGE(TAG, "pcnt watch point config failed, err=%d", (int)err);
        goto init_fail;
    }

    err = pcnt_unit_enable(s_encoder.unit);
    if (err == ESP_OK) {
        err = pcnt_unit_clear_count(s_encoder.unit);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_start(s_encoder.unit);
    }
    if (err != ESP_OK) {
        APP_LOGE(TAG, "pcnt start failed, err=%d", (int)err);
        goto init_fail;
    }

    /* 当前机构 PWM2 抬头时原始计数增大，默认不翻转即可保持全接口正值抬头。 */
    s_encoder.inverted = false;
    s_encoder.initialized = true;
    APP_LOGI(TAG, "encoder ready, enc_a=IO%d enc_b=IO%d, %d counts/rev inverted=%u",
             BRUSHED_ENCODER_A_GPIO, BRUSHED_ENCODER_B_GPIO,
             BRUSHED_ENCODER_COUNTS_PER_REV, s_encoder.inverted ? 1U : 0U);
    return ESP_OK;

init_fail:
    /* 释放已创建的 PCNT 资源并回到未初始化（先通道后 unit）。 */
    if (s_encoder.chan_b != NULL) {
        (void)pcnt_del_channel(s_encoder.chan_b);
    }
    if (s_encoder.chan_a != NULL) {
        (void)pcnt_del_channel(s_encoder.chan_a);
    }
    if (s_encoder.unit != NULL) {
        (void)pcnt_del_unit(s_encoder.unit);
    }
    s_encoder.unit = NULL;
    s_encoder.chan_a = NULL;
    s_encoder.chan_b = NULL;
    vSemaphoreDelete(s_encoder.lock);
    s_encoder.lock = NULL;
    return err;
}

bool brushed_encoder_is_ready(void) {
    return s_encoder.initialized;
}

/* 在同一把锁内读取硬件计数与极性，采样错误由位置控制任务统一停机并记录。 */
esp_err_t brushed_encoder_read_count(int32_t* count) {
    if (count == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_encoder.initialized || (s_encoder.lock == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_encoder.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    int raw = 0;
    const esp_err_t err = pcnt_unit_get_count(s_encoder.unit, &raw);
    if (err == ESP_OK) {
        *count = s_encoder.inverted ? -raw : raw;
    }
    xSemaphoreGive(s_encoder.lock);
    return err;
}

void brushed_encoder_reset(void) {
    if (!s_encoder.initialized || (s_encoder.lock == NULL)) {
        return;
    }
    if (xSemaphoreTake(s_encoder.lock, portMAX_DELAY) == pdTRUE) {
        (void)pcnt_unit_clear_count(s_encoder.unit);
        xSemaphoreGive(s_encoder.lock);
    }
}

void brushed_encoder_set_inverted(bool invert) {
    if (s_encoder.lock == NULL) {
        return;
    }
    if (xSemaphoreTake(s_encoder.lock, portMAX_DELAY) == pdTRUE) {
        s_encoder.inverted = invert;
        xSemaphoreGive(s_encoder.lock);
    }
}

bool brushed_encoder_is_inverted(void) {
    if (s_encoder.lock == NULL) {
        return false;
    }
    bool inverted = false;
    if (xSemaphoreTake(s_encoder.lock, portMAX_DELAY) == pdTRUE) {
        inverted = s_encoder.inverted;
        xSemaphoreGive(s_encoder.lock);
    }
    return inverted;
}
