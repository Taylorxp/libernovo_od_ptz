/**
 * @file as5600.c
 * @brief AS5600 磁编码器实例实现：I2C 读取角度寄存器并换算弧度。
 */

#include "as5600.h"

#include <stdbool.h>
#include <stddef.h>

#include "app_log.h"

static const char *const TAG = "[as5600]";

/* AS5600 角度寄存器起始地址、状态寄存器与角度满量程。 */
enum {
    AS5600_REG_STATUS = 0x0B,
    AS5600_REG_RAW_ANGLE_MSB = 0x0C,
    AS5600_I2C_TIMEOUT_MS = 20,
};

/* 初始化 I2C 总线并挂载 AS5600 设备，失败时回收已创建句柄。 */
esp_err_t as5600_init(const as5600_config_t* config, as5600_t* encoder) {
    if ((config == NULL) || (encoder == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (encoder->is_initialized) {
        return ESP_OK;
    }

    encoder->bus = NULL;
    encoder->device = NULL;

    i2c_master_bus_config_t bus_config = {
        .i2c_port = config->i2c_port,
        .sda_io_num = config->sda_gpio,
        .scl_io_num = config->scl_gpio,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_config, &encoder->bus);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "i2c bus init failed, port=%d err=%d", config->i2c_port, (int)err);
        return err;
    }

    i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = config->address,
        .scl_speed_hz = config->speed_hz,
    };
    err = i2c_master_bus_add_device(encoder->bus, &device_config, &encoder->device);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "add i2c device failed, port=%d err=%d", config->i2c_port, (int)err);
        (void)i2c_del_master_bus(encoder->bus);
        encoder->bus = NULL;
        return err;
    }

    encoder->is_initialized = true;
    /* 记录实际配置的 I2C 引脚与速率，便于核对硬件接线。 */
    APP_LOGI(TAG, "as5600 initialized, port=%d sda=%d scl=%d speed_hz=%u", config->i2c_port, config->sda_gpio,
             config->scl_gpio, (unsigned)config->speed_hz);
    /* 读取磁铁状态寄存器，辅助定位编码器角度恒为 0 是否由磁铁缺失导致。 */
    uint8_t status = 0U;
    if (as5600_read_status(encoder, &status) == ESP_OK) {
        APP_LOGI(TAG, "as5600 status=0x%02X md=%d ml=%d mh=%d", (unsigned)status,
                 (int)((status >> 5) & 0x01U), (int)((status >> 4) & 0x01U), (int)((status >> 3) & 0x01U));
    } else {
        APP_LOGW(TAG, "as5600 status read failed, port=%d", config->i2c_port);
    }
    return ESP_OK;
}

/* 读取 AS5600 状态寄存器（0x0B）。 */
esp_err_t as5600_read_status(as5600_t* encoder, uint8_t* status) {
    if ((encoder == NULL) || (status == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!encoder->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t register_address = AS5600_REG_STATUS;
    return i2c_master_transmit_receive(encoder->device, &register_address, 1, status, 1,
                                       AS5600_I2C_TIMEOUT_MS);
}

/* 通过 I2C 读取原始角度寄存器并拼接为 12 位无符号值。 */
esp_err_t as5600_read_raw_angle(as5600_t* encoder, uint16_t* raw_angle) {
    if ((encoder == NULL) || (raw_angle == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!encoder->is_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t register_address = AS5600_REG_RAW_ANGLE_MSB;
    uint8_t rx_buffer[2] = {0};
    esp_err_t err = i2c_master_transmit_receive(encoder->device, &register_address, 1, rx_buffer,
                                                sizeof(rx_buffer), AS5600_I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    *raw_angle = (uint16_t)(((uint16_t)rx_buffer[0] << 8) | (uint16_t)rx_buffer[1]);
    /* 原始角度只使用低 12 位有效数据。 */
    *raw_angle &= (uint16_t)(AS5600_COUNTS_PER_REV - 1);
    return ESP_OK;
}

/* 将原始角度换算为 [0, 2*pi) 弧度。 */
float as5600_raw_to_radians(uint16_t raw_angle) {
    /* 每圈 4096 计数对应 2*pi 弧度。 */
    const float full_circle_rad = 6.28318530717958647692f;
    return ((float)(raw_angle % AS5600_COUNTS_PER_REV) * full_circle_rad) / (float)AS5600_COUNTS_PER_REV;
}

/* 在整数域处理跨圈回绕，避免将原始读数先转换为浮点角度再求差。 */
int32_t as5600_angle_delta_counts(uint16_t current_angle, uint16_t previous_angle) {
    int32_t delta = (int32_t)current_angle - (int32_t)previous_angle;
    if (delta >= (AS5600_COUNTS_PER_REV / 2)) {
        delta -= AS5600_COUNTS_PER_REV;
    } else if (delta < -(AS5600_COUNTS_PER_REV / 2)) {
        delta += AS5600_COUNTS_PER_REV;
    }
    return delta;
}

/* 删除设备与总线，允许重复调用。 */
void as5600_deinit(as5600_t* encoder) {
    if (encoder == NULL) {
        return;
    }

    if (encoder->device != NULL) {
        (void)i2c_master_bus_rm_device(encoder->device);
        encoder->device = NULL;
    }

    if (encoder->bus != NULL) {
        (void)i2c_del_master_bus(encoder->bus);
        encoder->bus = NULL;
    }

    if (encoder->is_initialized) {
        APP_LOGI(TAG, "as5600 deinitialized");
    }
    encoder->is_initialized = false;
}
