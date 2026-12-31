/** @file as5600.h @brief FOC 主机测试编码器类型，不访问硬件。 */
#ifndef OD_PTZ_AS5600_H
#define OD_PTZ_AS5600_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

enum { AS5600_COUNTS_PER_REV = 4096 };

typedef struct {
    int sda_gpio;
    int scl_gpio;
    int i2c_port;
    uint16_t address;
    uint32_t speed_hz;
} as5600_config_t;

typedef struct {
    void* bus;
    void* device;
    bool is_initialized;
} as5600_t;

esp_err_t as5600_init(const as5600_config_t* config, as5600_t* encoder);
esp_err_t as5600_read_raw_angle(as5600_t* encoder, uint16_t* raw_angle);
esp_err_t as5600_read_status(as5600_t* encoder, uint8_t* status);
float as5600_raw_to_radians(uint16_t raw_angle);
int32_t as5600_angle_delta_counts(uint16_t current_angle, uint16_t previous_angle);
void as5600_deinit(as5600_t* encoder);

#endif /* OD_PTZ_AS5600_H */
