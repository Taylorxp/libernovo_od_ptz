/** @file esp_err.h @brief 仅供 FOC 主机测试使用的返回码。 */
#ifndef OD_PTZ_TEST_ESP_ERR_H
#define OD_PTZ_TEST_ESP_ERR_H

typedef int esp_err_t;
enum {
    ESP_OK = 0,
    ESP_ERR_NO_MEM = 0x101,
    ESP_ERR_INVALID_ARG = 0x102,
    ESP_ERR_INVALID_STATE = 0x103,
    ESP_ERR_TIMEOUT = 0x107,
};

#endif /* OD_PTZ_TEST_ESP_ERR_H */
