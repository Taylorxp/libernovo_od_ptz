#ifndef OD_PTZ_BRUSHED_ENCODER_H
#define OD_PTZ_BRUSHED_ENCODER_H

/**
 * @file brushed_encoder.h
 * @brief 有刷电机 3（TILT）180B 正交编码器接口：PCNT 四倍频计数。
 *
 * 180B 为 AB 双相增量式磁性霍尔编码器（基础脉冲 3PPR，电机轴），YF-80
 * 减速比 1:374，四倍频后输出轴分辨率 4488 counts/转。集电极开漏输出，
 * 引脚启用内部上拉，供电 3.3V。
 *
 * 增量编码器无绝对零点：零位 = 上电时刻姿态；MODE/使能/占空比命令不再
 * 清零计数，仅在初始化或显式归零时调用 brushed_encoder_reset() 重建零参考。
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 编码器引脚（用户 2026-12-25 确认：gpio20 与 USB-JTAG 控制台冲突弃用）。 */
enum {
    BRUSHED_ENCODER_A_GPIO = 1, /*!< ENC_A（当前机构 PWM2 抬头时原始计数增加，默认 inv=0）。 */
    BRUSHED_ENCODER_B_GPIO = 2, /*!< ENC_B。 */
};

/** 输出轴分辨率：3PPR × 374 减速比 × 4 倍频 = 4488 counts/转。 */
#define BRUSHED_ENCODER_COUNTS_PER_REV 4488

/**
 * @brief 初始化编码器：GPIO 内部上拉 + PCNT 正交四倍频计数。
 *
 * @return 成功返回 `ESP_OK`，重复调用返回 `ESP_OK`，硬件失败返回错误码。
 */
esp_err_t brushed_encoder_init(void);

/** 编码器是否初始化成功（失败时控制层退化为无实测反馈）。 */
bool brushed_encoder_is_ready(void);

/**
 * @brief 读取带极性符号的累计计数，失败时不把零当作有效位置。
 *
 * @param[out] count 自上次归零以来的计数，仅成功时写入。
 * @return ESP_OK 表示采样有效，否则返回驱动或状态错误。
 */
esp_err_t brushed_encoder_read_count(int32_t* count);

/** 清零累计计数，重建零参考。 */
void brushed_encoder_reset(void);

/** 设置极性翻转（运行时生效、不持久化，上电恢复当前机构标定默认 inv=0）。 */
void brushed_encoder_set_inverted(bool invert);

/** 读取当前极性翻转状态。 */
bool brushed_encoder_is_inverted(void);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_BRUSHED_ENCODER_H */
