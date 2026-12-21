#ifndef OD_PTZ_FOC_MATH_H
#define OD_PTZ_FOC_MATH_H

/**
 * @file foc_math.h
 * @brief FOC 数学工具：角度归一化、跨零差值与反 Park/SVPWM 占空比计算。
 */

#ifdef __cplusplus
extern "C" {
#endif

/** dq 轴电压集合，成员均已归一化到母线电压（U/Vbus）。 */
typedef struct {
    float ud; /*!< 直轴电压归一化值，建议范围 -0.5~0.5。 */
    float uq; /*!< 交轴电压归一化值，建议范围 -0.577~0.577。 */
} foc_dq_voltage_t;

/**
 * @brief 将角度归一化到 [-pi, pi) 区间。
 *
 * @param[in] angle_rad 输入角度（弧度）。
 * @return 归一化后的角度（弧度）。
 */
float foc_math_wrap_pi(float angle_rad);

/**
 * @brief 计算两个角度之间的最短差值，结果位于 [-pi, pi)。
 *
 * @param[in] target_rad 目标角度（弧度）。
 * @param[in] current_rad 当前角度（弧度）。
 * @return 最短角度差（弧度）。
 */
float foc_math_angle_diff(float target_rad, float current_rad);

/**
 * @brief 由 dq 轴电压与电角度计算三相 SVPWM 占空比。
 *
 * 依次执行反 Park 变换、反 Clarke 变换和零序注入（等效 SVPWM），
 * 输出为 0.0~1.0 范围的占空比。
 *
 * @param[in] voltage 归一化 dq 轴电压，非空。
 * @param[in] electrical_angle_rad 电角度（弧度）。
 * @param[out] duties 三相占空比输出数组，顺序为 U、V、W。
 */
void foc_math_dq_to_duties(const foc_dq_voltage_t* voltage, float electrical_angle_rad, float duties[3]);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_FOC_MATH_H */
