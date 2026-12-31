/**
 * @file foc_math.c
 * @brief FOC 数学工具实现：角度处理与 dq 到三相占空比换算。
 */

#include "foc_math.h"

#include <math.h>
#include <stddef.h>

/* 圆周率与 2*pi 常量，使用 float 精度。 */
static const float FOC_MATH_PI = 3.14159265358979323846f;
static const float FOC_MATH_TWO_PI = 6.28318530717958647692f;
/* sqrt(3)/2，用于反 Clarke 变换。 */
static const float FOC_MATH_SQRT3_OVER_2 = 0.86602540378443864676f;

/* 将任意角度折叠到 [-pi, pi) 区间。 */
float foc_math_wrap_pi(float angle_rad) {
    float wrapped = fmodf(angle_rad + FOC_MATH_PI, FOC_MATH_TWO_PI);
    if (wrapped < 0.0f) {
        wrapped += FOC_MATH_TWO_PI;
    }

    return wrapped - FOC_MATH_PI;
}

/* 计算目标角度与当前角度的最短差值。 */
float foc_math_angle_diff(float target_rad, float current_rad) {
    return foc_math_wrap_pi(target_rad - current_rad);
}

/* 反 Park + 反 Clarke + 零序注入生成三相占空比。 */
void foc_math_dq_to_duties(const foc_dq_voltage_t* voltage, float electrical_angle_rad, float duties[3]) {
    if ((voltage == NULL) || (duties == NULL)) {
        return;
    }

    const float sin_theta = sinf(electrical_angle_rad);
    const float cos_theta = cosf(electrical_angle_rad);
    /* 反 Park：dq 旋转坐标系到 alpha-beta 静止坐标系（幅值不变形式）。 */
    const float alpha = voltage->ud * cos_theta - voltage->uq * sin_theta;
    const float beta = voltage->ud * sin_theta + voltage->uq * cos_theta;
    /* 反 Clarke：两相静止到三相归一化相电压，三相对称且和为 0。 */
    const float phase_u = alpha;
    const float phase_v = -0.5f * alpha + FOC_MATH_SQRT3_OVER_2 * beta;
    const float phase_w = -0.5f * alpha - FOC_MATH_SQRT3_OVER_2 * beta;
    /* 零序注入等效 SVPWM：把三相最大值与最小值的中点移到零，居中输出。 */
    float min_phase = phase_u;
    float max_phase = phase_u;
    if (phase_v < min_phase) {
        min_phase = phase_v;
    }
    if (phase_w < min_phase) {
        min_phase = phase_w;
    }
    if (phase_v > max_phase) {
        max_phase = phase_v;
    }
    if (phase_w > max_phase) {
        max_phase = phase_w;
    }
    const float zero_sequence = -0.5f * (max_phase + min_phase);
    duties[0] = 0.5f + phase_u + zero_sequence;
    duties[1] = 0.5f + phase_v + zero_sequence;
    duties[2] = 0.5f + phase_w + zero_sequence;
    /* 限制占空比到 0.0~1.0，防止比较值越界。 */
    for (size_t index = 0; index < 3U; ++index) {
        if (duties[index] < 0.0f) {
            duties[index] = 0.0f;
        } else if (duties[index] > 1.0f) {
            duties[index] = 1.0f;
        }
    }
}
