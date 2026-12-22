/**
 * @file foc_pid.c
 * @brief 离散 PID 控制器实现：位置式积分限幅 + 输出限幅。
 */

#include "foc_pid.h"

#include <math.h>
#include <stddef.h>

/* 判断浮点值是否为有限数。 */
static bool prv_is_finite(float value) {
    return isfinite(value);
}

/* 将数值限幅到 [min_value, max_value]。 */
static float prv_clamp(float value, float min_value, float max_value) {
    if (value < min_value) {
        return min_value;
    }

    if (value > max_value) {
        return max_value;
    }

    return value;
}

/* 初始化 PID 配置并清零状态。 */
bool foc_pid_init(foc_pid_t* pid, const foc_pid_config_t* config) {
    if (pid == NULL || config == NULL) {
        return false;
    }

    if (!prv_is_finite(config->kp) || !prv_is_finite(config->ki) ||
        !prv_is_finite(config->kd) || !prv_is_finite(config->output_min) ||
        !prv_is_finite(config->output_max) || !prv_is_finite(config->output_ramp)) {
        return false;
    }

    if ((config->output_min > config->output_max) || (config->output_ramp < 0.0f)) {
        return false;
    }

    pid->kp = config->kp;
    pid->ki = config->ki;
    pid->kd = config->kd;
    pid->output_min = config->output_min;
    pid->output_max = config->output_max;
    pid->output_ramp = config->output_ramp;
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->last_output = 0.0f;
    pid->is_initialized = true;
    return true;
}

/* 仅更新增益，保持积分和限幅不变。 */
bool foc_pid_set_gains(foc_pid_t* pid, foc_pid_gains_t gains) {
    if (pid == NULL || !pid->is_initialized) {
        return false;
    }

    if (!prv_is_finite(gains.kp) || !prv_is_finite(gains.ki) || !prv_is_finite(gains.kd)) {
        return false;
    }

    pid->kp = gains.kp;
    pid->ki = gains.ki;
    pid->kd = gains.kd;
    return true;
}

/* 更新输出限幅，并同步收紧积分终值。 */
bool foc_pid_set_output_limits(foc_pid_t* pid, float output_min, float output_max) {
    if (pid == NULL || !pid->is_initialized) {
        return false;
    }

    if (!prv_is_finite(output_min) || !prv_is_finite(output_max) || output_min > output_max) {
        return false;
    }

    pid->output_min = output_min;
    pid->output_max = output_max;
    pid->integral = prv_clamp(pid->integral, output_min, output_max);
    pid->last_output = prv_clamp(pid->last_output, output_min, output_max);
    return true;
}

/* 更新输出变化率上限，0 表示不限制。 */
bool foc_pid_set_output_ramp(foc_pid_t* pid, float output_ramp) {
    if ((pid == NULL) || !pid->is_initialized) {
        return false;
    }

    if (!prv_is_finite(output_ramp) || (output_ramp < 0.0f)) {
        return false;
    }

    pid->output_ramp = output_ramp;
    return true;
}

/* 计算一次 PID 输出：比例 + 积分 + 误差微分，并限幅与输出斜坡限制。 */
float foc_pid_update(foc_pid_t* pid, float error, float dt_s) {
    if (pid == NULL || !pid->is_initialized || !(dt_s > 0.0f) || !prv_is_finite(error)) {
        return 0.0f;
    }

    /* 积分项按当前限幅范围做抗饱和限制。 */
    pid->integral += pid->ki * error * dt_s;
    pid->integral = prv_clamp(pid->integral, pid->output_min, pid->output_max);

    const float derivative = (error - pid->previous_error) / dt_s;
    pid->previous_error = error;

    float output = pid->kp * error + pid->integral + pid->kd * derivative;
    output = prv_clamp(output, pid->output_min, pid->output_max);
    if (pid->output_ramp > 0.0f) {
        /* 限制每个周期的输出变化量，抑制目标或增益突变导致的电压冲击。 */
        const float max_delta = pid->output_ramp * dt_s;
        output = prv_clamp(output, pid->last_output - max_delta, pid->last_output + max_delta);
        output = prv_clamp(output, pid->output_min, pid->output_max);
    }
    pid->last_output = output;
    return output;
}

/* 清零内部状态，不改变增益、限幅与输出斜坡配置。 */
void foc_pid_reset(foc_pid_t* pid) {
    if (pid == NULL) {
        return;
    }

    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->last_output = 0.0f;
}
