#ifndef OD_PTZ_FOC_PID_H
#define OD_PTZ_FOC_PID_H

/**
 * @file foc_pid.h
 * @brief 带输出限幅与积分限幅的离散 PID 控制器接口。
 */

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** PID 增益集合（不含限幅）。 */
typedef struct {
    float kp; /*!< 比例系数。 */
    float ki; /*!< 积分系数。 */
    float kd; /*!< 微分系数。 */
} foc_pid_gains_t;

/** PID 参数集合：比例、积分、微分系数、输出范围与输出变化率上限。 */
typedef struct {
    float kp;          /*!< 比例系数。 */
    float ki;          /*!< 积分系数。 */
    float kd;          /*!< 微分系数。 */
    float output_min;  /*!< 输出下限，需小于等于 output_max。 */
    float output_max;  /*!< 输出上限。 */
    float output_ramp; /*!< 输出变化率上限，单位/秒；0 表示不限制。 */
} foc_pid_config_t;

/** PID 运行状态对象，由调用方分配。 */
typedef struct {
    float kp;             /*!< 当前比例系数。 */
    float ki;             /*!< 当前积分系数。 */
    float kd;             /*!< 当前微分系数。 */
    float output_min;     /*!< 当前输出下限。 */
    float output_max;     /*!< 当前输出上限。 */
    float output_ramp;    /*!< 输出变化率上限，0 表示不限制。 */
    float integral;       /*!< 积分累计项（已乘 ki 后的输出量）。 */
    float previous_error; /*!< 上一次误差，用于差分计算微分项。 */
    float last_output;    /*!< 上一次输出，用于输出斜坡限制。 */
    bool is_initialized;  /*!< 是否已初始化。 */
} foc_pid_t;

/**
 * @brief 初始化 PID 控制器并清零内部状态。
 *
 * @param[out] pid PID 对象地址。
 * @param[in] config 参数与限幅配置，需满足 output_min <= output_max。
 * @return 成功返回 true，参数无效返回 false。
 */
bool foc_pid_init(foc_pid_t* pid, const foc_pid_config_t* config);

/**
 * @brief 更新 PID 增益，保留积分项与限幅配置。
 *
 * @param[in,out] pid PID 对象地址。
 * @param[in] gains 新的增益集合。
 * @return 成功返回 true，对象未初始化或参数无效返回 false。
 */
bool foc_pid_set_gains(foc_pid_t* pid, foc_pid_gains_t gains);

/**
 * @brief 更新 PID 输出限幅范围。
 *
 * @param[in,out] pid PID 对象地址。
 * @param[in] output_min 输出下限。
 * @param[in] output_max 输出上限。
 * @return 成功返回 true，参数无效返回 false。
 */
bool foc_pid_set_output_limits(foc_pid_t* pid, float output_min, float output_max);

/**
 * @brief 更新输出变化率上限（输出斜坡）。
 *
 * @param[in,out] pid PID 对象地址。
 * @param[in] output_ramp 输出变化率上限，单位/秒，0 表示不限制。
 * @return 成功返回 true，参数无效返回 false。
 */
bool foc_pid_set_output_ramp(foc_pid_t* pid, float output_ramp);

/**
 * @brief 执行一次 PID 计算。
 *
 * 积分项按 ki * error * dt 累加，并限制在输出限幅范围内；输出结果同样限幅，
 * 当 output_ramp 大于 0 时再限制每周期的输出变化量。
 *
 * @param[in,out] pid PID 对象地址。
 * @param[in] error 当前误差值。
 * @param[in] dt_s 采样周期（秒），必须大于 0。
 * @return PID 输出值；未初始化或 dt 无效时返回 0。
 */
float foc_pid_update(foc_pid_t* pid, float error, float dt_s);

/**
 * @brief 清零积分项与上一次误差。
 *
 * @param[in,out] pid PID 对象地址。
 */
void foc_pid_reset(foc_pid_t* pid);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_FOC_PID_H */
