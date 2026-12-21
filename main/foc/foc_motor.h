#ifndef OD_PTZ_FOC_MOTOR_H
#define OD_PTZ_FOC_MOTOR_H

/**
 * @file foc_motor.h
 * @brief 双电机 FOC 控制核心接口：按电机编号独立管理上电对齐、速度/位置闭环与遥测。
 *
 * 两台电机共享一个 1 kHz 控制任务，但在同一任务周期内分别读取各自的 AS5600、
 * 运行各自的 PID，并写入各自 MCPWM 组；参数、命令、遥测与状态全部按实例隔离。
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#include "foc_pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 电机运动控制模式。 */
typedef enum {
    FOC_MODE_VELOCITY = 0, /*!< 速度闭环模式，目标单位为 rad/s。 */
    FOC_MODE_POSITION = 1, /*!< 位置闭环模式，目标单位为 rad。 */
} foc_mode_t;

/** 电机控制状态。 */
typedef enum {
    FOC_STATE_IDLE = 0,    /*!< 空闲，驱动关闭，等待控制命令。 */
    FOC_STATE_ALIGNING = 1,/*!< 上电对齐与方向识别进行中。 */
    FOC_STATE_RUNNING = 2, /*!< 闭环运行中，驱动使能。 */
    FOC_STATE_FAULT = 3,   /*!< 故障状态，驱动关闭，需 STOP 或 ALIGN 恢复。 */
} foc_state_t;

/** 电机与控制参数集合，成员含义与单位见注释。 */
typedef struct {
    uint8_t pole_pairs;            /*!< 电机极对数，范围 1~64。 */
    float supply_voltage_v;        /*!< 供电电压，单位 V，范围 3.0~60.0。 */
    float voltage_limit_v;         /*!< 电压限幅，单位 V，范围 0.1~supply/2。 */
    float velocity_limit_rad_s;    /*!< 速度限幅，单位 rad/s，范围 0.1~200。 */
    float align_voltage_v;         /*!< 对齐电压，单位 V，范围 0.1~voltage_limit。 */
    float velocity_lpf_tc_s;       /*!< 速度低通滤波时间常数，单位 s，范围 0~1。 */
    float velocity_kp;             /*!< 速度环比例系数。 */
    float velocity_ki;             /*!< 速度环积分系数。 */
    float velocity_kd;             /*!< 速度环微分系数。 */
    float angle_kp;                /*!< 位置环比例系数。 */
    float angle_ki;                /*!< 位置环积分系数。 */
    float angle_kd;                /*!< 位置环微分系数。 */
} foc_params_t;

/** 控制遥测快照，由控制任务周期更新。 */
typedef struct {
    uint32_t timestamp_ms;         /*!< 采样时间戳，单位 ms（单调运行时间）。 */
    foc_mode_t mode;               /*!< 当前控制模式。 */
    foc_state_t state;             /*!< 当前控制状态。 */
    float angle_rad;               /*!< 电机轴多圈机械角度，单位 rad。 */
    float velocity_rad_s;          /*!< 滤波后的电机轴速度，单位 rad/s。 */
    float target;                  /*!< 当前目标值：速度模式为 rad/s，位置模式为 rad。 */
    float uq_v;                    /*!< 交轴电压输出，单位 V。 */
    float ud_v;                    /*!< 直轴电压输出，单位 V。 */
    bool is_enabled;               /*!< 驱动使能引脚当前电平状态。 */
} foc_telemetry_t;

/**
 * @brief 初始化指定编号电机的 PWM、编码器与 PID，并自动开始上电对齐。
 *
 * 首次调用同时创建共享的 1 kHz 控制任务；同一电机重复调用返回 `ESP_OK`。
 *
 * @param[in] motor_id 电机编号，有效范围 0~FOC_MOTOR_COUNT-1。
 * @return 成功返回 `ESP_OK`，电机编号无效返回 `ESP_ERR_INVALID_ARG`，
 *         硬件或任务创建失败返回对应错误码并回滚本电机已申请资源。
 */
esp_err_t foc_motor_init(uint8_t motor_id);

/**
 * @brief 设置指定电机的控制模式与目标值并请求进入闭环运行。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] mode 目标模式。
 * @param[in] target 目标值：速度模式为 rad/s，位置模式为 rad。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t foc_motor_set_mode(uint8_t motor_id, foc_mode_t mode, float target);

/**
 * @brief 在运行状态下更新指定电机的目标值。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] target 目标值：速度模式为 rad/s，位置模式为 rad。
 * @return 成功返回 `ESP_OK`，参数非法返回 `ESP_ERR_INVALID_ARG`，
 *         非运行状态返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t foc_motor_set_target(uint8_t motor_id, float target);

/**
 * @brief 请求停止指定电机：关闭驱动并回到空闲状态。
 *
 * @param[in] motor_id 电机编号。
 */
void foc_motor_stop(uint8_t motor_id);

/**
 * @brief 请求指定电机重新执行上电对齐与方向识别。
 *
 * @param[in] motor_id 电机编号。
 */
void foc_motor_request_align(uint8_t motor_id);

/**
 * @brief 更新指定电机速度环 PID 增益。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] gains 速度环增益集合。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t foc_motor_set_velocity_pid(uint8_t motor_id, foc_pid_gains_t gains);

/**
 * @brief 更新指定电机位置环 PID 增益。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] gains 位置环增益集合。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t foc_motor_set_angle_pid(uint8_t motor_id, foc_pid_gains_t gains);

/**
 * @brief 更新指定电机电压限幅与速度限幅。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] voltage_limit_v 电压限幅，单位 V。
 * @param[in] velocity_limit_rad_s 速度限幅，单位 rad/s。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t foc_motor_set_limits(uint8_t motor_id, float voltage_limit_v, float velocity_limit_rad_s);

/**
 * @brief 更新指定电机速度低通滤波时间常数。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] time_constant_s 滤波时间常数，单位 s，范围 0~1。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t foc_motor_set_velocity_lpf(uint8_t motor_id, float time_constant_s);

/**
 * @brief 更新指定电机极对数与供电电压。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] pole_pairs 极对数，范围 1~64。
 * @param[in] supply_voltage_v 供电电压，单位 V，范围 3.0~60.0。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t foc_motor_set_motor_config(uint8_t motor_id, uint8_t pole_pairs, float supply_voltage_v);

/**
 * @brief 读取指定电机的当前参数快照。
 *
 * @param[in] motor_id 电机编号。
 * @param[out] params 参数输出地址，非空。
 */
void foc_motor_get_params(uint8_t motor_id, foc_params_t* params);

/**
 * @brief 读取指定电机的当前遥测快照。
 *
 * @param[in] motor_id 电机编号。
 * @param[out] telemetry 遥测输出地址，非空。
 */
void foc_motor_get_telemetry(uint8_t motor_id, foc_telemetry_t* telemetry);

/**
 * @brief 读取共享 FOC 控制任务的栈高水位。
 *
 * @return 最小剩余栈，单位字节；任务未创建时返回 0。
 */
uint32_t foc_motor_get_stack_high_water_mark(void);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_FOC_MOTOR_H */
