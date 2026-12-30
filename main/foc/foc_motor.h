#ifndef OD_PTZ_FOC_MOTOR_H
#define OD_PTZ_FOC_MOTOR_H

/**
 * @file foc_motor.h
 * @brief 多路 FOC 控制核心接口：每路独立管理上电对齐、速度/位置闭环与遥测。
 *
 * 控制任务以 1 kHz 周期读取 AS5600、运行 PID 并写入 MCPWM；
 * 参数、命令、遥测与状态由实例锁保护。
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
    FOC_MODE_VELOCITY = 0, /*!< 速度闭环模式，目标单位为 RPM。 */
    FOC_MODE_POSITION = 1, /*!< 位置闭环模式，目标单位为 rad。 */
} foc_mode_t;

/** 电机控制状态。 */
typedef enum {
    FOC_STATE_IDLE = 0,    /*!< 空闲，驱动关闭，等待控制命令。 */
    FOC_STATE_ALIGNING = 1,/*!< 上电对齐与方向识别进行中。 */
    FOC_STATE_RUNNING = 2, /*!< 闭环运行中，驱动使能。 */
    FOC_STATE_FAULT = 3,   /*!< 故障状态，驱动关闭，需 STOP 或 ALIGN 恢复。 */
} foc_state_t;

/** 停止原因最大字节数（含结尾 '\0'）。 */
#define FOC_STOP_REASON_MAX_BYTES 32

/** 电机与控制参数集合，成员含义与单位见注释。 */
typedef struct {
    uint8_t pole_pairs;            /*!< 电机极对数，范围 1~64。 */
    float supply_voltage_v;        /*!< 供电电压，单位 V，范围 3.0~60.0。 */
    float voltage_limit_v;         /*!< 电压限幅，单位 V，范围 0.1~supply。 */
    float velocity_limit_rpm;      /*!< 速度限幅，单位 RPM，范围 1~3000。 */
    float acceleration_rpm_s;      /*!< 运动轨迹加速度限幅，单位 RPM/s，范围 1~30000。 */
    float velocity_ramp_v_s;       /*!< 速度环电压输出斜坡，单位 V/s。 */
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
    uint32_t ble_consumed;         /*!< 最近实际消费的 BLE 目标或停止序号，零表示未确认。 */
    uint32_t timestamp_ms;         /*!< 采样时间戳，单位 ms（单调运行时间）。 */
    foc_mode_t mode;               /*!< 当前控制模式。 */
    foc_state_t state;             /*!< 当前控制状态。 */
    double angle_rad;              /*!< 电机轴多圈机械角度，单位 rad，保留长期运行的计数精度。 */
    float velocity_rpm;            /*!< 滤波后的电机轴速度，单位 RPM。 */
    double target;                 /*!< 当前目标值：速度模式为 RPM，位置模式为 rad。 */
    float uq_v;                    /*!< 交轴电压输出，单位 V。 */
    float ud_v;                    /*!< 直轴电压输出，单位 V。 */
    bool is_enabled;               /*!< 驱动使能引脚当前电平状态。 */
    bool foc_ok;                   /*!< FOC 对齐与编码器初始化是否有效。 */
    bool feedback_valid;           /*!< 编码器反馈是否有效且未超时。 */
    bool aligned;                  /*!< 当前是否保持有效对齐零点。 */
    bool sensor_present;           /*!< 启动/对齐探测时编码器与磁铁是否就绪。 */
    uint8_t magnet_status;         /*!< 最近一次 AS5600 状态寄存器值。 */
    int8_t sensor_direction;       /*!< 对齐识别到的传感器方向：+1 或 -1。 */
    uint32_t sample_count;         /*!< 有效编码器采样累计次数。 */
    uint32_t read_failures;        /*!< 编码器读取失败累计次数。 */
    uint32_t last_sample_age_ms;   /*!< 最近一次有效采样的年龄，单位 ms。 */
    uint32_t fault_stops;          /*!< 运行中触发保护停机的累计次数。 */
    float tracking_error_rad;      /*!< 位置模式目标与实测轴角误差，单位 rad。 */
    double trajectory_rad;         /*!< 位置模式带限幅的轨迹位置，单位 rad。 */
    char stop_reason[FOC_STOP_REASON_MAX_BYTES]; /*!< 最近一次停止或故障原因。 */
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
 * @brief 设置指定电机的控制模式与目标值。
 *
 * 停机或故障状态下仅配置模式和目标，不会使能驱动；运行中仅允许更新当前模式的目标，
 * 切换模式需先停止。实际使能需调用 foc_motor_set_enabled()。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] mode 目标模式。
 * @param[in] target 目标值：速度模式为 RPM，位置模式为 rad。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`，
 *         运行中尝试切换模式返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t foc_motor_set_mode(uint8_t motor_id, foc_mode_t mode, double target);

/**
 * @brief 设置指定电机位置轨迹的时间缩放系数。
 *
 * 范围 0.01~1.0，默认 1.0；仅在停止态使能前下发有效，供双轴协调运动同步到达使用。
 * 停止、故障、对齐、模式配置或在线位置目标更新后会复位为 1.0，使能时保留。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] time_scale 时间缩放系数，范围 0.01~1.0。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`，
 *         电机运行中返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t foc_motor_set_position_time_scale(uint8_t motor_id, float time_scale);

/**
 * @brief 请求使能或关闭指定电机的闭环输出。
 *
 * 使能前会检查对齐、反馈新鲜度和磁状态是否就绪，不满足时返回 `ESP_ERR_INVALID_STATE`。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] enabled true 请求使能，false 请求停机。
 * @return 成功返回 `ESP_OK`，编号无效返回 `ESP_ERR_INVALID_ARG`，
 *         使能条件不满足返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t foc_motor_set_enabled(uint8_t motor_id, bool enabled);

/**
 * @brief 刷新指定电机的心跳时间，运行中超过 1.5 s 未刷新会触发保护停机。
 *
 * @param[in] motor_id 电机编号。
 */
void foc_motor_heartbeat(uint8_t motor_id);

/**
 * @brief 在运行状态下更新指定电机的目标值。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] target 目标值：速度模式为 RPM，位置模式为 rad。
 * @return 成功返回 `ESP_OK`，参数非法返回 `ESP_ERR_INVALID_ARG`，
 *         非运行状态返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t foc_motor_set_target(uint8_t motor_id, double target);

/** @brief BLE 结束动作。是否能保持由控制任务根据本拍反馈和实际模式决定。 */
typedef enum {
    FOC_END_MEASURED, /*!< 中止时以新鲜实测角重建位置保持。 */
    FOC_END_ENDPOINT, /*!< 自然到位时保持已经消费的终点。 */
    FOC_END_DISABLE,  /*!< 保护或隔离时强制关断。 */
} foc_end_action_t;

/**
 * @brief 提交运行中的 BLE 目标，控制任务消费后由遥测回显序号。
 * @param[in] motor_id 电机索引。
 * @param[in] target 位置 rad 或速度 RPM。
 * @param[in] token 非零内部序号。
 * @return ESP_OK 表示已排队，失败时不更新序号。
 */
esp_err_t foc_motor_submit_target(uint8_t motor_id, double target, uint32_t token);

/**
 * @brief 撤销待执行目标和使能，停止不清保护故障。
 * @param[in] motor_id 电机索引。
 * @param[in] action 自然结束、中止或强制关断。
 * @param[in] token 非零内部确认序号。
 * @return ESP_OK 表示命令已排队，输出仍需遥测确认。
 */
esp_err_t foc_motor_end_motion(uint8_t motor_id, foc_end_action_t action, uint32_t token);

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
 * @param[in] velocity_limit_rpm 速度限幅，单位 RPM，范围 1~3000。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t foc_motor_set_limits(uint8_t motor_id, float voltage_limit_v, float velocity_limit_rpm);

/**
 * @brief 更新指定电机速度低通滤波时间常数。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] time_constant_s 滤波时间常数，单位 s，范围 0~1。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t foc_motor_set_velocity_lpf(uint8_t motor_id, float time_constant_s);

/**
 * @brief 更新指定电机运动轨迹加速度限幅。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] acceleration_rpm_s 加速度限幅，单位 RPM/s，范围 1~30000。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t foc_motor_set_acceleration(uint8_t motor_id, float acceleration_rpm_s);

/**
 * @brief 更新指定电机速度环电压输出斜坡。
 *
 * @param[in] motor_id 电机编号。
 * @param[in] ramp_v_s 输出变化率上限，单位 V/s，范围 10~100000。
 * @return 成功返回 `ESP_OK`，参数或编号无效返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t foc_motor_set_velocity_ramp(uint8_t motor_id, float ramp_v_s);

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
