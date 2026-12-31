#ifndef OD_PTZ_BRUSHED_MOTOR_H
#define OD_PTZ_BRUSHED_MOTOR_H

/**
 * @file brushed_motor.h
 * @brief 有刷电机 3（TILT/PITCH）控制层：编码器实测反馈 + 位置闭环 + 保护。
 *
 * YF-80 带 180B AB 相增量编码器（ENC_A=GPIO1、ENC_B=GPIO2，PCNT 四倍频，
 * 输出轴 4488 counts/转）：位置与速度遥测全部来自编码器实测；POSITION
 * 模式以实测位置做 P 控制闭环；VELOCITY 模式以实测输出轴 RPM 做前馈+PI
 * 闭环并带条件抗饱和/积分分离；DUTY 模式保持占空比开环执行。
 * CURR 电流反馈用于遥测与过流保护；编码器位移同时用于堵转检测。
 */

#include <stdbool.h>
#include <stdint.h>

#include "drivers/brushed_driver.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 电机 3 硬件配置：PWM1=GPIO42、PWM2=GPIO41、EN=GPIO40、CURR=GPIO9(ADC1_CH8)。 */
extern const brushed_hw_config_t g_brushed_hw_config;

/** 有刷电机控制模式。 */
typedef enum {
    BRUSHED_MODE_DUTY = 0,     /*!< 直接方向 + 占空比（FWD/REV 命令）。 */
    BRUSHED_MODE_VELOCITY = 1, /*!< 速度闭环 PI：目标为输出轴 RPM（默认限幅 ±16 RPM，可调 1~21 RPM）。 */
    BRUSHED_MODE_POSITION = 2, /*!< 位置闭环：目标为 rad，编码器实测位置 P 控制。 */
} brushed_mode_t;

/** 电机控制状态。 */
typedef enum {
    BRUSHED_STATE_IDLE = 0,    /*!< 空闲，输出滑行（EN=0）。 */
    BRUSHED_STATE_RUNNING = 1, /*!< 执行中，驱动使能。 */
    BRUSHED_STATE_FAULT = 2,   /*!< 故障（过流等），输出滑行，需 STOP 恢复。 */
} brushed_state_t;

/** 停止原因最大字节数（含结尾 '\0'）。 */
#define BRUSHED_STOP_REASON_MAX_BYTES 32

/** 控制遥测快照，由控制任务周期更新。 */
typedef struct {
    uint32_t ble_consumed;        /*!< 控制任务最近实际消费的 BLE 目标或关断序号。 */
    uint32_t timestamp_ms;        /*!< 遥测发布时刻，单位 ms。 */
    uint32_t sample_ms;           /*!< 最近有效编码器计数的时间，配置更新不会刷新它。 */
    brushed_mode_t mode;          /*!< 当前控制模式。 */
    brushed_state_t state;        /*!< 当前控制状态。 */
    bool is_enabled;              /*!< 输出是否使能。 */
    int8_t direction;             /*!< 当前逻辑方向：-1 低头、0 停止、+1 抬头。 */
    float duty_pct;               /*!< 当前占空比，0~97。 */
    double position_rad;          /*!< 编码器实测位置，单位 rad（仅初始化时清零，跨运动保持绝对位置）。 */
    float velocity_rad_s;         /*!< 编码器实测速度（实际时间差 50 ms 窗口），单位 rad/s（输出轴）。 */
    float velocity_kp;            /*!< VELOCITY 速度环比例增益，单位 %/RPM。 */
    float velocity_ki;            /*!< VELOCITY 速度环积分增益，单位 %/(RPM·s)。 */
    double target;                /*!< 当前目标：速度模式为 RPM，位置模式为 rad，占空比模式为占空比%。 */
    float current_a;              /*!< CURR 换算电流，单位 A。 */
    float current_offset_v;       /*!< CURR 零偏电压，单位 V。 */
    int32_t encoder_count;        /*!< 编码器累计计数（含极性符号）。 */
    bool encoder_ok;              /*!< 本拍编码器计数是否有效。 */
    bool velocity_valid;          /*!< 速度窗口已积累足够的真实样本。 */
    bool drive_enabled;           /*!< 桥驱动 EN 命令电平，与控制器运行使能独立。 */
    bool encoder_inverted;        /*!< 编码器极性是否处于翻转状态。 */
    float current_limit_a;        /*!< 过流保护阈值，单位 A。 */
    bool driver_ok;               /*!< 底层驱动是否初始化成功。 */
    uint32_t fault_stops;         /*!< 触发保护停机的累计次数。 */
    char stop_reason[BRUSHED_STOP_REASON_MAX_BYTES]; /*!< 最近一次停止或故障原因。 */
} brushed_telemetry_t;

/**
 * @brief 初始化有刷电机：底层驱动 + 100 Hz 控制任务。
 *
 * 失败时记录错误并保持未激活，不影响其它电机与 BLE。
 *
 * @return 成功返回 `ESP_OK`，重复调用返回 `ESP_OK`，硬件失败返回对应错误码。
 */
esp_err_t brushed_motor_init(void);

/**
 * @brief 查询电机 3 是否就绪：驱动已初始化且无故障。
 *
 * @return true 表示有刷驱动可用于运动，BLE v3 D2 就绪位还检查反馈与占用状态。
 */
bool brushed_motor_is_ready(void);

/**
 * @brief 配置控制模式与目标（需先处于 IDLE/FAULT 恢复后）。
 *
 * @param[in] mode 目标模式。
 * @param[in] target 速度模式为 RPM，位置模式为 rad。
 * @return 成功返回 `ESP_OK`，未初始化或参数非法返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t brushed_motor_set_mode(brushed_mode_t mode, double target);

/**
 * @brief 在当前模式下更新目标值。
 *
 * @param[in] target 新目标（单位同当前模式）。
 * @return 成功返回 `ESP_OK`，未运行返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t brushed_motor_set_target(double target);

/**
 * @brief 提交带消费序号的运行中目标。
 * @param[in] target 位置 rad 或速度 RPM。
 * @param[in] token 非零内部序号。
 * @return ESP_OK 表示排队成功，控制任务实际采用后在遥测中回显。
 */
esp_err_t brushed_motor_submit_target(double target, uint32_t token);

/**
 * @brief 撤销目标，要求控制任务滑行关断并保留故障。
 * @param[in] token 非零内部确认序号。
 * @return ESP_OK 表示排队成功，仍须确认控制器关闭及 EN 低。
 */
esp_err_t brushed_motor_end_motion(uint32_t token);

/**
 * @brief 设置 VELOCITY 速度闭环 PI 增益（仅 VELOCITY 模式使用）。
 *
 * @param[in] kp 比例增益，范围 0~BRUSHED_VELOCITY_KP_MAX，单位 %/RPM。
 * @param[in] ki 积分增益，范围 0~BRUSHED_VELOCITY_KI_MAX，单位 %/(RPM·s)。
 * @return 成功返回 `ESP_OK`；参数非法返回 `ESP_ERR_INVALID_ARG`，未初始化返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t brushed_motor_set_velocity_pi(float kp, float ki);

/**
 * @brief 设置运行时限幅（BLE v3 C5 与串口速度目标共用，重启恢复默认 16 RPM）。
 *
 * @param[in] limit_rpm 速度限幅绝对值，范围 1~21 RPM。
 * @return 成功返回 `ESP_OK`；参数非法返回 `ESP_ERR_INVALID_ARG`，未初始化返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t brushed_motor_set_velocity_limit_rpm(float limit_rpm);

/**
 * @brief 读取当前运行时限幅。
 *
 * @param[out] limit_rpm 速度限幅输出，单位 RPM。
 * @return 成功返回 `ESP_OK`；空指针返回 `ESP_ERR_INVALID_ARG`，未初始化返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t brushed_motor_get_velocity_limit_rpm(float* limit_rpm);

/**
 * @brief BLE 轨迹末段下发精定位目标，近端点动后等待惯性消散。
 *
 * @param[in] target_rad 上电零参考下的目标角度，单位 rad。
 * @return 运行中的位置模式且采样有效时返回 ESP_OK，否则拒绝。
 */
esp_err_t brushed_motor_set_precision_target(double target_rad);

/** BLE 末段允许的编码器角误差，单位为厘度。 */
#define BRUSHED_PRECISION_TOLERANCE_CDEG 20

/**
 * @brief 直接占空比命令：设置方向与占空比并进入 DUTY 模式执行。
 *
 * @param[in] direction +1 抬头、-1 低头，其它值视为 0（停止）。
 * @param[in] duty_pct 占空比 0~97，越界钳制。
 * @return 成功返回 `ESP_OK`。
 */
esp_err_t brushed_motor_set_duty(int8_t direction, float duty_pct);

/**
 * @brief 请求使能或关闭输出。
 *
 * @param[in] enabled true 使能执行，false 停机（滑行）。
 * @return 成功返回 `ESP_OK`，故障态使能且电流未恢复返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t brushed_motor_set_enabled(bool enabled);

/**
 * @brief 刷新心跳：执行中超过 1.5 s 未刷新触发保护停机（滑行）。
 */
void brushed_motor_heartbeat(void);

/**
 * @brief 请求停止：输出滑行并回到空闲；故障态在电流恢复后可清除。
 */
void brushed_motor_stop(void);

/**
 * @brief 进入刹车态（EN=1 双 PWM 为 0）；保持当前模式，STOP 后退出。
 */
void brushed_motor_brake(void);

/**
 * @brief 在静止状态校准 CURR 零偏。
 *
 * @return 成功返回 `ESP_OK`，驱动不可用或正在执行返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t brushed_motor_calibrate_current(void);

/**
 * @brief 显式清零编码器位置零参考（仅空闲态允许）。
 *
 * MODE/使能/占空比命令不再自动清零编码器；需要把当前位置重新定义为 0 rad 时调用。
 *
 * @return 成功返回 `ESP_OK`，未初始化或非空闲态返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t brushed_motor_zero_position(void);

/**
 * @brief 读取当前遥测快照。
 *
 * @param[out] telemetry 遥测输出地址，非空。
 */
void brushed_motor_get_telemetry(brushed_telemetry_t* telemetry);

/**
 * @brief 读取控制任务栈高水位；任务未创建时返回 0。
 */
uint32_t brushed_motor_get_stack_high_water_mark(void);

/* 位置执行器参数（可按实机调整的编译期常量，见 brushed_motor.c）。 */
#define BRUSHED_POSITION_DEADBAND_RAD 0.005f

/* 满占空比硬上限，与 brushed_driver 内部限幅保持一致（YF-80 资料 0~97%）。 */
#define BRUSHED_DUTY_LIMIT_PCT 97.0f

/* 有载速度基准：YF-80 有载最大 16 RPM，97% 满占空比对应此速度，
 * 用于 VELOCITY 前馈、POSITION 目标速度折算与 PTZ tilt 时长估算，同时作为默认速度限幅。 */
#define BRUSHED_MAX_SPEED_RPM 16.0f
#define BRUSHED_LOADED_FULL_SPEED_RAD_S 1.6755f
/* 运行时限幅范围：默认 16 RPM，硬件空载规格上限 21 RPM（BLE v3 C5 可调，不持久化）。 */
#define BRUSHED_VELOCITY_LIMIT_MIN_RPM 1.0f
#define BRUSHED_VELOCITY_LIMIT_MAX_RPM 21.0f

/* 空载最大转速 21 RPM 仅作安全上限参考，避免空载时超过规格。 */
#define BRUSHED_NO_LOAD_MAX_SPEED_RAD_S 2.1991f

/* VELOCITY 速度闭环 PI 默认值（COM3 实机调参）与可调范围（前馈按 16 RPM/97% 折算）。 */
#define BRUSHED_DEFAULT_VELOCITY_KP 1.2f
#define BRUSHED_DEFAULT_VELOCITY_KI 50.0f
#define BRUSHED_VELOCITY_KP_MAX 100.0f
#define BRUSHED_VELOCITY_KI_MAX 1000.0f

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_BRUSHED_MOTOR_H */
