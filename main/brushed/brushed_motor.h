#ifndef OD_PTZ_BRUSHED_MOTOR_H
#define OD_PTZ_BRUSHED_MOTOR_H

/**
 * @file brushed_motor.h
 * @brief 有刷电机 3（TILT/PITCH）控制层：开环执行 + 航位推算 + 电流保护。
 *
 * YF-80 无编码器：位置/速度无法闭环。位置与速度目标换算为方向 + 占空比
 * 开环执行；位置/速度反馈为基于满占空名义速度的航位推算估计值，仅供
 * 0x85 上报、串口遥测与位置执行器误差计算，不声称真实闭环精度。
 * CURR 电流反馈用于遥测与过流保护（超阈值持续触发故障停机）。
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
    BRUSHED_MODE_VELOCITY = 1, /*!< 速度开环：目标为 RPM，按名义速度折算占空比。 */
    BRUSHED_MODE_POSITION = 2, /*!< 位置开环：目标为 rad，按估计位置误差折算占空比。 */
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
    uint32_t timestamp_ms;        /*!< 采样时间戳，单位 ms。 */
    brushed_mode_t mode;          /*!< 当前控制模式。 */
    brushed_state_t state;        /*!< 当前控制状态。 */
    bool is_enabled;              /*!< 输出是否使能。 */
    int8_t direction;             /*!< 当前方向：-1 反转、0 停止、+1 正转。 */
    float duty_pct;               /*!< 当前占空比，0~97。 */
    double position_rad;          /*!< 航位推算估计位置，单位 rad（每次进入执行时以当前姿态清零）。 */
    float velocity_rad_s;         /*!< 估计速度，单位 rad/s。 */
    double target;                /*!< 当前目标：速度模式为 RPM，位置模式为 rad，占空比模式为占空比%。 */
    float current_a;              /*!< CURR 换算电流，单位 A。 */
    float current_offset_v;       /*!< CURR 零偏电压，单位 V。 */
    float nominal_speed_rad_s;    /*!< 满占空名义速度，单位 rad/s。 */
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
 * @return true 表示可用于运动（0x86 ready 与 PTZ 就绪条件之一）。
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
 * @brief 直接占空比命令：设置方向与占空比并进入 DUTY 模式执行。
 *
 * @param[in] direction +1 正转、-1 反转，其它值视为 0（停止）。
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
 * @brief 设置满占空名义速度（航位推算与速度折算基准）。
 *
 * @param[in] speed_rad_s 满占空速度，单位 rad/s，范围 0.01~100。
 * @return 成功返回 `ESP_OK`，参数非法返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t brushed_motor_set_nominal_speed(float speed_rad_s);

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

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_BRUSHED_MOTOR_H */
