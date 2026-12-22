/**
 * @file foc_motor.c
 * @brief 双电机 FOC 控制核心实现：按电机实例隔离状态机、上电对齐与闭环控制。
 *
 * 任务划分：
 * - 单个控制任务以 1 kHz 周期依次处理所有已初始化电机：读取各自 AS5600、
 *   更新多圈角度与滤波速度、运行各自 PID、计算 SVPWM 占空比并写入各自 MCPWM 组。
 * - 串口调试任务按电机编号通过各实例互斥锁访问参数槽与命令槽。
 */

#include "foc_motor.h"

#include <math.h>
#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "app_log.h"
#include "as5600.h"
#include "foc_config.h"
#include "foc_math.h"
#include "foc_pid.h"
#include "foc_pwm_driver.h"

static const char* TAG = "[foc_motor]";

/* 参数校验边界常量。 */
enum {
    FOC_POLE_PAIRS_MIN = 1,
    FOC_POLE_PAIRS_MAX = 64,
};

static const float s_two_pi = 6.28318530717958647692f;
static const float s_supply_voltage_min_v = 3.0f;
static const float s_supply_voltage_max_v = 60.0f;
static const float s_voltage_limit_min_v = 0.1f;
static const float s_velocity_limit_min_rad_s = 0.1f;
static const float s_velocity_limit_max_rad_s = 200.0f;
static const float s_lpf_tc_max_s = 1.0f;

/* 对齐阶段枚举：按官方 SimpleFOC initFOC 流程执行。 */
typedef enum {
    FOC_ALIGN_PHASE_HOLD = 0,          /*!< 固定电角度 0 保持，确认转子被吸附。 */
    FOC_ALIGN_PHASE_SWEEP_FORWARD = 1, /*!< 电角度从 0 正向扫到 2π，记录终点 mid 角度。 */
    FOC_ALIGN_PHASE_SWEEP_BACKWARD = 2,/*!< 电角度从 2π 反向扫回 0，记录终点 end 角度。 */
    FOC_ALIGN_PHASE_ZERO_HOLD = 3,     /*!< 固定电角度 0 保持 700ms 后记录零点。 */
} foc_align_phase_t;

/* 控制任务与串口任务共享、由实例互斥锁保护的命令槽。 */
typedef struct {
    bool stop;            /*!< 请求停止并回到空闲。 */
    bool align;           /*!< 请求重新对齐。 */
    bool mode_valid;      /*!< 模式与目标命令有效。 */
    foc_mode_t mode;      /*!< 请求的控制模式。 */
    bool target_valid;    /*!< 目标更新命令有效。 */
    float target;         /*!< 请求的目标值。 */
} foc_command_slot_t;

/* 仅控制任务访问的内部运行状态。 */
typedef struct {
    foc_state_t state;         /*!< 当前控制状态。 */
    foc_mode_t mode;           /*!< 当前控制模式。 */
    float target;              /*!< 当前目标值。 */
    bool is_aligned;           /*!< 对齐零点是否有效。 */
    int8_t direction;          /*!< 传感器方向：+1 或 -1。 */
    float zero_mech_angle;     /*!< 电角度为 0 时的原始机械多圈角度。 */
    float mech_angle;          /*!< 原始机械多圈角度累计值。 */
    float prev_raw_rad;        /*!< 上一次编码器原始弧度。 */
    bool has_prev_sample;      /*!< 是否已有上一次编码器样本。 */
    float control_angle;       /*!< 控制坐标系下的机械角度。 */
    float velocity_filt;       /*!< 控制坐标系下滤波后的速度。 */
    float uq_v;                /*!< 交轴电压。 */
    float ud_v;                /*!< 直轴电压。 */
    bool is_enabled;           /*!< 驱动使能状态。 */
    uint32_t i2c_fail_count;   /*!< 连续 I2C 读取失败次数。 */
} foc_runtime_t;

/* 暂存的目标命令：模式与目标值。 */
typedef struct {
    foc_mode_t mode; /*!< 请求的控制模式。 */
    float target;    /*!< 请求的目标值：速度模式为 rad/s，位置模式为 rad。 */
} foc_mode_target_t;

/* 对齐完成前收到的模式命令，暂存到对齐结束后执行。 */
typedef struct {
    bool valid;         /*!< 是否存在暂存命令。 */
    foc_mode_t mode;    /*!< 暂存的模式。 */
    float target;       /*!< 暂存的目标值。 */
} foc_deferred_command_t;

/* 对齐运行变量。 */
typedef struct {
    foc_align_phase_t phase; /*!< 当前对齐阶段。 */
    uint32_t tick;           /*!< 当前阶段已运行周期数。 */
    float mid_angle;         /*!< 正向扫描结束时的机械角度。 */
    float end_angle;         /*!< 反向扫描结束时的机械角度。 */
} foc_align_runtime_t;

/* 单台电机的完整运行实例，所有共享字段由该实例互斥锁保护。 */
typedef struct {
    uint8_t motor_id;                      /*!< 电机编号 0~FOC_MOTOR_COUNT-1。 */
    foc_pwm_driver_t pwm;                  /*!< 该电机的 PWM 驱动实例。 */
    as5600_t encoder;                      /*!< 该电机的编码器实例。 */
    SemaphoreHandle_t mutex;               /*!< 参数与遥测共享锁。 */
    foc_params_t params;                   /*!< 当前控制参数。 */
    foc_command_slot_t command;            /*!< 命令槽。 */
    foc_telemetry_t telemetry;             /*!< 遥测快照。 */
    foc_state_t shared_state;              /*!< 共享状态快照。 */
    foc_runtime_t runtime;                 /*!< 控制任务私有运行状态。 */
    foc_deferred_command_t deferred;       /*!< 暂存命令。 */
    foc_align_runtime_t align;             /*!< 对齐运行变量。 */
    foc_pid_t velocity_pid;                /*!< 速度环 PID 对象。 */
    foc_pid_t angle_pid;                   /*!< 位置环 PID 对象。 */
    bool is_active;                        /*!< 实例是否已初始化并可被控制任务处理。 */
} foc_motor_instance_t;

/* 默认参数初始化，集中引用 foc_config.h 中的默认宏。 */
static const foc_params_t s_default_params = {
    .pole_pairs = (uint8_t)FOC_DEFAULT_POLE_PAIRS,
    .supply_voltage_v = FOC_DEFAULT_SUPPLY_VOLTAGE_V,
    .voltage_limit_v = FOC_DEFAULT_VOLTAGE_LIMIT_V,
    .velocity_limit_rad_s = FOC_DEFAULT_VELOCITY_LIMIT_RAD_S,
    .align_voltage_v = FOC_DEFAULT_ALIGN_VOLTAGE_V,
    .velocity_lpf_tc_s = FOC_DEFAULT_VELOCITY_LPF_TC_S,
    .velocity_kp = FOC_DEFAULT_VEL_LOOP_KP,
    .velocity_ki = FOC_DEFAULT_VEL_LOOP_KI,
    .velocity_kd = FOC_DEFAULT_VEL_LOOP_KD,
    .angle_kp = FOC_DEFAULT_ANGLE_LOOP_KP,
    .angle_ki = FOC_DEFAULT_ANGLE_LOOP_KI,
    .angle_kd = FOC_DEFAULT_ANGLE_LOOP_KD,
};

/* 每台电机一个实例，静态分配在内部 RAM。 */
static foc_motor_instance_t s_motors[FOC_MOTOR_COUNT];
static TaskHandle_t s_control_task;

/* 根据电机编号获取实例；编号非法时返回 NULL。 */
static foc_motor_instance_t* prv_motor_from_id(uint8_t motor_id) {
    if (motor_id >= (uint8_t)FOC_MOTOR_COUNT) {
        return NULL;
    }

    return &s_motors[motor_id];
}

/* 判断数值是否为有限浮点数。 */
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

/* 校验并归一化速度目标值到速度限幅范围。 */
static float prv_clamp_target(foc_mode_t mode, float target, const foc_params_t* params) {
    if (mode == FOC_MODE_VELOCITY) {
        return prv_clamp(target, -params->velocity_limit_rad_s, params->velocity_limit_rad_s);
    }

    return target;
}

/* 更新共享状态，供串口任务查询。 */
static void prv_set_state(foc_motor_instance_t* motor, foc_state_t state) {
    motor->runtime.state = state;
    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
        motor->shared_state = state;
        xSemaphoreGive(motor->mutex);
    }
}

/* 在互斥锁保护下复制当前参数快照。 */
static void prv_copy_params(foc_motor_instance_t* motor, foc_params_t* params) {
    if (params == NULL) {
        return;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
        *params = motor->params;
        xSemaphoreGive(motor->mutex);
    }
}

/* 输出零矢量占空比（三相 0.5）并关闭驱动使能。 */
static void prv_output_safe_state(foc_motor_instance_t* motor) {
    const foc_pwm_duty_t zero_duty = {.u = 0.5f, .v = 0.5f, .w = 0.5f};
    (void)foc_pwm_driver_set_duty(&motor->pwm, &zero_duty);
    foc_pwm_driver_set_enable(&motor->pwm, false);
    motor->runtime.is_enabled = false;
    motor->runtime.uq_v = 0.0f;
    motor->runtime.ud_v = 0.0f;
}

/* 使能驱动并保持零矢量，为对齐或闭环运行做准备。 */
static void prv_enable_zero_vector(foc_motor_instance_t* motor) {
    const foc_pwm_duty_t zero_duty = {.u = 0.5f, .v = 0.5f, .w = 0.5f};
    (void)foc_pwm_driver_set_duty(&motor->pwm, &zero_duty);
    foc_pwm_driver_set_enable(&motor->pwm, true);
    motor->runtime.is_enabled = true;
}

/* 在互斥锁保护下刷新遥测快照。 */
static void prv_publish_telemetry(foc_motor_instance_t* motor) {
    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) != pdTRUE) {
        return;
    }

    motor->telemetry.timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
    motor->telemetry.mode = motor->runtime.mode;
    motor->telemetry.state = motor->runtime.state;
    motor->telemetry.angle_rad = motor->runtime.control_angle;
    motor->telemetry.velocity_rad_s = motor->runtime.velocity_filt;
    motor->telemetry.target = motor->runtime.target;
    motor->telemetry.uq_v = motor->runtime.uq_v;
    motor->telemetry.ud_v = motor->runtime.ud_v;
    motor->telemetry.is_enabled = motor->runtime.is_enabled;
    xSemaphoreGive(motor->mutex);
}

/* 将参数中的 PID 增益与输出限幅同步到本实例两个 PID 对象。 */
static void prv_sync_pid_config(foc_motor_instance_t* motor, const foc_params_t* params) {
    const foc_pid_gains_t velocity_gains = {
        .kp = params->velocity_kp,
        .ki = params->velocity_ki,
        .kd = params->velocity_kd,
    };
    const foc_pid_gains_t angle_gains = {
        .kp = params->angle_kp,
        .ki = params->angle_ki,
        .kd = params->angle_kd,
    };
    (void)foc_pid_set_gains(&motor->velocity_pid, velocity_gains);
    (void)foc_pid_set_output_limits(&motor->velocity_pid, -params->voltage_limit_v, params->voltage_limit_v);
    (void)foc_pid_set_gains(&motor->angle_pid, angle_gains);
    (void)foc_pid_set_output_limits(&motor->angle_pid, -params->velocity_limit_rad_s,
                                    params->velocity_limit_rad_s);
}

/* 停止运动：关闭驱动、清空暂存命令并回到空闲状态。 */
static void prv_stop_motion(foc_motor_instance_t* motor) {
    (void)foc_pid_reset(&motor->velocity_pid);
    (void)foc_pid_reset(&motor->angle_pid);
    motor->runtime.uq_v = 0.0f;
    motor->runtime.ud_v = 0.0f;
    motor->deferred.valid = false;
    prv_output_safe_state(motor);
    prv_set_state(motor, FOC_STATE_IDLE);
    APP_LOGI(TAG, "motor=%u stopped, state=idle", (unsigned)motor->motor_id);
}

/* 进入对齐流程：清零相关状态并开启驱动。 */
static void prv_start_alignment(foc_motor_instance_t* motor, const foc_params_t* params) {
    motor->runtime.is_aligned = false;
    motor->runtime.direction = 1;
    motor->runtime.uq_v = 0.0f;
    motor->runtime.ud_v = 0.0f;
    motor->runtime.velocity_filt = 0.0f;
    motor->runtime.i2c_fail_count = 0U;
    motor->deferred.valid = false;
    motor->align.phase = FOC_ALIGN_PHASE_HOLD;
    motor->align.tick = 0U;
    motor->align.mid_angle = 0.0f;
    motor->align.end_angle = 0.0f;
    (void)foc_pid_reset(&motor->velocity_pid);
    (void)foc_pid_reset(&motor->angle_pid);
    prv_enable_zero_vector(motor);
    prv_set_state(motor, FOC_STATE_ALIGNING);
    APP_LOGI(TAG, "motor=%u alignment started, align_voltage=%.2fV hold=%dms sweep=%dms zero_hold=%dms",
             (unsigned)motor->motor_id, (double)params->align_voltage_v, FOC_ALIGN_HOLD_MS, FOC_ALIGN_SWEEP_MS,
             FOC_ALIGN_ZERO_HOLD_MS);
}

/* 应用模式与目标命令；未运行时切入闭环运行状态。 */
static void prv_apply_mode_command(foc_motor_instance_t* motor, const foc_params_t* params,
                                   const foc_mode_target_t* mode_target) {
    const foc_mode_t mode = mode_target->mode;
    const float target = mode_target->target;
    const bool is_entering_run = (motor->runtime.state != FOC_STATE_RUNNING);
    const bool is_mode_changed = (mode != motor->runtime.mode);
    if (is_entering_run || is_mode_changed) {
        (void)foc_pid_reset(&motor->velocity_pid);
        (void)foc_pid_reset(&motor->angle_pid);
        motor->runtime.velocity_filt = 0.0f;
    }

    motor->runtime.mode = mode;
    motor->runtime.target = prv_clamp_target(mode, target, params);
    if (is_entering_run) {
        prv_enable_zero_vector(motor);
        prv_set_state(motor, FOC_STATE_RUNNING);
    }
    APP_LOGI(TAG, "motor=%u mode=%s target=%.3f", (unsigned)motor->motor_id,
             (mode == FOC_MODE_VELOCITY) ? "velocity" : "position", (double)motor->runtime.target);
}

/* 消费串口任务写入的命令槽。 */
static void prv_handle_commands(foc_motor_instance_t* motor, const foc_params_t* params) {
    foc_command_slot_t command = {0};
    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
        command = motor->command;
        motor->command.stop = false;
        motor->command.align = false;
        motor->command.mode_valid = false;
        motor->command.target_valid = false;
        xSemaphoreGive(motor->mutex);
    }

    if (command.stop) {
        prv_stop_motion(motor);
        return;
    }

    if (command.align) {
        prv_start_alignment(motor, params);
        return;
    }

    if (command.mode_valid) {
        if (motor->runtime.state == FOC_STATE_FAULT) {
            APP_LOGW(TAG, "motor=%u mode command ignored in fault state", (unsigned)motor->motor_id);
        } else if (motor->runtime.state == FOC_STATE_ALIGNING) {
            motor->deferred.valid = true;
            motor->deferred.mode = command.mode;
            motor->deferred.target = command.target;
        } else if (motor->runtime.is_aligned) {
            const foc_mode_target_t mode_target = {.mode = command.mode, .target = command.target};
            prv_apply_mode_command(motor, params, &mode_target);
        } else {
            /* 未完成对齐时先自动重新对齐，对齐结束后再执行本次目标。 */
            APP_LOGW(TAG, "motor=%u mode command before alignment, starting alignment first",
                     (unsigned)motor->motor_id);
            prv_start_alignment(motor, params);
            motor->deferred.valid = true;
            motor->deferred.mode = command.mode;
            motor->deferred.target = command.target;
        }
    }

    if (command.target_valid && !command.mode_valid) {
        if (motor->runtime.state == FOC_STATE_RUNNING) {
            motor->runtime.target = prv_clamp_target(motor->runtime.mode, command.target, params);
        } else {
            APP_LOGW(TAG, "motor=%u target command ignored, state=%d", (unsigned)motor->motor_id,
                     (int)motor->runtime.state);
        }
    }
}

/* 进入故障状态：关闭驱动并记录原因，故障后需重新对齐才能运行。 */
static void prv_enter_fault(foc_motor_instance_t* motor, const char* reason) {
    motor->runtime.is_aligned = false;
    prv_output_safe_state(motor);
    prv_set_state(motor, FOC_STATE_FAULT);
    APP_LOGE(TAG, "motor=%u fault: %s, driver disabled", (unsigned)motor->motor_id, reason);
}

/* 读取编码器并更新多圈机械角度、控制角度和滤波速度。 */
static bool prv_update_measurement(foc_motor_instance_t* motor, const foc_params_t* params, float dt_s) {
    uint16_t raw_angle = 0U;
    esp_err_t err = as5600_read_raw_angle(&motor->encoder, &raw_angle);
    if (err != ESP_OK) {
        ++motor->runtime.i2c_fail_count;
        if (motor->runtime.i2c_fail_count >= (uint32_t)FOC_MAX_I2C_FAIL_COUNT) {
            prv_enter_fault(motor, "i2c read failed too many times");
        } else if (motor->runtime.is_enabled) {
            /* 读取失败期间输出零矢量，等待下一次重试。 */
            const foc_pwm_duty_t zero_duty = {.u = 0.5f, .v = 0.5f, .w = 0.5f};
            (void)foc_pwm_driver_set_duty(&motor->pwm, &zero_duty);
        }
        return false;
    }

    motor->runtime.i2c_fail_count = 0U;
    const float raw_rad = as5600_raw_to_radians(raw_angle);
    if (!motor->runtime.has_prev_sample) {
        motor->runtime.prev_raw_rad = raw_rad;
        motor->runtime.has_prev_sample = true;
        return true;
    }

    const float delta_rad = foc_math_angle_diff(raw_rad, motor->runtime.prev_raw_rad);
    motor->runtime.prev_raw_rad = raw_rad;
    motor->runtime.mech_angle += delta_rad;

    /* 控制坐标系速度 = 方向系数 × 原始机械角速度。 */
    const float raw_velocity = (motor->runtime.direction * delta_rad) / dt_s;
    const float tc = params->velocity_lpf_tc_s;
    const float alpha = (tc > 0.0f) ? (tc / (tc + dt_s)) : 0.0f;
    if (alpha <= 0.0f) {
        motor->runtime.velocity_filt = raw_velocity;
    } else {
        motor->runtime.velocity_filt += alpha * (raw_velocity - motor->runtime.velocity_filt);
    }

    if (motor->runtime.is_aligned) {
        motor->runtime.control_angle =
            (float)motor->runtime.direction * (motor->runtime.mech_angle - motor->runtime.zero_mech_angle);
    } else {
        motor->runtime.control_angle = motor->runtime.mech_angle;
    }
    return true;
}

/* 对齐完成判定：按官方 SimpleFOC 正向/反向扫描的终点差确定方向，零点取稳定结束位置。 */
static void prv_finish_alignment(foc_motor_instance_t* motor, const foc_params_t* params) {
    /* 正向扫描后转子位于约 +极距处，反向扫描回到起点；mid-end 的符号即转向。 */
    const float delta_mech = motor->align.mid_angle - motor->align.end_angle;
    const float expected_mech = s_two_pi / (float)params->pole_pairs;
    const float threshold = 0.25f * expected_mech;
    if (!prv_is_finite(delta_mech) || fabsf(delta_mech) < threshold) {
        APP_LOGE(TAG, "motor=%u alignment failed: sweep delta=%.4f expected_abs>=%.4f", (unsigned)motor->motor_id,
                 (double)delta_mech, (double)threshold);
        prv_enter_fault(motor, "alignment motion not detected");
        return;
    }

    motor->runtime.direction = (delta_mech > 0.0f) ? 1 : -1;
    motor->runtime.zero_mech_angle = motor->runtime.mech_angle;
    motor->runtime.control_angle = 0.0f;
    motor->runtime.is_aligned = true;
    motor->runtime.velocity_filt = 0.0f;
    (void)foc_pid_reset(&motor->velocity_pid);
    (void)foc_pid_reset(&motor->angle_pid);
    APP_LOGI(TAG, "motor=%u alignment done, direction=%d zero_angle=%.4f sweep_delta=%.4f mid=%.4f end=%.4f",
             (unsigned)motor->motor_id, (int)motor->runtime.direction,
             (double)motor->runtime.zero_mech_angle, (double)delta_mech, (double)motor->align.mid_angle,
             (double)motor->align.end_angle);

    if (motor->deferred.valid) {
        const foc_mode_target_t mode_target = {.mode = motor->deferred.mode, .target = motor->deferred.target};
        motor->deferred.valid = false;
        prv_apply_mode_command(motor, params, &mode_target);
        return;
    }

    /* 上电对齐完成后按默认速度目标自动进入闭环，方便直接观察电机转动。 */
    if (FOC_AUTO_RUN_AFTER_ALIGN != 0) {
        const foc_mode_target_t auto_target = {
            .mode = FOC_MODE_VELOCITY,
            .target = FOC_DEFAULT_AUTO_RUN_VELOCITY_RAD_S,
        };
        APP_LOGI(TAG, "motor=%u auto run after alignment, target=%.3frad/s", (unsigned)motor->motor_id,
                 (double)auto_target.target);
        prv_apply_mode_command(motor, params, &auto_target);
        return;
    }

    prv_output_safe_state(motor);
    prv_set_state(motor, FOC_STATE_IDLE);
}

/* 对齐阶段周期执行：按官方 SimpleFOC initFOC 流程：保持 -> 正向扫一圈 -> 反向扫回 -> 零点保持。 */
static void prv_align_tick(foc_motor_instance_t* motor, const foc_params_t* params) {
    const uint32_t hold_ticks = (uint32_t)((FOC_ALIGN_HOLD_MS * FOC_CONTROL_LOOP_HZ) / 1000);
    const uint32_t sweep_ticks = (uint32_t)((FOC_ALIGN_SWEEP_MS * FOC_CONTROL_LOOP_HZ) / 1000);
    const uint32_t zero_hold_ticks = (uint32_t)((FOC_ALIGN_ZERO_HOLD_MS * FOC_CONTROL_LOOP_HZ) / 1000);
    float field_angle = 0.0f;

    switch (motor->align.phase) {
        case FOC_ALIGN_PHASE_HOLD:
            ++motor->align.tick;
            if (motor->align.tick >= hold_ticks) {
                motor->align.phase = FOC_ALIGN_PHASE_SWEEP_FORWARD;
                motor->align.tick = 0U;
            }
            break;

        case FOC_ALIGN_PHASE_SWEEP_FORWARD:
            ++motor->align.tick;
            field_angle = s_two_pi * (float)motor->align.tick / (float)sweep_ticks;
            if (motor->align.tick >= sweep_ticks) {
                /* 正向扫描到 2π 时记录机械角度 mid，用于与反向扫描终点比较确定方向。 */
                motor->align.mid_angle = motor->runtime.mech_angle;
                motor->align.phase = FOC_ALIGN_PHASE_SWEEP_BACKWARD;
                motor->align.tick = 0U;
            }
            break;

        case FOC_ALIGN_PHASE_SWEEP_BACKWARD:
            ++motor->align.tick;
            field_angle = s_two_pi * (1.0f - (float)motor->align.tick / (float)sweep_ticks);
            if (motor->align.tick >= sweep_ticks) {
                motor->align.end_angle = motor->runtime.mech_angle;
                motor->align.phase = FOC_ALIGN_PHASE_ZERO_HOLD;
                motor->align.tick = 0U;
            }
            break;

        case FOC_ALIGN_PHASE_ZERO_HOLD:
            field_angle = 0.0f;
            ++motor->align.tick;
            if (motor->align.tick >= zero_hold_ticks) {
                prv_finish_alignment(motor, params);
                return;
            }
            break;

        default:
            break;
    }

    const float align_voltage = prv_clamp(params->align_voltage_v, 0.0f, params->voltage_limit_v);
    const float supply = (params->supply_voltage_v > 0.0f) ? params->supply_voltage_v : FOC_DEFAULT_SUPPLY_VOLTAGE_V;
    const foc_dq_voltage_t align_voltage_dq = {
        .ud = align_voltage / supply,
        .uq = 0.0f,
    };
    float duties[3] = {0.5f, 0.5f, 0.5f};
    foc_math_dq_to_duties(&align_voltage_dq, field_angle, duties);
    const foc_pwm_duty_t duty = {.u = duties[0], .v = duties[1], .w = duties[2]};
    (void)foc_pwm_driver_set_duty(&motor->pwm, &duty);
    motor->runtime.ud_v = align_voltage;
    motor->runtime.uq_v = 0.0f;
}

/* 闭环运行周期执行：速度环 PI 与位置环 PID 串联，并输出 SVPWM。 */
static void prv_run_tick(foc_motor_instance_t* motor, const foc_params_t* params, float dt_s) {
    prv_sync_pid_config(motor, params);
    const float supply = (params->supply_voltage_v > 0.0f) ? params->supply_voltage_v : FOC_DEFAULT_SUPPLY_VOLTAGE_V;

    if (motor->runtime.mode == FOC_MODE_VELOCITY) {
        const float target_velocity = prv_clamp(motor->runtime.target, -params->velocity_limit_rad_s,
                                                params->velocity_limit_rad_s);
        motor->runtime.uq_v = foc_pid_update(&motor->velocity_pid,
                                             target_velocity - motor->runtime.velocity_filt, dt_s);
    } else {
        const float velocity_target = foc_pid_update(&motor->angle_pid,
                                                     motor->runtime.target - motor->runtime.control_angle, dt_s);
        motor->runtime.uq_v = foc_pid_update(&motor->velocity_pid,
                                             velocity_target - motor->runtime.velocity_filt, dt_s);
    }
    motor->runtime.ud_v = 0.0f;

    const float electrical_angle = foc_math_wrap_pi((float)params->pole_pairs * motor->runtime.control_angle);
    const foc_dq_voltage_t voltage_dq = {
        .ud = motor->runtime.ud_v / supply,
        .uq = motor->runtime.uq_v / supply,
    };
    float duties[3] = {0.5f, 0.5f, 0.5f};
    foc_math_dq_to_duties(&voltage_dq, electrical_angle, duties);
    const foc_pwm_duty_t duty = {.u = duties[0], .v = duties[1], .w = duties[2]};
    (void)foc_pwm_driver_set_duty(&motor->pwm, &duty);
}

/* 单台电机控制周期入口：命令处理 -> 测量更新 -> 状态机执行 -> 遥测发布。 */
static void prv_control_tick(foc_motor_instance_t* motor, const foc_params_t* params, float dt_s) {
    prv_handle_commands(motor, params);

    if (motor->runtime.state == FOC_STATE_FAULT) {
        prv_publish_telemetry(motor);
        return;
    }

    if (!prv_update_measurement(motor, params, dt_s)) {
        prv_publish_telemetry(motor);
        return;
    }

    switch (motor->runtime.state) {
        case FOC_STATE_ALIGNING:
            prv_align_tick(motor, params);
            break;

        case FOC_STATE_RUNNING:
            prv_run_tick(motor, params, dt_s);
            break;

        default:
            break;
    }

    prv_publish_telemetry(motor);
}

/* FOC 控制任务主循环：1 kHz 周期调度，单周期内依次处理所有已激活电机。 */
static void prv_control_task(void* argument) {
    (void)argument;
    const TickType_t period_ticks = pdMS_TO_TICKS(1000 / FOC_CONTROL_LOOP_HZ);
    TickType_t last_wake = xTaskGetTickCount();
    int64_t last_us = esp_timer_get_time();

    while (true) {
        vTaskDelayUntil(&last_wake, (period_ticks > 0) ? period_ticks : 1);
        const int64_t now_us = esp_timer_get_time();
        float dt_s = (float)(now_us - last_us) * 1.0e-6f;
        last_us = now_us;
        /* dt 合理性保护：过小使用标称周期，过大限幅到 50 ms。 */
        if (!(dt_s > 0.0001f)) {
            dt_s = 1.0f / (float)FOC_CONTROL_LOOP_HZ;
        } else if (dt_s > 0.05f) {
            dt_s = 0.05f;
        }

        for (size_t index = 0; index < (size_t)FOC_MOTOR_COUNT; ++index) {
            foc_motor_instance_t* motor = &s_motors[index];
            /* 使用原子读避免看到另一核初始化到一半的实例。 */
            if (!__atomic_load_n(&motor->is_active, __ATOMIC_ACQUIRE)) {
                continue;
            }

            foc_params_t params;
            prv_copy_params(motor, &params);
            prv_control_tick(motor, &params, dt_s);
        }
    }
}

/* 初始化某台电机的 PID 对象，输出限幅初始为默认参数。 */
static esp_err_t prv_init_pids(foc_motor_instance_t* motor) {
    const foc_pid_config_t velocity_config = {
        .kp = motor->params.velocity_kp,
        .ki = motor->params.velocity_ki,
        .kd = motor->params.velocity_kd,
        .output_min = -motor->params.voltage_limit_v,
        .output_max = motor->params.voltage_limit_v,
    };
    const foc_pid_config_t angle_config = {
        .kp = motor->params.angle_kp,
        .ki = motor->params.angle_ki,
        .kd = motor->params.angle_kd,
        .output_min = -motor->params.velocity_limit_rad_s,
        .output_max = motor->params.velocity_limit_rad_s,
    };

    if (!foc_pid_init(&motor->velocity_pid, &velocity_config) || !foc_pid_init(&motor->angle_pid, &angle_config)) {
        APP_LOGE(TAG, "motor=%u pid init failed", (unsigned)motor->motor_id);
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

/* 按硬件配置表初始化某台电机的 PWM 与编码器，失败时回滚本实例资源。 */
static esp_err_t prv_init_hardware(foc_motor_instance_t* motor, const foc_motor_hw_config_t* hw) {
    const foc_pwm_hw_config_t pwm_config = {
        .phase_u_gpio = hw->phase_u_gpio,
        .phase_v_gpio = hw->phase_v_gpio,
        .phase_w_gpio = hw->phase_w_gpio,
        .enable_gpio = hw->enable_gpio,
        .mcpwm_group_id = hw->mcpwm_group_id,
    };
    esp_err_t err = foc_pwm_driver_init(&pwm_config, &motor->pwm);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "motor=%u pwm driver init failed, err=%d", (unsigned)motor->motor_id, (int)err);
        return err;
    }

    const as5600_config_t encoder_config = {
        .sda_gpio = hw->sda_gpio,
        .scl_gpio = hw->scl_gpio,
        .i2c_port = hw->i2c_port,
        .address = hw->encoder_address,
        /* 单电机统一使用配置的 AS5600 I2C 速率。 */
        .speed_hz = (uint32_t)FOC_ENCODER_I2C_SPEED_HZ,
    };
    err = as5600_init(&encoder_config, &motor->encoder);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "motor=%u as5600 init failed, err=%d", (unsigned)motor->motor_id, (int)err);
        foc_pwm_driver_deinit(&motor->pwm);
        return err;
    }

    return ESP_OK;
}

/* 初始化指定编号电机：创建实例互斥锁、PID、PWM、编码器与共享控制任务。 */
esp_err_t foc_motor_init(uint8_t motor_id) {
    foc_motor_instance_t* motor = prv_motor_from_id(motor_id);
    if (motor == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (motor->is_active) {
        return ESP_OK;
    }

    const foc_motor_hw_config_t* hw = &g_foc_motor_hw_configs[motor_id];
    /* 清零实例并设置初始字段，避免残留句柄影响失败回滚。 */
    *motor = (foc_motor_instance_t){0};
    motor->motor_id = motor_id;
    motor->params = s_default_params;
    motor->runtime.state = FOC_STATE_IDLE;
    motor->runtime.mode = FOC_MODE_VELOCITY;
    motor->runtime.direction = 1;
    motor->shared_state = FOC_STATE_IDLE;

    motor->mutex = xSemaphoreCreateMutex();
    if (motor->mutex == NULL) {
        APP_LOGE(TAG, "motor=%u mutex create failed", (unsigned)motor_id);
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = prv_init_pids(motor);
    if (err != ESP_OK) {
        vSemaphoreDelete(motor->mutex);
        motor->mutex = NULL;
        return err;
    }

    err = prv_init_hardware(motor, hw);
    if (err != ESP_OK) {
        vSemaphoreDelete(motor->mutex);
        motor->mutex = NULL;
        return err;
    }

    /* 启动后自动执行上电对齐与方向识别，期间串口仍可查询状态。 */
    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
        motor->command.align = true;
        xSemaphoreGive(motor->mutex);
    }

    /* 共享控制任务只需创建一次，后续电机直接加入处理循环。 */
    if (s_control_task == NULL) {
        const BaseType_t created = xTaskCreate(prv_control_task, "foc_control", FOC_CONTROL_TASK_STACK_BYTES,
                                               NULL, FOC_CONTROL_TASK_PRIORITY, &s_control_task);
        if (created != pdPASS) {
            APP_LOGE(TAG, "motor=%u control task create failed", (unsigned)motor_id);
            as5600_deinit(&motor->encoder);
            foc_pwm_driver_deinit(&motor->pwm);
            vSemaphoreDelete(motor->mutex);
            motor->mutex = NULL;
            s_control_task = NULL;
            return ESP_ERR_NO_MEM;
        }
    }

    /* 释放语义原子写：确保控制任务看到完整初始化的实例。 */
    __atomic_store_n(&motor->is_active, true, __ATOMIC_RELEASE);
    APP_LOGI(TAG, "motor=%u initialized, pole_pairs=%u supply=%.2fV group=%d i2c_port=%d", (unsigned)motor_id,
             (unsigned)motor->params.pole_pairs, (double)motor->params.supply_voltage_v, hw->mcpwm_group_id,
             hw->i2c_port);
    return ESP_OK;
}

/* 取得已初始化电机实例；参数非法或未初始化时返回错误。 */
static esp_err_t prv_get_active_motor(uint8_t motor_id, foc_motor_instance_t** motor) {
    foc_motor_instance_t* candidate = prv_motor_from_id(motor_id);
    if (candidate == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (candidate->mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    *motor = candidate;
    return ESP_OK;
}

/* 校验并写入模式与目标命令。 */
esp_err_t foc_motor_set_mode(uint8_t motor_id, foc_mode_t mode, float target) {
    if ((mode != FOC_MODE_VELOCITY) && (mode != FOC_MODE_POSITION)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!prv_is_finite(target)) {
        return ESP_ERR_INVALID_ARG;
    }

    foc_motor_instance_t* motor = NULL;
    esp_err_t result = prv_get_active_motor(motor_id, &motor);
    if (result != ESP_OK) {
        return result;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    if (motor->shared_state == FOC_STATE_FAULT) {
        result = ESP_ERR_INVALID_STATE;
    } else {
        const float clamped = prv_clamp_target(mode, target, &motor->params);
        motor->command.mode_valid = true;
        motor->command.mode = mode;
        motor->command.target_valid = false;
        motor->command.target = clamped;
    }
    xSemaphoreGive(motor->mutex);
    return result;
}

/* 在运行状态下更新目标值。 */
esp_err_t foc_motor_set_target(uint8_t motor_id, float target) {
    if (!prv_is_finite(target)) {
        return ESP_ERR_INVALID_ARG;
    }

    foc_motor_instance_t* motor = NULL;
    esp_err_t result = prv_get_active_motor(motor_id, &motor);
    if (result != ESP_OK) {
        return result;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    if (motor->shared_state != FOC_STATE_RUNNING) {
        result = ESP_ERR_INVALID_STATE;
    } else {
        motor->command.target_valid = true;
        motor->command.target = target;
    }
    xSemaphoreGive(motor->mutex);
    return result;
}

/* 请求停止指定电机控制。 */
void foc_motor_stop(uint8_t motor_id) {
    foc_motor_instance_t* motor = prv_motor_from_id(motor_id);
    if ((motor == NULL) || (motor->mutex == NULL)) {
        return;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
        motor->command.stop = true;
        xSemaphoreGive(motor->mutex);
    }
}

/* 请求指定电机重新执行上电对齐。 */
void foc_motor_request_align(uint8_t motor_id) {
    foc_motor_instance_t* motor = prv_motor_from_id(motor_id);
    if ((motor == NULL) || (motor->mutex == NULL)) {
        return;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
        motor->command.align = true;
        xSemaphoreGive(motor->mutex);
    }
}

/* 校验 PID 增益是否为有限数。 */
static bool prv_is_valid_gains(foc_pid_gains_t gains) {
    return prv_is_finite(gains.kp) && prv_is_finite(gains.ki) && prv_is_finite(gains.kd);
}

/* 更新速度环 PID 增益。 */
esp_err_t foc_motor_set_velocity_pid(uint8_t motor_id, foc_pid_gains_t gains) {
    if (!prv_is_valid_gains(gains)) {
        return ESP_ERR_INVALID_ARG;
    }

    foc_motor_instance_t* motor = NULL;
    esp_err_t result = prv_get_active_motor(motor_id, &motor);
    if (result != ESP_OK) {
        return result;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    motor->params.velocity_kp = gains.kp;
    motor->params.velocity_ki = gains.ki;
    motor->params.velocity_kd = gains.kd;
    xSemaphoreGive(motor->mutex);
    return ESP_OK;
}

/* 更新位置环 PID 增益。 */
esp_err_t foc_motor_set_angle_pid(uint8_t motor_id, foc_pid_gains_t gains) {
    if (!prv_is_valid_gains(gains)) {
        return ESP_ERR_INVALID_ARG;
    }

    foc_motor_instance_t* motor = NULL;
    esp_err_t result = prv_get_active_motor(motor_id, &motor);
    if (result != ESP_OK) {
        return result;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    motor->params.angle_kp = gains.kp;
    motor->params.angle_ki = gains.ki;
    motor->params.angle_kd = gains.kd;
    xSemaphoreGive(motor->mutex);
    return ESP_OK;
}

/* 更新电压限幅与速度限幅，电压限幅受供电电压一半限制。 */
esp_err_t foc_motor_set_limits(uint8_t motor_id, float voltage_limit_v, float velocity_limit_rad_s) {
    if (!prv_is_finite(voltage_limit_v) || !prv_is_finite(velocity_limit_rad_s)) {
        return ESP_ERR_INVALID_ARG;
    }

    foc_motor_instance_t* motor = NULL;
    esp_err_t result = prv_get_active_motor(motor_id, &motor);
    if (result != ESP_OK) {
        return result;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    const float max_voltage = 0.5f * motor->params.supply_voltage_v;
    if ((voltage_limit_v < s_voltage_limit_min_v) || (voltage_limit_v > max_voltage) ||
        (velocity_limit_rad_s < s_velocity_limit_min_rad_s) ||
        (velocity_limit_rad_s > s_velocity_limit_max_rad_s)) {
        result = ESP_ERR_INVALID_ARG;
    } else {
        motor->params.voltage_limit_v = voltage_limit_v;
        motor->params.velocity_limit_rad_s = velocity_limit_rad_s;
        if (motor->params.align_voltage_v > voltage_limit_v) {
            motor->params.align_voltage_v = voltage_limit_v;
        }
    }
    xSemaphoreGive(motor->mutex);
    return result;
}

/* 更新速度低通滤波时间常数。 */
esp_err_t foc_motor_set_velocity_lpf(uint8_t motor_id, float time_constant_s) {
    if (!prv_is_finite(time_constant_s) || (time_constant_s < 0.0f) || (time_constant_s > s_lpf_tc_max_s)) {
        return ESP_ERR_INVALID_ARG;
    }

    foc_motor_instance_t* motor = NULL;
    esp_err_t result = prv_get_active_motor(motor_id, &motor);
    if (result != ESP_OK) {
        return result;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    motor->params.velocity_lpf_tc_s = time_constant_s;
    xSemaphoreGive(motor->mutex);
    return ESP_OK;
}

/* 更新极对数与供电电压；极对数变化会触发该电机重新对齐。 */
esp_err_t foc_motor_set_motor_config(uint8_t motor_id, uint8_t pole_pairs, float supply_voltage_v) {
    if ((pole_pairs < FOC_POLE_PAIRS_MIN) || (pole_pairs > FOC_POLE_PAIRS_MAX) ||
        !prv_is_finite(supply_voltage_v) || (supply_voltage_v < s_supply_voltage_min_v) ||
        (supply_voltage_v > s_supply_voltage_max_v)) {
        return ESP_ERR_INVALID_ARG;
    }

    foc_motor_instance_t* motor = NULL;
    esp_err_t result = prv_get_active_motor(motor_id, &motor);
    if (result != ESP_OK) {
        return result;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    const bool is_pole_pairs_changed = (pole_pairs != motor->params.pole_pairs);
    motor->params.pole_pairs = pole_pairs;
    motor->params.supply_voltage_v = supply_voltage_v;
    /* 供电变化后重新收敛限幅，防止电压请求超过母线一半。 */
    const float max_voltage = 0.5f * supply_voltage_v;
    if (motor->params.voltage_limit_v > max_voltage) {
        motor->params.voltage_limit_v = max_voltage;
    }
    if (motor->params.align_voltage_v > motor->params.voltage_limit_v) {
        motor->params.align_voltage_v = motor->params.voltage_limit_v;
    }
    if (is_pole_pairs_changed) {
        motor->command.align = true;
    }
    xSemaphoreGive(motor->mutex);
    return ESP_OK;
}

/* 读取指定电机参数快照。 */
void foc_motor_get_params(uint8_t motor_id, foc_params_t* params) {
    if (params == NULL) {
        return;
    }

    foc_motor_instance_t* motor = prv_motor_from_id(motor_id);
    if ((motor == NULL) || (motor->mutex == NULL)) {
        *params = s_default_params;
        return;
    }

    prv_copy_params(motor, params);
}

/* 读取指定电机遥测快照。 */
void foc_motor_get_telemetry(uint8_t motor_id, foc_telemetry_t* telemetry) {
    if (telemetry == NULL) {
        return;
    }

    foc_motor_instance_t* motor = prv_motor_from_id(motor_id);
    if ((motor == NULL) || (motor->mutex == NULL)) {
        *telemetry = (foc_telemetry_t){0};
        return;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
        *telemetry = motor->telemetry;
        xSemaphoreGive(motor->mutex);
    }
}

/* 读取共享 FOC 控制任务的栈高水位，单位字节。 */
uint32_t foc_motor_get_stack_high_water_mark(void) {
    if (s_control_task == NULL) {
        return 0U;
    }

    return (uint32_t)uxTaskGetStackHighWaterMark(s_control_task);
}
