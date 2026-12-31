/**
 * @file foc_motor.c
 * @brief 多路 FOC 控制核心实现：每路独立状态机、上电对齐、轨迹规划与安全保护。
 *
 * 任务划分：
 * - 控制任务以 1 kHz 周期处理已初始化电机：读取 AS5600 与磁状态、
 *   更新多圈角度与自适应速度、运行轨迹规划与 PID、计算 SVPWM 占空比并写入 MCPWM 组。
 * - 串口调试任务通过实例互斥锁访问参数槽与命令槽。
 *
 * 安全行为对齐参考安全版：上电对齐完成后保持停止，必须显式使能；
 * 运行中受心跳超时、反馈超时、磁状态、角度跳变、超速与外部位置扰动保护。
 */

#include "foc_motor.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "app_log.h"
#include "as5600.h"
#include "board_cfg.h"
#include "foc_config.h"
#include "foc_math.h"
#include "foc_motion.h"
#include "foc_pid.h"
#include "foc_pwm_driver.h"

static const char *const TAG = "[foc_motor]";

/* 参数校验边界与保护时间常量。 */
enum {
    FOC_POLE_PAIRS_MIN = 1,
    FOC_POLE_PAIRS_MAX = 64,
    FOC_OVERSPEED_HOLD_US = 50000,          /* 普通超速持续 50 ms 触发保护。 */
    FOC_SEVERE_OVERSPEED_HOLD_US = 5000,    /* 严重超速持续 5 ms 触发保护。 */
    FOC_MAX_ENCODER_SAMPLE_GAP_US = 10000,  /* 运行中编码器采样间隔上限，避免跨半圈后误判方向。 */
    FOC_FEEDBACK_TIMEOUT_US = 50000,        /* 反馈新鲜度上限 50 ms，对齐参考安全版。 */
    FOC_HEARTBEAT_TIMEOUT_US = 1500000,     /* 运行中心跳超时 1500 ms。 */
    FOC_MAGNET_POLL_ENABLED_US = 20000,     /* 使能时磁状态轮询周期 20 ms。 */
    FOC_MAGNET_POLL_IDLE_US = 100000,       /* 空闲时磁状态轮询周期 100 ms。 */
    FOC_MAGNET_MISSING_HOLD_US = 20000,     /* 未检测到磁铁持续 20 ms 后停机。 */
    FOC_SPEED_HISTORY_SIZE = 32,            /* 自适应速度估计历史样本数，约 32 ms 窗口。 */
    FOC_SPEED_MIN_COUNTS = 8,               /* 速度估计至少累计的编码器计数变化。 */
    FOC_SPEED_MIN_WINDOW_US = 2000,         /* 速度估计最小时间窗口 2 ms。 */
    FOC_SPEED_MAX_WINDOW_US = 20000,        /* 速度估计最大时间窗口 20 ms。 */
    FOC_SPEED_MIN_US = 100,                 /* 有效速度估计的最小时间跨度。 */
    FOC_ANGLE_JUMP_MAX_RPM = 12000,         /* 角度跳变合理性检查的最大折算转速。 */
};

/* 停止动作类型：命令停止、可恢复保护故障、需重新对齐的故障。 */
typedef enum foc_stop_kind {
    FOC_STOP_KIND_COMMAND = 0,       /**< 显式停机或心跳超时，保留对齐。 */
    FOC_STOP_KIND_SAFE_FAULT = 1,    /**< 连续采样保护故障，保留对齐便于重新使能。 */
    FOC_STOP_KIND_FAULT_REALIGN = 2, /**< 编码器/对齐异常，清除对齐需重新 ALIGN。 */
} foc_stop_kind_t;

/* 自适应速度估计的历史样本。 */
typedef struct foc_speed_sample {
    int64_t stamp_us;   /**< 采样时间戳，单位 us。 */
    int64_t mech_count; /**< 采样时的多圈机械整数计数。 */
} foc_speed_sample_t;

static const float FOC_TWO_PI = 6.28318530717958647692f;
/* 原始整数计数到机械弧度的双精度比例，每圈固定 4096 个计数。 */
static const double FOC_RAD_PER_COUNT = 6.28318530717958647692 / (double)AS5600_COUNTS_PER_REV;
static const float FOC_SUPPLY_VOLT_MIN_V = 3.0f;
static const float FOC_SUPPLY_VOLT_MAX_V = 60.0f;
static const float FOC_VOLT_LIMIT_MIN_V = 0.1f;
static const float FOC_VEL_LIMIT_MIN_RPM = 1.0f;
static const float FOC_VEL_LIMIT_MAX_RPM = 3000.0f;
static const float FOC_ACCEL_MIN_RPM_S = 1.0f;
static const float FOC_ACCEL_MAX_RPM_S = 30000.0f;
static const float FOC_RAMP_MIN_V_S = 10.0f;
static const float FOC_RAMP_MAX_V_S = 100000.0f;
static const float FOC_LPF_TC_MAX_S = 1.0f;
/* 超速检测独立于用户可调的速度环滤波参数。 */
static const float FOC_PROT_FILTER_TC_S = 0.01f;
static const float FOC_OVERSPEED_MARGIN_RAD_S = 2.0f;
static const float FOC_OVERSPEED_MARGIN_RATIO = 0.1f;
static const float FOC_SEVERE_OVERSPEED_RATIO = 2.0f;
/* 速度超过 200 RPM 时降低速度环增益，与参考实现一致。 */
static const float FOC_HIGH_SPEED_THRESHOLD_RPM = 200.0f;
static const float FOC_HIGH_SPEED_P_SCALE = 2.0f / 3.0f;
static const float FOC_HIGH_SPEED_I_SCALE = 8.0f / 15.0f;
/* 位置模式外部扰动上限 200°。 */
static const double FOC_DISTURBANCE_LIMIT_RAD = 3.490658503988659;
/* 安全保护编译开关，0 时编译为台架旁路版本。 */
static const bool FOC_PROTECTIONS_ENABLED = (FOC_MOTION_PROTECTIONS != 0);

/* 对齐阶段枚举：按官方 SimpleFOC initFOC 流程执行。 */
typedef enum foc_align_phase {
    FOC_ALIGN_PHASE_HOLD = 0,          /**< 固定电角度 0 保持，确认转子被吸附。 */
    FOC_ALIGN_PHASE_SWEEP_FORWARD = 1, /**< 电角度从 0 正向扫到 2π，记录终点 mid 角度。 */
    FOC_ALIGN_PHASE_SWEEP_BACKWARD = 2,/**< 电角度从 2π 反向扫回 0，记录终点 end 角度。 */
    FOC_ALIGN_PHASE_ZERO_HOLD = 3,     /**< 固定电角度 0 保持 700ms 后记录零点。 */
} foc_align_phase_t;

/* 控制任务与串口任务共享、由实例互斥锁保护的命令槽。 */
typedef struct foc_command_slot {
    uint32_t target_token; /**< 与目标同锁写入，禁止普通目标冒领 BLE 样本。 */
    uint32_t end_token;    /**< 非零时本拍优先结束 BLE 运动。 */
    foc_end_action_t end_action;
    bool stop;            /**< 请求停止并回到空闲。 */
    bool align;           /**< 请求重新对齐。 */
    bool mode_valid;      /**< 模式与目标命令有效。 */
    foc_mode_t mode;      /**< 请求的控制模式。 */
    bool target_valid;    /**< 目标更新命令有效。 */
    double target;        /**< 请求的目标值，位置命令保留双精度。 */
    bool enable_valid;    /**< 使能/停机请求有效。 */
    bool enable;          /**< true 请求使能，false 请求停机。 */
    bool heartbeat;       /**< 刷新心跳请求。 */
    bool time_scale_valid;/**< 位置轨迹时间缩放请求有效。 */
    double position_time_scale; /**< 请求的位置轨迹时间缩放系数。 */
} foc_command_slot_t;

/* 仅控制任务访问的内部运行状态。 */
typedef struct foc_runtime {
    foc_state_t state;         /**< 当前控制状态。 */
    foc_mode_t mode;           /**< 当前控制模式。 */
    double target;             /**< 当前目标值。 */
    bool is_aligned;           /**< 对齐零点是否有效。 */
    bool foc_ok;               /**< FOC 初始化与对齐是否有效。 */
    bool sensor_present;       /**< 启动/对齐探测时编码器与磁铁是否就绪。 */
    bool feedback_valid;       /**< 编码器反馈是否有效且未超时。 */
    int8_t direction;          /**< 传感器方向：+1 或 -1。 */
    int64_t zero_mech_count;   /**< 电角度为 0 时的原始机械多圈计数。 */
    int64_t mech_count;        /**< 原始机械多圈整数计数，逐计数累计不丢精度。 */
    uint16_t prev_raw_angle;   /**< 上一次编码器原始计数。 */
    int64_t prev_sample_us;    /**< 上一次有效编码器采样的单调时间，单位 us。 */
    bool has_prev_sample;      /**< 是否已有上一次编码器样本。 */
    double control_angle;      /**< 控制坐标系下的机械角度，单位 rad。 */
    float velocity_filt;       /**< 控制坐标系下滤波后的速度。 */
    float uq_v;                /**< 交轴电压。 */
    float ud_v;                /**< 直轴电压。 */
    bool is_enabled;           /**< 驱动使能状态。 */
    uint32_t i2c_fail_count;   /**< 连续 I2C 读取失败次数。 */
    float protection_speed_rad_s; /**< 独立滤波后的实测速度绝对值。 */
    int64_t overspeed_since_us;   /**< 普通超速开始时间，0 表示未持续超速。 */
    int64_t severe_overspeed_since_us; /**< 严重超速开始时间，0 表示未持续超速。 */
    foc_motion_t motion;       /**< 轨迹规划状态。 */
    double position_time_scale; /**< 位置轨迹时间缩放系数，默认 1.0，供双轴同步使用。 */
    int64_t last_good_sample_us; /**< 最近一次有效采样的时间戳。 */
    uint16_t last_good_raw;    /**< 最近一次有效采样的原始计数。 */
    bool has_last_good_raw;    /**< 是否存在最近一次有效原始计数。 */
    uint32_t sample_count;     /**< 有效采样累计次数。 */
    uint32_t read_failures;    /**< 编码器读取失败累计次数。 */
    uint32_t fault_stops;      /**< 运行中保护停机累计次数。 */
    uint8_t magnet_status;     /**< 最近一次 AS5600 状态寄存器值。 */
    bool magnet_valid;         /**< 磁状态是否有效且检测到磁铁。 */
    uint32_t magnet_read_failures; /**< 磁状态读取失败累计次数。 */
    int64_t magnet_good_us;    /**< 最近一次磁状态有效时间。 */
    int64_t magnet_bad_since_us; /**< 未检测到磁铁开始时间。 */
    int64_t last_magnet_poll_us; /**< 最近一次磁状态轮询时间。 */
    int64_t last_heartbeat_us; /**< 最近一次心跳刷新时间。 */
    char stop_reason[FOC_STOP_REASON_MAX_BYTES]; /**< 最近一次停止或故障原因。 */
    foc_speed_sample_t speed_history[FOC_SPEED_HISTORY_SIZE]; /**< 自适应速度估计历史。 */
    size_t speed_history_head; /**< 历史环形缓冲写位置。 */
    size_t speed_history_count; /**< 历史有效样本数。 */
    bool applied_valid;        /**< 在线参数快照是否已初始化。 */
    float applied_velocity_kp; /**< 已应用速度环 Kp。 */
    float applied_velocity_ki; /**< 已应用速度环 Ki。 */
    float applied_velocity_kd; /**< 已应用速度环 Kd。 */
    float applied_angle_kp;    /**< 已应用位置环 Kp。 */
    float applied_angle_ki;    /**< 已应用位置环 Ki。 */
    float applied_angle_kd;    /**< 已应用位置环 Kd。 */
    float applied_voltage_limit_v; /**< 已应用电压限幅。 */
    float applied_velocity_limit_rpm; /**< 已应用速度限幅，单位 RPM。 */
    float applied_velocity_ramp_v_s; /**< 已应用电压输出斜坡。 */
    uint32_t ble_consumed; /**< 控制任务实际消费的最后一个内部序号。 */
    uint32_t pending_end;  /**< 等待本拍实测后再建立保持。 */
    foc_end_action_t end_action;
} foc_runtime_t;

/* 暂存的目标命令：模式与目标值。 */
typedef struct foc_mode_target {
    foc_mode_t mode; /**< 请求的控制模式。 */
    double target;   /**< 请求的目标值：速度模式为 RPM，位置模式为 rad。 */
} foc_mode_target_t;

/* 对齐完成前收到的模式命令，暂存到对齐结束后执行。 */
typedef struct foc_deferred_command {
    bool valid;         /**< 是否存在暂存命令。 */
    foc_mode_t mode;    /**< 暂存的模式。 */
    double target;      /**< 暂存的目标值。 */
} foc_deferred_command_t;

/* 对齐运行变量。 */
typedef struct foc_align_runtime {
    foc_align_phase_t phase; /**< 当前对齐阶段。 */
    uint32_t tick;           /**< 当前阶段已运行周期数。 */
    int64_t mid_count;       /**< 正向扫描结束时的机械整数计数。 */
    int64_t end_count;       /**< 反向扫描结束时的机械整数计数。 */
} foc_align_runtime_t;

/* 单台电机的完整运行实例，所有共享字段由该实例互斥锁保护。 */
typedef struct foc_motor_instance {
    uint8_t motor_id;                      /**< 电机编号 0~FOC_MOTOR_COUNT-1。 */
    foc_pwm_driver_t pwm;                  /**< 该电机的 PWM 驱动实例。 */
    as5600_t encoder;                      /**< 该电机的编码器实例。 */
    SemaphoreHandle_t mutex;               /**< 参数与遥测共享锁。 */
    foc_params_t params;                   /**< 当前控制参数。 */
    foc_command_slot_t command;            /**< 命令槽。 */
    foc_telemetry_t telemetry;             /**< 遥测快照。 */
    foc_state_t shared_state;              /**< 共享状态快照。 */
    foc_mode_t shared_mode;                /**< 共享控制模式快照。 */
    foc_runtime_t runtime;                 /**< 控制任务私有运行状态。 */
    foc_deferred_command_t deferred;       /**< 暂存命令。 */
    foc_align_runtime_t align;             /**< 对齐运行变量。 */
    foc_pid_t velocity_pid;                /**< 速度环 PID 对象。 */
    foc_pid_t angle_pid;                   /**< 位置环 PID 对象。 */
    bool is_active;                        /**< 实例是否已初始化并可被控制任务处理。 */
} foc_motor_instance_t;

/* 默认参数初始化，集中引用 foc_config.h 中的默认宏。 */
static const foc_params_t DEFAULT_PARAMS = {
    .pole_pairs = (uint8_t)FOC_DEFAULT_POLE_PAIRS,
    .supply_voltage_v = FOC_DEFAULT_SUPPLY_VOLTAGE_V,
    .voltage_limit_v = FOC_DEFAULT_VOLTAGE_LIMIT_V,
    .velocity_limit_rpm = FOC_DEFAULT_VELOCITY_LIMIT_RPM,
    .acceleration_rpm_s = FOC_DEFAULT_ACCELERATION_RPM_S,
    .velocity_ramp_v_s = FOC_DEFAULT_VELOCITY_RAMP_V_S,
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
static foc_motor_instance_t motors_[FOC_MOTOR_COUNT];
static TaskHandle_t control_task_;

/* 根据电机编号获取实例；编号非法时返回 NULL。 */
static foc_motor_instance_t* prv_motor_from_id(uint8_t motor_id) {
    if (motor_id >= (uint8_t)FOC_MOTOR_COUNT) {
        return NULL;
    }

    return &motors_[motor_id];
}

/* 判断数值是否为有限浮点数。 */
static bool prv_is_finite(float value) {
    return isfinite(value);
}

/* 判断数值是否为有限双精度浮点数。 */
static bool prv_is_finite_double(double value) {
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
static double prv_clamp_target(foc_mode_t mode, double target, const foc_params_t* params) {
    if (mode == FOC_MODE_VELOCITY) {
        /* 速度目标对外单位为 RPM，先在双精度域限幅。 */
        const double limit = (double)params->velocity_limit_rpm;
        if (target > limit) {
            return limit;
        }
        if (target < -limit) {
            return -limit;
        }
    }

    return target;
}

/* 对齐后由整数计数差计算控制坐标，未经对齐时保持原始机械坐标。 */
static void prv_update_control_angle(foc_motor_instance_t* motor) {
    const int64_t count = motor->runtime.is_aligned ?
        (motor->runtime.mech_count - motor->runtime.zero_mech_count) * (int64_t)motor->runtime.direction :
        motor->runtime.mech_count;
    motor->runtime.control_angle = (double)count * FOC_RAD_PER_COUNT;
}

/* 记录最近一次停止或故障原因，供遥测与诊断输出。 */
static void prv_set_stop_reason(foc_motor_instance_t* motor, const char* reason) {
    (void)snprintf(motor->runtime.stop_reason, sizeof(motor->runtime.stop_reason), "%s",
                   (reason != NULL) ? reason : "");
}

/* 停止、故障及重新对齐时清除保护历史，防止旧计时影响下一次运动。 */
static void prv_reset_speed_protection(foc_motor_instance_t* motor) {
    motor->runtime.protection_speed_rad_s = 0.0f;
    motor->runtime.overspeed_since_us = 0;
    motor->runtime.severe_overspeed_since_us = 0;
}

/* 清空自适应速度估计历史，重新建立窗口基准。 */
static void prv_reset_speed_history(foc_motor_instance_t* motor) {
    motor->runtime.speed_history_head = 0U;
    motor->runtime.speed_history_count = 0U;
}

/* 向速度历史追加当前采样，环形覆盖最旧样本。 */
static void prv_push_speed_sample(foc_motor_instance_t* motor, int64_t now_us) {
    foc_runtime_t* runtime = &motor->runtime;
    runtime->speed_history[runtime->speed_history_head].stamp_us = now_us;
    runtime->speed_history[runtime->speed_history_head].mech_count = runtime->mech_count;
    runtime->speed_history_head = (runtime->speed_history_head + 1U) % (size_t)FOC_SPEED_HISTORY_SIZE;
    if (runtime->speed_history_count < (size_t)FOC_SPEED_HISTORY_SIZE) {
        ++runtime->speed_history_count;
    }
}

/* 按自适应时间/计数窗口估算原始机械角速度，无运动时精确返回 0。 */
static float prv_estimate_velocity(foc_motor_instance_t* motor) {
    const foc_runtime_t* runtime = &motor->runtime;
    if (runtime->speed_history_count < 2U) {
        return 0.0f;
    }

    const size_t newest_index = (runtime->speed_history_head + (size_t)FOC_SPEED_HISTORY_SIZE - 1U) %
                                (size_t)FOC_SPEED_HISTORY_SIZE;
    const foc_speed_sample_t* newest = &runtime->speed_history[newest_index];
    const foc_speed_sample_t* oldest = newest;
    for (size_t back = 1U; back < runtime->speed_history_count; ++back) {
        const size_t index = (newest_index + (size_t)FOC_SPEED_HISTORY_SIZE - back) %
                             (size_t)FOC_SPEED_HISTORY_SIZE;
        const foc_speed_sample_t* candidate = &runtime->speed_history[index];
        oldest = candidate;
        const int64_t age_us = newest->stamp_us - candidate->stamp_us;
        const int64_t count_delta = llabs(newest->mech_count - candidate->mech_count);
        if ((count_delta >= (int64_t)FOC_SPEED_MIN_COUNTS) && (age_us >= (int64_t)FOC_SPEED_MIN_WINDOW_US)) {
            break;
        }
        if (age_us >= (int64_t)FOC_SPEED_MAX_WINDOW_US) {
            break;
        }
    }
    if (oldest == newest) {
        const size_t previous_index = (newest_index + (size_t)FOC_SPEED_HISTORY_SIZE - 1U) %
                                      (size_t)FOC_SPEED_HISTORY_SIZE;
        oldest = &runtime->speed_history[previous_index];
    }

    const int64_t span_us = newest->stamp_us - oldest->stamp_us;
    if (span_us < (int64_t)FOC_SPEED_MIN_US) {
        return 0.0f;
    }
    const double delta_rad = (double)(newest->mech_count - oldest->mech_count) * FOC_RAD_PER_COUNT;
    return (float)((delta_rad * (double)runtime->direction) / ((double)span_us * 1.0e-6));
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

/* 先关闭使能再设置零矢量，避免 PWM 更新异常或日志延迟影响保护关断。 */
static void prv_output_safe_state(foc_motor_instance_t* motor) {
    const foc_pwm_duty_t zero_duty = {.u = 0.5f, .v = 0.5f, .w = 0.5f};
    foc_pwm_driver_set_enable(&motor->pwm, false);
    (void)foc_pwm_driver_set_duty(&motor->pwm, &zero_duty);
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

/* 在互斥锁保护下刷新遥测快照，供串口与网页显示。 */
static void prv_publish_telemetry(foc_motor_instance_t* motor) {
    const int64_t now_us = esp_timer_get_time();
    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) != pdTRUE) {
        return;
    }

    motor->telemetry.ble_consumed = motor->runtime.ble_consumed;
    motor->telemetry.timestamp_ms = (uint32_t)(now_us / 1000LL);
    motor->telemetry.mode = motor->runtime.mode;
    motor->telemetry.state = motor->runtime.state;
    motor->telemetry.angle_rad = motor->runtime.control_angle;
    /* 遥测速度按 RPM 输出，内部控制与轨迹仍使用 rad/s。 */
    motor->telemetry.velocity_rpm = motor->runtime.velocity_filt * FOC_RAD_S_TO_RPM;
    motor->telemetry.target = motor->runtime.target;
    motor->telemetry.uq_v = motor->runtime.uq_v;
    motor->telemetry.ud_v = motor->runtime.ud_v;
    motor->telemetry.is_enabled = motor->runtime.is_enabled;
    motor->telemetry.foc_ok = motor->runtime.foc_ok;
    motor->telemetry.feedback_valid = motor->runtime.feedback_valid;
    motor->telemetry.aligned = motor->runtime.is_aligned;
    motor->telemetry.sensor_present = motor->runtime.sensor_present;
    motor->telemetry.magnet_status = motor->runtime.magnet_status;
    motor->telemetry.sensor_direction = motor->runtime.direction;
    motor->telemetry.sample_count = motor->runtime.sample_count;
    motor->telemetry.read_failures = motor->runtime.read_failures;
    motor->telemetry.last_sample_age_ms = (motor->runtime.last_good_sample_us > 0) ?
        (uint32_t)((now_us - motor->runtime.last_good_sample_us) / 1000LL) : 0U;
    motor->telemetry.fault_stops = motor->runtime.fault_stops;
    motor->telemetry.trajectory_rad = motor->runtime.motion.trajectory_rad;
    if (motor->runtime.mode == FOC_MODE_POSITION) {
        motor->telemetry.tracking_error_rad =
            (float)(motor->runtime.motion.target_rad - motor->runtime.control_angle);
    } else {
        motor->telemetry.tracking_error_rad = 0.0f;
    }
    (void)snprintf(motor->telemetry.stop_reason, sizeof(motor->telemetry.stop_reason), "%s",
                   motor->runtime.stop_reason);
    motor->shared_mode = motor->runtime.mode;
    xSemaphoreGive(motor->mutex);
}

/* 统一停止入口：关闭输出、复位轨迹并按停止类型更新状态与统计。 */
static void prv_stop_with_reason(foc_motor_instance_t* motor, const char* reason, foc_stop_kind_t kind) {
    const bool was_running = (motor->runtime.state == FOC_STATE_RUNNING) && motor->runtime.is_enabled;
    const bool is_fault = (kind != FOC_STOP_KIND_COMMAND);
    if (kind == FOC_STOP_KIND_FAULT_REALIGN) {
        motor->runtime.is_aligned = false;
        motor->runtime.foc_ok = false;
        motor->runtime.has_prev_sample = false;
        motor->runtime.has_last_good_raw = false;
    }

    (void)foc_pid_reset(&motor->velocity_pid);
    (void)foc_pid_reset(&motor->angle_pid);
    motor->runtime.uq_v = 0.0f;
    motor->runtime.ud_v = 0.0f;
    motor->deferred.valid = false;
    prv_reset_speed_protection(motor);
    prv_reset_speed_history(motor);
    foc_motion_reset(&motor->runtime.motion, motor->runtime.control_angle);
    /* 停止或故障后清除协同时间缩放，后续运动恢复单轴默认轨迹速度。 */
    motor->runtime.position_time_scale = FOC_MOTION_TIME_SCALE_MAX;
    prv_output_safe_state(motor);
    prv_set_stop_reason(motor, reason);

    if (is_fault) {
        if (was_running) {
            ++motor->runtime.fault_stops;
        }
        prv_set_state(motor, FOC_STATE_FAULT);
        APP_LOGE(TAG, "motor=%u fault reason=%s", (unsigned)motor->motor_id, motor->runtime.stop_reason);
    } else {
        prv_set_state(motor, FOC_STATE_IDLE);
        APP_LOGI(TAG, "motor=%u stopped reason=%s state=idle", (unsigned)motor->motor_id,
                 motor->runtime.stop_reason);
    }
}

/* 进入需要重新对齐的故障状态。 */
static void prv_enter_fault(foc_motor_instance_t* motor, const char* reason) {
    prv_stop_with_reason(motor, reason, FOC_STOP_KIND_FAULT_REALIGN);
}

/* 探测编码器原始角度与磁状态，确认磁铁就位后建立反馈新鲜度基线。 */
static bool prv_probe_sensor(foc_motor_instance_t* motor) {
    const int64_t now_us = esp_timer_get_time();
    uint16_t raw_angle = 0U;
    if (as5600_read_raw_angle(&motor->encoder, &raw_angle) != ESP_OK) {
        ++motor->runtime.read_failures;
        motor->runtime.sensor_present = false;
        motor->runtime.feedback_valid = false;
        APP_LOGE(TAG, "motor=%u encoder probe failed at startup", (unsigned)motor->motor_id);
        return false;
    }

    uint8_t status = 0xFFU;
    if (as5600_read_status(&motor->encoder, &status) != ESP_OK) {
        ++motor->runtime.magnet_read_failures;
        motor->runtime.sensor_present = false;
        motor->runtime.feedback_valid = false;
        APP_LOGE(TAG, "motor=%u magnet status probe failed", (unsigned)motor->motor_id);
        return false;
    }

    motor->runtime.magnet_status = status;
    if ((status == 0xFFU) || ((status & 0xC0U) != 0U) || ((status & 0x20U) == 0U)) {
        motor->runtime.sensor_present = false;
        motor->runtime.magnet_valid = false;
        motor->runtime.feedback_valid = false;
        APP_LOGE(TAG, "motor=%u magnet not ready status=0x%02X", (unsigned)motor->motor_id, (unsigned)status);
        return false;
    }

    motor->runtime.sensor_present = true;
    motor->runtime.magnet_valid = true;
    motor->runtime.magnet_good_us = now_us;
    motor->runtime.magnet_bad_since_us = 0;
    motor->runtime.last_magnet_poll_us = now_us;
    motor->runtime.feedback_valid = true;
    motor->runtime.last_good_sample_us = now_us;
    APP_LOGI(TAG, "motor=%u sensor probe ok status=0x%02X raw=%u", (unsigned)motor->motor_id,
             (unsigned)status, (unsigned)raw_angle);
    return true;
}

/* 周期读取 AS5600 磁状态，使能期间发现异常时触发保护停机。 */
static void prv_update_magnet(foc_motor_instance_t* motor, int64_t now_us) {
    if (!motor->runtime.sensor_present) {
        return;
    }

    const bool enabled = motor->runtime.is_enabled &&
        ((motor->runtime.state == FOC_STATE_RUNNING) || (motor->runtime.state == FOC_STATE_ALIGNING));
    const int64_t period_us = enabled ? (int64_t)FOC_MAGNET_POLL_ENABLED_US : (int64_t)FOC_MAGNET_POLL_IDLE_US;
    if ((now_us - motor->runtime.last_magnet_poll_us) < period_us) {
        return;
    }
    motor->runtime.last_magnet_poll_us = now_us;

    uint8_t status = 0xFFU;
    if (as5600_read_status(&motor->encoder, &status) != ESP_OK) {
        ++motor->runtime.magnet_read_failures;
        motor->runtime.magnet_valid = false;
        if (FOC_PROTECTIONS_ENABLED && enabled) {
            prv_stop_with_reason(motor, "fault: status read failed", FOC_STOP_KIND_SAFE_FAULT);
        }
        return;
    }

    motor->runtime.magnet_status = status;
    if ((status == 0xFFU) || ((status & 0xC0U) != 0U)) {
        motor->runtime.magnet_valid = false;
        if (FOC_PROTECTIONS_ENABLED && enabled) {
            prv_stop_with_reason(motor, "fault: invalid magnet bits", FOC_STOP_KIND_SAFE_FAULT);
        }
        APP_LOGW(TAG, "motor=%u invalid magnet status=0x%02X", (unsigned)motor->motor_id, (unsigned)status);
        return;
    }

    if ((status & 0x20U) == 0U) {
        motor->runtime.magnet_valid = false;
        if (motor->runtime.magnet_bad_since_us == 0) {
            motor->runtime.magnet_bad_since_us = now_us;
        }
        if (FOC_PROTECTIONS_ENABLED && enabled &&
            ((now_us - motor->runtime.magnet_bad_since_us) >= (int64_t)FOC_MAGNET_MISSING_HOLD_US)) {
            prv_stop_with_reason(motor, "fault: magnet not detected", FOC_STOP_KIND_SAFE_FAULT);
        }
        return;
    }

    motor->runtime.magnet_valid = true;
    motor->runtime.magnet_good_us = now_us;
    motor->runtime.magnet_bad_since_us = 0;
}

/* 将参数中的 PID 增益、输出限幅与斜坡同步到本实例 PID，并在运行中参数变化时复位速度积分。 */
static void prv_sync_pid_config(foc_motor_instance_t* motor, const foc_params_t* params) {
    foc_runtime_t* runtime = &motor->runtime;
    const bool is_changed = runtime->applied_valid &&
        ((params->velocity_kp != runtime->applied_velocity_kp) ||
         (params->velocity_ki != runtime->applied_velocity_ki) ||
         (params->velocity_kd != runtime->applied_velocity_kd) ||
         (params->angle_kp != runtime->applied_angle_kp) ||
         (params->angle_ki != runtime->applied_angle_ki) ||
         (params->angle_kd != runtime->applied_angle_kd) ||
         (params->voltage_limit_v != runtime->applied_voltage_limit_v) ||
         (params->velocity_limit_rpm != runtime->applied_velocity_limit_rpm) ||
         (params->velocity_ramp_v_s != runtime->applied_velocity_ramp_v_s));
    if (is_changed && (runtime->state == FOC_STATE_RUNNING)) {
        /* 在线修改增益、限幅或斜坡时只清速度环积分与斜坡历史，保持轨迹不变。 */
        (void)foc_pid_reset(&motor->velocity_pid);
        APP_LOGI(TAG, "motor=%u control config updated, velocity pid reset", (unsigned)motor->motor_id);
    }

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
    (void)foc_pid_set_output_ramp(&motor->velocity_pid, params->velocity_ramp_v_s);
    /* 位置环输出是速度参考，内部限幅换算为 rad/s。 */
    const float velocity_limit_rad_s = params->velocity_limit_rpm * FOC_RPM_TO_RAD_S;
    (void)foc_pid_set_gains(&motor->angle_pid, angle_gains);
    (void)foc_pid_set_output_limits(&motor->angle_pid, -velocity_limit_rad_s, velocity_limit_rad_s);
    (void)foc_pid_set_output_ramp(&motor->angle_pid, 0.0f);

    runtime->applied_valid = true;
    runtime->applied_velocity_kp = params->velocity_kp;
    runtime->applied_velocity_ki = params->velocity_ki;
    runtime->applied_velocity_kd = params->velocity_kd;
    runtime->applied_angle_kp = params->angle_kp;
    runtime->applied_angle_ki = params->angle_ki;
    runtime->applied_angle_kd = params->angle_kd;
    runtime->applied_voltage_limit_v = params->voltage_limit_v;
    runtime->applied_velocity_limit_rpm = params->velocity_limit_rpm;
    runtime->applied_velocity_ramp_v_s = params->velocity_ramp_v_s;
}

/* 停止状态下配置模式与目标，不使能驱动。 */
static void prv_configure_mode_stopped(foc_motor_instance_t* motor, const foc_params_t* params,
                                       const foc_mode_target_t* mode_target) {
    (void)foc_pid_reset(&motor->velocity_pid);
    (void)foc_pid_reset(&motor->angle_pid);
    motor->runtime.velocity_filt = 0.0f;
    motor->runtime.mode = mode_target->mode;
    motor->runtime.target = prv_clamp_target(mode_target->mode, mode_target->target, params);
    foc_motion_reset(&motor->runtime.motion, motor->runtime.control_angle);
    /* 重新配置模式时恢复默认时间缩放，协调运动随后会单独下发目标缩放系数。 */
    motor->runtime.position_time_scale = FOC_MOTION_TIME_SCALE_MAX;
    if (motor->runtime.mode == FOC_MODE_POSITION) {
        foc_motion_configure_position(&motor->runtime.motion, motor->runtime.control_angle,
                                      motor->runtime.target);
    }
    APP_LOGI(TAG, "motor=%u mode=%s target=%.3f configured, waiting enable", (unsigned)motor->motor_id,
             (mode_target->mode == FOC_MODE_VELOCITY) ? "velocity" : "position",
             (double)motor->runtime.target);
}

/* 运行状态下更新目标，保持当前轨迹连续。 */
static void prv_apply_live_target(foc_motor_instance_t* motor, const foc_params_t* params,
                                  const foc_mode_target_t* mode_target) {
    motor->runtime.target = prv_clamp_target(motor->runtime.mode, mode_target->target, params);
    /* 在线独立目标更新不使用双轴同步缩放，恢复默认时间缩放。 */
    motor->runtime.position_time_scale = FOC_MOTION_TIME_SCALE_MAX;
    if (motor->runtime.mode == FOC_MODE_POSITION) {
        foc_motion_configure_position(&motor->runtime.motion, motor->runtime.control_angle,
                                      motor->runtime.target);
    }
    /* 支架轨迹/伺服以 100 Hz 连续刷新在线目标，降为调试级别避免日志洪泛。 */
    APP_LOGD(TAG, "motor=%u target updated to %.3f", (unsigned)motor->motor_id,
             (double)motor->runtime.target);
}

/* 使能前检查对齐、反馈与磁状态是否满足安全条件。 */
static bool prv_can_enable(const foc_motor_instance_t* motor, int64_t now_us, const char** reason) {
    const foc_runtime_t* runtime = &motor->runtime;
    if (!runtime->is_aligned || !runtime->foc_ok || !runtime->sensor_present) {
        *reason = "blocked: not aligned";
        return false;
    }
    if (!runtime->feedback_valid ||
        ((now_us - runtime->last_good_sample_us) > (int64_t)FOC_FEEDBACK_TIMEOUT_US)) {
        *reason = "blocked: feedback not ready";
        return false;
    }
    if (!runtime->magnet_valid || (runtime->magnet_status == 0xFFU) ||
        ((runtime->magnet_status & 0xC0U) != 0U) || ((runtime->magnet_status & 0x20U) == 0U) ||
        ((now_us - runtime->magnet_good_us) > (int64_t)FOC_FEEDBACK_TIMEOUT_US)) {
        *reason = "blocked: magnet not ready";
        return false;
    }
    return true;
}

/* 执行使能：重新播种轨迹、复位 PID 并进入闭环运行。 */
static bool prv_try_enable(foc_motor_instance_t* motor, const foc_params_t* params, int64_t now_us) {
    const char* reason = "blocked: enable rejected";
    if (!prv_can_enable(motor, now_us, &reason)) {
        prv_set_stop_reason(motor, reason);
        APP_LOGW(TAG, "motor=%u enable failed reason=%s", (unsigned)motor->motor_id, reason);
        return false;
    }

    (void)foc_pid_reset(&motor->velocity_pid);
    (void)foc_pid_reset(&motor->angle_pid);
    prv_sync_pid_config(motor, params);
    prv_reset_speed_protection(motor);
    foc_motion_reset(&motor->runtime.motion, motor->runtime.control_angle);
    if (motor->runtime.mode == FOC_MODE_POSITION) {
        foc_motion_configure_position(&motor->runtime.motion, motor->runtime.control_angle,
                                      motor->runtime.target);
    }
    motor->runtime.uq_v = 0.0f;
    motor->runtime.ud_v = 0.0f;
    prv_enable_zero_vector(motor);
    motor->runtime.last_heartbeat_us = now_us;
    prv_set_stop_reason(motor, "ok");
    prv_set_state(motor, FOC_STATE_RUNNING);
    APP_LOGI(TAG, "motor=%u enabled mode=%s target=%.3f", (unsigned)motor->motor_id,
             (motor->runtime.mode == FOC_MODE_VELOCITY) ? "velocity" : "position",
             (double)motor->runtime.target);
    return true;
}

/* 进入对齐流程：先确认传感器与磁铁就绪，再清零状态并开启驱动。 */
static void prv_start_alignment(foc_motor_instance_t* motor, const foc_params_t* params) {
    /* 先关闭输出，避免探测编码器期间继续保持上一次闭环电压。 */
    prv_output_safe_state(motor);
    if (!prv_probe_sensor(motor)) {
        prv_stop_with_reason(motor, "fault: sensor not ready", FOC_STOP_KIND_FAULT_REALIGN);
        return;
    }

    motor->runtime.is_aligned = false;
    motor->runtime.foc_ok = false;
    motor->runtime.direction = 1;
    motor->runtime.uq_v = 0.0f;
    motor->runtime.ud_v = 0.0f;
    motor->runtime.velocity_filt = 0.0f;
    motor->runtime.i2c_fail_count = 0U;
    motor->runtime.has_prev_sample = false;
    motor->runtime.has_last_good_raw = false;
    /* 对齐会重建零点与轨迹，清除协同时间缩放。 */
    motor->runtime.position_time_scale = FOC_MOTION_TIME_SCALE_MAX;
    motor->deferred.valid = false;
    motor->align.phase = FOC_ALIGN_PHASE_HOLD;
    motor->align.tick = 0U;
    motor->align.mid_count = 0;
    motor->align.end_count = 0;
    prv_reset_speed_protection(motor);
    prv_reset_speed_history(motor);
    foc_motion_reset(&motor->runtime.motion, motor->runtime.control_angle);
    (void)foc_pid_reset(&motor->velocity_pid);
    (void)foc_pid_reset(&motor->angle_pid);
    prv_enable_zero_vector(motor);
    prv_set_stop_reason(motor, "aligning");
    prv_set_state(motor, FOC_STATE_ALIGNING);
    APP_LOGI(TAG, "motor=%u alignment started, align_voltage=%.2fV hold=%dms sweep=%dms zero_hold=%dms",
             (unsigned)motor->motor_id, (double)params->align_voltage_v, FOC_ALIGN_HOLD_MS, FOC_ALIGN_SWEEP_MS,
             FOC_ALIGN_ZERO_HOLD_MS);
}

/* 消费串口任务写入的命令槽，按停止、对齐、模式配置、目标更新、使能顺序处理。 */
static void prv_handle_commands(foc_motor_instance_t* motor, const foc_params_t* params) {
    foc_command_slot_t command = {0};
    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
        command = motor->command;
        motor->command.end_token = 0U;
        motor->command.target_token = 0U;
        motor->command.stop = false;
        motor->command.align = false;
        motor->command.mode_valid = false;
        motor->command.target_valid = false;
        motor->command.enable_valid = false;
        motor->command.heartbeat = false;
        motor->command.time_scale_valid = false;
        xSemaphoreGive(motor->mutex);
    }

    const int64_t now_us = esp_timer_get_time();
    if (command.heartbeat && motor->runtime.is_enabled) {
        motor->runtime.last_heartbeat_us = now_us;
    }

    /* 先锁住收尾动作。本拍不再应用任何旧目标、对齐或使能。 */
    if (command.end_token != 0U) {
        motor->runtime.pending_end = command.end_token;
        motor->runtime.end_action = command.end_action;
        if (command.stop || (command.enable_valid && !command.enable)) {
            motor->runtime.end_action = FOC_END_DISABLE;
        }
        motor->deferred.valid = false;
        return;
    }

    if (command.stop) {
        prv_stop_with_reason(motor, "stopped by command", FOC_STOP_KIND_COMMAND);
        return;
    }

    if (command.align) {
        prv_start_alignment(motor, params);
        return;
    }

    if (command.enable_valid && !command.enable) {
        if ((motor->runtime.state == FOC_STATE_RUNNING) ||
            (motor->runtime.state == FOC_STATE_ALIGNING)) {
            prv_stop_with_reason(motor, "disabled by command", FOC_STOP_KIND_COMMAND);
        }
    }

    if (command.mode_valid) {
        const foc_mode_target_t mode_target = {.mode = command.mode, .target = command.target};
        if (motor->runtime.state == FOC_STATE_RUNNING) {
            if (command.mode != motor->runtime.mode) {
                APP_LOGW(TAG, "motor=%u mode change rejected while running, stop first",
                         (unsigned)motor->motor_id);
            } else {
                prv_apply_live_target(motor, params, &mode_target);
            }
        } else if (motor->runtime.state == FOC_STATE_ALIGNING) {
            motor->deferred.valid = true;
            motor->deferred.mode = command.mode;
            motor->deferred.target = command.target;
        } else {
            prv_configure_mode_stopped(motor, params, &mode_target);
        }
    }

    if (command.target_valid && !command.mode_valid) {
        if (motor->runtime.state == FOC_STATE_RUNNING) {
            const foc_mode_target_t target_command = {.mode = motor->runtime.mode, .target = command.target};
            prv_apply_live_target(motor, params, &target_command);
            motor->runtime.ble_consumed = command.target_token;
        } else {
            APP_LOGW(TAG, "motor=%u target command ignored, state=%d", (unsigned)motor->motor_id,
                     (int)motor->runtime.state);
        }
    }

    if (command.time_scale_valid) {
        /* 时间缩放在模式配置之后、使能之前生效，确保使能时保留协调运动系数。 */
        motor->runtime.position_time_scale = command.position_time_scale;
        APP_LOGD(TAG, "motor=%u position time scale updated to %.4f", (unsigned)motor->motor_id,
                 motor->runtime.position_time_scale);
    }

    if (command.enable_valid && command.enable) {
        if (motor->runtime.state == FOC_STATE_RUNNING) {
            motor->runtime.last_heartbeat_us = now_us;
        } else if (motor->runtime.state == FOC_STATE_ALIGNING) {
            prv_set_stop_reason(motor, "blocked: aligning");
            APP_LOGW(TAG, "motor=%u enable ignored during alignment", (unsigned)motor->motor_id);
        } else if (motor->runtime.state == FOC_STATE_FAULT) {
            /* 命令入队之后发生保护时，旧使能不得跨过故障。 */
            APP_LOGW(TAG, "motor=%u pending enable discarded on fault", (unsigned)motor->motor_id);
        } else {
            /* 使能前强制刷新一次磁状态，确保预检查使用的是最新读数。 */
            motor->runtime.last_magnet_poll_us = 0;
            prv_update_magnet(motor, now_us);
            (void)prv_try_enable(motor, params, now_us);
        }
    }
}

/* 检测实际超速的持续时间，保护判断先于闭环或对齐的下一次电压输出。 */
static bool prv_check_overspeed(foc_motor_instance_t* motor, const foc_params_t* params, int64_t now_us) {
    const float speed = motor->runtime.protection_speed_rad_s;
    const float limit_rad_s = params->velocity_limit_rpm * FOC_RPM_TO_RAD_S;
    const float threshold = limit_rad_s +
        fmaxf(FOC_OVERSPEED_MARGIN_RAD_S, limit_rad_s * FOC_OVERSPEED_MARGIN_RATIO);
    const float severe_threshold = threshold * FOC_SEVERE_OVERSPEED_RATIO;

    if (speed > threshold) {
        if (motor->runtime.overspeed_since_us == 0) {
            motor->runtime.overspeed_since_us = now_us;
        }
    } else {
        motor->runtime.overspeed_since_us = 0;
    }
    if (speed > severe_threshold) {
        if (motor->runtime.severe_overspeed_since_us == 0) {
            motor->runtime.severe_overspeed_since_us = now_us;
        }
    } else {
        motor->runtime.severe_overspeed_since_us = 0;
    }

    const bool severe = (motor->runtime.severe_overspeed_since_us != 0) &&
        ((now_us - motor->runtime.severe_overspeed_since_us) >= FOC_SEVERE_OVERSPEED_HOLD_US);
    const bool overspeed = (motor->runtime.overspeed_since_us != 0) &&
        ((now_us - motor->runtime.overspeed_since_us) >= FOC_OVERSPEED_HOLD_US);
    if (!severe && !overspeed) {
        return true;
    }

    const int64_t duration_us = now_us -
        (severe ? motor->runtime.severe_overspeed_since_us : motor->runtime.overspeed_since_us);
    const float feedback_speed = motor->runtime.velocity_filt;
    const double target = motor->runtime.target;
    /* 先立即关闭驱动，再记录触发保护时的实测值。 */
    prv_stop_with_reason(motor, "fault: speed exceeds limit", FOC_STOP_KIND_SAFE_FAULT);
    APP_LOGE(TAG, "motor=%u overspeed level=%s speed=%.3f feedback=%.3f threshold=%.3f duration_us=%lld target=%.3f",
             (unsigned)motor->motor_id, severe ? "severe" : "normal", (double)speed, (double)feedback_speed,
             (double)(severe ? severe_threshold : threshold), (long long)duration_us, target);
    return false;
}

/* 读取编码器并更新多圈机械角度、自适应速度、保护状态与控制角度。 */
static bool prv_update_measurement(foc_motor_instance_t* motor, const foc_params_t* params) {
    const int64_t now_us = esp_timer_get_time();
    uint16_t raw_angle = 0U;
    esp_err_t err = as5600_read_raw_angle(&motor->encoder, &raw_angle);
    if (err != ESP_OK) {
        ++motor->runtime.read_failures;
        ++motor->runtime.i2c_fail_count;
        /* 无有效反馈时不继续累计超速时间；避免长采样间隔导致实际速度混叠。 */
        prv_reset_speed_protection(motor);
        const bool enabled = motor->runtime.is_enabled;
        if (FOC_PROTECTIONS_ENABLED && enabled && motor->runtime.has_prev_sample &&
            ((now_us - motor->runtime.prev_sample_us) > FOC_MAX_ENCODER_SAMPLE_GAP_US)) {
            prv_enter_fault(motor, "encoder measurement gap");
        } else if (FOC_PROTECTIONS_ENABLED && enabled &&
                   (motor->runtime.i2c_fail_count >= (uint32_t)FOC_MAX_I2C_FAIL_COUNT)) {
            prv_enter_fault(motor, "i2c read failed too many times");
        } else if (enabled) {
            /* 读取失败期间输出零矢量，等待下一次重试。 */
            const foc_pwm_duty_t zero_duty = {.u = 0.5f, .v = 0.5f, .w = 0.5f};
            (void)foc_pwm_driver_set_duty(&motor->pwm, &zero_duty);
        }
        if ((now_us - motor->runtime.last_good_sample_us) > (int64_t)FOC_FEEDBACK_TIMEOUT_US) {
            motor->runtime.feedback_valid = false;
        }
        return false;
    }

    motor->runtime.i2c_fail_count = 0U;
    /* 使能期间检查相邻有效采样角度跳变，超出 12000 RPM 折算合理性范围时停机。 */
    if (FOC_PROTECTIONS_ENABLED && motor->runtime.is_enabled && motor->runtime.has_last_good_raw) {
        const int32_t jump_counts = as5600_angle_delta_counts(raw_angle, motor->runtime.last_good_raw);
        const float jump_deg = fabsf((float)jump_counts) * 360.0f / (float)AS5600_COUNTS_PER_REV;
        const int64_t sample_dt_us = now_us - motor->runtime.last_good_sample_us;
        const double max_dt_s = fmax(0.002, (double)sample_dt_us * 1.0e-6);
        const float allowed_deg = (float)(((double)FOC_ANGLE_JUMP_MAX_RPM / 60.0) * 360.0 * max_dt_s) + 2.0f;
        if (jump_deg > allowed_deg) {
            prv_enter_fault(motor, "fault: angle jump exceeds limit");
            APP_LOGE(TAG, "motor=%u angle jump=%.2fdeg allowed=%.2fdeg", (unsigned)motor->motor_id,
                     (double)jump_deg, (double)allowed_deg);
            return false;
        }
    }

    if (!motor->runtime.has_prev_sample) {
        motor->runtime.prev_raw_angle = raw_angle;
        motor->runtime.prev_sample_us = now_us;
        motor->runtime.has_prev_sample = true;
        motor->runtime.velocity_filt = 0.0f;
        motor->runtime.sample_count++;
        motor->runtime.feedback_valid = true;
        motor->runtime.last_good_sample_us = now_us;
        motor->runtime.last_good_raw = raw_angle;
        motor->runtime.has_last_good_raw = true;
        prv_reset_speed_history(motor);
        prv_push_speed_sample(motor, now_us);
        prv_update_control_angle(motor);
        return true;
    }

    /* 使用本路编码器两次成功读取的实际时间差，避免 I2C 时序造成速度计算错误。 */
    const int64_t sample_us = now_us - motor->runtime.prev_sample_us;
    if ((sample_us <= 0) || (sample_us > FOC_MAX_ENCODER_SAMPLE_GAP_US)) {
        if (FOC_PROTECTIONS_ENABLED && motor->runtime.is_enabled) {
            prv_enter_fault(motor, "encoder measurement gap");
            APP_LOGE(TAG, "motor=%u invalid encoder gap_us=%lld", (unsigned)motor->motor_id, (long long)sample_us);
            return false;
        }
        /* 空闲期间无法可靠判断长时间间隔内的跨圈运动，重新建立采样基准。 */
        if (FOC_PROTECTIONS_ENABLED) {
            motor->runtime.is_aligned = false;
            motor->runtime.foc_ok = false;
        }
        motor->runtime.prev_raw_angle = raw_angle;
        motor->runtime.prev_sample_us = now_us;
        motor->runtime.velocity_filt = 0.0f;
        motor->runtime.sample_count++;
        motor->runtime.feedback_valid = true;
        motor->runtime.last_good_sample_us = now_us;
        motor->runtime.last_good_raw = raw_angle;
        motor->runtime.has_last_good_raw = true;
        prv_reset_speed_protection(motor);
        prv_reset_speed_history(motor);
        prv_push_speed_sample(motor, now_us);
        prv_update_control_angle(motor);
        return true;
    }

    const int32_t delta_count = as5600_angle_delta_counts(raw_angle, motor->runtime.prev_raw_angle);
    motor->runtime.prev_raw_angle = raw_angle;
    motor->runtime.prev_sample_us = now_us;
    motor->runtime.mech_count += (int64_t)delta_count;
    motor->runtime.sample_count++;
    motor->runtime.feedback_valid = true;
    motor->runtime.last_good_sample_us = now_us;
    motor->runtime.last_good_raw = raw_angle;
    motor->runtime.has_last_good_raw = true;
    prv_push_speed_sample(motor, now_us);
    const float raw_velocity = prv_estimate_velocity(motor);
    const float dt_s = (float)sample_us * 1.0e-6f;

    /* 一阶低通权重为 dt/(tc+dt)；原式误用 tc/(tc+dt)，使实际滤波时间常数仅约 1 ms，
     * 速度反馈噪声放大后位置保持出现约 35 Hz 抖动（见 BLE 三轴定位实机测试）。 */
    const float tc = params->velocity_lpf_tc_s;
    const float alpha = (tc > 0.0f) ? (dt_s / (tc + dt_s)) : 1.0f;
    if (alpha >= 1.0f) {
        motor->runtime.velocity_filt = raw_velocity;
    } else {
        motor->runtime.velocity_filt += alpha * (raw_velocity - motor->runtime.velocity_filt);
    }

    prv_update_control_angle(motor);
    if (FOC_PROTECTIONS_ENABLED &&
        (!isfinite(raw_velocity) || !isfinite(motor->runtime.control_angle))) {
        prv_enter_fault(motor, "fault: non-finite feedback");
        return false;
    }
    if (motor->runtime.is_enabled) {
        /* 固定 10 ms 低通消除编码器计数量化抖动，保护不依赖用户可调的速度滤波。 */
        const float weight = dt_s / (FOC_PROT_FILTER_TC_S + dt_s);
        motor->runtime.protection_speed_rad_s += weight *
            (fabsf(raw_velocity) - motor->runtime.protection_speed_rad_s);
        if (FOC_PROTECTIONS_ENABLED) {
            return prv_check_overspeed(motor, params, now_us);
        }
    }
    return true;
}

/* 对齐完成判定：按官方 SimpleFOC 正向/反向扫描的终点差确定方向，零点取稳定结束位置。 */
static void prv_finish_alignment(foc_motor_instance_t* motor, const foc_params_t* params) {
    /* 正向扫描后转子位于约 +极距处，反向扫描回到起点；mid-end 的符号即转向。 */
    /* 先计算整数终点差，再换算为弧度，避免大角度浮点相减丢失精度。 */
    const int64_t delta_count = motor->align.mid_count - motor->align.end_count;
    const double delta_mech = (double)delta_count * FOC_RAD_PER_COUNT;
    const float expected_mech = FOC_TWO_PI / (float)params->pole_pairs;
    const float threshold = 0.25f * expected_mech;
    if (fabs(delta_mech) < (double)threshold) {
        APP_LOGE(TAG, "motor=%u alignment failed: sweep delta=%.4f expected_abs>=%.4f", (unsigned)motor->motor_id,
                 (double)delta_mech, (double)threshold);
        prv_enter_fault(motor, "alignment motion not detected");
        return;
    }

    motor->runtime.direction = (delta_count > 0) ? 1 : -1;
    motor->runtime.zero_mech_count = motor->runtime.mech_count;
    motor->runtime.control_angle = 0.0;
    motor->runtime.is_aligned = true;
    motor->runtime.foc_ok = true;
    motor->runtime.velocity_filt = 0.0f;
    /* 对齐成功后恢复默认时间缩放，避免旧缩放残留影响独立位置运动。 */
    motor->runtime.position_time_scale = FOC_MOTION_TIME_SCALE_MAX;
    (void)foc_pid_reset(&motor->velocity_pid);
    (void)foc_pid_reset(&motor->angle_pid);
    foc_motion_reset(&motor->runtime.motion, 0.0);
    prv_output_safe_state(motor);
    prv_set_stop_reason(motor, "ready");
    prv_set_state(motor, FOC_STATE_IDLE);
    APP_LOGI(TAG, "motor=%u alignment done, direction=%d zero_angle=%.4f sweep_delta=%.4f mid=%.4f end=%.4f state=idle",
             (unsigned)motor->motor_id, (int)motor->runtime.direction,
             (double)motor->runtime.zero_mech_count * FOC_RAD_PER_COUNT, delta_mech,
             (double)motor->align.mid_count * FOC_RAD_PER_COUNT, (double)motor->align.end_count * FOC_RAD_PER_COUNT);

    if (motor->deferred.valid) {
        const foc_mode_target_t mode_target = {.mode = motor->deferred.mode, .target = motor->deferred.target};
        motor->deferred.valid = false;
        prv_configure_mode_stopped(motor, params, &mode_target);
    } else if (motor->runtime.mode == FOC_MODE_POSITION) {
        /* 位置模式未收到新目标时，以当前零点位置作为后续轨迹起点。 */
        foc_motion_configure_position(&motor->runtime.motion, 0.0, motor->runtime.target);
    }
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
            field_angle = FOC_TWO_PI * (float)motor->align.tick / (float)sweep_ticks;
            if (motor->align.tick >= sweep_ticks) {
                /* 正向扫描到 2π 时记录机械角度 mid，用于与反向扫描终点比较确定方向。 */
                motor->align.mid_count = motor->runtime.mech_count;
                motor->align.phase = FOC_ALIGN_PHASE_SWEEP_BACKWARD;
                motor->align.tick = 0U;
            }
            break;

        case FOC_ALIGN_PHASE_SWEEP_BACKWARD:
            ++motor->align.tick;
            field_angle = FOC_TWO_PI * (1.0f - (float)motor->align.tick / (float)sweep_ticks);
            if (motor->align.tick >= sweep_ticks) {
                motor->align.end_count = motor->runtime.mech_count;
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

/* 闭环运行周期执行：心跳检查、轨迹推进、位置环/速度环 PID 与 SVPWM 输出。 */
static void prv_run_tick(foc_motor_instance_t* motor, const foc_params_t* params, float dt_s) {
    const int64_t now_us = esp_timer_get_time();
    if (FOC_PROTECTIONS_ENABLED &&
        ((now_us - motor->runtime.last_heartbeat_us) > (int64_t)FOC_HEARTBEAT_TIMEOUT_US)) {
        prv_stop_with_reason(motor, "heartbeat timeout", FOC_STOP_KIND_COMMAND);
        return;
    }

    prv_sync_pid_config(motor, params);
    /* 对外目标与限幅为 RPM/RPM/s，进入轨迹规划前换算为内部 rad/s、rad/s²。 */
    const foc_motion_command_t motion_command = {
        .target_rad = motor->runtime.target,
        .velocity_target_rad_s = (motor->runtime.mode == FOC_MODE_VELOCITY) ?
            motor->runtime.target * (double)FOC_RPM_TO_RAD_S : 0.0,
        .shaft_rad = motor->runtime.control_angle,
        .velocity_limit_rad_s = (double)params->velocity_limit_rpm * (double)FOC_RPM_TO_RAD_S,
        .acceleration_rad_s2 = (double)params->acceleration_rpm_s * (double)FOC_RPM_TO_RAD_S,
        .velocity_mode = (motor->runtime.mode == FOC_MODE_VELOCITY),
        .feedback_valid = motor->runtime.feedback_valid,
        .time_scale = motor->runtime.position_time_scale,
    };
    const double velocity_reference = foc_motion_step(&motor->runtime.motion, &motion_command, (double)dt_s);

    /* 目标/轨迹速度超过 200 RPM 时按参考实现降低速度环增益，用户显示值仍为基准参数。 */
    const double speed_reference_rpm = (motor->runtime.mode == FOC_MODE_VELOCITY) ?
        motor->runtime.target : velocity_reference * (double)FOC_RAD_S_TO_RPM;
    const bool is_high_speed = fabs(speed_reference_rpm) > (double)FOC_HIGH_SPEED_THRESHOLD_RPM;
    const foc_pid_gains_t velocity_gains = {
        .kp = params->velocity_kp * (is_high_speed ? FOC_HIGH_SPEED_P_SCALE : 1.0f),
        .ki = params->velocity_ki * (is_high_speed ? FOC_HIGH_SPEED_I_SCALE : 1.0f),
        .kd = params->velocity_kd,
    };
    (void)foc_pid_set_gains(&motor->velocity_pid, velocity_gains);

    if (FOC_PROTECTIONS_ENABLED && (motor->runtime.mode == FOC_MODE_POSITION)) {
        /* 使用轨迹而非最终目标比较，避免正常长距离运动误触发扰动保护。 */
        const double disturbance = fabs(motor->runtime.motion.trajectory_rad - motor->runtime.control_angle);
        if (disturbance > FOC_DISTURBANCE_LIMIT_RAD) {
            const double target = motor->runtime.target;
            prv_stop_with_reason(motor, "fault: external disturbance", FOC_STOP_KIND_SAFE_FAULT);
            APP_LOGE(TAG, "motor=%u external disturbance=%.3frad limit=%.3frad target=%.3f",
                     (unsigned)motor->motor_id, disturbance, FOC_DISTURBANCE_LIMIT_RAD, target);
            return;
        }
    }

    if (motor->runtime.mode == FOC_MODE_VELOCITY) {
        motor->runtime.uq_v = foc_pid_update(&motor->velocity_pid,
                                             (float)velocity_reference - motor->runtime.velocity_filt, dt_s);
    } else {
        /* 位置模式：轨迹速度前馈 + 位置环修正，避免长行程高速时 P 控制滞后过大。 */
        const float angle_error = (float)(motor->runtime.motion.trajectory_rad - motor->runtime.control_angle);
        const float angle_correction = foc_pid_update(&motor->angle_pid, angle_error, dt_s);
        const float velocity_limit_rad_s = params->velocity_limit_rpm * FOC_RPM_TO_RAD_S;
        const float velocity_ff = (float)(velocity_reference * motor->runtime.position_time_scale);
        float velocity_target = velocity_ff + angle_correction;
        if (velocity_target > velocity_limit_rad_s) {
            velocity_target = velocity_limit_rad_s;
        } else if (velocity_target < -velocity_limit_rad_s) {
            velocity_target = -velocity_limit_rad_s;
        }
        motor->runtime.uq_v = foc_pid_update(&motor->velocity_pid,
                                             velocity_target - motor->runtime.velocity_filt, dt_s);
    }
    motor->runtime.ud_v = 0.0f;

    /* 先把多圈整数计数限制在一圈内，再乘极对数取模，避免大角度乘法造成电角度漂移。 */
    const float supply = (params->supply_voltage_v > 0.0f) ? params->supply_voltage_v : FOC_DEFAULT_SUPPLY_VOLTAGE_V;
    const int64_t relative_count = motor->runtime.mech_count - motor->runtime.zero_mech_count;
    const int32_t mechanical_count = (int32_t)(relative_count % AS5600_COUNTS_PER_REV);
    const int32_t electrical_count = (mechanical_count * motor->runtime.direction *
                                      (int32_t)params->pole_pairs) % AS5600_COUNTS_PER_REV;
    const float electrical_angle = foc_math_wrap_pi((float)electrical_count * (float)FOC_RAD_PER_COUNT);
    const foc_dq_voltage_t voltage_dq = {
        .ud = motor->runtime.ud_v / supply,
        .uq = motor->runtime.uq_v / supply,
    };
    float duties[3] = {0.5f, 0.5f, 0.5f};
    foc_math_dq_to_duties(&voltage_dq, electrical_angle, duties);
    const foc_pwm_duty_t duty = {.u = duties[0], .v = duties[1], .w = duties[2]};
    (void)foc_pwm_driver_set_duty(&motor->pwm, &duty);
}

/* 本拍取样后、计算输出前撤销旧轨迹，故障和关断始终优先于保持。 */
static void prv_finish_ble_motion(foc_motor_instance_t* motor, bool measured) {
    foc_runtime_t* runtime = &motor->runtime;
    const char* reason = NULL;
    const bool running = runtime->state == FOC_STATE_RUNNING;
    const bool position = running && runtime->is_enabled && (runtime->mode == FOC_MODE_POSITION);
    const bool valid = position && measured && prv_can_enable(motor, esp_timer_get_time(), &reason);
    if (valid && (runtime->end_action != FOC_END_DISABLE)) {
        if (runtime->end_action == FOC_END_MEASURED) {
            runtime->target = runtime->control_angle;
        }
        /* 保留实测速率和保护窗口，只复位原轨迹及环路累积量。 */
        foc_motion_reset(&runtime->motion, runtime->control_angle);
        foc_motion_configure_position(&runtime->motion, runtime->control_angle, runtime->target);
        runtime->position_time_scale = FOC_MOTION_TIME_SCALE_MAX;
        /* 自然到位保留带载保持所需的环路状态；只有中止重建目标时清除旧累积量。 */
        if (runtime->end_action == FOC_END_MEASURED) {
            (void)foc_pid_reset(&motor->velocity_pid);
            (void)foc_pid_reset(&motor->angle_pid);
        }
    } else if (running || (runtime->state == FOC_STATE_ALIGNING)) {
        const bool invalid = position && !valid;
        prv_stop_with_reason(motor, invalid ? "invalid hold feedback" : "BLE disable",
                             invalid ? FOC_STOP_KIND_SAFE_FAULT : FOC_STOP_KIND_COMMAND);
    }
    if (runtime->ble_consumed != runtime->pending_end) {
        APP_LOGD(TAG, "motor=%u BLE end token=%lu state=%u", (unsigned)motor->motor_id,
                 (unsigned long)runtime->pending_end, (unsigned)runtime->state);
    }
    runtime->ble_consumed = runtime->pending_end;
    runtime->pending_end = 0U;
}

/* 单台电机控制周期入口：命令处理 -> 测量与磁状态 -> 状态机执行 -> 遥测发布。 */
static void prv_control_tick(foc_motor_instance_t* motor, const foc_params_t* params, float dt_s) {
    const int64_t now_us = esp_timer_get_time();
    prv_handle_commands(motor, params);

    bool measurement_ok = false;
    if (motor->runtime.sensor_present) {
        measurement_ok = prv_update_measurement(motor, params);
        prv_update_magnet(motor, now_us);
    }

    if (motor->runtime.feedback_valid &&
        ((now_us - motor->runtime.last_good_sample_us) > (int64_t)FOC_FEEDBACK_TIMEOUT_US)) {
        motor->runtime.feedback_valid = false;
        if (FOC_PROTECTIONS_ENABLED && (motor->runtime.state == FOC_STATE_RUNNING)) {
            prv_stop_with_reason(motor, "fault: feedback timeout", FOC_STOP_KIND_SAFE_FAULT);
        }
    }

    if (motor->runtime.pending_end != 0U) {
        prv_finish_ble_motion(motor, measurement_ok);
    }

    if (motor->runtime.state == FOC_STATE_ALIGNING) {
        if (measurement_ok) {
            prv_align_tick(motor, params);
        }
    } else if (motor->runtime.state == FOC_STATE_RUNNING) {
        if (measurement_ok) {
            prv_run_tick(motor, params, dt_s);
        }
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
            foc_motor_instance_t* motor = &motors_[index];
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

/* 初始化某台电机的 PID 对象，输出限幅与斜坡初始为默认参数。 */
static esp_err_t prv_init_pids(foc_motor_instance_t* motor) {
    const foc_pid_config_t velocity_config = {
        .kp = motor->params.velocity_kp,
        .ki = motor->params.velocity_ki,
        .kd = motor->params.velocity_kd,
        .output_min = -motor->params.voltage_limit_v,
        .output_max = motor->params.voltage_limit_v,
        .output_ramp = motor->params.velocity_ramp_v_s,
    };
    const float velocity_limit_rad_s = motor->params.velocity_limit_rpm * FOC_RPM_TO_RAD_S;
    const foc_pid_config_t angle_config = {
        .kp = motor->params.angle_kp,
        .ki = motor->params.angle_ki,
        .kd = motor->params.angle_kd,
        .output_min = -velocity_limit_rad_s,
        .output_max = velocity_limit_rad_s,
        .output_ramp = 0.0f,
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
        /* 每路电机统一使用配置的 AS5600 I2C 速率。 */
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
    motor->params = DEFAULT_PARAMS;
    motor->runtime.state = FOC_STATE_IDLE;
    motor->runtime.mode = FOC_MODE_VELOCITY;
    motor->runtime.direction = 1;
    motor->runtime.magnet_status = 0xFFU;
    motor->runtime.position_time_scale = FOC_MOTION_TIME_SCALE_MAX;
    prv_set_stop_reason(motor, "startup");
    motor->shared_state = FOC_STATE_IDLE;
    motor->shared_mode = motor->runtime.mode;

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

    /* 上电先探测编码器与磁状态；未就绪时保持故障状态，仍允许后续 ALIGN 重试。 */
    if (prv_probe_sensor(motor)) {
        if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
            motor->command.align = true;
            xSemaphoreGive(motor->mutex);
        }
    } else {
        motor->runtime.is_aligned = false;
        motor->runtime.foc_ok = false;
        prv_set_stop_reason(motor, "sensor not ready at startup");
        motor->runtime.state = FOC_STATE_FAULT;
        motor->shared_state = FOC_STATE_FAULT;
        APP_LOGE(TAG, "motor=%u sensor not ready at startup, state=fault", (unsigned)motor_id);
    }

    /* 共享控制任务只需创建一次，后续电机直接加入处理循环。 */
    if (control_task_ == NULL) {
        const BaseType_t created = xTaskCreate(prv_control_task, "foc_control", FOC_CONTROL_TASK_STACK_BYTES,
                                               NULL, FOC_CONTROL_TASK_PRIORITY, &control_task_);
        if (created != pdPASS) {
            APP_LOGE(TAG, "motor=%u control task create failed", (unsigned)motor_id);
            as5600_deinit(&motor->encoder);
            foc_pwm_driver_deinit(&motor->pwm);
            vSemaphoreDelete(motor->mutex);
            motor->mutex = NULL;
            control_task_ = NULL;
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

/* 校验并写入模式与目标命令；运行中只允许更新当前模式目标。 */
esp_err_t foc_motor_set_mode(uint8_t motor_id, foc_mode_t mode, double target) {
    if ((mode != FOC_MODE_VELOCITY) && (mode != FOC_MODE_POSITION)) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 位置目标保留双精度，同时保持原有单精度目标允许的数值范围。 */
    if (!prv_is_finite_double(target) || (fabs(target) > (double)FLT_MAX)) {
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

    if ((motor->shared_state == FOC_STATE_RUNNING) && (motor->shared_mode != mode)) {
        result = ESP_ERR_INVALID_STATE;
    } else {
        const double clamped = prv_clamp_target(mode, target, &motor->params);
        motor->command.mode_valid = true;
        motor->command.mode = mode;
        motor->command.target_valid = false;
        motor->command.target = clamped;
    }
    xSemaphoreGive(motor->mutex);
    return result;
}

/* 设置位置轨迹时间缩放系数，范围 0.01~1.0，需在停止态使能前下发。 */
esp_err_t foc_motor_set_position_time_scale(uint8_t motor_id, float time_scale) {
    if (!prv_is_finite(time_scale) || (time_scale < (float)FOC_MOTION_TIME_SCALE_MIN) ||
        (time_scale > (float)FOC_MOTION_TIME_SCALE_MAX)) {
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

    if (motor->shared_state != FOC_STATE_IDLE) {
        result = ESP_ERR_INVALID_STATE;
    } else {
        motor->command.time_scale_valid = true;
        motor->command.position_time_scale = (double)time_scale;
        APP_LOGI(TAG, "motor=%u position time scale requested %.4f", (unsigned)motor_id, (double)time_scale);
    }
    xSemaphoreGive(motor->mutex);
    return result;
}

/* 请求使能或关闭指定电机，使能前按当前遥测快照执行预检查。 */
esp_err_t foc_motor_set_enabled(uint8_t motor_id, bool enabled) {
    foc_motor_instance_t* motor = NULL;
    esp_err_t result = prv_get_active_motor(motor_id, &motor);
    if (result != ESP_OK) {
        return result;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    if (enabled) {
        const foc_telemetry_t* telemetry = &motor->telemetry;
        const bool aligned_ok = telemetry->aligned && telemetry->foc_ok && telemetry->sensor_present;
        const bool feedback_ok = telemetry->feedback_valid &&
            (telemetry->last_sample_age_ms <= (uint32_t)(FOC_FEEDBACK_TIMEOUT_US / 1000));
        const bool magnet_ok = (telemetry->magnet_status != 0xFFU) &&
            ((telemetry->magnet_status & 0xC0U) == 0U) && ((telemetry->magnet_status & 0x20U) != 0U);
        /* 预检到真正使能之间也可能出现保护停机，拒绝把故障态当成空闲。 */
        const bool state_ok = (motor->shared_state == FOC_STATE_IDLE) || (motor->shared_state == FOC_STATE_RUNNING);
        if (!(aligned_ok && feedback_ok && magnet_ok && state_ok)) {
            result = ESP_ERR_INVALID_STATE;
        } else {
            motor->command.enable_valid = true;
            motor->command.enable = true;
        }
    } else {
        /* 关断覆盖同一命令槽内尚未消费的准备与目标，防止残留到下一组。 */
        if (motor->command.mode_valid || motor->command.target_valid) {
            APP_LOGD(TAG, "motor=%u disable cancelled pending commands", (unsigned)motor_id);
        }
        motor->command.mode_valid = false;
        motor->command.target_valid = false;
        motor->command.enable_valid = true;
        motor->command.enable = false;
    }
    xSemaphoreGive(motor->mutex);
    return result;
}

/* 刷新心跳时间：运行中串口命令或上位机周期心跳会调用本接口。 */
void foc_motor_heartbeat(uint8_t motor_id) {
    foc_motor_instance_t* motor = prv_motor_from_id(motor_id);
    if ((motor == NULL) || (motor->mutex == NULL)) {
        return;
    }

    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) == pdTRUE) {
        motor->command.heartbeat = true;
        xSemaphoreGive(motor->mutex);
    }
}

/* 在运行状态下更新目标值。 */
static esp_err_t prv_queue_target(uint8_t motor_id, double target, uint32_t token) {
    /* 在线位置目标更新同样保留双精度。 */
    if (!prv_is_finite_double(target) || (fabs(target) > (double)FLT_MAX)) {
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

    if ((motor->shared_state != FOC_STATE_RUNNING) || (motor->command.end_token != 0U)) {
        result = ESP_ERR_INVALID_STATE;
    } else {
        motor->command.target_token = token;
        motor->command.target_valid = true;
        motor->command.target = target;
    }
    xSemaphoreGive(motor->mutex);
    return result;
}

/* 普通在线更新不携带 BLE 确认。 */
esp_err_t foc_motor_set_target(uint8_t motor_id, double target) {
    return prv_queue_target(motor_id, target, 0U);
}

/* 样本与目标使用同一命令槽提交。 */
esp_err_t foc_motor_submit_target(uint8_t motor_id, double target, uint32_t token) {
    return token != 0U ? prv_queue_target(motor_id, target, token) : ESP_ERR_INVALID_ARG;
}

/* 只撤销本次运动的命令，不借用会清故障的串口 STOP。 */
esp_err_t foc_motor_end_motion(uint8_t motor_id, foc_end_action_t action, uint32_t token) {
    if ((token == 0U) || ((unsigned)action > FOC_END_DISABLE)) {
        return ESP_ERR_INVALID_ARG;
    }
    foc_motor_instance_t* motor = NULL;
    const esp_err_t result = prv_get_active_motor(motor_id, &motor);
    if (result != ESP_OK) {
        return result;
    }
    if (xSemaphoreTake(motor->mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    foc_command_slot_t* command = &motor->command;
    command->mode_valid = false;
    command->target_valid = false;
    command->enable_valid = false;
    command->time_scale_valid = false;
    command->heartbeat = false;
    command->end_action = action;
    command->end_token = token;
    xSemaphoreGive(motor->mutex);
    return ESP_OK;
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

/* 更新电压限幅与速度限幅，速度限幅对外单位为 RPM。 */
esp_err_t foc_motor_set_limits(uint8_t motor_id, float voltage_limit_v, float velocity_limit_rpm) {
    if (!prv_is_finite(voltage_limit_v) || !prv_is_finite(velocity_limit_rpm)) {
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

    const float max_voltage = motor->params.supply_voltage_v;
    if ((voltage_limit_v < FOC_VOLT_LIMIT_MIN_V) || (voltage_limit_v > max_voltage) ||
        (velocity_limit_rpm < FOC_VEL_LIMIT_MIN_RPM) || (velocity_limit_rpm > FOC_VEL_LIMIT_MAX_RPM)) {
        result = ESP_ERR_INVALID_ARG;
    } else {
        motor->params.voltage_limit_v = voltage_limit_v;
        motor->params.velocity_limit_rpm = velocity_limit_rpm;
        if (motor->params.align_voltage_v > voltage_limit_v) {
            motor->params.align_voltage_v = voltage_limit_v;
        }
    }
    xSemaphoreGive(motor->mutex);
    return result;
}

/* 更新速度低通滤波时间常数。 */
esp_err_t foc_motor_set_velocity_lpf(uint8_t motor_id, float time_constant_s) {
    if (!prv_is_finite(time_constant_s) || (time_constant_s < 0.0f) || (time_constant_s > FOC_LPF_TC_MAX_S)) {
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

/* 更新运动轨迹加速度限幅，单位 RPM/s。 */
esp_err_t foc_motor_set_acceleration(uint8_t motor_id, float acceleration_rpm_s) {
    if (!prv_is_finite(acceleration_rpm_s) || (acceleration_rpm_s < FOC_ACCEL_MIN_RPM_S) ||
        (acceleration_rpm_s > FOC_ACCEL_MAX_RPM_S)) {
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

    motor->params.acceleration_rpm_s = acceleration_rpm_s;
    APP_LOGD(TAG, "motor=%u acceleration set to %.3f RPM/s", (unsigned)motor_id, (double)acceleration_rpm_s);
    xSemaphoreGive(motor->mutex);
    return ESP_OK;
}

/* 更新速度环电压输出斜坡。 */
esp_err_t foc_motor_set_velocity_ramp(uint8_t motor_id, float ramp_v_s) {
    if (!prv_is_finite(ramp_v_s) || (ramp_v_s < FOC_RAMP_MIN_V_S) || (ramp_v_s > FOC_RAMP_MAX_V_S)) {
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

    motor->params.velocity_ramp_v_s = ramp_v_s;
    APP_LOGD(TAG, "motor=%u velocity ramp set to %.1f V/s", (unsigned)motor_id, (double)ramp_v_s);
    xSemaphoreGive(motor->mutex);
    return ESP_OK;
}

/* 更新极对数与供电电压；极对数变化会触发该电机重新对齐。 */
esp_err_t foc_motor_set_motor_config(uint8_t motor_id, uint8_t pole_pairs, float supply_voltage_v) {
    if ((pole_pairs < FOC_POLE_PAIRS_MIN) || (pole_pairs > FOC_POLE_PAIRS_MAX) ||
        !prv_is_finite(supply_voltage_v) || (supply_voltage_v < FOC_SUPPLY_VOLT_MIN_V) ||
        (supply_voltage_v > FOC_SUPPLY_VOLT_MAX_V)) {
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
    /* 供电变化后重新收敛限幅，防止电压请求超过母线电压。 */
    const float max_voltage = supply_voltage_v;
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
        *params = DEFAULT_PARAMS;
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
    if (control_task_ == NULL) {
        return 0U;
    }

    return (uint32_t)uxTaskGetStackHighWaterMark(control_task_);
}
