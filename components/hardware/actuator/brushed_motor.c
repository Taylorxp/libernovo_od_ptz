/**
 * @file brushed_motor.c
 * @brief 有刷电机 3 控制层实现：编码器实测反馈、位置闭环、速度闭环、堵转/过流保护与心跳超时。
 *
 * 100 Hz 控制任务独占驱动输出；参数、命令与遥测由互斥锁保护。
 * 编码器累计计数仅在初始化时清零，MODE/使能/占空比命令不再重置零参考，
 * 位置遥测与位置目标均为上电后的绝对位置，PTZ/stand 可直接使用绝对角度。
 * 位置与速度遥测来自编码器实测（速度用实际时间 + 约 50 ms 滑动窗口）；
 * VELOCITY 模式以前馈+PI 闭环调节占空比，POSITION 模式按误差换算目标速度后折算占空比。
 */

#include "brushed_motor.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "app_log.h"
#include "brushed_encoder.h"
#include "foc_config.h"

static const char *const TAG = "[brushed_motor]";

/* 电机 3 硬件配置：与 brief/spec 确认的引脚一致。 */
const brushed_hw_config_t g_brushed_hw_config = {
    .pwm1_gpio = 42,
    .pwm2_gpio = 41,
    .enable_gpio = 40,
    .adc_unit = ADC_UNIT_1,
    .adc_channel = ADC_CHANNEL_8, /* GPIO9 = ADC1_CH8。 */
    .ledc_timer = LEDC_TIMER_0,
    .ledc_ch1 = LEDC_CHANNEL_0,
    .ledc_ch2 = LEDC_CHANNEL_1,
    .ledc_speed_mode = LEDC_LOW_SPEED_MODE,
};

/* 控制任务与保护参数。 */
enum {
    BRUSHED_PWM_FREQ_HZ = 8000,          /**< YF-80 推荐 5~10 kHz 内取 8 kHz。 */
    BRUSHED_CONTROL_TASK_HZ = 100,       /**< 控制周期 10 ms。 */
    BRUSHED_CONTROL_TASK_STACK_BYTES = 4096,
    BRUSHED_CONTROL_TASK_PRIORITY = 9,   /* 略低于 FOC 控制任务（10）。 */
    BRUSHED_HEARTBEAT_TIMEOUT_US = 1500000,
    BRUSHED_OVERCURRENT_WINDOW_MS = 500,
    BRUSHED_STALL_WINDOW_MS = 1000,      /**< 堵转判定窗口。 */
};

/* 编码器换算：1 count 对应输出轴弧度（2π/4488）。 */
#define BRUSHED_ENCODER_RAD_PER_COUNT ((float)(2.0 * M_PI / (double)BRUSHED_ENCODER_COUNTS_PER_REV))
/* 速度实测：实际时间差 + 约 50 ms 滑动窗口，约 0.267 RPM/count（输出轴）。 */
#define BRUSHED_VELOCITY_WINDOW_US 50000LL
#define BRUSHED_VELOCITY_MIN_SPAN_US 20000LL
#define BRUSHED_VELOCITY_SAMPLE_CAPACITY 8U
/* 速度环积分周期保护范围，防止任务抖动/首拍造成过大积分增量。 */
#define BRUSHED_VELOCITY_DT_MIN_S 0.001f
#define BRUSHED_VELOCITY_DT_MAX_S 0.050f
/* 积分分离阈值：误差大于该值时只由前馈+P 响应，避免正反转阶跃积累大量积分。 */
#define BRUSHED_VELOCITY_INTEGRAL_ERROR_MAX_RPM 4.0f
/* 前馈标定系数：有载 16 RPM/97% 名义基准偏高，实机按系数折减，剩余偏差由 PI 补偿。 */
#define BRUSHED_VELOCITY_FEEDFORWARD_SCALE 0.82f

#define BRUSHED_DEFAULT_CURRENT_LIMIT_A 8.0f
/* 位置环：误差按比例换算目标速度（1/s），速度限幅到有载满速后再折算占空比；
 * 死区外叠加最小启动占空比，克服有载静摩擦（实机可按启停表现微调）。 */
#define BRUSHED_POSITION_KP_PER_S 8.0f
#define BRUSHED_POSITION_MIN_DUTY_PCT 25.0f
#define BRUSHED_CURRENT_LPF_ALPHA 0.3f
/* 故障清除的电流回滞：低于阈值的 80% 才允许恢复。 */
#define BRUSHED_FAULT_CLEAR_RATIO 0.8f
/* 堵转检测：占空比 ≥30% 持续 ≥1s 且窗口内位移 < 0.05 rad（输出轴）→ FAULT。 */
#define BRUSHED_STALL_DUTY_PCT 30.0f
#define BRUSHED_STALL_MIN_RAD 0.05f
#define BRUSHED_STALL_MIN_COUNTS \
    ((int32_t)((BRUSHED_STALL_MIN_RAD) / (BRUSHED_ENCODER_RAD_PER_COUNT)))

/** 速度窗口采样点：时间戳与累计计数。 */
typedef struct brushed_velocity_sample {
    int64_t time_us; /**< 采样时间，单位 us。 */
    int32_t count;   /**< 极性修正后的累计计数。 */
} brushed_velocity_sample_t;

/** 控制层共享状态，全部字段由互斥锁保护。 */
typedef struct brushed_motor_context {
    brushed_driver_t driver;          /**< 底层驱动实例。 */
    SemaphoreHandle_t lock;           /**< 互斥锁。 */
    TaskHandle_t task;                /**< 控制任务句柄。 */
    bool initialized;                 /**< 初始化是否成功。 */

    /* 命令请求（控制台/BLE 上下文写入，控制任务消费）。 */
    bool request_stop;                /**< 停止请求。 */
    bool request_brake;               /**< 刹车请求。 */
    bool request_enable;              /**< 使能请求（值见 enable_value）。 */
    bool enable_value;
    bool request_mode;                /**< 模式配置请求。 */
    brushed_mode_t request_mode_value;
    double request_mode_target;
    uint32_t target_token;             /**< 与目标一同消费的 BLE 样本确认。 */
    uint32_t disable_token;            /**< 仅实际关断后才能发布的序号。 */
    bool request_target;              /**< 目标更新请求。 */
    bool request_precision;           /**< 仅 BLE 末段目标使用精定位。 */
    bool precision_active;            /**< 当前目标是否使用点动收尾。 */
    uint8_t coast_ticks;              /**< 点动之后剩余滑行拍数。 */
    double request_target_value;
    bool request_duty;                /**< 直接占空比请求。 */
    int8_t request_duty_dir;
    float request_duty_pct;
    bool request_heartbeat;
    bool request_cal;

    /* 运行时状态（控制任务写入）。 */
    brushed_mode_t mode;
    brushed_state_t state;
    bool output_enabled;
    int8_t direction;
    float duty_pct;
    double position_rad;
    double target;
    float velocity_rad_s;
    float current_a;
    float current_limit_a;
    bool encoder_ok;                  /**< 编码器初始化成功。 */
    bool encoder_inverted;            /**< 极性翻转镜像（遥测用）。 */
    bool position_valid;              /**< 零参考重建后已有一次有效采样。 */
    int32_t encoder_count;            /**< 最近一次采样累计计数。 */
    /* 速度测量窗口与 VELOCITY 闭环 PI 状态。 */
    brushed_velocity_sample_t vel_samples[BRUSHED_VELOCITY_SAMPLE_CAPACITY];
    uint8_t vel_sample_head;          /**< 下一写入位置。 */
    uint8_t vel_sample_count;         /**< 有效历史样本数。 */
    int64_t vel_last_sample_us;       /**< 上一次有效采样时间，用于实际 dt。 */
    bool velocity_valid;              /**< 窗口速度是否有效。 */
    float sample_dt_s;                /**< 本拍实际采样周期，单位 s。 */
    float velocity_kp;                /**< 速度环比例增益。 */
    float velocity_ki;                /**< 速度环积分增益。 */
    float velocity_limit_rpm;         /**< 运行速度限幅，默认 16 RPM，范围 1~21 RPM。 */
    float velocity_integral;          /**< 积分项输出量（占空比 %）。 */
    int8_t velocity_pi_dir;           /**< 上次 PI 方向，用于反转复位积分。 */
    int32_t stall_ref_count;          /**< 堵转窗口起点计数。 */
    int64_t stall_since_us;           /**< 堵转窗口起点时间。 */
    int64_t last_heartbeat_us;
    int64_t overcurrent_since_us;
    uint32_t fault_stops;
    char stop_reason[BRUSHED_STOP_REASON_MAX_BYTES];
    brushed_telemetry_t telemetry;    /**< 最近一次发布的遥测快照。 */
} brushed_motor_context_t;

static brushed_motor_context_t brushed_;

/* 将停止原因写入上下文（调用方持锁）。 */
static void prv_set_reason(const char* reason) {
    (void)snprintf(brushed_.stop_reason, sizeof(brushed_.stop_reason), "%s",
                   (reason != NULL) ? reason : "");
}

/* 复位 VELOCITY 速度环积分与方向记忆（调用方持锁）。 */
static void prv_reset_velocity_pi_locked(void) {
    brushed_.velocity_integral = 0.0f;
    brushed_.velocity_pi_dir = 0;
}

/* 清空速度窗口历史（初始化或显式归零后重新建立，调用方持锁）。 */
static void prv_reset_velocity_history_locked(void) {
    brushed_.vel_sample_head = 0U;
    brushed_.vel_sample_count = 0U;
    brushed_.vel_last_sample_us = 0;
    brushed_.velocity_valid = false;
    brushed_.velocity_rad_s = 0.0f;
    brushed_.sample_dt_s = 1.0f / (float)BRUSHED_CONTROL_TASK_HZ;
}

/* 发布遥测快照（调用方持锁）。 */
static void prv_publish_telemetry(void) {
    brushed_telemetry_t* out = &brushed_.telemetry;
    out->timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
    /* v3 到位验收只计有效采样，不能把重复发布遥测当作新反馈。 */
    out->sample_ms = (uint32_t)(brushed_.vel_last_sample_us / 1000LL);
    out->velocity_valid = brushed_.velocity_valid;
    out->drive_enabled = brushed_.driver.drive_enabled;
    out->mode = brushed_.mode;
    out->state = brushed_.state;
    out->is_enabled = brushed_.output_enabled;
    out->direction = brushed_.direction;
    out->duty_pct = brushed_.duty_pct;
    out->position_rad = brushed_.position_rad;
    out->velocity_rad_s = brushed_.velocity_rad_s;
    out->velocity_kp = brushed_.velocity_kp;
    out->velocity_ki = brushed_.velocity_ki;
    out->target = brushed_.target;
    out->current_a = brushed_.current_a;
    out->current_limit_a = brushed_.current_limit_a;
    out->encoder_count = brushed_.encoder_count;
    /* 未取得首个有效样本或 PCNT 读失败时，不允许上层建立零点或判定到位。 */
    out->encoder_ok = brushed_.encoder_ok && brushed_.position_valid;
    out->encoder_inverted = brushed_.encoder_inverted;
    out->driver_ok = brushed_.initialized;
    out->fault_stops = brushed_.fault_stops;
    out->stop_reason[0] = '\0';
    strncat(out->stop_reason, brushed_.stop_reason, sizeof(out->stop_reason) - 1U);
}

/* 进入滑行并回到空闲态（调用方持锁）。 */
static void prv_enter_idle_locked(const char* reason) {
    brushed_driver_set_output(&brushed_.driver, BRUSHED_OUTPUT_COAST, 0.0f);
    brushed_.state = BRUSHED_STATE_IDLE;
    brushed_.output_enabled = false;
    brushed_.direction = 0;
    brushed_.duty_pct = 0.0f;
    brushed_.velocity_rad_s = 0.0f;
    prv_reset_velocity_pi_locked();
    prv_set_reason(reason);
    prv_publish_telemetry();
}

/* 进入故障态：滑行输出并累计故障次数（调用方持锁）。 */
static void prv_enter_fault_locked(const char* reason) {
    brushed_driver_set_output(&brushed_.driver, BRUSHED_OUTPUT_COAST, 0.0f);
    brushed_.state = BRUSHED_STATE_FAULT;
    brushed_.output_enabled = false;
    brushed_.direction = 0;
    brushed_.duty_pct = 0.0f;
    brushed_.velocity_rad_s = 0.0f;
    prv_reset_velocity_pi_locked();
    ++brushed_.fault_stops;
    prv_set_reason(reason);
    prv_publish_telemetry();
    APP_LOGW(TAG, "fault stop: %s, current=%.2fA", reason, (double)brushed_.current_a);
}

/* 仅在 BLE 末段使用。接近目标时至多驱动一拍，再滑行三拍，避免惯性造成连续反向纠偏。 */
static bool prv_position_needs_drive(double error_rad) {
    const double distance = fabs(error_rad);
    if (!brushed_.precision_active) {
        return distance > (double)BRUSHED_POSITION_DEADBAND_RAD;
    }
    const double tolerance = BRUSHED_PRECISION_TOLERANCE_CDEG * M_PI / 18000.0;
    if (distance <= tolerance) {
        brushed_.coast_ticks = 3U;
        return false;
    }
    if (brushed_.coast_ticks > 0U) {
        --brushed_.coast_ticks;
        return false;
    }
    if (distance <= 3.0 * tolerance) {
        brushed_.coast_ticks = 3U;
    }
    return true;
}

/* 按当前模式计算本拍输出（调用方持锁）。 */
static void prv_apply_output_locked(float dt_s) {
    float duty = 0.0f;
    int8_t direction = 0;

    switch (brushed_.mode) {
        case BRUSHED_MODE_DUTY:
            duty = (float)brushed_.target;
            direction = (duty > 0.0f) ? 1 : ((duty < 0.0f) ? -1 : 0);
            duty = fabsf(duty);
            break;
        case BRUSHED_MODE_VELOCITY: {
            /* 速度闭环：前馈 + PI，反馈为编码器 50 ms 窗口实测输出轴 RPM；目标已在入口钳制 ±16 RPM。 */
            if (fabs(brushed_.target) <= 1.0e-6) {
                prv_reset_velocity_pi_locked();
                direction = 0;
                break;
            }
            const int8_t dir = (brushed_.target > 0.0) ? 1 : -1;
            if (brushed_.velocity_pi_dir != dir) {
                /* 正反转切换时清空旧方向积分，避免残余积分造成反向冲击。 */
                brushed_.velocity_integral = 0.0f;
                brushed_.velocity_pi_dir = dir;
            }
            direction = dir;
            const double target_rpm = fabs(brushed_.target);
            const double feedforward =
                (target_rpm / (double)BRUSHED_MAX_SPEED_RPM) * (double)BRUSHED_DUTY_LIMIT_PCT *
                (double)BRUSHED_VELOCITY_FEEDFORWARD_SCALE;
            const double measured_rpm = (brushed_.velocity_valid)
                                            ? (double)brushed_.velocity_rad_s *
                                                  (double)FOC_RAD_S_TO_RPM * (double)dir
                                            : 0.0;
            const double error_rpm = target_rpm - measured_rpm;
            const double dt = fmin(fmax((double)dt_s, (double)BRUSHED_VELOCITY_DT_MIN_S),
                                   (double)BRUSHED_VELOCITY_DT_MAX_S);
            const double kp = (double)brushed_.velocity_kp;
            const double ki = (double)brushed_.velocity_ki;
            const double p_term = kp * error_rpm;
            double integral = (double)brushed_.velocity_integral;
            const double candidate = integral + ki * error_rpm * dt;
            const double candidate_out = feedforward + p_term + candidate;
            /* 条件积分抗饱和：输出已饱和且误差仍推向饱和方向时冻结积分；
             * 误差超过分离阈值时也只由前馈+P 响应，避免正反转阶跃积累大量积分。 */
            const bool saturated_high = (candidate_out > (double)BRUSHED_DUTY_LIMIT_PCT) && (error_rpm > 0.0);
            const bool saturated_low = (candidate_out < 0.0) && (error_rpm < 0.0);
            const bool within_integral_band = fabs(error_rpm) <= (double)BRUSHED_VELOCITY_INTEGRAL_ERROR_MAX_RPM;
            if (!saturated_high && !saturated_low && within_integral_band) {
                integral = candidate;
            }
            integral = fmin(fmax(integral, -(double)BRUSHED_DUTY_LIMIT_PCT), (double)BRUSHED_DUTY_LIMIT_PCT);
            brushed_.velocity_integral = (float)integral;
            duty = (float)fmin(fmax(feedforward + p_term + integral, 0.0), (double)BRUSHED_DUTY_LIMIT_PCT);
            break;
        }
        case BRUSHED_MODE_POSITION: {
            /* 位置环：误差换算目标速度（限幅到运行时速度限幅）再折算占空比，死区外保持最小启动占空比。 */
            const double error_rad = brushed_.target - brushed_.position_rad;
            if (prv_position_needs_drive(error_rad)) {
                direction = (error_rad > 0.0) ? 1 : -1;
                const double speed_limit_rad_s =
                    (double)brushed_.velocity_limit_rpm * (double)FOC_RPM_TO_RAD_S;
                double speed_rad_s = fabs(error_rad) * (double)BRUSHED_POSITION_KP_PER_S;
                if (speed_rad_s > speed_limit_rad_s) {
                    speed_rad_s = speed_limit_rad_s;
                }
                duty = (float)((speed_rad_s / (double)BRUSHED_LOADED_FULL_SPEED_RAD_S) *
                               (double)BRUSHED_DUTY_LIMIT_PCT);
                if (duty < BRUSHED_POSITION_MIN_DUTY_PCT) {
                    duty = BRUSHED_POSITION_MIN_DUTY_PCT;
                }
            }
            break;
        }
        default:
            break;
    }

    /* 非法值归零，并按 97% 满占空比硬上限先收敛一次。 */
    if (!isfinite(duty) || (duty < 0.0f)) {
        duty = 0.0f;
    }
    if (duty > BRUSHED_DUTY_LIMIT_PCT) {
        duty = BRUSHED_DUTY_LIMIT_PCT;
    }
    if (duty <= 0.0f) {
        /* 零占空比按滑行处理（EN=0），避免 EN=1 双 PWM=0 变成带电刹车。 */
        direction = 0;
    }
    brushed_.duty_pct = duty;
    brushed_.direction = direction;

    /* 全接口统一逻辑坐标：正值抬头使用 PWM2，负值低头使用 PWM1；编码器极性同步配套。 */
    if (direction > 0) {
        brushed_driver_set_output(&brushed_.driver, BRUSHED_OUTPUT_REVERSE, duty);
    } else if (direction < 0) {
        brushed_driver_set_output(&brushed_.driver, BRUSHED_OUTPUT_FORWARD, duty);
    } else {
        /* 到位或零目标：按停止语义进入滑行（EN=0）。 */
        brushed_driver_set_output(&brushed_.driver, BRUSHED_OUTPUT_COAST, 0.0f);
    }
}

/* 采样编码器：更新位置、实际 dt 与滑动窗口速度；失去反馈时清空速度历史。 */
static void prv_sample_position_locked(int64_t now_us) {
    int32_t count = 0;
    if (!brushed_.encoder_ok || (brushed_encoder_read_count(&count) != ESP_OK)) {
        brushed_.position_valid = false;
        prv_reset_velocity_history_locked();
        /* 位置闭环和速度闭环都依赖编码器，失反馈时必须立即滑行。 */
        if ((brushed_.state == BRUSHED_STATE_RUNNING) &&
            ((brushed_.mode == BRUSHED_MODE_POSITION) || (brushed_.mode == BRUSHED_MODE_VELOCITY))) {
            prv_enter_fault_locked("encoder unavailable");
        }
        return;
    }
    brushed_.encoder_count = count;
    brushed_.encoder_inverted = brushed_encoder_is_inverted();
    const double pos_rad = (double)count * (double)BRUSHED_ENCODER_RAD_PER_COUNT;

    /* 实际采样周期：相邻有效样本时间差；首拍保留标称周期。 */
    if (brushed_.vel_sample_count > 0U) {
        const int64_t dt_us = now_us - brushed_.vel_last_sample_us;
        if (dt_us > 0) {
            const double dt_s = (double)dt_us / 1.0e6;
            brushed_.sample_dt_s = (float)fmin(fmax(dt_s, (double)BRUSHED_VELOCITY_DT_MIN_S),
                                                (double)BRUSHED_VELOCITY_DT_MAX_S);
        }
    }
    brushed_.vel_last_sample_us = now_us;

    /* 写入环形历史：优先取 age >= 50 ms 的最旧样本，历史不足时使用可用最旧样本。 */
    const uint8_t cap = (uint8_t)BRUSHED_VELOCITY_SAMPLE_CAPACITY;
    brushed_.vel_samples[brushed_.vel_sample_head] =
        (brushed_velocity_sample_t){.time_us = now_us, .count = count};
    brushed_.vel_sample_head = (uint8_t)((brushed_.vel_sample_head + 1U) % cap);
    if (brushed_.vel_sample_count < cap) {
        ++brushed_.vel_sample_count;
    }
    if (brushed_.vel_sample_count >= 2U) {
        const uint8_t oldest = (uint8_t)((brushed_.vel_sample_head + cap - brushed_.vel_sample_count) % cap);
        uint8_t chosen = oldest;
        for (uint8_t offset = 0U; (uint8_t)(offset + 1U) < brushed_.vel_sample_count; ++offset) {
            const uint8_t index = (uint8_t)((oldest + offset) % cap);
            if ((now_us - brushed_.vel_samples[index].time_us) >= BRUSHED_VELOCITY_WINDOW_US) {
                chosen = index;
                break;
            }
        }
        const int64_t span_us = now_us - brushed_.vel_samples[chosen].time_us;
        if (span_us >= BRUSHED_VELOCITY_MIN_SPAN_US) {
            const int64_t delta_count = (int64_t)count - (int64_t)brushed_.vel_samples[chosen].count;
            const double rad_s =
                (double)delta_count * (double)BRUSHED_ENCODER_RAD_PER_COUNT * 1.0e6 / (double)span_us;
            brushed_.velocity_rad_s = (float)rad_s;
            brushed_.velocity_valid = true;
        }
    }
    brushed_.position_rad = pos_rad;
    brushed_.position_valid = true;
}

/* 控制任务主体：消费命令、执行输出、采样电流/编码器并做保护判断。 */
static void prv_control_task(void* argument) {
    (void)argument;
    const int64_t overcurrent_window_us = (int64_t)BRUSHED_OVERCURRENT_WINDOW_MS * 1000LL;
    const int64_t stall_window_us = (int64_t)BRUSHED_STALL_WINDOW_MS * 1000LL;

    while (true) {
        int64_t now_us = esp_timer_get_time();

        if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) == pdTRUE) {
            /* 1) 采样 CURR 并做一阶低通。 */
            const float raw_a = brushed_driver_read_current_a(&brushed_.driver);
            brushed_.current_a += (raw_a - brushed_.current_a) * BRUSHED_CURRENT_LPF_ALPHA;

            /* 2) 过流保护：超阈值持续窗口时间即故障停机。 */
            if (brushed_.current_a > brushed_.current_limit_a) {
                if (brushed_.overcurrent_since_us == 0) {
                    brushed_.overcurrent_since_us = now_us;
                } else if ((now_us - brushed_.overcurrent_since_us) >= overcurrent_window_us) {
                    prv_enter_fault_locked("overcurrent");
                }
            } else {
                brushed_.overcurrent_since_us = 0;
            }

            /* 3) 命令消费与心跳。 */
            if (brushed_.request_heartbeat) {
                brushed_.request_heartbeat = false;
                brushed_.last_heartbeat_us = now_us;
            }
            if (brushed_.request_cal) {
                brushed_.request_cal = false;
                if (brushed_.state == BRUSHED_STATE_IDLE) {
                    (void)brushed_driver_calibrate_current_offset(&brushed_.driver);
                    brushed_.telemetry.current_offset_v = brushed_.driver.current_offset_v;
                }
            }
            if (brushed_.request_stop) {
                /* STOP 优先于同拍尚未消费的使能与点动，防止刚停下又被旧命令拉起。 */
                brushed_.request_enable = false;
                brushed_.request_duty = false;
                brushed_.request_stop = false;
                brushed_.request_brake = false;
                if (brushed_.state == BRUSHED_STATE_FAULT) {
                    /* 故障清除条件：电流回落到滞环以下才允许恢复空闲。 */
                    if (brushed_.current_a < (brushed_.current_limit_a * BRUSHED_FAULT_CLEAR_RATIO)) {
                        prv_enter_idle_locked("fault cleared");
                    } else {
                        prv_set_reason("fault: current not recovered");
                        prv_publish_telemetry();
                    }
                } else {
                    prv_enter_idle_locked("stopped by command");
                }
            }
            if (brushed_.request_brake && (brushed_.state == BRUSHED_STATE_RUNNING)) {
                brushed_.request_brake = false;
                brushed_driver_set_output(&brushed_.driver, BRUSHED_OUTPUT_BRAKE, 0.0f);
                brushed_.direction = 0;
                brushed_.duty_pct = 0.0f;
                brushed_.velocity_rad_s = 0.0f;
                prv_reset_velocity_pi_locked();
                prv_set_reason("brake");
            } else {
                brushed_.request_brake = false;
            }
            if (brushed_.request_duty) {
                brushed_.request_duty = false;
                brushed_.mode = BRUSHED_MODE_DUTY;
                prv_reset_velocity_pi_locked();
                /* 逻辑方向与接口一致：+1 抬头、-1 低头，0 视为停止。 */
                const double sign = (brushed_.request_duty_dir > 0)
                                        ? 1.0
                                        : ((brushed_.request_duty_dir < 0) ? -1.0 : 0.0);
                brushed_.target = (double)brushed_.request_duty_pct * sign;
                brushed_.state = BRUSHED_STATE_RUNNING;
                brushed_.output_enabled = true;
                brushed_.last_heartbeat_us = now_us;
                /* 零参考保持上电累计值，直接占空比命令不再清零编码器。 */
                prv_set_reason("duty");
            }
            if (brushed_.request_mode) {
                brushed_.request_mode = false;
                if (brushed_.state != BRUSHED_STATE_FAULT) {
                    /* 串口、PTZ 和下一条普通轨迹均恢复原有位置控制。 */
                    brushed_.precision_active = false;
                    brushed_.coast_ticks = 0U;
                    prv_reset_velocity_pi_locked();
                    brushed_.mode = brushed_.request_mode_value;
                    brushed_.target = brushed_.request_mode_target;
                    brushed_.last_heartbeat_us = now_us;
                    /* 零参考保持上电累计值，绝对位置目标跨 MODE/使能有效。 */
                    prv_set_reason("mode configured");
                    APP_LOGI(TAG, "mode configured, mode=%d target=%.4f", (int)brushed_.mode,
                             brushed_.target);
                }
            }
            if (brushed_.request_target) {
                brushed_.request_target = false;
                if (brushed_.state == BRUSHED_STATE_RUNNING) {
                    /* 重复刷新同一末段目标不能重置滑行等待。 */
                    if (brushed_.precision_active != brushed_.request_precision) {
                        brushed_.coast_ticks = 0U;
                    }
                    brushed_.precision_active = brushed_.request_precision;
                    brushed_.target = brushed_.request_target_value;
                    brushed_.telemetry.ble_consumed = brushed_.target_token;
                }
            }
            if (brushed_.request_enable) {
                brushed_.request_enable = false;
                if (brushed_.enable_value) {
                    /* 旧使能不能在保护触发后自动清故障，恢复仍由显式 STOP 处理。 */
                    if (brushed_.state == BRUSHED_STATE_IDLE) {
                        brushed_.state = BRUSHED_STATE_RUNNING;
                        brushed_.output_enabled = true;
                        brushed_.last_heartbeat_us = now_us;
                        prv_reset_velocity_pi_locked();
                        /* 使能不再清零编码器，保留上电以来的绝对位置。 */
                        prv_set_reason("running");
                    }
                } else {
                    if (brushed_.state != BRUSHED_STATE_FAULT) {
                        prv_enter_idle_locked("disabled by command");
                    } else if (brushed_.driver.drive_enabled) {
                        /* 关断写入失败时在故障态重试，不改变故障原因。 */
                        brushed_driver_set_output(&brushed_.driver, BRUSHED_OUTPUT_COAST, 0.0f);
                    }
                }
            }

            /* 4) 仅有效计数参与误差和实际时间窗口速度计算。 */
            prv_sample_position_locked(now_us);

            /* 5) 执行输出与堵转检测。 */
            if (brushed_.state == BRUSHED_STATE_RUNNING) {
                if ((now_us - brushed_.last_heartbeat_us) > (int64_t)BRUSHED_HEARTBEAT_TIMEOUT_US) {
                    prv_enter_idle_locked("heartbeat timeout");
                } else {
                    prv_apply_output_locked(brushed_.sample_dt_s);
                    /* 堵转检测：占空比持续作用而编码器位移不足 → FAULT（spec 4）。 */
                    if (brushed_.encoder_ok && (brushed_.direction != 0) &&
                        (brushed_.duty_pct >= BRUSHED_STALL_DUTY_PCT)) {
                        const int32_t moved = brushed_.encoder_count - brushed_.stall_ref_count;
                        if ((brushed_.stall_since_us == 0) || (moved > BRUSHED_STALL_MIN_COUNTS) ||
                            (moved < -BRUSHED_STALL_MIN_COUNTS)) {
                            /* 位移充足：以当前位置重建窗口起点。 */
                            brushed_.stall_since_us = now_us;
                            brushed_.stall_ref_count = brushed_.encoder_count;
                        } else if ((now_us - brushed_.stall_since_us) >= stall_window_us) {
                            prv_enter_fault_locked("stall detected");
                        }
                    } else {
                        brushed_.stall_since_us = 0;
                    }
                }
            }

            /* 同一把锁内确认控制器和桥驱动。关断失败时保持请求，下拍重试。 */
            if (brushed_.disable_token != 0U) {
                if (!brushed_.output_enabled && !brushed_.driver.drive_enabled) {
                    if (brushed_.telemetry.ble_consumed != brushed_.disable_token) {
                        APP_LOGD(TAG, "BLE coast confirmed token=%lu", (unsigned long)brushed_.disable_token);
                    }
                    brushed_.telemetry.ble_consumed = brushed_.disable_token;
                    brushed_.disable_token = 0U;
                } else {
                    brushed_.request_enable = true;
                    brushed_.enable_value = false;
                }
            }
            prv_publish_telemetry();
            xSemaphoreGive(brushed_.lock);
        }

        vTaskDelay(pdMS_TO_TICKS(1000U / (uint32_t)BRUSHED_CONTROL_TASK_HZ));
    }
}

esp_err_t brushed_motor_init(void) {
    if (brushed_.initialized) {
        return ESP_OK;
    }

    memset(&brushed_, 0, sizeof(brushed_));
    brushed_.lock = xSemaphoreCreateMutex();
    if (brushed_.lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = brushed_driver_init(&g_brushed_hw_config, BRUSHED_PWM_FREQ_HZ, &brushed_.driver);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "driver init failed, err=%d", (int)err);
        vSemaphoreDelete(brushed_.lock);
        brushed_.lock = NULL;
        return err;
    }

    brushed_.mode = BRUSHED_MODE_DUTY;
    brushed_.state = BRUSHED_STATE_IDLE;
    brushed_.current_limit_a = BRUSHED_DEFAULT_CURRENT_LIMIT_A;
    brushed_.velocity_kp = BRUSHED_DEFAULT_VELOCITY_KP;
    brushed_.velocity_ki = BRUSHED_DEFAULT_VELOCITY_KI;
    brushed_.velocity_limit_rpm = BRUSHED_MAX_SPEED_RPM;
    prv_reset_velocity_history_locked();
    /* 编码器初始化失败不阻断电机开环功能，但实测反馈与堵转检测不可用。 */
    const esp_err_t enc_err = brushed_encoder_init();
    brushed_.encoder_ok = (enc_err == ESP_OK);
    brushed_.encoder_inverted = brushed_encoder_is_inverted();
    if (enc_err != ESP_OK) {
        APP_LOGE(TAG, "encoder init failed err=%d, measured feedback unavailable", (int)enc_err);
    }
    prv_set_reason("ok");
    brushed_.initialized = true;
    prv_publish_telemetry();

    const BaseType_t created = xTaskCreate(prv_control_task, "brushed_motor",
                                           BRUSHED_CONTROL_TASK_STACK_BYTES, NULL,
                                           BRUSHED_CONTROL_TASK_PRIORITY, &brushed_.task);
    if (created != pdPASS) {
        APP_LOGE(TAG, "control task create failed");
        brushed_driver_deinit(&brushed_.driver);
        brushed_.initialized = false;
        vSemaphoreDelete(brushed_.lock);
        brushed_.lock = NULL;
        return ESP_ERR_NO_MEM;
    }

    APP_LOGI(TAG, "brushed motor ready, pwm=%uHz encoder=%d(%d counts/rev) ovc=%.1fA/%ums "
             "stall=%.0f%%/%ums",
             (unsigned)BRUSHED_PWM_FREQ_HZ, brushed_.encoder_ok ? 1 : 0,
             BRUSHED_ENCODER_COUNTS_PER_REV, (double)brushed_.current_limit_a,
             BRUSHED_OVERCURRENT_WINDOW_MS, (double)BRUSHED_STALL_DUTY_PCT,
             BRUSHED_STALL_WINDOW_MS);
    /* 打印有载/空载速度基准与位置环参数，便于实机核对占空比标定。 */
    APP_LOGI(TAG, "speed baseline=%.1fRPM at %.0f%% duty (no_load=%.1fRPM), pos_kp=%.1f/s min_duty=%.0f%%",
             (double)BRUSHED_MAX_SPEED_RPM, (double)BRUSHED_DUTY_LIMIT_PCT,
             (double)(BRUSHED_NO_LOAD_MAX_SPEED_RAD_S / FOC_RPM_TO_RAD_S),
             (double)BRUSHED_POSITION_KP_PER_S, (double)BRUSHED_POSITION_MIN_DUTY_PCT);
    APP_LOGI(TAG, "logical direction: positive=up(PWM2), negative=down(PWM1)");
    APP_LOGI(TAG, "precision positioning tolerance=%d cdeg, pulse=1 tick coast=3 ticks",
             BRUSHED_PRECISION_TOLERANCE_CDEG);
    APP_LOGI(TAG, "velocity closed-loop enabled, window=%lldms kp=%.2f ki=%.2f",
             (long long)(BRUSHED_VELOCITY_WINDOW_US / 1000LL), (double)brushed_.velocity_kp,
             (double)brushed_.velocity_ki);
    return ESP_OK;
}

bool brushed_motor_is_ready(void) {
    if (!brushed_.initialized || (brushed_.lock == NULL)) {
        return false;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) != pdTRUE) {
        return false;
    }
    const bool ready = (brushed_.state != BRUSHED_STATE_FAULT);
    xSemaphoreGive(brushed_.lock);
    return ready;
}

/* 将速度模式目标限幅到当前运行限幅（默认 ±16 RPM，调用方持锁）。 */
static double prv_clamp_velocity_target(double target) {
    const double limit = (double)brushed_.velocity_limit_rpm;
    if (target > limit) {
        APP_LOGW(TAG, "velocity target %.2fRPM clamped to %.2fRPM", target, limit);
        return limit;
    }
    if (target < -limit) {
        APP_LOGW(TAG, "velocity target %.2fRPM clamped to %.2fRPM", target, -limit);
        return -limit;
    }
    return target;
}

esp_err_t brushed_motor_set_mode(brushed_mode_t mode, double target) {
    if (!brushed_.initialized || !isfinite(target)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 速度模式入口统一限幅到当前运行限幅，位置模式目标保持绝对角度。 */
    if (mode == BRUSHED_MODE_VELOCITY) {
        target = prv_clamp_velocity_target(target);
    }
    brushed_.request_mode = true;
    brushed_.request_mode_value = mode;
    brushed_.request_mode_target = target;
    xSemaphoreGive(brushed_.lock);
    return ESP_OK;
}

esp_err_t brushed_motor_set_velocity_pi(float kp, float ki) {
    if (!isfinite(kp) || !isfinite(ki) || (kp < 0.0f) || (kp > BRUSHED_VELOCITY_KP_MAX) ||
        (ki < 0.0f) || (ki > BRUSHED_VELOCITY_KI_MAX)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!brushed_.initialized || (brushed_.lock == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    brushed_.velocity_kp = kp;
    brushed_.velocity_ki = ki;
    /* 改参时清空积分，避免旧积分叠加到新参数上产生瞬时冲击。 */
    brushed_.velocity_integral = 0.0f;
    prv_publish_telemetry();
    xSemaphoreGive(brushed_.lock);
    APP_LOGI(TAG, "velocity pi set kp=%.4f ki=%.4f", (double)kp, (double)ki);
    return ESP_OK;
}

esp_err_t brushed_motor_set_velocity_limit_rpm(float limit_rpm) {
    if (!isfinite(limit_rpm) || (limit_rpm < BRUSHED_VELOCITY_LIMIT_MIN_RPM) ||
        (limit_rpm > BRUSHED_VELOCITY_LIMIT_MAX_RPM)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!brushed_.initialized || (brushed_.lock == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    brushed_.velocity_limit_rpm = limit_rpm;
    /* 速度模式旧目标/排队目标超过新限幅时同步收敛，避免下发后仍执行更高速度。 */
    if (brushed_.mode == BRUSHED_MODE_VELOCITY) {
        if (brushed_.target > (double)limit_rpm) {
            brushed_.target = (double)limit_rpm;
        } else if (brushed_.target < -(double)limit_rpm) {
            brushed_.target = -(double)limit_rpm;
        }
    }
    if (brushed_.request_mode && (brushed_.request_mode_value == BRUSHED_MODE_VELOCITY)) {
        if (brushed_.request_mode_target > (double)limit_rpm) {
            brushed_.request_mode_target = (double)limit_rpm;
        } else if (brushed_.request_mode_target < -(double)limit_rpm) {
            brushed_.request_mode_target = -(double)limit_rpm;
        }
    }
    if (brushed_.request_target && (brushed_.mode == BRUSHED_MODE_VELOCITY)) {
        if (brushed_.request_target_value > (double)limit_rpm) {
            brushed_.request_target_value = (double)limit_rpm;
        } else if (brushed_.request_target_value < -(double)limit_rpm) {
            brushed_.request_target_value = -(double)limit_rpm;
        }
    }
    prv_publish_telemetry();
    xSemaphoreGive(brushed_.lock);
    APP_LOGI(TAG, "velocity limit set to %.2fRPM", (double)limit_rpm);
    return ESP_OK;
}

esp_err_t brushed_motor_get_velocity_limit_rpm(float* limit_rpm) {
    if (limit_rpm == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!brushed_.initialized || (brushed_.lock == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    *limit_rpm = brushed_.velocity_limit_rpm;
    xSemaphoreGive(brushed_.lock);
    return ESP_OK;
}

/* 缓存目标和采样要求，二者必须由控制任务在同一拍消费。 */
static esp_err_t prv_queue_target(double target, bool precision, uint32_t token) {
    if (!brushed_.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!isfinite(target)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    const bool can_position = (brushed_.mode == BRUSHED_MODE_POSITION) && brushed_.position_valid;
    const bool running = (brushed_.state == BRUSHED_STATE_RUNNING) &&
                         (brushed_.disable_token == 0U) && (!precision || can_position);
    if (running) {
        /* 运行中速度目标同样限幅到 ±16 RPM，位置目标保持绝对角度。 */
        if (brushed_.mode == BRUSHED_MODE_VELOCITY) {
            target = prv_clamp_velocity_target(target);
        }
        brushed_.target_token = token;
        brushed_.request_precision = precision;
        brushed_.request_target = true;
        brushed_.request_target_value = target;
    }
    xSemaphoreGive(brushed_.lock);
    return running ? ESP_OK : ESP_ERR_INVALID_STATE;
}

/* 普通在线目标沿用原有死区。 */
esp_err_t brushed_motor_set_target(double target) {
    return prv_queue_target(target, false, 0U);
}

/* 后端实际采用时才回显内部序号。 */
esp_err_t brushed_motor_submit_target(double target, uint32_t token) {
    return token != 0U ? prv_queue_target(target, false, token) : ESP_ERR_INVALID_ARG;
}

/* 精定位参数只影响 BLE 末段，停止后仍为 EN=0。 */
esp_err_t brushed_motor_set_precision_target(double target_rad) {
    return prv_queue_target(target_rad, true, 0U);
}

esp_err_t brushed_motor_set_duty(int8_t direction, float duty_pct) {
    if (!isfinite(duty_pct)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    brushed_.request_duty = true;
    /* 与接口说明一致：+1 正转、-1 反转，0 表示停止输出。 */
    brushed_.request_duty_dir = (direction > 0) ? 1 : ((direction < 0) ? -1 : 0);
    float clamped = duty_pct;
    if (clamped < 0.0f) {
        clamped = 0.0f;
    }
    if (clamped > BRUSHED_DUTY_LIMIT_PCT) {
        clamped = BRUSHED_DUTY_LIMIT_PCT;
    }
    brushed_.request_duty_pct = clamped;
    xSemaphoreGive(brushed_.lock);
    return ESP_OK;
}

/* 关断命令与其确认序号一次性入槽，普通使能不能抢占待确认的关断。 */
static esp_err_t prv_queue_enable(bool enabled, uint32_t token) {
    if (!brushed_.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 故障态使能被拒绝且不入队：故障清除需走 STOP（电流回落后）再使能，
     * 避免调用方收到错误后电机仍被队列请求意外启动。 */
    if (enabled && ((brushed_.state == BRUSHED_STATE_FAULT) || (brushed_.disable_token != 0U))) {
        xSemaphoreGive(brushed_.lock);
        return ESP_ERR_INVALID_STATE;
    }
    /* 关断撤销尚未消费的模式与目标，故障恢复仍由显式 STOP 决定。 */
    if (!enabled) {
        if (token != 0U) {
            brushed_.disable_token = token;
        }
        if (brushed_.request_mode || brushed_.request_target || brushed_.request_duty) {
            APP_LOGD(TAG, "disable cancelled pending commands mode=%u target=%u",
                     (unsigned)brushed_.request_mode, (unsigned)brushed_.request_target);
        }
        brushed_.request_mode = false;
        brushed_.request_target = false;
        brushed_.request_duty = false;
        brushed_.request_brake = false;
    }
    brushed_.request_enable = true;
    brushed_.enable_value = enabled;
    xSemaphoreGive(brushed_.lock);
    return ESP_OK;
}

/* 普通启停不改变 BLE 确认序号。 */
esp_err_t brushed_motor_set_enabled(bool enabled) {
    return prv_queue_enable(enabled, 0U);
}

/* 保留保护故障，依靠控制任务实际消费后确认滑行。 */
esp_err_t brushed_motor_end_motion(uint32_t token) {
    if (token == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    return prv_queue_enable(false, token);
}

/* 普通运行心跳不能替代 BLE 的会话续期。 */
void brushed_motor_heartbeat(void) {
    if (brushed_.lock == NULL) {
        return;
    }
    if (xSemaphoreTake(brushed_.lock, 0) == pdTRUE) {
        brushed_.request_heartbeat = true;
        xSemaphoreGive(brushed_.lock);
    }
}

void brushed_motor_stop(void) {
    if (brushed_.lock == NULL) {
        return;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) == pdTRUE) {
        brushed_.request_stop = true;
        xSemaphoreGive(brushed_.lock);
    }
}

void brushed_motor_brake(void) {
    if (brushed_.lock == NULL) {
        return;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) == pdTRUE) {
        brushed_.request_brake = true;
        xSemaphoreGive(brushed_.lock);
    }
}

esp_err_t brushed_motor_calibrate_current(void) {
    if (!brushed_.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    const bool idle = (brushed_.state == BRUSHED_STATE_IDLE);
    if (idle) {
        brushed_.request_cal = true;
    }
    xSemaphoreGive(brushed_.lock);
    return idle ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t brushed_motor_zero_position(void) {
    if (!brushed_.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 运行中清零会造成位置目标跳变，仅允许空闲态显式重建零参考。 */
    if (brushed_.state != BRUSHED_STATE_IDLE) {
        xSemaphoreGive(brushed_.lock);
        return ESP_ERR_INVALID_STATE;
    }
    if (brushed_.encoder_ok) {
        brushed_encoder_reset();
    }
    brushed_.position_rad = 0.0;
    prv_reset_velocity_history_locked();
    prv_reset_velocity_pi_locked();
    brushed_.encoder_count = 0;
    brushed_.stall_ref_count = 0;
    brushed_.stall_since_us = 0;
    brushed_.position_valid = false;
    prv_publish_telemetry();
    xSemaphoreGive(brushed_.lock);
    APP_LOGI(TAG, "position zero reference reset");
    return ESP_OK;
}

void brushed_motor_get_telemetry(brushed_telemetry_t* telemetry) {
    if ((telemetry == NULL) || (brushed_.lock == NULL)) {
        return;
    }
    if (xSemaphoreTake(brushed_.lock, portMAX_DELAY) == pdTRUE) {
        *telemetry = brushed_.telemetry;
        telemetry->current_offset_v = brushed_.driver.current_offset_v;
        xSemaphoreGive(brushed_.lock);
    }
}

uint32_t brushed_motor_get_stack_high_water_mark(void) {
    if (brushed_.task == NULL) {
        return 0U;
    }
    return (uint32_t)uxTaskGetStackHighWaterMark(brushed_.task);
}
