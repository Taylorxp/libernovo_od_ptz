/**
 * @file brushed_motor.c
 * @brief 有刷电机 3 控制层实现：编码器实测反馈、位置闭环、堵转/过流保护与心跳超时。
 *
 * 100 Hz 控制任务独占驱动输出；参数、命令与遥测由互斥锁保护。
 * 编码器累计计数在每次进入执行（使能或直接占空比命令）时清零重建零
 * 参考，上层（stand/PTZ）在使能后捕获零点，语义与 FOC 对齐零点一致。
 * 位置与速度遥测来自编码器实测；POSITION 模式以实测位置做 P 控制。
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

static const char* TAG = "[brushed_motor]";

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
    BRUSHED_PWM_FREQ_HZ = 8000,          /*!< YF-80 推荐 5~10 kHz 内取 8 kHz。 */
    BRUSHED_CONTROL_TASK_HZ = 100,       /*!< 控制周期 10 ms。 */
    BRUSHED_CONTROL_TASK_STACK_BYTES = 4096,
    BRUSHED_CONTROL_TASK_PRIORITY = 9,   /* 略低于 FOC 控制任务（10）。 */
    BRUSHED_HEARTBEAT_TIMEOUT_US = 1500000,
    BRUSHED_OVERCURRENT_WINDOW_MS = 500,
    BRUSHED_STALL_WINDOW_MS = 1000,      /*!< 堵转判定窗口。 */
};

/* 编码器换算：1 count 对应输出轴弧度（2π/4488）。 */
#define BRUSHED_ENCODER_RAD_PER_COUNT ((float)(2.0 * M_PI / (double)BRUSHED_ENCODER_COUNTS_PER_REV))
/* 速度实测一阶低通系数（100Hz 下时间常数约 23ms）。 */
#define BRUSHED_VELOCITY_LPF_ALPHA 0.3f

#define BRUSHED_DEFAULT_CURRENT_LIMIT_A 8.0f
/* 位置执行器：占空比 = K_p * |误差|，限幅 97%。 */
#define BRUSHED_POSITION_KP_PCT_PER_RAD 200.0f
#define BRUSHED_CURRENT_LPF_ALPHA 0.3f
/* 故障清除的电流回滞：低于阈值的 80% 才允许恢复。 */
#define BRUSHED_FAULT_CLEAR_RATIO 0.8f
/* 堵转检测：占空比 ≥30% 持续 ≥1s 且窗口内位移 < 0.05 rad（输出轴）→ FAULT。 */
#define BRUSHED_STALL_DUTY_PCT 30.0f
#define BRUSHED_STALL_MIN_RAD 0.05f
#define BRUSHED_STALL_MIN_COUNTS \
    ((int32_t)((BRUSHED_STALL_MIN_RAD) / (BRUSHED_ENCODER_RAD_PER_COUNT)))

/** 控制层共享状态，全部字段由互斥锁保护。 */
typedef struct {
    brushed_driver_t driver;          /*!< 底层驱动实例。 */
    SemaphoreHandle_t lock;           /*!< 互斥锁。 */
    TaskHandle_t task;                /*!< 控制任务句柄。 */
    bool initialized;                 /*!< 初始化是否成功。 */

    /* 命令请求（控制台/BLE 上下文写入，控制任务消费）。 */
    bool request_stop;                /*!< 停止请求。 */
    bool request_brake;               /*!< 刹车请求。 */
    bool request_enable;              /*!< 使能请求（值见 enable_value）。 */
    bool enable_value;
    bool request_mode;                /*!< 模式配置请求。 */
    brushed_mode_t request_mode_value;
    double request_mode_target;
    bool request_target;              /*!< 目标更新请求。 */
    double request_target_value;
    bool request_duty;                /*!< 直接占空比请求。 */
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
    bool encoder_ok;                  /*!< 编码器初始化成功。 */
    bool encoder_inverted;            /*!< 极性翻转镜像（遥测用）。 */
    bool position_valid;              /*!< 零参考重建后已有一次有效采样。 */
    int32_t encoder_count;            /*!< 最近一次采样累计计数。 */
    int32_t stall_ref_count;          /*!< 堵转窗口起点计数。 */
    int64_t stall_since_us;           /*!< 堵转窗口起点时间。 */
    int64_t last_heartbeat_us;
    int64_t overcurrent_since_us;
    uint32_t fault_stops;
    char stop_reason[BRUSHED_STOP_REASON_MAX_BYTES];
    brushed_telemetry_t telemetry;    /*!< 最近一次发布的遥测快照。 */
} brushed_motor_context_t;

static brushed_motor_context_t s_brushed;

/* 将停止原因写入上下文（调用方持锁）。 */
static void prv_set_reason(const char* reason) {
    (void)snprintf(s_brushed.stop_reason, sizeof(s_brushed.stop_reason), "%s",
                   (reason != NULL) ? reason : "");
}

/* 发布遥测快照（调用方持锁）。 */
static void prv_publish_telemetry(void) {
    brushed_telemetry_t* out = &s_brushed.telemetry;
    out->timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
    out->mode = s_brushed.mode;
    out->state = s_brushed.state;
    out->is_enabled = s_brushed.output_enabled;
    out->direction = s_brushed.direction;
    out->duty_pct = s_brushed.duty_pct;
    out->position_rad = s_brushed.position_rad;
    out->velocity_rad_s = s_brushed.velocity_rad_s;
    out->target = s_brushed.target;
    out->current_a = s_brushed.current_a;
    out->current_limit_a = s_brushed.current_limit_a;
    out->encoder_count = s_brushed.encoder_count;
    out->encoder_ok = s_brushed.encoder_ok;
    out->encoder_inverted = s_brushed.encoder_inverted;
    out->driver_ok = s_brushed.initialized;
    out->fault_stops = s_brushed.fault_stops;
    out->stop_reason[0] = '\0';
    strncat(out->stop_reason, s_brushed.stop_reason, sizeof(out->stop_reason) - 1U);
}

/* 进入滑行并回到空闲态（调用方持锁）。 */
static void prv_enter_idle_locked(const char* reason) {
    brushed_driver_set_output(&s_brushed.driver, BRUSHED_OUTPUT_COAST, 0.0f);
    s_brushed.state = BRUSHED_STATE_IDLE;
    s_brushed.output_enabled = false;
    s_brushed.direction = 0;
    s_brushed.duty_pct = 0.0f;
    s_brushed.velocity_rad_s = 0.0f;
    prv_set_reason(reason);
    prv_publish_telemetry();
}

/* 进入故障态：滑行输出并累计故障次数（调用方持锁）。 */
static void prv_enter_fault_locked(const char* reason) {
    brushed_driver_set_output(&s_brushed.driver, BRUSHED_OUTPUT_COAST, 0.0f);
    s_brushed.state = BRUSHED_STATE_FAULT;
    s_brushed.output_enabled = false;
    s_brushed.direction = 0;
    s_brushed.duty_pct = 0.0f;
    s_brushed.velocity_rad_s = 0.0f;
    ++s_brushed.fault_stops;
    prv_set_reason(reason);
    prv_publish_telemetry();
    APP_LOGW(TAG, "fault stop: %s, current=%.2fA", reason, (double)s_brushed.current_a);
}

/* 按当前模式计算本拍输出（调用方持锁）。 */
static void prv_apply_output_locked(float dt_s) {
    float duty = 0.0f;
    int8_t direction = 0;

    switch (s_brushed.mode) {
        case BRUSHED_MODE_DUTY:
            duty = (float)s_brushed.target;
            direction = (duty > 0.0f) ? 1 : ((duty < 0.0f) ? -1 : 0);
            duty = fabsf(duty);
            break;
        case BRUSHED_MODE_VELOCITY: {
            /* 速度开环：按满速规格（21RPM）折算占空比，编码器反馈遥测实际速度。 */
            const double speed_rad_s = s_brushed.target * (double)FOC_RPM_TO_RAD_S;
            direction = (speed_rad_s > 0.0) ? 1 : ((speed_rad_s < 0.0) ? -1 : 0);
            const double frac = fabs(speed_rad_s) / (double)BRUSHED_FULL_SPEED_RAD_S;
            duty = (float)(frac * 100.0);
            break;
        }
        case BRUSHED_MODE_POSITION: {
            const double error_rad = s_brushed.target - s_brushed.position_rad;
            if (fabs(error_rad) > (double)BRUSHED_POSITION_DEADBAND_RAD) {
                direction = (error_rad > 0.0) ? 1 : -1;
                duty = (float)fabs(error_rad) * BRUSHED_POSITION_KP_PCT_PER_RAD;
            }
            break;
        }
        default:
            break;
    }

    /* 驱动层对 0~97% 再做一次硬限幅，此处先归一化。 */
    if (!isfinite(duty) || (duty < 0.0f)) {
        duty = 0.0f;
    }
    if (duty > 97.0f) {
        duty = 97.0f;
    }
    s_brushed.duty_pct = duty;
    s_brushed.direction = direction;

    if (direction > 0) {
        brushed_driver_set_output(&s_brushed.driver, BRUSHED_OUTPUT_FORWARD, duty);
    } else if (direction < 0) {
        brushed_driver_set_output(&s_brushed.driver, BRUSHED_OUTPUT_REVERSE, duty);
    } else {
        /* 到位或零目标：按停止语义进入滑行（EN=0）。 */
        brushed_driver_set_output(&s_brushed.driver, BRUSHED_OUTPUT_COAST, 0.0f);
    }

    (void)dt_s; /* 位置/速度由编码器采样提供，本函数不再推算。 */
}

/* 重建位置零参考：清零编码器累计计数并复位速度与堵转窗口（调用方持锁）。 */
static void prv_reset_position_locked(void) {
    if (s_brushed.encoder_ok) {
        brushed_encoder_reset();
    }
    s_brushed.position_rad = 0.0;
    s_brushed.velocity_rad_s = 0.0f;
    s_brushed.position_valid = false;
    s_brushed.stall_since_us = 0;
}

/* 控制任务主体：消费命令、执行输出、采样电流/编码器并做保护判断。 */
static void prv_control_task(void* argument) {
    (void)argument;
    const float dt_s = 1.0f / (float)BRUSHED_CONTROL_TASK_HZ;
    const int64_t overcurrent_window_us = (int64_t)BRUSHED_OVERCURRENT_WINDOW_MS * 1000LL;
    const int64_t stall_window_us = (int64_t)BRUSHED_STALL_WINDOW_MS * 1000LL;

    while (true) {
        int64_t now_us = esp_timer_get_time();

        if (xSemaphoreTake(s_brushed.lock, portMAX_DELAY) == pdTRUE) {
            /* 1) 采样 CURR 并做一阶低通。 */
            const float raw_a = brushed_driver_read_current_a(&s_brushed.driver);
            s_brushed.current_a += (raw_a - s_brushed.current_a) * BRUSHED_CURRENT_LPF_ALPHA;

            /* 2) 过流保护：超阈值持续窗口时间即故障停机。 */
            if (s_brushed.current_a > s_brushed.current_limit_a) {
                if (s_brushed.overcurrent_since_us == 0) {
                    s_brushed.overcurrent_since_us = now_us;
                } else if ((now_us - s_brushed.overcurrent_since_us) >= overcurrent_window_us) {
                    prv_enter_fault_locked("overcurrent");
                }
            } else {
                s_brushed.overcurrent_since_us = 0;
            }

            /* 3) 命令消费与心跳。 */
            if (s_brushed.request_heartbeat) {
                s_brushed.request_heartbeat = false;
                s_brushed.last_heartbeat_us = now_us;
            }
            if (s_brushed.request_cal) {
                s_brushed.request_cal = false;
                if (s_brushed.state == BRUSHED_STATE_IDLE) {
                    (void)brushed_driver_calibrate_current_offset(&s_brushed.driver);
                    s_brushed.telemetry.current_offset_v = s_brushed.driver.current_offset_v;
                }
            }
            if (s_brushed.request_stop) {
                s_brushed.request_stop = false;
                s_brushed.request_brake = false;
                if (s_brushed.state == BRUSHED_STATE_FAULT) {
                    /* 故障清除条件：电流回落到滞环以下才允许恢复空闲。 */
                    if (s_brushed.current_a < (s_brushed.current_limit_a * BRUSHED_FAULT_CLEAR_RATIO)) {
                        prv_enter_idle_locked("fault cleared");
                    } else {
                        prv_set_reason("fault: current not recovered");
                        prv_publish_telemetry();
                    }
                } else {
                    prv_enter_idle_locked("stopped by command");
                }
            }
            if (s_brushed.request_brake && (s_brushed.state == BRUSHED_STATE_RUNNING)) {
                s_brushed.request_brake = false;
                brushed_driver_set_output(&s_brushed.driver, BRUSHED_OUTPUT_BRAKE, 0.0f);
                s_brushed.direction = 0;
                s_brushed.duty_pct = 0.0f;
                s_brushed.velocity_rad_s = 0.0f;
                prv_set_reason("brake");
            } else {
                s_brushed.request_brake = false;
            }
            if (s_brushed.request_duty) {
                s_brushed.request_duty = false;
                s_brushed.mode = BRUSHED_MODE_DUTY;
                s_brushed.target =
                    (double)s_brushed.request_duty_pct * ((s_brushed.request_duty_dir >= 0) ? 1.0 : -1.0);
                s_brushed.state = BRUSHED_STATE_RUNNING;
                s_brushed.output_enabled = true;
                s_brushed.last_heartbeat_us = now_us;
                /* 编码器零参考在每次进入执行时重建（spec 3.4）。 */
                prv_reset_position_locked();
                prv_set_reason("duty");
            }
            if (s_brushed.request_mode) {
                s_brushed.request_mode = false;
                if (s_brushed.state != BRUSHED_STATE_FAULT) {
                    s_brushed.mode = s_brushed.request_mode_value;
                    s_brushed.target = s_brushed.request_mode_target;
                    s_brushed.last_heartbeat_us = now_us;
                    /* 每次下发 MODE 进入执行时重建编码器零参考（spec 3.4）。 */
                    prv_reset_position_locked();
                    prv_set_reason("mode configured");
                }
            }
            if (s_brushed.request_target) {
                s_brushed.request_target = false;
                if (s_brushed.state == BRUSHED_STATE_RUNNING) {
                    s_brushed.target = s_brushed.request_target_value;
                }
            }
            if (s_brushed.request_enable) {
                s_brushed.request_enable = false;
                if (s_brushed.enable_value) {
                    if (s_brushed.state == BRUSHED_STATE_FAULT) {
                        if (s_brushed.current_a < (s_brushed.current_limit_a * BRUSHED_FAULT_CLEAR_RATIO)) {
                            prv_enter_idle_locked("fault cleared");
                        }
                    }
                    if (s_brushed.state == BRUSHED_STATE_IDLE) {
                        s_brushed.state = BRUSHED_STATE_RUNNING;
                        s_brushed.output_enabled = true;
                        s_brushed.last_heartbeat_us = now_us;
                        /* 编码器零参考在每次使能时重建（spec 3.4）。 */
                        prv_reset_position_locked();
                        prv_set_reason("running");
                    }
                } else {
                    if (s_brushed.state != BRUSHED_STATE_FAULT) {
                        prv_enter_idle_locked("disabled by command");
                    }
                }
            }

            /* 4) 编码器实测：累计计数 → 实测位置与差分低通速度。
             * 采样放在命令消费之后，零参考重建（MODE/使能/占空比）立即生效，
             * position_valid=false 避免清零瞬间产生速度尖峰。 */
            if (s_brushed.encoder_ok) {
                const int32_t count = brushed_encoder_get_count();
                s_brushed.encoder_count = count;
                s_brushed.encoder_inverted = brushed_encoder_is_inverted();
                const double pos_rad = (double)count * (double)BRUSHED_ENCODER_RAD_PER_COUNT;
                if (s_brushed.position_valid) {
                    const float inst_vel = (float)((pos_rad - s_brushed.position_rad) / (double)dt_s);
                    s_brushed.velocity_rad_s +=
                        (inst_vel - s_brushed.velocity_rad_s) * BRUSHED_VELOCITY_LPF_ALPHA;
                }
                s_brushed.position_rad = pos_rad;
                s_brushed.position_valid = true;
            }

            /* 5) 执行输出与堵转检测。 */
            if (s_brushed.state == BRUSHED_STATE_RUNNING) {
                if ((now_us - s_brushed.last_heartbeat_us) > (int64_t)BRUSHED_HEARTBEAT_TIMEOUT_US) {
                    prv_enter_idle_locked("heartbeat timeout");
                } else {
                    prv_apply_output_locked(dt_s);
                    /* 堵转检测：占空比持续作用而编码器位移不足 → FAULT（spec 4）。 */
                    if (s_brushed.encoder_ok && (s_brushed.direction != 0) &&
                        (s_brushed.duty_pct >= BRUSHED_STALL_DUTY_PCT)) {
                        const int32_t moved = s_brushed.encoder_count - s_brushed.stall_ref_count;
                        if ((s_brushed.stall_since_us == 0) || (moved > BRUSHED_STALL_MIN_COUNTS) ||
                            (moved < -BRUSHED_STALL_MIN_COUNTS)) {
                            /* 位移充足：以当前位置重建窗口起点。 */
                            s_brushed.stall_since_us = now_us;
                            s_brushed.stall_ref_count = s_brushed.encoder_count;
                        } else if ((now_us - s_brushed.stall_since_us) >= stall_window_us) {
                            prv_enter_fault_locked("stall detected");
                        }
                    } else {
                        s_brushed.stall_since_us = 0;
                    }
                }
            }

            prv_publish_telemetry();
            xSemaphoreGive(s_brushed.lock);
        }

        vTaskDelay(pdMS_TO_TICKS(1000U / (uint32_t)BRUSHED_CONTROL_TASK_HZ));
    }
}

esp_err_t brushed_motor_init(void) {
    if (s_brushed.initialized) {
        return ESP_OK;
    }

    memset(&s_brushed, 0, sizeof(s_brushed));
    s_brushed.lock = xSemaphoreCreateMutex();
    if (s_brushed.lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = brushed_driver_init(&g_brushed_hw_config, BRUSHED_PWM_FREQ_HZ, &s_brushed.driver);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "driver init failed, err=%d", (int)err);
        vSemaphoreDelete(s_brushed.lock);
        s_brushed.lock = NULL;
        return err;
    }

    s_brushed.mode = BRUSHED_MODE_DUTY;
    s_brushed.state = BRUSHED_STATE_IDLE;
    s_brushed.current_limit_a = BRUSHED_DEFAULT_CURRENT_LIMIT_A;
    /* 编码器初始化失败不阻断电机开环功能，但实测反馈与堵转检测不可用。 */
    const esp_err_t enc_err = brushed_encoder_init();
    s_brushed.encoder_ok = (enc_err == ESP_OK);
    s_brushed.encoder_inverted = brushed_encoder_is_inverted();
    if (enc_err != ESP_OK) {
        APP_LOGE(TAG, "encoder init failed err=%d, measured feedback unavailable", (int)enc_err);
    }
    prv_set_reason("ok");
    s_brushed.initialized = true;
    prv_publish_telemetry();

    const BaseType_t created = xTaskCreate(prv_control_task, "brushed_motor",
                                           BRUSHED_CONTROL_TASK_STACK_BYTES, NULL,
                                           BRUSHED_CONTROL_TASK_PRIORITY, &s_brushed.task);
    if (created != pdPASS) {
        APP_LOGE(TAG, "control task create failed");
        brushed_driver_deinit(&s_brushed.driver);
        s_brushed.initialized = false;
        vSemaphoreDelete(s_brushed.lock);
        s_brushed.lock = NULL;
        return ESP_ERR_NO_MEM;
    }

    APP_LOGI(TAG, "brushed motor ready, pwm=%uHz encoder=%d(%d counts/rev) ovc=%.1fA/%ums "
             "stall=%.0f%%/%ums",
             (unsigned)BRUSHED_PWM_FREQ_HZ, s_brushed.encoder_ok ? 1 : 0,
             BRUSHED_ENCODER_COUNTS_PER_REV, (double)s_brushed.current_limit_a,
             BRUSHED_OVERCURRENT_WINDOW_MS, (double)BRUSHED_STALL_DUTY_PCT,
             BRUSHED_STALL_WINDOW_MS);
    return ESP_OK;
}

bool brushed_motor_is_ready(void) {
    if (!s_brushed.initialized || (s_brushed.lock == NULL)) {
        return false;
    }
    if (xSemaphoreTake(s_brushed.lock, portMAX_DELAY) != pdTRUE) {
        return false;
    }
    const bool ready = (s_brushed.state != BRUSHED_STATE_FAULT);
    xSemaphoreGive(s_brushed.lock);
    return ready;
}

esp_err_t brushed_motor_set_mode(brushed_mode_t mode, double target) {
    if (!s_brushed.initialized || !isfinite(target)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(s_brushed.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    s_brushed.request_mode = true;
    s_brushed.request_mode_value = mode;
    s_brushed.request_mode_target = target;
    xSemaphoreGive(s_brushed.lock);
    return ESP_OK;
}

esp_err_t brushed_motor_set_target(double target) {
    if (!isfinite(target)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(s_brushed.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    const bool running = (s_brushed.state == BRUSHED_STATE_RUNNING);
    if (running) {
        s_brushed.request_target = true;
        s_brushed.request_target_value = target;
    }
    xSemaphoreGive(s_brushed.lock);
    return running ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t brushed_motor_set_duty(int8_t direction, float duty_pct) {
    if (!isfinite(duty_pct)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(s_brushed.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    s_brushed.request_duty = true;
    s_brushed.request_duty_dir = (direction >= 0) ? 1 : -1;
    float clamped = duty_pct;
    if (clamped < 0.0f) {
        clamped = 0.0f;
    }
    if (clamped > 97.0f) {
        clamped = 97.0f;
    }
    s_brushed.request_duty_pct = clamped;
    xSemaphoreGive(s_brushed.lock);
    return ESP_OK;
}

esp_err_t brushed_motor_set_enabled(bool enabled) {
    if (!s_brushed.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_brushed.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 故障态使能被拒绝且不入队：故障清除需走 STOP（电流回落后）再使能，
     * 避免调用方收到错误后电机仍被队列请求意外启动。 */
    if (enabled && (s_brushed.state == BRUSHED_STATE_FAULT)) {
        xSemaphoreGive(s_brushed.lock);
        return ESP_ERR_INVALID_STATE;
    }
    s_brushed.request_enable = true;
    s_brushed.enable_value = enabled;
    xSemaphoreGive(s_brushed.lock);
    return ESP_OK;
}

void brushed_motor_heartbeat(void) {
    if (s_brushed.lock == NULL) {
        return;
    }
    if (xSemaphoreTake(s_brushed.lock, 0) == pdTRUE) {
        s_brushed.request_heartbeat = true;
        xSemaphoreGive(s_brushed.lock);
    }
}

void brushed_motor_stop(void) {
    if (s_brushed.lock == NULL) {
        return;
    }
    if (xSemaphoreTake(s_brushed.lock, portMAX_DELAY) == pdTRUE) {
        s_brushed.request_stop = true;
        xSemaphoreGive(s_brushed.lock);
    }
}

void brushed_motor_brake(void) {
    if (s_brushed.lock == NULL) {
        return;
    }
    if (xSemaphoreTake(s_brushed.lock, portMAX_DELAY) == pdTRUE) {
        s_brushed.request_brake = true;
        xSemaphoreGive(s_brushed.lock);
    }
}

esp_err_t brushed_motor_calibrate_current(void) {
    if (!s_brushed.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_brushed.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    const bool idle = (s_brushed.state == BRUSHED_STATE_IDLE);
    if (idle) {
        s_brushed.request_cal = true;
    }
    xSemaphoreGive(s_brushed.lock);
    return idle ? ESP_OK : ESP_ERR_INVALID_STATE;
}

void brushed_motor_get_telemetry(brushed_telemetry_t* telemetry) {
    if ((telemetry == NULL) || (s_brushed.lock == NULL)) {
        return;
    }
    if (xSemaphoreTake(s_brushed.lock, portMAX_DELAY) == pdTRUE) {
        *telemetry = s_brushed.telemetry;
        telemetry->current_offset_v = s_brushed.driver.current_offset_v;
        xSemaphoreGive(s_brushed.lock);
    }
}

uint32_t brushed_motor_get_stack_high_water_mark(void) {
    if (s_brushed.task == NULL) {
        return 0U;
    }
    return (uint32_t)uxTaskGetStackHighWaterMark(s_brushed.task);
}
