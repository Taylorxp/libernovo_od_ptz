/**
 * @file brushed_motor.c
 * @brief 有刷电机 3 控制层实现：开环执行、航位推算、过流保护与心跳超时。
 *
 * 100 Hz 控制任务独占驱动输出；参数、命令与遥测由互斥锁保护。
 * 估计位置在每次进入执行（使能或直接占空比命令）时以当前姿态清零，
 * 上层（stand/PTZ）在使能后捕获零点，语义与 FOC 对齐零点一致。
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
};

/* 默认可调参数：满占空名义速度 3000 cdeg/s（≈0.524 rad/s，实机标定后修正）。 */
#define BRUSHED_DEFAULT_NOMINAL_SPEED_CDEG_S 3000.0f
#define BRUSHED_DEFAULT_NOMINAL_SPEED_RAD_S \
    (BRUSHED_DEFAULT_NOMINAL_SPEED_CDEG_S * (float)(M_PI / 18000.0))
#define BRUSHED_DEFAULT_CURRENT_LIMIT_A 8.0f
/* 位置执行器：占空比 = K_p * |误差|，限幅 97%。 */
#define BRUSHED_POSITION_KP_PCT_PER_RAD 200.0f
#define BRUSHED_CURRENT_LPF_ALPHA 0.3f
/* 故障清除的电流回滞：低于阈值的 80% 才允许恢复。 */
#define BRUSHED_FAULT_CLEAR_RATIO 0.8f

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
    float request_nominal_speed;
    bool request_nominal_speed_valid;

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
    float nominal_speed_rad_s;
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
    out->nominal_speed_rad_s = s_brushed.nominal_speed_rad_s;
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
            const double speed_rad_s = s_brushed.target * (double)FOC_RPM_TO_RAD_S;
            direction = (speed_rad_s > 0.0) ? 1 : ((speed_rad_s < 0.0) ? -1 : 0);
            const double frac = fabs(speed_rad_s) / (double)s_brushed.nominal_speed_rad_s;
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

    /* 航位推算：估计速度 = 方向 × (占空比/100%) × 满占空名义速度。 */
    s_brushed.velocity_rad_s =
        (float)((double)s_brushed.direction * ((double)duty / 100.0) * (double)s_brushed.nominal_speed_rad_s);
    s_brushed.position_rad += (double)s_brushed.velocity_rad_s * (double)dt_s;
}

/* 控制任务主体：消费命令、执行输出、采样电流并做保护判断。 */
static void prv_control_task(void* argument) {
    (void)argument;
    const float dt_s = 1.0f / (float)BRUSHED_CONTROL_TASK_HZ;
    const int64_t overcurrent_window_us = (int64_t)BRUSHED_OVERCURRENT_WINDOW_MS * 1000LL;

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
            if (s_brushed.request_nominal_speed_valid) {
                s_brushed.request_nominal_speed_valid = false;
                if ((s_brushed.request_nominal_speed >= 0.01f) &&
                    (s_brushed.request_nominal_speed <= 100.0f)) {
                    s_brushed.nominal_speed_rad_s = s_brushed.request_nominal_speed;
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
                /* 无编码器：估计位置在每次进入执行时以当前姿态清零（spec 3.1）。 */
                s_brushed.position_rad = 0.0;
                s_brushed.velocity_rad_s = 0.0f;
                prv_set_reason("duty");
            }
            if (s_brushed.request_mode) {
                s_brushed.request_mode = false;
                if (s_brushed.state != BRUSHED_STATE_FAULT) {
                    s_brushed.mode = s_brushed.request_mode_value;
                    s_brushed.target = s_brushed.request_mode_target;
                    s_brushed.last_heartbeat_us = now_us;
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
                        /* 无编码器：估计位置在每次使能时以当前姿态清零（spec 3.1）。 */
                        s_brushed.position_rad = 0.0;
                        s_brushed.velocity_rad_s = 0.0f;
                        prv_set_reason("running");
                    }
                } else {
                    if (s_brushed.state != BRUSHED_STATE_FAULT) {
                        prv_enter_idle_locked("disabled by command");
                    }
                }
            }

            /* 4) 执行输出与航位推算。 */
            if (s_brushed.state == BRUSHED_STATE_RUNNING) {
                if ((now_us - s_brushed.last_heartbeat_us) > (int64_t)BRUSHED_HEARTBEAT_TIMEOUT_US) {
                    prv_enter_idle_locked("heartbeat timeout");
                } else {
                    prv_apply_output_locked(dt_s);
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
    s_brushed.nominal_speed_rad_s = BRUSHED_DEFAULT_NOMINAL_SPEED_RAD_S;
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

    APP_LOGI(TAG, "brushed motor ready, pwm=%uHz nominal=%.1frad/s ovc=%.1fA/%ums",
             (unsigned)BRUSHED_PWM_FREQ_HZ, (double)s_brushed.nominal_speed_rad_s,
             (double)s_brushed.current_limit_a, BRUSHED_OVERCURRENT_WINDOW_MS);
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

esp_err_t brushed_motor_set_nominal_speed(float speed_rad_s) {
    if (!isfinite(speed_rad_s) || (speed_rad_s < 0.01f) || (speed_rad_s > 100.0f)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(s_brushed.lock, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }
    s_brushed.request_nominal_speed_valid = true;
    s_brushed.request_nominal_speed = speed_rad_s;
    xSemaphoreGive(s_brushed.lock);
    return ESP_OK;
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
