/**
 * @file foc_motor_test.c
 * @brief 直接执行真实 FOC 收尾逻辑，验证 BLE 自然到位不会撤销带载保持所需的 PID 状态。
 */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "../main/foc/foc_motor.c"

static int64_t s_now_us = 1000000;

int64_t esp_timer_get_time(void) {
    return s_now_us;
}

esp_err_t foc_pwm_driver_set_duty(foc_pwm_driver_t* driver, const foc_pwm_duty_t* duty) {
    (void)driver;
    (void)duty;
    return ESP_OK;
}

void foc_pwm_driver_set_enable(foc_pwm_driver_t* driver, bool is_enabled) {
    (void)driver;
    (void)is_enabled;
}

/* 未执行到的硬件路径只满足链接；被测收尾逻辑使用上面的真实 PWM 输出边界。 */
const foc_motor_hw_config_t g_foc_motor_hw_configs[FOC_MOTOR_COUNT] = {0};

esp_err_t foc_pwm_driver_init(const foc_pwm_hw_config_t* config, foc_pwm_driver_t* driver) {
    (void)config;
    (void)driver;
    return ESP_OK;
}

void foc_pwm_driver_deinit(foc_pwm_driver_t* driver) {
    (void)driver;
}

esp_err_t as5600_init(const as5600_config_t* config, as5600_t* encoder) {
    (void)config;
    (void)encoder;
    return ESP_OK;
}

esp_err_t as5600_read_raw_angle(as5600_t* encoder, uint16_t* raw_angle) {
    (void)encoder;
    *raw_angle = 0;
    return ESP_OK;
}

esp_err_t as5600_read_status(as5600_t* encoder, uint8_t* status) {
    (void)encoder;
    *status = 0x20;
    return ESP_OK;
}

int32_t as5600_angle_delta_counts(uint16_t current_angle, uint16_t previous_angle) {
    return (int32_t)current_angle - (int32_t)previous_angle;
}

void as5600_deinit(as5600_t* encoder) {
    (void)encoder;
}

#define CHECK(condition) do { \
    if (!(condition)) { \
        (void)fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #condition); \
        return false; \
    } \
} while (0)

static foc_motor_instance_t prv_running_motor(foc_end_action_t action) {
    foc_motor_instance_t motor = {0};
    motor.mutex = (SemaphoreHandle_t)1;
    motor.params = s_default_params;
    motor.is_active = true;
    motor.runtime.state = FOC_STATE_RUNNING;
    motor.runtime.mode = FOC_MODE_POSITION;
    motor.runtime.target = 1.25;
    motor.runtime.is_aligned = true;
    motor.runtime.foc_ok = true;
    motor.runtime.sensor_present = true;
    motor.runtime.feedback_valid = true;
    motor.runtime.direction = 1;
    motor.runtime.control_angle = 1.25;
    motor.runtime.is_enabled = true;
    motor.runtime.last_good_sample_us = s_now_us;
    motor.runtime.magnet_status = 0x20;
    motor.runtime.magnet_valid = true;
    motor.runtime.magnet_good_us = s_now_us;
    motor.runtime.position_time_scale = 0.5;
    motor.runtime.pending_end = 42;
    motor.runtime.end_action = action;
    foc_motion_configure_position(&motor.runtime.motion, 1.20, motor.runtime.target);

    const foc_pid_config_t velocity_config = {
        .kp = 0.2f, .ki = 5.0f, .kd = 0.001f,
        .output_min = -5.0f, .output_max = 5.0f, .output_ramp = 1000.0f,
    };
    const foc_pid_config_t angle_config = {
        .kp = 8.0f, .ki = 0.0f, .kd = 0.1f,
        .output_min = -40.0f, .output_max = 40.0f, .output_ramp = 0.0f,
    };
    (void)foc_pid_init(&motor.velocity_pid, &velocity_config);
    (void)foc_pid_init(&motor.angle_pid, &angle_config);
    motor.velocity_pid.integral = -0.60f;
    motor.velocity_pid.previous_error = -0.02f;
    motor.velocity_pid.last_output = -0.61f;
    motor.angle_pid.integral = 0.20f;
    motor.angle_pid.previous_error = 0.03f;
    motor.angle_pid.last_output = 0.15f;
    motor.runtime.uq_v = motor.velocity_pid.last_output;
    return motor;
}

/* 人工中止更换保持目标，旧轨迹和旧 PID 累积量必须失效。 */
static bool test_measured_stop_resets_pid(void) {
    foc_motor_instance_t motor = prv_running_motor(FOC_END_MEASURED);
    motor.runtime.control_angle = 1.20;

    prv_finish_ble_motion(&motor, true);

    CHECK(motor.runtime.state == FOC_STATE_RUNNING);
    CHECK(motor.runtime.is_enabled);
    CHECK(motor.runtime.target == 1.20);
    CHECK(motor.velocity_pid.integral == 0.0f);
    CHECK(motor.velocity_pid.previous_error == 0.0f);
    CHECK(motor.velocity_pid.last_output == 0.0f);
    CHECK(motor.angle_pid.integral == 0.0f);
    CHECK(motor.angle_pid.previous_error == 0.0f);
    CHECK(motor.angle_pid.last_output == 0.0f);
    CHECK(motor.runtime.ble_consumed == 42U);
    CHECK(motor.runtime.pending_end == 0U);
    return true;
}

/* 自然到位保持原目标，复位积分会制造实机已测得的 Uq 塌落和二次回摆。 */
static bool test_natural_endpoint_preserves_pid(void) {
    foc_motor_instance_t motor = prv_running_motor(FOC_END_ENDPOINT);
    const foc_pid_t velocity_before = motor.velocity_pid;
    const foc_pid_t angle_before = motor.angle_pid;

    prv_finish_ble_motion(&motor, true);

    CHECK(motor.runtime.state == FOC_STATE_RUNNING);
    CHECK(motor.runtime.is_enabled);
    CHECK(motor.runtime.target == 1.25);
    CHECK(motor.velocity_pid.integral == velocity_before.integral);
    CHECK(motor.velocity_pid.previous_error == velocity_before.previous_error);
    CHECK(motor.velocity_pid.last_output == velocity_before.last_output);
    CHECK(motor.angle_pid.integral == angle_before.integral);
    CHECK(motor.angle_pid.previous_error == angle_before.previous_error);
    CHECK(motor.angle_pid.last_output == angle_before.last_output);
    CHECK(motor.runtime.position_time_scale == FOC_MOTION_TIME_SCALE_MAX);
    CHECK(motor.runtime.ble_consumed == 42U);
    CHECK(motor.runtime.pending_end == 0U);
    return true;
}

int main(void) {
    if (!test_measured_stop_resets_pid()) {
        return 1;
    }
    (void)puts("PASS measured stop resets PID");
    if (!test_natural_endpoint_preserves_pid()) {
        return 1;
    }
    (void)puts("PASS natural endpoint preserves PID");
    (void)puts("2/2 FOC end-motion tests passed");
    return 0;
}
