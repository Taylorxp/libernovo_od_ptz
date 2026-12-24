/**
 * @file ptz_motion.c
 * @brief PTZ 双轴运动编排实现：协调位置运动规划、状态跟踪、故障联动与心跳封装。
 *
 * 设计要点：
 * - 不创建任务/队列/动态内存，所有调用均发生在串口控制台任务上下文。
 * - 双轴协调运动通过位置轨迹时间缩放实现：公共总时长取两轴最短时间较大值，
 *   每轴缩放系数 k = T_i / T_common，使两轴同时启动、同时到达。
 * - 任一路故障或反馈失效时停止另一路，置 FAULT；PTZ STOP 统一复位。
 */

#include "ptz_motion.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "esp_timer.h"

#include "app_log.h"
#include "foc_config.h"
#include "foc_motion.h"
#include "foc_motor.h"

static const char* TAG = "[ptz_motion]";

/* 运行常量：反馈采样年龄上限、原因缓冲区大小与启动宽限时间。 */
enum {
    PTZ_SAMPLE_AGE_MAX_MS = 50,
    PTZ_REASON_BYTES = 32,
    PTZ_START_GRACE_US = 200000,
};

/* 判定轨迹到达目标的容差，单位 rad。 */
static const double s_finish_tolerance_rad = 1.0e-6;

/* 逻辑轴到电机编号的映射：pan=M1(motor_id=0)，tilt=M2(motor_id=1)。 */
static const uint8_t s_axis_motor_ids[PTZ_AXIS_COUNT] = {0U, 1U};

/* 每轴有效运动限幅（内部单位 rad/s 与 rad/s²）。 */
typedef struct {
    double velocity_rad_s;
    double acceleration_rad_s2;
} ptz_axis_limits_t;

/* 协调运动规划结果。 */
typedef struct {
    double target_rad[PTZ_AXIS_COUNT];
    double scale[PTZ_AXIS_COUNT];
    double duration_s;
} ptz_sync_plan_t;

/* PTZ 编排上下文，只由串口控制台任务访问。 */
typedef struct {
    ptz_motion_state_t state;
    double target_rad[PTZ_AXIS_COUNT];
    double scale[PTZ_AXIS_COUNT];
    double duration_s;
    int64_t start_deadline_us;
    char reason[PTZ_REASON_BYTES];
} ptz_motion_context_t;

static ptz_motion_context_t s_ptz;

/* 将字符串安全写入上下文原因字段。 */
static void prv_set_reason(const char* reason) {
    (void)snprintf(s_ptz.reason, sizeof(s_ptz.reason), "%s", (reason != NULL) ? reason : "");
}

/* 将时间缩放系数限制在接口允许范围。 */
static double prv_clamp_scale(double scale) {
    if (!isfinite(scale) || (scale > FOC_MOTION_TIME_SCALE_MAX)) {
        return FOC_MOTION_TIME_SCALE_MAX;
    }
    if (scale < FOC_MOTION_TIME_SCALE_MIN) {
        return FOC_MOTION_TIME_SCALE_MIN;
    }
    return scale;
}

/* 判断单轴是否满足开始运动的前置条件：空闲、对齐、反馈与磁状态就绪。 */
static bool prv_axis_ready(const foc_telemetry_t* telemetry) {
    if (telemetry->state != FOC_STATE_IDLE) {
        return false;
    }
    if (!telemetry->aligned || !telemetry->foc_ok || !telemetry->sensor_present) {
        return false;
    }
    if (!telemetry->feedback_valid || (telemetry->last_sample_age_ms > (uint32_t)PTZ_SAMPLE_AGE_MAX_MS)) {
        return false;
    }
    if ((telemetry->magnet_status == 0xFFU) || ((telemetry->magnet_status & 0xC0U) != 0U) ||
        ((telemetry->magnet_status & 0x20U) == 0U)) {
        return false;
    }
    return true;
}

/* 按当前参数与可选的速度/加速度上限计算单轴有效限幅，并换算到内部 rad 单位。 */
static ptz_axis_limits_t prv_compute_limits(const foc_params_t* params, float velocity_cap_rpm,
                                            float acceleration_cap_rpm_s) {
    double velocity_rpm = (double)params->velocity_limit_rpm;
    if ((velocity_cap_rpm > 0.0f) && ((double)velocity_cap_rpm < velocity_rpm)) {
        velocity_rpm = (double)velocity_cap_rpm;
    }
    double acceleration_rpm_s = (double)params->acceleration_rpm_s;
    if ((acceleration_cap_rpm_s > 0.0f) && ((double)acceleration_cap_rpm_s < acceleration_rpm_s)) {
        acceleration_rpm_s = (double)acceleration_cap_rpm_s;
    }

    const ptz_axis_limits_t limits = {
        .velocity_rad_s = velocity_rpm * (double)FOC_RPM_TO_RAD_S,
        .acceleration_rad_s2 = acceleration_rpm_s * (double)FOC_RPM_TO_RAD_S,
    };
    return limits;
}

/* 停止两路电机，供失败回滚与统一停止使用。 */
static void prv_stop_all_axes(void) {
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        foc_motor_stop(s_axis_motor_ids[axis]);
    }
}

/* 读取两路遥测与参数快照，返回是否两路都满足启动前置条件。 */
static bool prv_both_axes_ready(foc_telemetry_t telemetry[PTZ_AXIS_COUNT],
                                foc_params_t params[PTZ_AXIS_COUNT]) {
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        foc_motor_get_telemetry(s_axis_motor_ids[axis], &telemetry[axis]);
        foc_motor_get_params(s_axis_motor_ids[axis], &params[axis]);
        if (!prv_axis_ready(&telemetry[axis])) {
            APP_LOGW(TAG, "axis=%u not ready state=%d aligned=%d feedback=%d", (unsigned)axis,
                     (int)telemetry[axis].state, telemetry[axis].aligned ? 1 : 0,
                     telemetry[axis].feedback_valid ? 1 : 0);
            return false;
        }
    }
    return true;
}

/* 下发协调位置运动：两轴配置位置模式、时间缩放并使能，任一步失败回滚停止两路。 */
static esp_err_t prv_start_sync_move(const ptz_sync_plan_t* plan) {
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        const uint8_t motor_id = s_axis_motor_ids[axis];
        const esp_err_t err = foc_motor_set_mode(motor_id, FOC_MODE_POSITION, plan->target_rad[axis]);
        if (err != ESP_OK) {
            APP_LOGE(TAG, "axis=%u set mode failed err=%d", (unsigned)axis, (int)err);
            prv_stop_all_axes();
            return err;
        }
    }

    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        const uint8_t motor_id = s_axis_motor_ids[axis];
        const esp_err_t err = foc_motor_set_position_time_scale(motor_id, (float)plan->scale[axis]);
        if (err != ESP_OK) {
            APP_LOGE(TAG, "axis=%u set time scale failed err=%d", (unsigned)axis, (int)err);
            prv_stop_all_axes();
            return err;
        }
    }

    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        const uint8_t motor_id = s_axis_motor_ids[axis];
        const esp_err_t err = foc_motor_set_enabled(motor_id, true);
        if (err != ESP_OK) {
            APP_LOGE(TAG, "axis=%u enable failed err=%d", (unsigned)axis, (int)err);
            prv_stop_all_axes();
            return err;
        }
    }
    return ESP_OK;
}

/* 初始化 PTZ 运动编排状态。 */
esp_err_t ptz_motion_init(void) {
    memset(&s_ptz, 0, sizeof(s_ptz));
    s_ptz.state = PTZ_MOTION_IDLE;
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        s_ptz.scale[axis] = FOC_MOTION_TIME_SCALE_MAX;
    }
    prv_set_reason("ready");
    APP_LOGI(TAG, "ptz motion initialized, pan=M1 tilt=M2");
    return ESP_OK;
}

/* 执行双轴协调位置运动：按每轴最短时间计算公共总时长与时间缩放系数。 */
esp_err_t ptz_motion_move_to(const ptz_move_command_t* command) {
    if ((command == NULL) || !isfinite(command->pan_rad) || !isfinite(command->tilt_rad) ||
        !isfinite(command->velocity_rpm) || !isfinite(command->acceleration_rpm_s) ||
        (command->velocity_rpm < 0.0f) || (command->acceleration_rpm_s < 0.0f)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_ptz.state != PTZ_MOTION_IDLE) {
        APP_LOGW(TAG, "move rejected, ptz state=%d", (int)s_ptz.state);
        return ESP_ERR_INVALID_STATE;
    }

    foc_telemetry_t telemetry[PTZ_AXIS_COUNT] = {0};
    foc_params_t params[PTZ_AXIS_COUNT] = {0};
    if (!prv_both_axes_ready(telemetry, params)) {
        return ESP_ERR_INVALID_STATE;
    }

    ptz_sync_plan_t plan = {0};
    double move_times[PTZ_AXIS_COUNT] = {0.0};
    double common_time_s = 0.0;
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        const double target = (axis == (uint8_t)PTZ_AXIS_PAN) ? command->pan_rad : command->tilt_rad;
        const ptz_axis_limits_t limits = prv_compute_limits(&params[axis], command->velocity_rpm,
                                                            command->acceleration_rpm_s);
        plan.target_rad[axis] = target;
        move_times[axis] = foc_motion_estimate_duration(target - telemetry[axis].angle_rad,
                                                        limits.velocity_rad_s, limits.acceleration_rad_s2);
        if (move_times[axis] > common_time_s) {
            common_time_s = move_times[axis];
        }
    }

    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        if ((move_times[axis] > 0.0) && (common_time_s > 0.0)) {
            plan.scale[axis] = prv_clamp_scale(move_times[axis] / common_time_s);
        } else {
            plan.scale[axis] = FOC_MOTION_TIME_SCALE_MAX;
        }
    }
    plan.duration_s = common_time_s;

    const esp_err_t err = prv_start_sync_move(&plan);
    if (err != ESP_OK) {
        s_ptz.state = PTZ_MOTION_IDLE;
        prv_set_reason("start failed");
        return err;
    }

    s_ptz.state = PTZ_MOTION_MOVING;
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        s_ptz.target_rad[axis] = plan.target_rad[axis];
        s_ptz.scale[axis] = plan.scale[axis];
    }
    s_ptz.duration_s = plan.duration_s;
    /* 给控制任务消费命令槽留出启动宽限时间，避免控制台快速轮询误判未使能。 */
    s_ptz.start_deadline_us = esp_timer_get_time() + (int64_t)PTZ_START_GRACE_US;
    prv_set_reason("moving");
    APP_LOGI(TAG, "coordinated move started pan=%.4f tilt=%.4f duration=%.3fs k_pan=%.4f k_tilt=%.4f",
             plan.target_rad[0], plan.target_rad[1], plan.duration_s, plan.scale[0], plan.scale[1]);
    return ESP_OK;
}

/* 配置双轴独立速度模式并使能，任一路失败回滚停止两路。 */
esp_err_t ptz_motion_set_velocity(const ptz_velocity_command_t* command) {
    if ((command == NULL) || !isfinite(command->pan_rpm) || !isfinite(command->tilt_rpm)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_ptz.state != PTZ_MOTION_IDLE) {
        return ESP_ERR_INVALID_STATE;
    }

    foc_telemetry_t telemetry[PTZ_AXIS_COUNT] = {0};
    foc_params_t params[PTZ_AXIS_COUNT] = {0};
    if (!prv_both_axes_ready(telemetry, params)) {
        return ESP_ERR_INVALID_STATE;
    }

    const double targets[PTZ_AXIS_COUNT] = {(double)command->pan_rpm, (double)command->tilt_rpm};
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        const uint8_t motor_id = s_axis_motor_ids[axis];
        const esp_err_t err = foc_motor_set_mode(motor_id, FOC_MODE_VELOCITY, targets[axis]);
        if (err != ESP_OK) {
            APP_LOGE(TAG, "axis=%u set velocity mode failed err=%d", (unsigned)axis, (int)err);
            prv_stop_all_axes();
            return err;
        }
    }
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        const uint8_t motor_id = s_axis_motor_ids[axis];
        const esp_err_t err = foc_motor_set_enabled(motor_id, true);
        if (err != ESP_OK) {
            APP_LOGE(TAG, "axis=%u enable failed err=%d", (unsigned)axis, (int)err);
            prv_stop_all_axes();
            return err;
        }
    }

    prv_set_reason("velocity");
    APP_LOGI(TAG, "velocity command applied pan=%.2fRPM tilt=%.2fRPM", (double)command->pan_rpm,
             (double)command->tilt_rpm);
    return ESP_OK;
}

/* 单轴独立位置运动便捷入口；velocity_rpm 低于限幅时通过时间缩放限制该次运动速度。 */
esp_err_t ptz_motion_move_axis(ptz_axis_t axis, double target_rad, float velocity_rpm) {
    /* 轴参数只接受 pan/tilt，避免与匿名枚举 PTZ_AXIS_COUNT 比较触发编译告警。 */
    if (((axis != PTZ_AXIS_PAN) && (axis != PTZ_AXIS_TILT)) || !isfinite(target_rad) ||
        !isfinite(velocity_rpm) || (velocity_rpm < 0.0f)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_ptz.state != PTZ_MOTION_IDLE) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t motor_id = s_axis_motor_ids[axis];
    foc_telemetry_t telemetry = {0};
    foc_params_t params = {0};
    foc_motor_get_telemetry(motor_id, &telemetry);
    foc_motor_get_params(motor_id, &params);
    if (!prv_axis_ready(&telemetry)) {
        return ESP_ERR_INVALID_STATE;
    }

    const double distance_rad = target_rad - telemetry.angle_rad;
    const ptz_axis_limits_t full_limits = prv_compute_limits(&params, 0.0f, 0.0f);
    const double full_time_s = foc_motion_estimate_duration(distance_rad, full_limits.velocity_rad_s,
                                                            full_limits.acceleration_rad_s2);
    double scale = FOC_MOTION_TIME_SCALE_MAX;
    if ((velocity_rpm > 0.0f) && (full_time_s > 0.0)) {
        const ptz_axis_limits_t requested_limits = prv_compute_limits(&params, velocity_rpm, 0.0f);
        const double requested_time_s = foc_motion_estimate_duration(distance_rad,
                                                                     requested_limits.velocity_rad_s,
                                                                     full_limits.acceleration_rad_s2);
        if (requested_time_s > full_time_s) {
            scale = prv_clamp_scale(full_time_s / requested_time_s);
        }
    }

    esp_err_t err = foc_motor_set_mode(motor_id, FOC_MODE_POSITION, target_rad);
    if (err != ESP_OK) {
        return err;
    }
    err = foc_motor_set_position_time_scale(motor_id, (float)scale);
    if (err != ESP_OK) {
        foc_motor_stop(motor_id);
        return err;
    }
    err = foc_motor_set_enabled(motor_id, true);
    if (err != ESP_OK) {
        foc_motor_stop(motor_id);
        return err;
    }
    APP_LOGI(TAG, "axis=%u move target=%.4f scale=%.4f", (unsigned)axis, target_rad, scale);
    return ESP_OK;
}

/* 读取当前 PTZ 状态。 */
esp_err_t ptz_motion_get_state(ptz_motion_state_t* state) {
    if (state == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *state = s_ptz.state;
    return ESP_OK;
}

/* 读取 PTZ 状态快照。 */
esp_err_t ptz_motion_get_status(ptz_motion_status_t* status) {
    if (status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    status->state = s_ptz.state;
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        status->target_rad[axis] = s_ptz.target_rad[axis];
        status->scale[axis] = s_ptz.scale[axis];
    }
    status->duration_s = s_ptz.duration_s;
    (void)snprintf(status->reason, sizeof(status->reason), "%s", s_ptz.reason);
    return ESP_OK;
}

/* 当前是否处于 PTZ 协调流程（非 IDLE 状态均需要先 PTZ STOP 才能下发单轴运动命令）。 */
bool ptz_motion_is_coordinating(void) {
    return s_ptz.state != PTZ_MOTION_IDLE;
}

/* 周期检查：处理启动宽限期、故障联动与两轴轨迹到达判定。 */
void ptz_motion_tick(void) {
    if ((s_ptz.state != PTZ_MOTION_MOVING) && (s_ptz.state != PTZ_MOTION_HOLDING)) {
        return;
    }

    foc_telemetry_t telemetry[PTZ_AXIS_COUNT] = {0};
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        foc_motor_get_telemetry(s_axis_motor_ids[axis], &telemetry[axis]);
    }

    if (s_ptz.state == PTZ_MOTION_MOVING) {
        const bool both_running = (telemetry[0].state == FOC_STATE_RUNNING) &&
                                  (telemetry[1].state == FOC_STATE_RUNNING);
        if (!both_running && (esp_timer_get_time() < s_ptz.start_deadline_us)) {
            /* 命令槽需由 1 kHz 控制任务消费，启动阶段在宽限时间内继续等待。 */
            return;
        }
        if (both_running) {
            s_ptz.start_deadline_us = 0;
        }
    }

    bool abnormal[PTZ_AXIS_COUNT] = {false, false};
    bool any_abnormal = false;
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        abnormal[axis] = (telemetry[axis].state != FOC_STATE_RUNNING) || !telemetry[axis].feedback_valid ||
                         !telemetry[axis].aligned;
        if (abnormal[axis]) {
            any_abnormal = true;
        }
    }

    if (any_abnormal) {
        uint8_t fault_axis = 0U;
        for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
            if (abnormal[axis]) {
                fault_axis = axis;
                break;
            }
        }
        for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
            if (!abnormal[axis]) {
                foc_motor_stop(s_axis_motor_ids[axis]);
            }
        }
        s_ptz.state = PTZ_MOTION_FAULT;
        s_ptz.start_deadline_us = 0;
        const char* reason = (telemetry[fault_axis].stop_reason[0] != '\0') ?
            telemetry[fault_axis].stop_reason : "fault";
        prv_set_reason(reason);
        APP_LOGE(TAG, "coordinated move abort axis=%u reason=%s, stop companion axis", (unsigned)fault_axis,
                 reason);
        return;
    }

    if (s_ptz.state == PTZ_MOTION_MOVING) {
        const bool pan_done = fabs(telemetry[0].trajectory_rad - s_ptz.target_rad[0]) <= s_finish_tolerance_rad;
        const bool tilt_done = fabs(telemetry[1].trajectory_rad - s_ptz.target_rad[1]) <= s_finish_tolerance_rad;
        if (pan_done && tilt_done) {
            s_ptz.state = PTZ_MOTION_HOLDING;
            prv_set_reason("holding");
            APP_LOGI(TAG, "coordinated move reached target, holding pan=%.4f tilt=%.4f",
                     telemetry[0].angle_rad, telemetry[1].angle_rad);
        }
    }
}

/* 停止两路电机并复位 PTZ 编排状态。 */
void ptz_motion_stop(void) {
    prv_stop_all_axes();
    s_ptz.state = PTZ_MOTION_IDLE;
    s_ptz.start_deadline_us = 0;
    s_ptz.duration_s = 0.0;
    for (uint8_t axis = 0U; axis < (uint8_t)PTZ_AXIS_COUNT; ++axis) {
        s_ptz.target_rad[axis] = 0.0;
        s_ptz.scale[axis] = FOC_MOTION_TIME_SCALE_MAX;
    }
    prv_set_reason("stopped");
    APP_LOGI(TAG, "ptz motion stopped and reset to idle");
}
