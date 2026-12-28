/**
 * @file stand_motion.c
 * @brief 支架运控层实现：A6 伺服外环、A0 Hermite 关键帧轨迹、会话看门狗。
 *
 * 三电机混合驱动：axis0(yaw)与 axis2(roll)由 FOC 电机位置闭环执行；
 * axis1(pitch)由 YF-80 有刷电机执行（180B 编码器实测位置闭环）。
 * 伺服把偏移按动态特性积分成位置目标，轨迹每节拍直接下发曲线位置；
 * 多圈协议 v2 已移除软件角度包络，机械限位由主机保证。
 * 所有共享状态由互斥锁保护，handle_frame 与 tick 可运行在不同任务上下文。
 */

#include "stand_motion.h"

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "esp_timer.h"

#include "app_log.h"
#include "brushed_motor.h"
#include "foc_config.h"
#include "foc_motion.h"
#include "foc_motor.h"

static const char* TAG = "[stand_motion]";

/* 协议轴数量：axis0=yaw、axis1=pitch、axis2=roll。 */
enum {
    STAND_AXIS_COUNT = 3,
};

/* rad 与 cdeg 换算：1 rad = 18000/pi cdeg。 */
#define STAND_RAD_TO_CDEG (18000.0 / M_PI)
#define STAND_CDEG_TO_RAD (M_PI / 18000.0)
/* FOC 速度限幅可配置范围（与 foc_motor_set_limits 的 1~3000 RPM 一致）。 */
#define STAND_FOC_VELOCITY_LIMIT_MAX_RPM 3000U

/* A6 伺服外环参数（参考实测：死区 600~800、斜率 2~3、上限 3500~4000）。 */
#define STAND_SERVO_DEADBAND_CDEG 700.0
#define STAND_SERVO_GAIN_CDPS_PER_CDEG 2.5
#define STAND_SERVO_SPEED_CAP_CDPS 3800.0

/* keepalive 超时：参考 0x81 约 700 ms 周期，留 300 ms 余量。 */
#define STAND_SESSION_TIMEOUT_US (1000 * 1000)

/* A1 预计时长收尾时间（抓包推断语义：末帧 dtMs + 约 900 ms）。 */
#define STAND_TRAJECTORY_TAIL_MS 900

/* 末帧后最多留 3 s 收敛时间。连续新采样必须共同覆盖 200 ms，不能重复计算旧快照。 */
enum {
    STAND_SETTLE_MS = 200,
    STAND_SETTLE_TIMEOUT_MS = 3000,
    STAND_SAMPLE_GAP_MS = 30,
    STAND_ACK_TIMEOUT_MS = 500,
    STAND_DIRECT_SPEED_PREP_TIMEOUT_US = 500000,
    STAND_EVENT_BYTES = STAND_ATTENTION_ECHO_PAYLOAD_LEN + 4,
};

/* 反馈流 MCU 时钟标称标度：约 341 ticks/ms。 */
#define STAND_MCU_TICKS_PER_MS 341

/* 发出使能请求后的过渡宽限时间：FOC 控制任务需至少一拍消费命令并发布遥测。 */
#define STAND_OUTPUT_REENABLE_GRACE_US 50000

/** 每轴一个执行段、一个候补段。掩码为零表示空闲，同一请求的所有轴共用 seq 和掩码。 */
typedef struct {
    uint8_t mask;
    uint8_t seq;
    uint8_t count;
    uint8_t acks_due; /*!< 最后一条 A1 提交给协议栈之后才允许启动。 */
    uint32_t min_duration_ms; /*!< 本段按轴物理限幅估算的最短到位时间。 */
    stand_keyframe_t points[STAND_TRAJECTORY_KEYFRAME_CAPACITY];
} stand_segment_t;

/** 单轴运控状态。 */
typedef struct {
    uint8_t axis_id;            /*!< 协议轴编号（0=yaw，1=pitch，2=roll）。 */
    uint8_t motor_id;           /*!< FOC 电机编号（仅 is_brushed=false 时有效）。 */
    bool is_brushed;            /*!< 本轴是否由有刷电机 3（编码器位置闭环）执行。 */
    int axis_sign;              /*!< 协议轴到电机角度的符号：axis0=-1，axis1/axis2=+1。 */
    bool zero_valid;            /*!< 零点是否已捕获。 */
    double zero_rad;            /*!< 协议零点对应的电机角度，单位 rad。 */
    double hold_target_rad;     /*!< 当前位置目标（电机坐标系），单位 rad。 */
    bool output_enabled;        /*!< 本轴输出是否已使能。 */
    int64_t enable_request_us;  /*!< 最近一次使能请求时刻，用于区分使能过渡与电机侧停机。 */
    /* A6 伺服。 */
    double servo_target_cdeg;   /*!< 伺服积分出的协议轴目标位置，单位 cdeg。 */
    bool servo_active;          /*!< A6 伺服本拍正在驱动电机（超过死区）。 */
    /* 同一请求所有轴必须在同一段连续时间内达标。 */
    stand_segment_t active;
    stand_segment_t pending;
    int64_t traj_start_us;
    bool settling;
    bool in_tolerance;
    uint32_t stable_since_ms;
    uint32_t sample_ms;
    /* 0xB1 直接速度请求状态（每轴独立；全局仅允许一条活动直接速度）。 */
    bool direct_speed_active;   /*!< 已受理且尚未终结。 */
    bool direct_speed_configured; /*!< 已请求停止旧运动并下发速度模式/使能。 */
    bool direct_speed_running;  /*!< 已确认电机在目标速度模式运行。 */
    bool direct_speed_timed;    /*!< true=定时，false=持续。 */
    uint8_t direct_speed_seq;   /*!< 请求序号。 */
    int16_t direct_speed_rpm;   /*!< 目标 RPM（有符号）。 */
    uint32_t direct_speed_duration_ms; /*!< 定时总时长，单位 ms。 */
    int64_t direct_speed_start_us; /*!< 受理时刻，用于准备超时。 */
    int64_t direct_speed_deadline_us; /*!< 运行确认后的定时截止时刻。 */
} stand_axis_t;

/** 轴后端统一快照：屏蔽 FOC 与有刷电机的状态/遥测差异。 */
typedef struct {
    bool running;    /*!< 执行中（FOC RUNNING / 有刷 RUNNING）。 */
    bool fault;      /*!< 故障。 */
    bool aligning;   /*!< 对齐中（仅 FOC）。 */
    bool zero_ready; /*!< 零点捕获条件是否满足（FOC 对齐+反馈有效 / 有刷驱动就绪）。 */
    bool position_mode; /*!< 后端仍在执行位置模式。 */
    bool velocity_mode; /*!< 后端正在执行速度模式（0xB1 直接速度确认用）。 */
    bool stalled;       /*!< 有刷轴堵转保护。 */
    bool encoder_failed; /*!< M3 无有效计数时单独报告反馈故障。 */
    bool coasting;      /*!< 有刷轴当前无驱动。 */
    uint32_t sample_ms; /*!< 最近一次成功采样的单调时间。 */
    double target_rad;  /*!< 后端实际消费的目标，防止只写入命令槽就宣称到位。 */
    double angle_rad; /*!< 当前位置：FOC 编码器角度 / 有刷编码器实测位置。 */
} stand_axis_snapshot_t;

/** 通知事件队列条目（编码后的完整帧）。 */
typedef struct {
    uint8_t bytes[STAND_EVENT_BYTES]; /* 队列最长事件是 15 字节 AC 回显，反馈另发。 */
} stand_event_t;

/** 运控层全局状态。 */
static struct {
    SemaphoreHandle_t lock;     /*!< 互斥锁，保护本结构体全部字段。 */
    uint32_t generation;        /*!< 断连、退订时使已经取出的旧帧失效。 */
    bool link_up;               /*!< BLE 已连接。 */
    bool enabled_latch;         /*!< 0x9A 使能锁存，断连清除。 */
    bool session_active;        /*!< 0x81 跟踪会话生效中。 */
    int64_t session_last_us;    /*!< 最近一次 0x81 保活时间，单位 us。 */
    int64_t offset_us;           /*!< 视觉偏移独立过期，保活不能延长旧视觉目标。 */
    bool offset_valid;          /*!< 已收到过 A6 偏移。 */
    int32_t offset_x_cdeg;      /*!< 最新 offsetX。 */
    int32_t offset_y_cdeg;      /*!< 最新 offsetY。 */
    uint16_t offset_lease;      /*!< 最新租约位掩码。 */
    stand_axis_t axes[STAND_AXIS_COUNT]; /*!< axis0=yaw(M1)、axis1=pitch(M3 有刷)、axis2=roll(M2)。 */
    stand_event_t events[STAND_EVENT_QUEUE_DEPTH]; /*!< 通知事件环形队列。 */
    uint8_t event_head;         /*!< 队列写指针。 */
    uint8_t event_tail;         /*!< 队列读指针。 */
} s_stand;

/* 读取轴后端统一快照：FOC 电机走 foc_motor，有刷轴走 brushed_motor。 */
static void prv_axis_snapshot(const stand_axis_t* axis, stand_axis_snapshot_t* out) {
    memset(out, 0, sizeof(*out));
    if (axis->is_brushed) {
        brushed_telemetry_t telemetry = {0};
        brushed_motor_get_telemetry(&telemetry);
        out->running = (telemetry.state == BRUSHED_STATE_RUNNING) && telemetry.is_enabled;
        out->fault = (telemetry.state == BRUSHED_STATE_FAULT);
        /* 初始化失败、采样错误、长时间未更新的遥测均不能当作真实零位。 */
        out->sample_ms = telemetry.timestamp_ms;
        out->position_mode = telemetry.mode == BRUSHED_MODE_POSITION;
        out->velocity_mode = telemetry.mode == BRUSHED_MODE_VELOCITY;
        out->target_rad = telemetry.target;
        out->coasting = telemetry.direction == 0;
        out->encoder_failed = !telemetry.encoder_ok;
        out->stalled = out->fault && (strcmp(telemetry.stop_reason, "stall detected") == 0);
        out->zero_ready = telemetry.driver_ok && telemetry.encoder_ok && !out->fault;
        out->angle_rad = telemetry.position_rad;
    } else {
        foc_telemetry_t telemetry = {0};
        foc_motor_get_telemetry(axis->motor_id, &telemetry);
        out->running = (telemetry.state == FOC_STATE_RUNNING) && telemetry.is_enabled;
        out->fault = (telemetry.state == FOC_STATE_FAULT);
        out->aligning = (telemetry.state == FOC_STATE_ALIGNING);
        out->sample_ms = telemetry.timestamp_ms - telemetry.last_sample_age_ms;
        out->position_mode = telemetry.mode == FOC_MODE_POSITION;
        out->velocity_mode = telemetry.mode == FOC_MODE_VELOCITY;
        out->target_rad = telemetry.target;
        out->coasting = true;
        out->zero_ready = telemetry.aligned && telemetry.feedback_valid && telemetry.foc_ok &&
                          telemetry.sensor_present && ((telemetry.magnet_status & 0xE0U) == 0x20U) &&
                          (telemetry.last_sample_age_ms <= 10U);
        out->angle_rad = telemetry.angle_rad;
    }
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
    if ((now_ms - out->sample_ms > STAND_SAMPLE_GAP_MS) || !isfinite(out->angle_rad)) {
        out->zero_ready = false;
    }
}

/* 配置轴后端位置模式与初始目标（FOC 位置闭环 / 有刷编码器位置闭环）。 */
static esp_err_t prv_axis_configure_position(const stand_axis_t* axis, double target_rad) {
    if (axis->is_brushed) {
        return brushed_motor_set_mode(BRUSHED_MODE_POSITION, target_rad);
    }
    return foc_motor_set_mode(axis->motor_id, FOC_MODE_POSITION, target_rad);
}

/* 在线更新轴后端位置目标。 */
static esp_err_t prv_axis_update_target(const stand_axis_t* axis, double target_rad) {
    if (axis->is_brushed) {
        return brushed_motor_set_target(target_rad);
    }
    return foc_motor_set_target(axis->motor_id, target_rad);
}

/* 使能轴后端输出。 */
static esp_err_t prv_axis_enable(const stand_axis_t* axis) {
    if (axis->is_brushed) {
        return brushed_motor_set_enabled(true);
    }
    return foc_motor_set_enabled(axis->motor_id, true);
}

/* 请求轴后端停止（滑行/停机）。 */
static void prv_axis_stop(const stand_axis_t* axis) {
    if (axis->is_brushed) {
        brushed_motor_stop();
    } else {
        foc_motor_stop(axis->motor_id);
    }
}

/* 刷新轴后端心跳。 */
static void prv_axis_heartbeat(const stand_axis_t* axis) {
    if (axis->is_brushed) {
        brushed_motor_heartbeat();
    } else {
        foc_motor_heartbeat(axis->motor_id);
    }
}

/**
 * @brief 捕获协议零点：后端就绪后把当前角度定义为该轴 0 cdeg。
 *
 * @param[in,out] axis 轴状态。
 * @param[in] snapshot 轴后端快照。
 */
static void prv_capture_zero(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot) {
    if (!axis->zero_valid && snapshot->zero_ready && !snapshot->fault && !snapshot->aligning) {
        axis->zero_rad = snapshot->angle_rad;
        axis->hold_target_rad = snapshot->angle_rad;
        axis->servo_target_cdeg = 0.0;
        axis->zero_valid = true;
        APP_LOGI(TAG, "axis zero captured, axis=%u zero=%.4frad", (unsigned)axis->axis_id,
                 axis->zero_rad);
    }
}

/**
 * @brief 把协议轴位置换算为电机角度，单位 rad。
 *
 * @param[in] axis 轴状态。
 * @param[in] position_cdeg 协议轴位置，单位 cdeg。
 * @return 电机坐标系角度，单位 rad。
 */
static double prv_axis_cdeg_to_motor_rad(const stand_axis_t* axis, double position_cdeg) {
    return axis->zero_rad + (double)axis->axis_sign * position_cdeg * STAND_CDEG_TO_RAD;
}

/**
 * @brief 把电机遥测角度换算为协议轴位置，单位 cdeg。
 *
 * @param[in] axis 轴状态。
 * @param[in] angle_rad 电机角度，单位 rad。
 * @return 协议轴位置，单位 cdeg。
 */
static double prv_motor_rad_to_axis_cdeg(const stand_axis_t* axis, double angle_rad) {
    return (double)axis->axis_sign * (angle_rad - axis->zero_rad) * STAND_RAD_TO_CDEG;
}

/**
 * @brief 把双精度 cdeg 饱和到协议 i32 cdeg 范围，避免多圈累计越界回绕。
 *
 * @param[in] position_cdeg 协议轴位置，单位 cdeg。
 * @return 饱和后的 i32 cdeg。
 */
static int32_t prv_cdeg_to_i32(double position_cdeg) {
    if (position_cdeg >= (double)INT32_MAX) {
        return INT32_MAX;
    }
    if (position_cdeg <= (double)INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)lround(position_cdeg);
}

/* 是否存在尚未终结的 0xB1 直接速度请求。 */
static bool prv_direct_speed_any_active(void) {
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        if (s_stand.axes[i].direct_speed_active) {
            return true;
        }
    }
    return false;
}

/* 为每条已受理的轴段/直接速度保留一个终态位置。心跳和回显不能覆盖运动回执。 */
static int prv_event_budget(void) {
    const int used = (s_stand.event_head + STAND_EVENT_QUEUE_DEPTH - s_stand.event_tail) %
                     STAND_EVENT_QUEUE_DEPTH;
    int free_slots = STAND_EVENT_QUEUE_DEPTH - 1 - used;
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* axis = &s_stand.axes[i];
        free_slots -= (axis->active.mask != 0U) + (axis->pending.mask != 0U) +
                      (axis->direct_speed_active ? 1 : 0);
    }
    return free_slots;
}

/* 入队时不覆盖旧帧。调用方已检查预算，终态直接使用受理时预留的位置。 */
static void prv_push_event(const uint8_t* bytes, size_t length) {
    const uint8_t next = (uint8_t)((s_stand.event_head + 1U) % STAND_EVENT_QUEUE_DEPTH);
    if ((next == s_stand.event_tail) || (length > STAND_EVENT_BYTES) || (length < 4U)) {
        APP_LOGE(TAG, "event unavailable, len=%u", (unsigned)length);
        return;
    }
    stand_event_t* slot = &s_stand.events[s_stand.event_head];
    memcpy(slot->bytes, bytes, length);
    s_stand.event_head = next;
}

/* 配置初始位置并请求使能。启动失败由上层终止整组，禁止自动停止其它控制源再抢占。 */
static bool prv_enable_output(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot) {
    if (axis->output_enabled) {
        return true;
    }
    if (!axis->zero_valid || !snapshot->zero_ready || (snapshot->running && !snapshot->position_mode)) {
        return false;
    }
    axis->servo_target_cdeg = prv_motor_rad_to_axis_cdeg(axis, snapshot->angle_rad);
    axis->hold_target_rad = snapshot->angle_rad;
    if ((prv_axis_configure_position(axis, snapshot->angle_rad) != ESP_OK) || (prv_axis_enable(axis) != ESP_OK)) {
        return false;
    }
    axis->output_enabled = true;
    axis->enable_request_us = esp_timer_get_time();
    APP_LOGI(TAG, "axis output requested, axis=%u", (unsigned)axis->axis_id);
    return true;
}

/* 仅关闭 BLE 所持有的 M3 输出，禁用请求不会像 STOP 一样解除硬件故障。 */
static void prv_coast_pitch(stand_axis_t* axis) {
    if (axis->is_brushed && axis->output_enabled) {
        (void)brushed_motor_set_enabled(false);
        axis->output_enabled = false;
    }
}

/**
 * @brief 保持当前姿态：把位置目标钉在当前实测角度并同步伺服积分基准。
 *
 * @param[in,out] axis 轴状态。
 * @param[in] snapshot 轴后端快照。
 */
static void prv_hold_position(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot) {
    axis->active.mask = 0U;
    axis->pending.mask = 0U;
    axis->settling = false;
    axis->in_tolerance = false;
    axis->servo_active = false;
    prv_coast_pitch(axis);
    if (snapshot->fault || !snapshot->zero_ready || snapshot->aligning) {
        if (axis->output_enabled && !snapshot->fault && !snapshot->aligning) {
            prv_axis_stop(axis);
        }
        axis->output_enabled = false;
        return;
    }
    if (axis->zero_valid) {
        axis->servo_target_cdeg = prv_motor_rad_to_axis_cdeg(axis, snapshot->angle_rad);
    }
    if (axis->output_enabled) {
        axis->hold_target_rad = snapshot->angle_rad;
        if (!snapshot->position_mode || (prv_axis_update_target(axis, axis->hold_target_rad) != ESP_OK)) {
            prv_axis_stop(axis);
            axis->output_enabled = false;
        }
    }
}

/**
 * @brief Hermite 三次插值：在关键帧序列上求 t_ms 时刻的位置。
 *
 * 首尾之外按端点位置外推（调用方在到达末帧后不再使用）。
 *
 * @param[in] keyframes 关键帧序列。
 * @param[in] count 关键帧数。
 * @param[in] t_ms 相对轨迹起点的时刻，单位 ms。
 * @return 插值位置，单位 cdeg。
 */
static double prv_hermite_position(const stand_keyframe_t* keyframes, uint8_t count, double t_ms) {
    if (count == 0) {
        return 0.0;
    }
    if (count == 1 || t_ms <= (double)keyframes[0].delta_ms) {
        return (double)keyframes[0].position_cdeg;
    }
    for (uint8_t i = 0; i + 1 < count; ++i) {
        const stand_keyframe_t* k0 = &keyframes[i];
        const stand_keyframe_t* k1 = &keyframes[i + 1];
        const double t0 = (double)k0->delta_ms;
        const double t1 = (double)k1->delta_ms;
        if (t_ms < t1 || i + 2 == count) {
            const double dt = t1 - t0;
            if (dt <= 0.0) {
                return (double)k1->position_cdeg;
            }
            const double h = (t_ms - t0) / dt;
            const double h2 = h * h;
            const double h3 = h2 * h;
            /* 切线为 cdps，换算成本段 cdeg 量纲后做标准 Hermite 基函数组合。 */
            const double m0 = (double)k0->tangent_out * dt / 1000.0;
            const double m1 = (double)k1->tangent_in * dt / 1000.0;
            return (2.0 * h3 - 3.0 * h2 + 1.0) * (double)k0->position_cdeg +
                   (h3 - 2.0 * h2 + h) * m0 + (-2.0 * h3 + 3.0 * h2) * (double)k1->position_cdeg +
                   (h3 - h2) * m1;
        }
    }
    return (double)keyframes[count - 1].position_cdeg;
}

/* 用掩码定位组成员；只有同一条指令的轴共享完成窗口。 */
static uint8_t prv_axis_bit(uint8_t axis_id) {
    return (uint8_t)(1U << axis_id);
}

/* 受理后的终态有预留槽，拒绝回执只使用未预留的容量。 */
static void prv_report_error(const stand_motion_failure_t* failure) {
    uint8_t out[STAND_EVENT_BYTES];
    if (failure->accepted || (prv_event_budget() > 0)) {
        prv_push_event(out, stand_frame_build_motion_error(out, failure));
    }
    APP_LOGW(TAG, "motion failed, seq=%u mask=%u phase=%u reason=%u cause=%u",
             (unsigned)failure->sequence, (unsigned)failure->mask, failure->accepted ? 1U : 0U,
             (unsigned)failure->reason, (unsigned)failure->cause_mask);
}

/* 一个轴异常即中止本次整组及依赖它的续传，互不相关的请求可以继续。 */
static void prv_abort_group(stand_axis_t* source, stand_motion_error_t reason, uint8_t cause) {
    const uint8_t mask = source->active.mask;
    if (mask == 0U) {
        return;
    }
    stand_motion_failure_t failure = {
        .sequence = source->active.seq, .mask = mask, .accepted = true, .reason = reason, .cause_mask = cause,
    };
    prv_report_error(&failure);
    if (source->pending.mask != 0U) {
        failure.sequence = source->pending.seq;
        prv_report_error(&failure);
    }
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        if ((mask & prv_axis_bit(i)) != 0U) {
            stand_axis_snapshot_t snapshot;
            prv_axis_snapshot(&s_stand.axes[i], &snapshot);
            prv_hold_position(&s_stand.axes[i], &snapshot);
        }
    }
}

/* 清空单轴直接速度请求状态。 */
static void prv_direct_speed_clear(stand_axis_t* axis) {
    axis->direct_speed_active = false;
    axis->direct_speed_configured = false;
    axis->direct_speed_running = false;
    axis->direct_speed_timed = false;
    axis->direct_speed_seq = 0U;
    axis->direct_speed_rpm = 0;
    axis->direct_speed_duration_ms = 0U;
    axis->direct_speed_start_us = 0;
    axis->direct_speed_deadline_us = 0;
}

/* 终止直接速度请求：停止电机并按已受理请求回 A8（链路断开时由调用方清理事件）。 */
static void prv_abort_direct_speed(stand_axis_t* axis, stand_motion_error_t reason) {
    if (!axis->direct_speed_active) {
        return;
    }
    const uint8_t seq = axis->direct_speed_seq;
    const uint8_t bit = prv_axis_bit(axis->axis_id);
    const int64_t start_us = axis->direct_speed_start_us;
    (void)start_us;
    prv_axis_stop(axis);
    axis->output_enabled = false;
    prv_direct_speed_clear(axis);
    if (s_stand.link_up) {
        const stand_motion_failure_t failure = {
            .sequence = seq, .mask = bit, .accepted = true, .reason = reason, .cause_mask = bit,
        };
        prv_report_error(&failure);
    }
}

/* 停止时先清跟踪输入，避免旧偏移下一拍再次拉起电机。断连后不跨连接重发事件。 */
static void prv_stop_all(stand_motion_error_t reason) {
    s_stand.session_active = false;
    s_stand.offset_valid = false;
    s_stand.offset_lease = 0U;
    uint8_t stopped = 0U;
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        if ((stopped & prv_axis_bit(i)) != 0U) {
            continue;
        }
        if (axis->direct_speed_active) {
            prv_abort_direct_speed(axis, reason);
            continue;
        }
        if ((axis->active.mask != 0U) && s_stand.link_up) {
            stopped |= axis->active.mask;
            prv_abort_group(axis, reason, 0U);
        } else {
            stand_axis_snapshot_t snapshot;
            prv_axis_snapshot(axis, &snapshot);
            prv_hold_position(axis, &snapshot);
        }
    }
}

/* 仅报告计划运动剩余时间，是否已经稳定由状态字和终态事件表示。 */
static uint32_t prv_traj_remaining_ms(const stand_axis_t* axis, int64_t now_us) {
    const stand_segment_t* segment = &axis->active;
    if (segment->mask == 0U) {
        return 0U;
    }
    const uint32_t last_ms = segment->points[segment->count - 1U].delta_ms;
    if ((segment->acks_due != 0U) || (now_us <= axis->traj_start_us)) {
        return last_ms;
    }
    const int64_t elapsed_ms = (now_us - axis->traj_start_us) / 1000LL;
    return elapsed_ms >= (int64_t)last_ms ? 0U : (uint32_t)((int64_t)last_ms - elapsed_ms);
}

/* 使用未截断的原始角度验收；相同时间戳的旧样本不能延长稳定窗口。 */
/* 注：多圈协议 v2 已移除软件安全包络，机械限位由主机控制。 */
static void prv_observe_endpoint(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot) {
    const double error = fabs(prv_motor_rad_to_axis_cdeg(axis, snapshot->angle_rad) - axis->servo_target_cdeg);
    const bool applied = fabs(snapshot->target_rad - axis->hold_target_rad) < 1.0e-8;
    if (!applied || !snapshot->coasting || (error > BRUSHED_PRECISION_TOLERANCE_CDEG)) {
        axis->in_tolerance = false;
        return;
    }
    if (!axis->in_tolerance || (snapshot->sample_ms - axis->sample_ms > STAND_SAMPLE_GAP_MS)) {
        axis->stable_since_ms = snapshot->sample_ms;
    }
    axis->in_tolerance = true;
    axis->sample_ms = snapshot->sample_ms;
}

/* 到达末帧只进入纠偏阶段，始终保留原请求目标，等待后端真正消费。 */
static stand_motion_error_t prv_tick_trajectory(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot,
                                                int64_t now_us) {
    const stand_segment_t* segment = &axis->active;
    if (segment->acks_due != 0U) {
        return (now_us - axis->traj_start_us > STAND_ACK_TIMEOUT_MS * 1000LL) ?
               STAND_ERROR_TIMEOUT : STAND_ERROR_NONE;
    }
    if (!prv_enable_output(axis, snapshot)) {
        return STAND_ERROR_DRIVE;
    }
    if (!snapshot->running || !snapshot->position_mode) {
        axis->in_tolerance = false;
        /* 配置和使能由另一任务消费，启动宽限内不向未运行的后端写目标。 */
        return (now_us - axis->enable_request_us > STAND_OUTPUT_REENABLE_GRACE_US) ?
               STAND_ERROR_DRIVE : STAND_ERROR_NONE;
    }
    const int64_t elapsed_ms = (now_us - axis->traj_start_us) / 1000LL;
    const stand_keyframe_t* last = &segment->points[segment->count - 1U];
    const bool final = elapsed_ms >= (int64_t)last->delta_ms;
    const double position = final ? (double)last->position_cdeg :
                            prv_hermite_position(segment->points, segment->count, (double)elapsed_ms);
    axis->servo_target_cdeg = position;
    axis->hold_target_rad = prv_axis_cdeg_to_motor_rad(axis, axis->servo_target_cdeg);
    if (!axis->settling) {
        const esp_err_t result = (final && axis->is_brushed) ?
                                 brushed_motor_set_precision_target(axis->hold_target_rad) :
                                 prv_axis_update_target(axis, axis->hold_target_rad);
        if (result != ESP_OK) {
            return STAND_ERROR_DRIVE;
        }
        axis->settling = final;
        return STAND_ERROR_NONE;
    }
    prv_observe_endpoint(axis, snapshot);
    return STAND_ERROR_NONE;
}

/* 所有轴同时达标后才按原线格式逐轴回 A7，续传从同一个新时刻开始。 */
static void prv_complete_group(uint8_t mask, int64_t now_us) {
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        if ((mask & prv_axis_bit(i)) == 0U) {
            continue;
        }
        stand_axis_t* axis = &s_stand.axes[i];
        uint8_t out[STAND_EVENT_BYTES];
        prv_push_event(out, stand_frame_build_axis_done(out, axis->active.seq, prv_axis_bit(i)));
        APP_LOGI(TAG, "position settled, seq=%u axis=%u", (unsigned)axis->active.seq, (unsigned)i);
        axis->active = axis->pending;
        axis->pending.mask = 0U;
        axis->settling = false;
        axis->in_tolerance = false;
        axis->traj_start_us = now_us;
        if (axis->active.mask == 0U) {
            prv_coast_pitch(axis);
        }
    }
}

/* 取各轴样本区间的交集。以无符号时间差比较，允许毫秒计数器回绕。 */
static void prv_check_group(stand_axis_t* first, int64_t now_us) {
    const uint8_t mask = first->active.mask;
    const uint32_t now_ms = (uint32_t)(now_us / 1000LL);
    uint8_t late_mask = 0U;
    uint32_t shortest_ms = UINT32_MAX;
    uint32_t oldest_ms = 0U;
    uint32_t duration_ms = 0U;
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        if ((mask & prv_axis_bit(i)) == 0U) {
            continue;
        }
        const stand_axis_t* axis = &s_stand.axes[i];
        const uint32_t end = axis->active.points[axis->active.count - 1U].delta_ms;
        if (duration_ms < end) {
            duration_ms = end;
        }
        if (duration_ms < axis->active.min_duration_ms) {
            duration_ms = axis->active.min_duration_ms;
        }
        if (!axis->in_tolerance) {
            late_mask |= prv_axis_bit(i);
            shortest_ms = 0U;
            continue;
        }
        const uint32_t span = now_ms - axis->stable_since_ms;
        const uint32_t age = now_ms - axis->sample_ms;
        if (axis->sample_ms - axis->stable_since_ms < STAND_SETTLE_MS) {
            late_mask |= prv_axis_bit(i);
        }
        if (span < shortest_ms) {
            shortest_ms = span;
        }
        if (age > oldest_ms) {
            oldest_ms = age;
        }
    }
    if (now_us - first->traj_start_us > ((int64_t)duration_ms + STAND_SETTLE_TIMEOUT_MS) * 1000LL) {
        prv_abort_group(first, STAND_ERROR_TIMEOUT, late_mask);
    } else if ((oldest_ms <= STAND_SAMPLE_GAP_MS) && (shortest_ms >= oldest_ms + STAND_SETTLE_MS)) {
        prv_complete_group(mask, now_us);
    }
}

/**
 * @brief A6 伺服节拍输入：本轴偏移、租约有效性与节拍周期。
 */
typedef struct {
    int32_t offset_cdeg; /*!< 本轴偏移，单位 cdeg。 */
    float dt_s;          /*!< 节拍周期，单位 s。 */
} stand_servo_input_t;

/**
 * @brief A6 伺服节拍：按偏移动态特性把目标向消差方向积分。
 *
 * @param[in,out] axis 轴状态。
 * @param[in] input 伺服输入。
 */
static void prv_tick_servo(stand_axis_t* axis, const stand_servo_input_t* input) {
    axis->servo_active = false;
    const double off = (double)input->offset_cdeg;
    double velocity_cdps = 0.0;
    if (fabs(off) > STAND_SERVO_DEADBAND_CDEG) {
        /* 参考实测：offX>0 驱动 yaw(axis0) 负向、offY>0 增大 axis1 正向（抬头）；
         * axis_sign 恰好给出该方向（axis0=-1、axis1=+1）。 */
        velocity_cdps = (double)axis->axis_sign * off * STAND_SERVO_GAIN_CDPS_PER_CDEG;
        if (velocity_cdps > STAND_SERVO_SPEED_CAP_CDPS) {
            velocity_cdps = STAND_SERVO_SPEED_CAP_CDPS;
        } else if (velocity_cdps < -STAND_SERVO_SPEED_CAP_CDPS) {
            velocity_cdps = -STAND_SERVO_SPEED_CAP_CDPS;
        }
    }
    axis->servo_active = (velocity_cdps != 0.0);
    axis->servo_target_cdeg += velocity_cdps * (double)input->dt_s;
}

/* 心跳及 AC 回显让出终态和最后一个拒绝回执的位置。 */
static void prv_handle_heartbeat(void) {
    uint8_t payload[STAND_HEARTBEAT_REPLY_LEN] = {stand_motion_is_ready() ? 0x01 : 0x00, 0x00};
    uint8_t out[STAND_EVENT_BYTES];
    if (prv_event_budget() > 1) {
        prv_push_event(out, stand_frame_encode(out, STAND_CMD_HEARTBEAT, payload, sizeof(payload)));
    }
}

/* 只有 0x81 会话开关刷新保活，重复保活不能清空有效偏移。 */
static void prv_handle_session(const stand_frame_t* frame) {
    bool enabled = false;
    if (stand_frame_parse_session(frame, &enabled)) {
        if (!enabled) {
            prv_stop_all(STAND_ERROR_STOPPED);
        } else if (!prv_direct_speed_any_active()) {
            s_stand.session_active = true;
            s_stand.session_last_us = esp_timer_get_time();
        } else {
            APP_LOGW(TAG, "session enable ignored while direct speed active");
        }
        APP_LOGD(TAG, "tracking session enabled=%d", enabled ? 1 : 0);
        return;
    }
    stand_attention_t attention;
    if (stand_frame_parse_attention(frame, &attention) && (prv_event_budget() > 1)) {
        uint8_t out[STAND_EVENT_BYTES];
        prv_push_event(out, stand_frame_build_attention_echo(out, &attention));
    }
}

/* 跟踪偏移在定位期间不缓存，结束后必须收到新的视觉观测才可重新跟踪。 */
static void prv_handle_track_offset(const stand_frame_t* frame) {
    stand_track_offset_t offset;
    if (!s_stand.session_active || !stand_frame_parse_track_offset(frame, &offset)) {
        return;
    }
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        if ((s_stand.axes[i].active.mask != 0U) || s_stand.axes[i].direct_speed_active) {
            return;
        }
    }
    s_stand.offset_us = esp_timer_get_time();
    s_stand.offset_valid = true;
    s_stand.offset_lease = offset.lease;
    s_stand.offset_x_cdeg = offset.offset_x_cdeg;
    s_stand.offset_y_cdeg = offset.offset_y_cdeg;
}

/* 不允许尚未终结的序号复用，避免迟到的 A1 启动另一条指令。 */
static bool prv_sequence_busy(uint8_t seq) {
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* axis = &s_stand.axes[i];
        if (((axis->active.mask != 0U) && (axis->active.seq == seq)) ||
            ((axis->pending.mask != 0U) && (axis->pending.seq == seq)) ||
            (axis->direct_speed_active && (axis->direct_speed_seq == seq))) {
            return true;
        }
    }
    uint8_t cursor = s_stand.event_tail;
    while (cursor != s_stand.event_head) {
        const uint8_t* bytes = s_stand.events[cursor].bytes;
        if (((bytes[1] == STAND_CMD_TRAJECTORY_ACK) || (bytes[1] == STAND_CMD_AXIS_DONE) ||
             (bytes[1] == STAND_CMD_MOTION_ERROR) || (bytes[1] == STAND_CMD_SPEED_LIMIT_ACK)) &&
            (bytes[3] == seq)) {
            return true;
        }
        cursor = (uint8_t)((cursor + 1U) % STAND_EVENT_QUEUE_DEPTH);
    }
    return false;
}

/* 取双精度秒到 u32 毫秒的饱和值，防止超大距离/低限幅估算溢出。 */
static uint32_t prv_seconds_to_ms_sat(double seconds) {
    if (!isfinite(seconds) || (seconds <= 0.0)) {
        return 0U;
    }
    const double ms = seconds * 1000.0;
    if (ms >= (double)UINT32_MAX) {
        return UINT32_MAX;
    }
    return (uint32_t)ceil(ms);
}

/* 取当前轴速度限幅换算的切线限幅（cdps，1 RPM = 600 cdeg/s）。 */
static double prv_axis_tangent_limit_cdps(const stand_axis_t* axis);

/* 把关键帧切线饱和到当前轴速度限幅对应的 i32 cdps。 */
static int32_t prv_clamp_tangent_i32(int32_t value, double limit_cdps);

/* 估算一组关键帧在当前轴物理限幅下的最短到位时间。 */
static uint32_t prv_block_min_duration_ms(const stand_axis_t* axis, const stand_keyframe_t* raw_points,
                                          uint8_t count) {
    if (count < 2U) {
        return 0U;
    }
    /* 按当前轴切线限幅饱和后采样 Hermite 曲线，计入弧长/超调，避免低估实际运动时间。 */
    const double tangent_limit = prv_axis_tangent_limit_cdps(axis);
    stand_keyframe_t points[STAND_TRAJECTORY_KEYFRAME_CAPACITY];
    if (count > (uint8_t)STAND_TRAJECTORY_KEYFRAME_CAPACITY) {
        count = (uint8_t)STAND_TRAJECTORY_KEYFRAME_CAPACITY;
    }
    for (uint8_t i = 0U; i < count; ++i) {
        points[i] = raw_points[i];
        points[i].tangent_in = prv_clamp_tangent_i32(points[i].tangent_in, tangent_limit);
        points[i].tangent_out = prv_clamp_tangent_i32(points[i].tangent_out, tangent_limit);
    }
    double distance_cdeg = 0.0;
    for (uint8_t i = 0U; i + 1U < count; ++i) {
        const double t0 = (double)points[i].delta_ms;
        const double t1 = (double)points[i + 1U].delta_ms;
        if (!(t1 > t0)) {
            continue;
        }
        const int samples = 16;
        double previous = prv_hermite_position(points, count, t0);
        for (int s = 1; s <= samples; ++s) {
            const double t = t0 + (t1 - t0) * (double)s / (double)samples;
            const double position = prv_hermite_position(points, count, t);
            distance_cdeg += fabs(position - previous);
            previous = position;
        }
    }
    const double distance_rad = distance_cdeg * STAND_CDEG_TO_RAD;
    if (!(distance_rad > 0.0)) {
        return 0U;
    }
    if (axis->is_brushed) {
        /* M3 位置模式按运行时速度限幅估算，但不超过 16 RPM 保守基准。 */
        float brushed_limit_rpm = BRUSHED_MAX_SPEED_RPM;
        (void)brushed_motor_get_velocity_limit_rpm(&brushed_limit_rpm);
        double speed_rpm = (double)brushed_limit_rpm;
        if (speed_rpm > (double)BRUSHED_MAX_SPEED_RPM) {
            speed_rpm = (double)BRUSHED_MAX_SPEED_RPM;
        }
        if (!(speed_rpm > 0.0)) {
            speed_rpm = (double)BRUSHED_MAX_SPEED_RPM;
        }
        return prv_seconds_to_ms_sat(distance_rad / (speed_rpm * (double)FOC_RPM_TO_RAD_S));
    }
    foc_params_t params = {0};
    foc_motor_get_params(axis->motor_id, &params);
    const double velocity_limit_rad_s = (double)params.velocity_limit_rpm * (double)FOC_RPM_TO_RAD_S;
    const double acceleration_rad_s2 = (double)params.acceleration_rpm_s * (double)FOC_RPM_TO_RAD_S;
    return prv_seconds_to_ms_sat(foc_motion_estimate_duration(distance_rad, velocity_limit_rad_s,
                                                               acceleration_rad_s2));
}

/* 校验续传关系与最大时长。多圈协议已无软件角度包络，机械限位由主机保证。 */
static stand_motion_error_t prv_validate_blocks(const stand_frame_t* frame, const stand_trajectory_header_t* header,
                                                uint32_t* duration_ms) {
    stand_block_cursor_t cursor = {0};
    stand_trajectory_block_t block;
    uint8_t busy_mask = 0U;
    while (stand_frame_next_trajectory_block(frame, &cursor, &block)) {
        const stand_axis_t* axis = &s_stand.axes[block.axis_id];
        const uint32_t last = block.keyframes[block.count - 1U].delta_ms;
        if (*duration_ms < last) {
            *duration_ms = last;
        }
        if ((header->continuation != 0U) && (axis->active.mask != 0U)) {
            if ((axis->pending.mask != 0U) || (axis->active.mask != header->axis_mask)) {
                return STAND_ERROR_BUSY;
            }
            busy_mask |= prv_axis_bit(block.axis_id);
        }
    }
    return ((busy_mask == 0U) || (busy_mask == header->axis_mask)) ? STAND_ERROR_NONE : STAND_ERROR_BUSY;
}

/* 取当前轴速度限幅换算的切线限幅（cdps，1 RPM = 600 cdeg/s）。 */
static double prv_axis_tangent_limit_cdps(const stand_axis_t* axis) {
    double limit_rpm = 0.0;
    if (axis->is_brushed) {
        float brushed_limit = 0.0f;
        if (brushed_motor_get_velocity_limit_rpm(&brushed_limit) == ESP_OK) {
            limit_rpm = (double)brushed_limit;
        } else {
            limit_rpm = (double)BRUSHED_MAX_SPEED_RPM;
        }
    } else {
        foc_params_t params = {0};
        foc_motor_get_params(axis->motor_id, &params);
        limit_rpm = (double)params.velocity_limit_rpm;
    }
    double limit_cdps = limit_rpm * 600.0;
    if (limit_cdps > (double)INT32_MAX) {
        limit_cdps = (double)INT32_MAX;
    }
    return limit_cdps;
}

/* 把关键帧切线饱和到当前轴速度限幅对应的 i32 cdps。 */
static int32_t prv_clamp_tangent_i32(int32_t value, double limit_cdps) {
    if ((double)value > limit_cdps) {
        return (int32_t)lround(limit_cdps);
    }
    if ((double)value < -limit_cdps) {
        return (int32_t)lround(-limit_cdps);
    }
    return value;
}

/* 用完整帧的轴数同时预留受理与终态事件。 */
static uint8_t prv_axis_count(uint8_t mask) {
    uint8_t count = 0U;
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        if ((mask & prv_axis_bit(i)) != 0U) {
            ++count;
        }
    }
    return count;
}

/* 只有全部校验通过才替换旧组，切线饱和到该轴当前速度限幅对应的 cdps。 */
static void prv_load_segment(const stand_trajectory_block_t* block, const stand_trajectory_header_t* header,
                             int64_t now_us) {
    stand_axis_t* axis = &s_stand.axes[block->axis_id];
    const bool queued = (header->continuation != 0U) && (axis->active.mask != 0U);
    if (!queued) {
        prv_abort_group(axis, STAND_ERROR_REPLACED, prv_axis_bit(block->axis_id));
        axis->traj_start_us = now_us;
        axis->servo_active = false;
        axis->in_tolerance = false;
        axis->settling = false;
    }
    const double tangent_limit = prv_axis_tangent_limit_cdps(axis);
    stand_segment_t* segment = queued ? &axis->pending : &axis->active;
    segment->seq = header->sequence;
    segment->mask = header->axis_mask;
    segment->count = block->count;
    segment->acks_due = prv_axis_count(header->axis_mask);
    for (uint8_t k = 0U; k < block->count; ++k) {
        stand_keyframe_t* point = &segment->points[k];
        *point = block->keyframes[k];
        point->tangent_in = prv_clamp_tangent_i32(point->tangent_in, tangent_limit);
        point->tangent_out = prv_clamp_tangent_i32(point->tangent_out, tangent_limit);
    }
    segment->min_duration_ms = prv_block_min_duration_ms(axis, segment->points, segment->count);
}

/* A0 的结构、参数、容量均在修改运行状态前检查，坏帧不能留下半条轨迹。 */
static void prv_handle_trajectory(const stand_frame_t* frame, int64_t now_us) {
    stand_trajectory_header_t header;
    const bool valid = stand_frame_validate_trajectory(frame, &header);
    if (valid && header.is_stop) {
        prv_stop_all(STAND_ERROR_STOPPED);
        APP_LOGI(TAG, "trajectory cleared by stop frame, seq=%u", (unsigned)header.sequence);
        return;
    }
    uint32_t duration_ms = 0U;
    stand_motion_error_t error = STAND_ERROR_NONE;
    if (!valid) {
        error = STAND_ERROR_FORMAT;
    } else if (!s_stand.enabled_latch) {
        error = STAND_ERROR_DISABLED;
    } else if (prv_direct_speed_any_active()) {
        error = STAND_ERROR_BUSY;
    } else if (!stand_motion_is_ready()) {
        error = STAND_ERROR_NOT_READY;
    } else if (prv_sequence_busy(header.sequence) || (prv_event_budget() <= 2 * prv_axis_count(header.axis_mask))) {
        error = STAND_ERROR_BUSY;
    } else {
        error = prv_validate_blocks(frame, &header, &duration_ms);
    }
    if (error != STAND_ERROR_NONE) {
        const stand_motion_failure_t rejected = {
            .reason = error,
            .accepted = false,
            .sequence = frame->length >= 2U ? frame->payload[1] : 0U,
            .mask = frame->length >= 3U ? frame->payload[2] : 0U,
        };
        prv_report_error(&rejected);
        return;
    }
    s_stand.offset_valid = false;
    stand_block_cursor_t cursor = {0};
    stand_trajectory_block_t block;
    uint8_t out[STAND_EVENT_BYTES];
    /* 预计时长至少覆盖各轴按当前物理限幅估算的最短到位时间，避免误报超时。 */
    uint32_t effective_ms = duration_ms;
    while (stand_frame_next_trajectory_block(frame, &cursor, &block)) {
        const stand_axis_t* axis = &s_stand.axes[block.axis_id];
        const uint32_t min_ms = prv_block_min_duration_ms(axis, block.keyframes, block.count);
        if (effective_ms < min_ms) {
            effective_ms = min_ms;
        }
    }
    uint32_t ack_ms = (effective_ms > (UINT32_MAX - (uint32_t)STAND_TRAJECTORY_TAIL_MS)) ?
                          UINT32_MAX : (effective_ms + (uint32_t)STAND_TRAJECTORY_TAIL_MS);
    cursor.offset = 0U;
    while (stand_frame_next_trajectory_block(frame, &cursor, &block)) {
        prv_load_segment(&block, &header, now_us);
        prv_push_event(out, stand_frame_build_trajectory_ack(out, header.sequence, ack_ms));
        ack_ms = 0U;
    }
    APP_LOGI(TAG, "trajectory accepted, seq=%u mask=%u duration=%ums effective=%ums", (unsigned)header.sequence,
             (unsigned)header.axis_mask, (unsigned)duration_ms, (unsigned)effective_ms);
}


/* 0xB0/0xB1 公共拒绝回执：从原始帧尽量取出 seq 与 axis mask。 */
static void prv_reject_direct_frame(const stand_frame_t* frame, stand_motion_error_t reason) {
    const uint8_t seq = (frame->length >= 1U) ? frame->payload[0] : 0U;
    uint8_t mask = 0U;
    if (frame->length >= 2U && frame->payload[1] < STAND_DIRECT_AXIS_COUNT) {
        mask = prv_axis_bit(frame->payload[1]);
    }
    const stand_motion_failure_t failure = {
        .sequence = seq, .mask = mask, .accepted = false, .reason = reason, .cause_mask = mask,
    };
    prv_report_error(&failure);
}

/* 0xB0 直接角度：合成两关键帧复用 A0 轨迹执行、验收与回执。 */
static void prv_handle_direct_angle(const stand_frame_t* frame, int64_t now_us) {
    stand_direct_angle_t request;
    if (!stand_frame_parse_direct_angle(frame, &request)) {
        prv_reject_direct_frame(frame, STAND_ERROR_FORMAT);
        return;
    }
    const uint8_t axis_id = request.axis_id;
    const uint8_t mask = prv_axis_bit(axis_id);
    stand_axis_t* axis = &s_stand.axes[axis_id];
    stand_motion_error_t error = STAND_ERROR_NONE;
    if (request.duration_ms == 0U) {
        error = STAND_ERROR_RANGE;
    } else if (!s_stand.enabled_latch) {
        error = STAND_ERROR_DISABLED;
    } else if (prv_direct_speed_any_active()) {
        error = STAND_ERROR_BUSY;
    } else if (!stand_motion_is_ready()) {
        error = STAND_ERROR_NOT_READY;
    } else if (prv_sequence_busy(request.sequence) || (axis->active.mask != 0U) || (axis->pending.mask != 0U) ||
               (prv_event_budget() <= 2)) {
        error = STAND_ERROR_BUSY;
    }
    double start_raw = 0.0;
    double target_cdeg = 0.0;
    if (error == STAND_ERROR_NONE) {
        stand_axis_snapshot_t snapshot;
        prv_axis_snapshot(axis, &snapshot);
        start_raw = prv_motor_rad_to_axis_cdeg(axis, snapshot.angle_rad);
        target_cdeg = request.relative ? round(start_raw + (double)request.value_cdeg) : (double)request.value_cdeg;
        if (!isfinite(start_raw) || !isfinite(target_cdeg) ||
            (target_cdeg < (double)INT32_MIN) || (target_cdeg > (double)INT32_MAX)) {
            error = STAND_ERROR_RANGE;
        }
    }
    if (error != STAND_ERROR_NONE) {
        const stand_motion_failure_t failure = {
            .sequence = request.sequence, .mask = mask, .accepted = false, .reason = error, .cause_mask = mask,
        };
        prv_report_error(&failure);
        return;
    }
    stand_trajectory_block_t block;
    memset(&block, 0, sizeof(block));
    block.axis_id = axis_id;
    block.count = 2U;
    block.keyframes[0].delta_ms = 0U;
    block.keyframes[0].position_cdeg = prv_cdeg_to_i32(start_raw);
    block.keyframes[1].delta_ms = request.duration_ms;
    block.keyframes[1].position_cdeg = (int32_t)lround(target_cdeg);
    stand_trajectory_header_t header = {
        .is_stop = false,
        .sequence = request.sequence,
        .axis_mask = mask,
        .continuation = 0U,
    };
    s_stand.offset_valid = false;
    prv_load_segment(&block, &header, now_us);
    uint32_t effective_ms = request.duration_ms;
    const uint32_t min_ms = prv_block_min_duration_ms(axis, block.keyframes, block.count);
    if (effective_ms < min_ms) {
        effective_ms = min_ms;
    }
    const uint32_t ack_ms = (effective_ms > (UINT32_MAX - (uint32_t)STAND_TRAJECTORY_TAIL_MS)) ?
                                UINT32_MAX : (effective_ms + (uint32_t)STAND_TRAJECTORY_TAIL_MS);
    uint8_t out[STAND_EVENT_BYTES];
    prv_push_event(out, stand_frame_build_trajectory_ack(out, request.sequence, ack_ms));
    APP_LOGI(TAG, "direct angle accepted, seq=%u axis=%u relative=%d start=%.1f target=%.1f dur=%ums effective=%ums",
             (unsigned)request.sequence, (unsigned)axis_id, request.relative ? 1 : 0, start_raw, target_cdeg,
             (unsigned)request.duration_ms, (unsigned)effective_ms);
}

/* 0xB1 直接速度：校验范围后交给周期任务完成停机/模式切换、心跳与定时。 */
static void prv_handle_direct_speed(const stand_frame_t* frame, int64_t now_us) {
    stand_direct_speed_t request;
    if (!stand_frame_parse_direct_speed(frame, &request)) {
        prv_reject_direct_frame(frame, STAND_ERROR_FORMAT);
        return;
    }
    const uint8_t axis_id = request.axis_id;
    const uint8_t mask = prv_axis_bit(axis_id);
    stand_axis_t* axis = &s_stand.axes[axis_id];
    stand_motion_error_t error = STAND_ERROR_NONE;
    uint8_t busy = 0U;
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* item = &s_stand.axes[i];
        if ((item->active.mask != 0U) || (item->pending.mask != 0U) || item->direct_speed_active) {
            busy = 1U;
        }
    }
    if (!s_stand.enabled_latch) {
        error = STAND_ERROR_DISABLED;
    } else if (busy || s_stand.session_active) {
        error = STAND_ERROR_BUSY;
    } else if (!stand_motion_is_ready()) {
        error = STAND_ERROR_NOT_READY;
    } else if (prv_sequence_busy(request.sequence) || (prv_event_budget() <= 2)) {
        error = STAND_ERROR_BUSY;
    } else if (request.rpm == 0) {
        error = STAND_ERROR_RANGE;
    } else if (axis->is_brushed) {
        float limit_rpm = BRUSHED_MAX_SPEED_RPM;
        (void)brushed_motor_get_velocity_limit_rpm(&limit_rpm);
        if (fabs((double)request.rpm) > (double)limit_rpm) {
            error = STAND_ERROR_RANGE;
        }
    } else {
        foc_params_t params = {0};
        foc_motor_get_params(axis->motor_id, &params);
        if (fabs((double)request.rpm) > (double)params.velocity_limit_rpm) {
            error = STAND_ERROR_RANGE;
        }
    }
    if (error != STAND_ERROR_NONE) {
        const stand_motion_failure_t failure = {
            .sequence = request.sequence, .mask = mask, .accepted = false, .reason = error, .cause_mask = mask,
        };
        prv_report_error(&failure);
        return;
    }
    axis->direct_speed_active = true;
    axis->direct_speed_configured = false;
    axis->direct_speed_running = false;
    axis->direct_speed_timed = request.duration_ms != 0U;
    axis->direct_speed_seq = request.sequence;
    axis->direct_speed_rpm = request.rpm;
    axis->direct_speed_duration_ms = request.duration_ms;
    axis->direct_speed_start_us = now_us;
    axis->direct_speed_deadline_us = 0;
    uint8_t out[STAND_EVENT_BYTES];
    prv_push_event(out, stand_frame_build_trajectory_ack(out, request.sequence, request.duration_ms));
    APP_LOGI(TAG, "direct speed accepted, seq=%u axis=%u rpm=%d duration=%ums",
             (unsigned)request.sequence, (unsigned)axis_id, (int)request.rpm,
             (unsigned)request.duration_ms);
}

/* 0xB2 速度限幅配置：仅使能且全局空闲时允许，成功回 0xB3，失败回 A8。 */
static void prv_handle_speed_limit(const stand_frame_t* frame) {
    stand_speed_limit_t request;
    if (!stand_frame_parse_speed_limit(frame, &request)) {
        prv_reject_direct_frame(frame, STAND_ERROR_FORMAT);
        return;
    }
    const uint8_t axis_id = request.axis_id;
    const uint8_t mask = prv_axis_bit(axis_id);
    stand_axis_t* axis = &s_stand.axes[axis_id];
    stand_motion_error_t error = STAND_ERROR_NONE;
    uint8_t busy = 0U;
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* item = &s_stand.axes[i];
        if ((item->active.mask != 0U) || (item->pending.mask != 0U) || item->direct_speed_active) {
            busy = 1U;
        }
    }
    if (!s_stand.enabled_latch) {
        error = STAND_ERROR_DISABLED;
    } else if (busy || prv_sequence_busy(request.sequence) || (prv_event_budget() <= 0)) {
        error = STAND_ERROR_BUSY;
    } else if ((request.limit_rpm == 0U) ||
               (axis->is_brushed && ((double)request.limit_rpm > (double)BRUSHED_VELOCITY_LIMIT_MAX_RPM)) ||
               (!axis->is_brushed && (request.limit_rpm > STAND_FOC_VELOCITY_LIMIT_MAX_RPM))) {
        error = STAND_ERROR_RANGE;
    }
    if (error == STAND_ERROR_NONE) {
        esp_err_t err = ESP_OK;
        if (axis->is_brushed) {
            err = brushed_motor_set_velocity_limit_rpm((float)request.limit_rpm);
        } else {
            foc_params_t params = {0};
            foc_motor_get_params(axis->motor_id, &params);
            err = foc_motor_set_limits(axis->motor_id, params.voltage_limit_v, (float)request.limit_rpm);
        }
        if (err != ESP_OK) {
            error = STAND_ERROR_DRIVE;
        }
    }
    if (error != STAND_ERROR_NONE) {
        const stand_motion_failure_t failure = {
            .sequence = request.sequence, .mask = mask, .accepted = false, .reason = error, .cause_mask = mask,
        };
        prv_report_error(&failure);
        return;
    }
    uint8_t out[STAND_EVENT_BYTES];
    prv_push_event(out, stand_frame_build_speed_limit_ack(out, &request));
    APP_LOGI(TAG, "speed limit set, seq=%u axis=%u rpm=%u", (unsigned)request.sequence,
             (unsigned)axis_id, (unsigned)request.limit_rpm);
}

/* 运控层初始化一次，重复调用不得覆盖锁和活跃运动。 */
esp_err_t stand_motion_init(void) {
    if (s_stand.lock != NULL) {
        return ESP_OK;
    }
    memset(&s_stand, 0, sizeof(s_stand));
    /* axis0=yaw -> M1（FOC pan，符号取反）；多圈协议无软件包络，机械限位由主机保证。 */
    s_stand.axes[0].axis_id = 0;
    s_stand.axes[0].motor_id = 0;
    s_stand.axes[0].is_brushed = false;
    s_stand.axes[0].axis_sign = -1;
    /* axis1=pitch -> M3（YF-80 有刷 tilt，编码器实测位置闭环）。 */
    s_stand.axes[1].axis_id = 1;
    s_stand.axes[1].is_brushed = true;
    s_stand.axes[1].axis_sign = +1;
    /* axis2=roll -> M2（FOC roll，直接映射）。 */
    s_stand.axes[2].axis_id = 2;
    s_stand.axes[2].motor_id = 1;
    s_stand.axes[2].is_brushed = false;
    s_stand.axes[2].axis_sign = +1;
    s_stand.lock = xSemaphoreCreateMutex();
    if (s_stand.lock == NULL) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* 每次处理控制帧之前也检查保活，迟到的保活不能让已经超时的会话复活。 */
static void prv_expire_session(int64_t now_us) {
    if (s_stand.session_active && (now_us - s_stand.session_last_us > STAND_SESSION_TIMEOUT_US)) {
        prv_stop_all(STAND_ERROR_SESSION);
        APP_LOGI(TAG, "tracking session timeout, hold position");
    }
    if (s_stand.offset_valid && (now_us - s_stand.offset_us > STAND_SESSION_TIMEOUT_US)) {
        s_stand.offset_valid = false;
    }
}

/* 消费 stand 任务取出的帧，断连或退订前已经取出的旧帧必须丢弃。 */
void stand_motion_handle_frame(const stand_frame_t* frame, uint32_t generation) {
    if ((frame == NULL) || (s_stand.lock == NULL)) {
        return;
    }
    xSemaphoreTake(s_stand.lock, portMAX_DELAY);
    if (!s_stand.link_up || (generation != s_stand.generation)) {
        xSemaphoreGive(s_stand.lock);
        return;
    }
    const int64_t now_us = esp_timer_get_time();
    prv_expire_session(now_us);
    switch (frame->command) {
        case STAND_CMD_HEARTBEAT:
            if (frame->length == 0U) {
                prv_handle_heartbeat();
            }
            break;
        case STAND_CMD_ENABLE:
            if ((frame->length == 1U) && (frame->payload[0] == 1U)) {
                s_stand.enabled_latch = true;
                APP_LOGI(TAG, "protocol enable latched");
            }
            break;
        case STAND_CMD_SESSION:
            prv_handle_session(frame);
            break;
        case STAND_CMD_TRACK_OFFSET:
            if (s_stand.enabled_latch && stand_motion_is_ready()) {
                prv_handle_track_offset(frame);
            }
            break;
        case STAND_CMD_TRAJECTORY:
            prv_handle_trajectory(frame, now_us);
            break;
        case STAND_CMD_DIRECT_ANGLE:
            prv_handle_direct_angle(frame, now_us);
            break;
        case STAND_CMD_DIRECT_SPEED:
            prv_handle_direct_speed(frame, now_us);
            break;
        case STAND_CMD_SPEED_LIMIT:
            prv_handle_speed_limit(frame);
            break;
        default:
            break;
    }
    xSemaphoreGive(s_stand.lock);
}

/* A6 仍是偏移伺服。没有租约、已过期或者仅有 roll 位时不启动对应电机。 */
static void prv_track_axis(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot, float dt_s) {
    const uint8_t id = axis->axis_id;
    const uint16_t lease = id == 0U ? STAND_LEASE_YAW : STAND_LEASE_PITCH;
    if (!s_stand.session_active || !s_stand.offset_valid || (id > 1U) ||
        ((s_stand.offset_lease & lease) == 0U)) {
        if (axis->servo_active) {
            prv_hold_position(axis, snapshot);
        }
        return;
    }
    const stand_servo_input_t servo = {
        .offset_cdeg = id == 0U ? s_stand.offset_x_cdeg : s_stand.offset_y_cdeg,
        .dt_s = dt_s,
    };
    if (!prv_enable_output(axis, snapshot) || !snapshot->running || !snapshot->position_mode) {
        return;
    }
    prv_tick_servo(axis, &servo);
    axis->hold_target_rad = prv_axis_cdeg_to_motor_rad(axis, axis->servo_target_cdeg);
    if (prv_axis_update_target(axis, axis->hold_target_rad) != ESP_OK) {
        s_stand.offset_valid = false;
        prv_hold_position(axis, snapshot);
    }
}

/* 后端停机、反馈失效或故障都不允许自动重启本次运动。 */
static stand_motion_error_t prv_check_output(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot,
                                             int64_t now_us) {
    /* 编码器读失败会同时触发后端故障，优先把可诊断的原因回传给主机。 */
    if (snapshot->encoder_failed) {
        return STAND_ERROR_FEEDBACK;
    }
    if (snapshot->fault) {
        return snapshot->stalled ? STAND_ERROR_STALL : STAND_ERROR_DRIVE;
    }
    if (!snapshot->zero_ready || snapshot->aligning) {
        return STAND_ERROR_FEEDBACK;
    }
    if (axis->output_enabled) {
        if (snapshot->running && snapshot->position_mode) {
            prv_axis_heartbeat(axis);
        } else if (now_us - axis->enable_request_us > STAND_OUTPUT_REENABLE_GRACE_US) {
            axis->output_enabled = false;
            return STAND_ERROR_STOPPED;
        }
    }
    return STAND_ERROR_NONE;
}


/* 直接速度状态机：准备/等待运行/刷新心跳/定时完成；错误返回给调用方回 A8。 */
static stand_motion_error_t prv_tick_direct_speed(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot,
                                                  int64_t now_us, bool* completed) {
    *completed = false;
    if (snapshot->encoder_failed) {
        return STAND_ERROR_FEEDBACK;
    }
    if (snapshot->fault) {
        return snapshot->stalled ? STAND_ERROR_STALL : STAND_ERROR_DRIVE;
    }
    if (snapshot->aligning || !snapshot->zero_ready) {
        return STAND_ERROR_FEEDBACK;
    }
    if (!axis->direct_speed_configured) {
        if (snapshot->running) {
            /* 先在原模式下停机，等待进入 IDLE 后再配置速度模式。 */
            prv_axis_stop(axis);
            axis->output_enabled = false;
            if (now_us - axis->direct_speed_start_us > (int64_t)STAND_DIRECT_SPEED_PREP_TIMEOUT_US) {
                return STAND_ERROR_DRIVE;
            }
            return STAND_ERROR_NONE;
        }
        esp_err_t err = ESP_OK;
        if (axis->is_brushed) {
            err = brushed_motor_set_mode(BRUSHED_MODE_VELOCITY, (double)axis->direct_speed_rpm);
            if (err == ESP_OK) {
                err = brushed_motor_set_enabled(true);
            }
        } else {
            err = foc_motor_set_mode(axis->motor_id, FOC_MODE_VELOCITY, (double)axis->direct_speed_rpm);
            if (err == ESP_OK) {
                err = foc_motor_set_enabled(axis->motor_id, true);
            }
        }
        if (err != ESP_OK) {
            return STAND_ERROR_DRIVE;
        }
        axis->output_enabled = true;
        axis->enable_request_us = now_us;
        axis->direct_speed_configured = true;
        return STAND_ERROR_NONE;
    }
    if (!axis->direct_speed_running) {
        if (snapshot->running && snapshot->velocity_mode) {
            axis->direct_speed_running = true;
            axis->direct_speed_deadline_us = now_us + (int64_t)axis->direct_speed_duration_ms * 1000LL;
            return STAND_ERROR_NONE;
        }
        if (now_us - axis->enable_request_us > (int64_t)STAND_DIRECT_SPEED_PREP_TIMEOUT_US) {
            return STAND_ERROR_DRIVE;
        }
        prv_axis_heartbeat(axis);
        return STAND_ERROR_NONE;
    }
    prv_axis_heartbeat(axis);
    if (!snapshot->running || !snapshot->velocity_mode) {
        return STAND_ERROR_STOPPED;
    }
    if (axis->direct_speed_timed && (now_us >= axis->direct_speed_deadline_us)) {
        const uint8_t seq = axis->direct_speed_seq;
        const uint8_t bit = prv_axis_bit(axis->axis_id);
        const uint8_t axis_id = axis->axis_id;
        prv_axis_stop(axis);
        axis->output_enabled = false;
        prv_direct_speed_clear(axis);
        uint8_t out[STAND_EVENT_BYTES];
        prv_push_event(out, stand_frame_build_axis_done(out, seq, bit));
        APP_LOGI(TAG, "direct speed complete, seq=%u axis=%u", (unsigned)seq, (unsigned)axis_id);
        *completed = true;
    }
    return STAND_ERROR_NONE;
}

/* 先采集和推进每轴，再检查每组；任何单轴失败都先于完成事件处理。 */
void stand_motion_tick(const stand_tick_input_t* input) {
    if ((input == NULL) || (s_stand.lock == NULL)) {
        return;
    }
    xSemaphoreTake(s_stand.lock, portMAX_DELAY);
    prv_expire_session(input->now_us);
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        stand_axis_snapshot_t snapshot;
        prv_axis_snapshot(axis, &snapshot);
        if (snapshot.aligning) {
            /* FOC 再次对齐会更新内部角度原点，不能复用之前的映射。 */
            axis->zero_valid = false;
        }
        prv_capture_zero(axis, &snapshot);
        if (axis->direct_speed_active) {
            bool completed = false;
            const stand_motion_error_t direct_error =
                prv_tick_direct_speed(axis, &snapshot, input->now_us, &completed);
            if (direct_error != STAND_ERROR_NONE) {
                s_stand.offset_valid = false;
                prv_abort_direct_speed(axis, direct_error);
            }
            continue;
        }
        stand_motion_error_t error = prv_check_output(axis, &snapshot, input->now_us);
        if ((error == STAND_ERROR_NONE) && (axis->active.mask != 0U)) {
            error = prv_tick_trajectory(axis, &snapshot, input->now_us);
        } else if (error == STAND_ERROR_NONE) {
            prv_track_axis(axis, &snapshot, input->dt_s);
        }
        if (error != STAND_ERROR_NONE) {
            s_stand.offset_valid = false;
            if (axis->active.mask != 0U) {
                prv_abort_group(axis, error, prv_axis_bit(i));
            } else if (axis->output_enabled || axis->servo_active) {
                prv_hold_position(axis, &snapshot);
            }
        }
    }
    uint8_t checked = 0U;
    const int64_t now_us = esp_timer_get_time();
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        if ((axis->active.mask != 0U) && ((checked & prv_axis_bit(i)) == 0U)) {
            checked |= axis->active.mask;
            prv_check_group(axis, now_us);
        }
    }
    xSemaphoreGive(s_stand.lock);
}

/* 读取队首，提交给 NimBLE 前保留事件。 */
bool stand_motion_peek_event(stand_frame_t* frame) {
    if (frame == NULL) {
        return false;
    }
    xSemaphoreTake(s_stand.lock, portMAX_DELAY);
    const bool has_event = s_stand.event_tail != s_stand.event_head;
    if (has_event) {
        const stand_event_t* event = &s_stand.events[s_stand.event_tail];
        frame->command = event->bytes[1];
        frame->length = event->bytes[2];
        memcpy(frame->payload, &event->bytes[3], frame->length);
    }
    xSemaphoreGive(s_stand.lock);
    return has_event;
}

/* A1 成功提交后才启动整组。续传的起点由上一组真正完成的时刻决定。 */
static void prv_ack_submitted(uint8_t seq) {
    const int64_t now_us = esp_timer_get_time();
    for (uint8_t i = 0U; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        stand_segment_t* segment = &axis->active;
        if (segment->seq != seq) {
            segment = &axis->pending;
        }
        if ((segment->mask != 0U) && (segment->seq == seq) && (segment->acks_due != 0U)) {
            --segment->acks_due;
            if ((segment == &axis->active) && (segment->acks_due == 0U)) {
                axis->traj_start_us = now_us;
            }
        }
    }
}

/* 只有 BLE 提交成功后才移走队首。 */
bool stand_motion_pop_event(stand_frame_t* frame) {
    if (frame == NULL) {
        return false;
    }
    xSemaphoreTake(s_stand.lock, portMAX_DELAY);
    const bool has_event = s_stand.event_tail != s_stand.event_head;
    if (has_event) {
        const stand_event_t* event = &s_stand.events[s_stand.event_tail];
        frame->command = event->bytes[1];
        frame->length = event->bytes[2];
        memcpy(frame->payload, &event->bytes[3], frame->length);
        if (frame->command == STAND_CMD_TRAJECTORY_ACK) {
            prv_ack_submitted(frame->payload[0]);
        }
        s_stand.event_tail = (uint8_t)((s_stand.event_tail + 1) % STAND_EVENT_QUEUE_DEPTH);
    }
    xSemaphoreGive(s_stand.lock);
    return has_event;
}

/* 0x85 保留原始布局，通过状态区分轨迹执行、收敛等待与无效反馈。 */
size_t stand_motion_build_feedback(uint8_t* out, int64_t now_us) {
    if (out == NULL) {
        return 0;
    }
    xSemaphoreTake(s_stand.lock, portMAX_DELAY);
    if (!s_stand.link_up || !s_stand.enabled_latch) {
        xSemaphoreGive(s_stand.lock);
        return 0;
    }
    stand_feedback_t feedback;
    memset(&feedback, 0, sizeof(feedback));
    uint32_t queue_remaining_ms = 0;
    bool moving = false;
    bool settling = false;
    bool invalid = false;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* axis = &s_stand.axes[i];
        stand_axis_snapshot_t snapshot;
        prv_axis_snapshot(axis, &snapshot);
        if (!axis->zero_valid || !snapshot.zero_ready || snapshot.fault || snapshot.aligning) {
            invalid = true;
        }
        if (axis->zero_valid) {
            const double position_cdeg = prv_motor_rad_to_axis_cdeg(axis, snapshot.angle_rad);
            feedback.measured_cdeg[i] = prv_cdeg_to_i32(position_cdeg);
            const double target = axis->direct_speed_active ? position_cdeg : axis->servo_target_cdeg;
            feedback.target_cdeg[i] = prv_cdeg_to_i32(target);
        }
        uint32_t remaining = 0U;
        if (axis->direct_speed_active) {
            if (axis->direct_speed_timed && axis->direct_speed_running &&
                (axis->direct_speed_deadline_us > now_us)) {
                const int64_t rem_ms = (axis->direct_speed_deadline_us - now_us) / 1000LL;
                remaining = (rem_ms > (int64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)rem_ms;
            }
        } else {
            remaining = prv_traj_remaining_ms(axis, now_us);
        }
        if (remaining > queue_remaining_ms) {
            queue_remaining_ms = remaining;
        }
        if (axis->direct_speed_active) {
            moving = true;
        } else if (axis->settling) {
            settling = true;
        } else if ((axis->active.mask != 0U) || axis->servo_active) {
            moving = true;
        }
    }
    feedback.queue_remaining_ms = queue_remaining_ms;
    feedback.status = settling ? STAND_STATUS_SETTLING : STAND_STATUS_READY;
    if (invalid || moving) {
        feedback.status = invalid ? STAND_STATUS_INVALID : STAND_STATUS_MOVING;
    }
    feedback.mcu_clock = (uint32_t)((uint64_t)now_us * STAND_MCU_TICKS_PER_MS / 1000ULL);
    const size_t len = stand_frame_build_feedback(out, &feedback);
    xSemaphoreGive(s_stand.lock);
    return len;
}

/* 退订和断连均清除运动、使能与旧事件。保留本次上电的零点。 */
void stand_motion_set_link(bool connected, uint32_t generation) {
    if (s_stand.lock == NULL) {
        return;
    }
    xSemaphoreTake(s_stand.lock, portMAX_DELAY);
    s_stand.generation = generation;
    /* 仍在同一订阅中切换代号表示 RX 溢出。保留通知队列，把已受理业务逐笔终结。 */
    if (s_stand.link_up && connected) {
        s_stand.enabled_latch = false;
        prv_stop_all(STAND_ERROR_RX_OVERFLOW);
    } else if (s_stand.link_up && !connected) {
        s_stand.link_up = false;
        s_stand.enabled_latch = false;
        prv_stop_all(STAND_ERROR_STOPPED);
        s_stand.event_head = 0U;
        s_stand.event_tail = 0U;
        APP_LOGI(TAG, "link down, FOC held and pitch released");
    }
    s_stand.link_up = connected;
    xSemaphoreGive(s_stand.lock);
}

/* 三轴都必须已捕获有效零点并有新鲜反馈，才能受理定位。 */
bool stand_motion_is_ready(void) {
    /* 两路 FOC 对齐且 M3 已有有效编码器反馈；控制入口不抢占其它运行模式。 */
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_snapshot_t snapshot;
        prv_axis_snapshot(&s_stand.axes[i], &snapshot);
        if (s_stand.axes[i].direct_speed_active || !s_stand.axes[i].zero_valid || snapshot.fault ||
            snapshot.aligning || !snapshot.zero_ready || (snapshot.running && !snapshot.position_mode)) {
            return false;
        }
    }
    return true;
}
