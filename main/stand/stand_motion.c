/**
 * @file stand_motion.c
 * @brief OD-PTZ BLE v3。stand 单任务持有会话、分片、联动组和事件，电机任务只交换命令和遥测。
 * 每轴最多属于一组。先占用、提交 D0，再准备、同时下发。停机确认之前不复用轴。
 */
#include "stand_motion.h"

#include <math.h>
#include <string.h>

#include "esp_timer.h"
#include "app_log.h"
#include "brushed_motor.h"
#include "foc_config.h"
#include "foc_motion.h"
#include "foc_motor.h"

static const char* TAG = "[stand_motion]";

#define STAND_RAD_TO_CDEG (18000.0 / M_PI)
#define STAND_CDEG_TO_RAD (M_PI / 18000.0)
#define STAND_WAIT_US (STAND_WAIT_MS * 1000LL)
#define STAND_LEASE_US (STAND_LEASE_MS * 1000LL)

/* 状态值直接对应 D1 和 D2，不向主机暴露内部准备子步骤。 */
enum {
    STAND_IDLE, STAND_PREPARING, STAND_RUNNING, STAND_SETTLING,
    STAND_STOPPING, STAND_HOLDING, STAND_FAULT,
};
enum {
    STAND_HISTORY = 8, STAND_EVENTS = 32,
    STAND_SAMPLE_GAP_MS = 30, STAND_SETTLE_MS = 200, STAND_TAIL_MS = 3000,
    /* 普通请求给停止、容量拒绝各留一格。已占轴和上传另计终态名额。 */
    STAND_CONTROL_RESERVE = 2,
    STAND_PUSH_LIMIT = STAND_EVENTS - STAND_CONTROL_RESERVE - STAND_AXIS_COUNT - 1,
};

/** 轨迹点时间相对同一起点，方向和单位均为协议坐标。 */
typedef struct {
    uint32_t delta_ms;
    int32_t position_cdeg;
    int32_t tangent_in;
    int32_t tangent_out;
} stand_keyframe_t;

/** 每个组只维护一套计时、指令版本和终态。id 为零的槽位可复用。 */
typedef struct {
    stand_header_t request;
    int64_t phase_us;        /*!< 等待回执、准备或停止的起点。 */
    int64_t start_us;        /*!< 全组第一拍。 */
    int64_t input_us;        /*!< 持续授权或跟踪观测的时间。 */
    int64_t previous_us;     /*!< 跟踪积分上一拍时间。 */
    uint32_t duration_ms;
    uint32_t estimate_ms;
    uint32_t sample;
    uint32_t submitted;     /*!< 后端尚未全部消费时只缓存最新输入。 */
    uint32_t batch_token;   /*!< 确认同组同一批目标，不复用主机样本号。 */
    uint32_t applied;
    uint8_t mode;
    uint8_t state;
    uint8_t phase;
    uint8_t reason;
    uint8_t cause;
    bool acknowledged;
    bool detached;           /*!< 断订阅后只收尾，禁止旧事件跨代。 */
} stand_group_t;

/** 一次读取得到的后端状态。发布时刻用于确认关断，测量时刻用于判断反馈新鲜度。 */
typedef struct {
    double angle_rad;
    double target;
    float rpm;
    uint32_t sample_ms;
    uint32_t consumed;
    uint32_t published_ms;
    uint8_t fault;
    bool valid;
    bool speed_valid;
    bool running;
    bool enabled;
    bool position;
    bool velocity;
    bool aligning;
} stand_snapshot_t;

/** 单轴执行数据与上电零点分开维护，退出会话不会重置零点。 */
typedef struct {
    stand_keyframe_t points[STAND_MAX_POINTS + 1];
    stand_snapshot_t feedback;
    stand_group_t* owner;
    double zero_rad;
    double demand;           /*!< 协议方向的位置厘度或速度 RPM。 */
    double track_cdeg;      /*!< 跟踪积分值与最近已下发目标分开维护。 */
    uint32_t stop_token;    /*!< 仅本次停止操作的后端确认有效。 */
    double motor_target;     /*!< 用于比较后端已消费的目标。 */
    int32_t input;           /*!< 速度或最新观测。 */
    uint32_t stable_ms;
    uint32_t last_sample_ms;
    uint32_t signature;
    uint16_t limit;
    int8_t sign;                /*!< 协议位置/速度与电机坐标之间的方向系数。 */
    int8_t track_sign;          /*!< 视觉偏差与协议角速度之间的独立方向系数。 */
    uint8_t bit;
    uint8_t motor_id;
    uint8_t count;
    bool is_brushed;
    bool zero;
    bool holding;
    bool stop_confirmed;      /*!< 本轮停止是否已在截止前收到正确消费序号。 */
    bool isolated;
    bool configured;
    bool stable;
} stand_axis_t;

/** D0 保存原命令。D2 只排队查询头和子类型，在发送时读取实时字段。 */
typedef struct {
    stand_header_t request;
    uint8_t phase;
    uint8_t reason;
    uint8_t cause;
    uint8_t detail;
} stand_event_t;

/** 每个 STOP 只等待它命中的那些组，重复停止可以共用后端确认。 */
typedef struct {
    stand_header_t request;
    uint32_t received_us;   /*!< 单调接收时间低 32 位，只比较 500 ms 内的差值。 */
    uint8_t pending;
} stand_stop_t;

/* 同一固定池前端排通知，尾部保留停止结果，两个区域绝不重叠。 */
typedef union {
    stand_event_t event;
    stand_stop_t stop;
} stand_slot_t;

/* 无堆申请。队列只有 stand 任务写入和消费，NimBLE 回调只操作 RX。 */
static struct {
    stand_axis_t axes[STAND_AXIS_COUNT];
    stand_group_t groups[STAND_AXIS_COUNT];
    stand_slot_t slots[STAND_EVENTS];
    stand_event_t history[STAND_HISTORY];
    uint32_t next_token;
    stand_upload_t upload;
    int64_t fragment_us;
    int64_t heartbeat_us;
    uint32_t last_id;
    uint32_t beat;
    uint32_t open_id;
    uint16_t sid;
    uint16_t issued;
    uint32_t dropped;
    uint8_t stop_count;
    uint8_t event_count;
    uint8_t history_next;
    bool subscribed;
    bool closing;
    bool initialized;
} s_stand;

/* 所有时间比较都用单调时间；样本差值用无符号毫秒，可跨 32 位回绕。 */
static uint32_t prv_now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000LL);
}

/* 从电机坐标换算到协议坐标，M1 取反；M3 内部正方向已统一为抬头。 */
static double prv_measured(const stand_axis_t* axis) {
    return axis->sign * (axis->feedback.angle_rad - axis->zero_rad) * STAND_RAD_TO_CDEG;
}

/* 有效位和写出的整数必须一致，禁止 i32 溢出后冒充另一角度。 */
static bool prv_representable(double value) {
    return isfinite(value) && (round(value) >= INT32_MIN) && (round(value) <= INT32_MAX);
}

/* 单轴命令已校验掩码，位值固定对应 M1、M3、M2。 */
static stand_axis_t* prv_axis(uint8_t bit) {
    return &s_stand.axes[bit == 1U ? 0 : (bit == 2U ? 1 : 2)];
}

/* M3 的控制器运行标志和桥驱动 EN 不是同一个量，零占空时实际滑行。 */
static void prv_read_brushed(stand_snapshot_t* out) {
    brushed_telemetry_t data = {0};
    brushed_motor_get_telemetry(&data);
    out->running = (data.state == BRUSHED_STATE_RUNNING) && data.is_enabled;
    /* 刹车时方向也是零，D2 和停止确认使用桥驱动实际下发的 EN。 */
    out->enabled = data.drive_enabled;
    out->angle_rad = data.position_rad;
    out->rpm = data.velocity_rad_s / FOC_RPM_TO_RAD_S;
    out->position = data.mode == BRUSHED_MODE_POSITION;
    out->velocity = data.mode == BRUSHED_MODE_VELOCITY;
    out->target = data.target;
    out->consumed = data.ble_consumed;
    out->published_ms = data.timestamp_ms;
    out->sample_ms = data.sample_ms;
    out->valid = data.driver_ok && data.encoder_ok;
    out->speed_valid = data.velocity_valid;
    if (data.state == BRUSHED_STATE_FAULT) {
        out->fault = data.encoder_ok ? STAND_DRIVE : STAND_FEEDBACK;
        if (strcmp(data.stop_reason, "overcurrent") == 0) {
            out->fault = STAND_OVERCURRENT;
        } else if (strcmp(data.stop_reason, "stall detected") == 0) {
            out->fault = STAND_STALL;
        }
    }
}

/* FOC 使用最近一次有效编码器采样的时间，不重复累计旧角度。 */
static void prv_read_foc(const stand_axis_t* axis, stand_snapshot_t* out) {
    foc_telemetry_t data = {0};
    foc_motor_get_telemetry(axis->motor_id, &data);
    out->running = (data.state == FOC_STATE_RUNNING) && data.is_enabled;
    out->enabled = data.is_enabled;
    out->aligning = data.state == FOC_STATE_ALIGNING;
    out->angle_rad = data.angle_rad;
    out->rpm = data.velocity_rpm;
    out->position = data.mode == FOC_MODE_POSITION;
    out->velocity = data.mode == FOC_MODE_VELOCITY;
    out->target = data.target;
    out->consumed = data.ble_consumed;
    out->published_ms = data.timestamp_ms;
    out->sample_ms = data.timestamp_ms - data.last_sample_age_ms;
    out->valid = data.aligned && data.foc_ok && data.feedback_valid && data.sensor_present &&
                 ((data.magnet_status & 0xE0U) == 0x20U) && (data.last_sample_age_ms <= 10U);
    out->speed_valid = out->valid;
    if (data.state == FOC_STATE_FAULT) {
        out->fault = data.feedback_valid ? STAND_DRIVE : STAND_FEEDBACK;
    }
}

/* 取实际配置，USB 空闲态修改的限幅也用于下一次 BLE 校验。 */
static uint16_t prv_limit(const stand_axis_t* axis) {
    float rpm = 0.0f;
    if (axis->is_brushed) {
        (void)brushed_motor_get_velocity_limit_rpm(&rpm);
    } else {
        foc_params_t params = {0};
        foc_motor_get_params(axis->motor_id, &params);
        rpm = params.velocity_limit_rpm;
    }
    return (uint16_t)lroundf(rpm);
}

/* 轴级准入。健康保持可接单，外部控制中的轴不得被 BLE 接管。 */
static bool prv_ready(const stand_axis_t* axis) {
    const stand_snapshot_t* fb = &axis->feedback;
    return (axis->owner == NULL) && !axis->isolated && fb->valid && !fb->fault &&
           !fb->aligning && (axis->limit > 0U) && (!fb->running || axis->holding);
}

/* 单纯撤销输出，不走会清故障的 USB STOP 命令。 */
static void prv_disable(stand_axis_t* axis) {
    axis->holding = false;
    if (axis->is_brushed) {
        (void)brushed_motor_set_enabled(false);
    } else {
        (void)foc_motor_set_enabled(axis->motor_id, false);
    }
}

/* 关断失败时保持隔离并按同一序号重试。 */
static void prv_force_off(stand_axis_t* axis) {
    if (axis->is_brushed) {
        (void)brushed_motor_end_motion(axis->stop_token);
    } else {
        (void)foc_motor_end_motion(axis->motor_id, FOC_END_DISABLE, axis->stop_token);
    }
}

/* 采样和捕获零点也在未订阅时执行。再次对齐必须使旧参考失效。 */
void stand_motion_sample(void) {
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        stand_snapshot_t* fb = &axis->feedback;
        memset(fb, 0, sizeof(*fb));
        if (axis->is_brushed) {
            prv_read_brushed(fb);
        } else {
            prv_read_foc(axis, fb);
        }
        axis->limit = prv_limit(axis);
        fb->valid = fb->valid && !fb->aligning && isfinite(fb->angle_rad) &&
                    (prv_now_ms() - fb->sample_ms <= STAND_SAMPLE_GAP_MS);
        if (fb->aligning) {
            axis->zero = false;
        } else if (!axis->zero && fb->valid && !fb->fault && (axis->owner == NULL)) {
            axis->zero_rad = fb->angle_rad;
            axis->zero = true;
        }
        fb->valid = fb->valid && axis->zero && prv_representable(prv_measured(axis));
        fb->speed_valid = fb->speed_valid && fb->valid && prv_representable(fb->rpm * 1000.0);
        if (axis->holding && (!fb->valid || fb->fault || !fb->running || !fb->position)) {
            axis->holding = false;
            if (fb->running && fb->position) {
                prv_disable(axis);
            }
        }
        if (axis->isolated) {
            /* 超时后即使出现空闲缓存，也必须有对应的强制关断确认。 */
            if ((fb->consumed == axis->stop_token) && !fb->enabled && !fb->running &&
                (prv_now_ms() - fb->published_ms <= STAND_SAMPLE_GAP_MS)) {
                axis->isolated = false;
            } else {
                prv_force_off(axis);
            }
        }
    }
}

/* 序号跨会话单调分配，零仅用于不要求消费确认的普通目标。 */
static uint32_t prv_next_token(void) {
    if (++s_stand.next_token == 0U) {
        ++s_stand.next_token;
    }
    return s_stand.next_token;
}

/* 仅速度和跟踪需要消费确认，普通定位沿用连续目标更新。 */
static esp_err_t prv_axis_update_target(const stand_axis_t* axis, double target_rad) {
    const uint32_t token = axis->owner->batch_token;
    if (axis->is_brushed) {
        return token ? brushed_motor_submit_target(target_rad, token) : brushed_motor_set_target(target_rad);
    }
    return token ? foc_motor_submit_target(axis->motor_id, target_rad, token) :
                   foc_motor_set_target(axis->motor_id, target_rad);
}

/* 使能轴后端输出。 */
static esp_err_t prv_axis_enable(const stand_axis_t* axis) {
    if (axis->is_brushed) {
        return brushed_motor_set_enabled(true);
    }
    return foc_motor_set_enabled(axis->motor_id, true);
}


/* 刷新轴后端心跳。 */
static void prv_axis_heartbeat(const stand_axis_t* axis) {
    if (axis->is_brushed) {
        brushed_motor_heartbeat();
    } else {
        foc_motor_heartbeat(axis->motor_id);
    }
}

/* 多轴使用相同采样时刻和段宽，按 Hermite 基函数求位置。 */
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

/* 切线已在读入时限幅，直接读取轴内点表，避免在任务栈上再复制 9 个点。 */
static uint32_t prv_estimate_ms(const stand_axis_t* axis) {
    const stand_keyframe_t* points = axis->points;
    const uint8_t count = axis->count;
    double distance_cdeg = 0.0;
    for (uint8_t i = 0U; i + 1U < count; ++i) {
        const double t0 = (double)points[i].delta_ms;
        const double t1 = (double)points[i + 1U].delta_ms;
        if (!(t1 > t0)) {
            continue;
        }
        const int samples = 16;
        /* 已知所在段，只访问相邻两点，避免在提交受理后的路径上反复扫描点表。 */
        double previous = points[i].position_cdeg;
        for (int s = 1; s <= samples; ++s) {
            const double t = t0 + (t1 - t0) * (double)s / (double)samples;
            const double position = prv_hermite_position(points + i, 2U, t);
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

/* 前端只存待发通知，尾端的待确认停止不会参与移动。 */
static void prv_remove_event(uint8_t index) {
    --s_stand.event_count;
    if (index < s_stand.event_count) {
        memmove(&s_stand.slots[index], &s_stand.slots[index + 1U],
                (s_stand.event_count - index) * sizeof(stand_slot_t));
    }
}

/* 每个活动组和未完上传各占一个未来终态。只允许挤出可重建的主动详情。 */
static bool prv_room(uint8_t needed) {
    unsigned used = s_stand.event_count + s_stand.stop_count + needed;
    if (s_stand.upload.header.id != 0U) {
        ++used;
    }
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        if (s_stand.groups[i].request.id && !s_stand.groups[i].detached) {
            ++used;
        }
    }
    for (uint8_t i = s_stand.event_count; (i > 0U) && (used > STAND_EVENTS); --i) {
        const stand_event_t* event = &s_stand.slots[i - 1U].event;
        if (event->detail && !event->request.id) {
            prv_axis(event->request.mask)->signature = UINT32_MAX;
            prv_remove_event(i - 1U);
            --used;
        }
    }
    return used <= STAND_EVENTS;
}

/* 已预留的结果只能用自己的名额。其他回放和查询不能耗尽停止名额。 */
static bool prv_queue(stand_event_t event, bool reserved) {
    if (!s_stand.subscribed) {
        return false;
    }
    /* 主动推送不能为了自身入队反复淘汰其他轴的详情。 */
    if (!event.request.id && event.detail && (s_stand.event_count + s_stand.stop_count >= STAND_PUSH_LIMIT)) {
        return false;
    }
    if (!reserved && !prv_room(1U + STAND_CONTROL_RESERVE)) {
        return false;
    }
    uint8_t index = s_stand.event_count;
    if (index + s_stand.stop_count >= STAND_EVENTS) {
        return false;
    }
    while (!event.detail && index && s_stand.slots[index - 1U].event.detail) {
        s_stand.slots[index] = s_stand.slots[index - 1U];
        --index;
    }
    s_stand.slots[index].event = event;
    ++s_stand.event_count;
    return true;
}

/* 有界通知池极端拥塞时保留可查询历史，按指数间隔报告丢失。 */
static void prv_note_drop(uint32_t id) {
    ++s_stand.dropped;
    if ((s_stand.dropped & (s_stand.dropped - 1U)) == 0U) {
        APP_LOGD(TAG, "notification capacity exhausted id=%lu total=%lu",
                 (unsigned long)id, (unsigned long)s_stand.dropped);
    }
}

/* 终态按结束顺序入历史，查询和回放不会挤掉旧记录。 */
static void prv_result(stand_event_t event) {
    const stand_header_t* request = &event.request;
    if ((request->sid == s_stand.sid) && (s_stand.sid != 0U) && (request->command != STAND_QUERY)) {
        s_stand.history[s_stand.history_next] = event;
        s_stand.history_next = (s_stand.history_next + 1U) % STAND_HISTORY;
    }
    /* 活动运动和已登记的停止先前已留位置。其他结果不得占用未来终态。 */
    const bool motion = (request->command == STAND_MOVE) && (event.phase != STAND_REJECTED);
    const bool control = ((request->command == STAND_STOP) || (request->command == STAND_SESSION)) &&
                         (event.phase != STAND_REJECTED);
    /* 拒绝和回放不能占用最后一个紧急请求位置。 */
    const bool urgent = (request->command == STAND_STOP) || (request->command == STAND_SESSION);
    const uint8_t needed = urgent ? 1U : 2U;
    if ((!motion && !control && !prv_room(needed)) || !prv_queue(event, true)) {
        prv_note_drop(request->id);
    }
}

/* 字段、资源或轴状态不满足时只返回一条拒绝。 */
static void prv_reject(stand_header_t request, uint8_t reason, uint8_t cause) {
    prv_result((stand_event_t){ .request = request, .phase = STAND_REJECTED, .reason = reason, .cause = cause });
}

/* 查询及主动变化通知只排队短标记，不在热路径分配完整包。 */
static bool prv_detail(stand_header_t request, uint8_t kind) {
    if (kind == 1U) {
        request.mask = STAND_MASK_ALL;
    }
    return prv_queue((stand_event_t){ .request = request, .detail = kind }, false);
}

/* 已终止的请求不能再收到排队中的受理回放。 */
static void prv_drop_accepted(stand_header_t request) {
    for (uint8_t i = s_stand.event_count; i > 0U; --i) {
        const stand_event_t* event = &s_stand.slots[i - 1U].event;
        if ((event->phase == STAND_ACCEPTED) && (event->request.id == request.id) &&
            (event->request.sid == request.sid)) {
            prv_remove_event(i - 1U);
        }
    }
}

/* 仅匹配本次订阅的活动组。 */
static stand_group_t* prv_group(uint32_t id) {
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_group_t* group = &s_stand.groups[i];
        if ((group->request.id == id) && (group->request.sid == s_stand.sid) && !group->detached) {
            return group;
        }
    }
    return NULL;
}

/* 返回 OK 表示已排队，BUSY 表示该请求暂时没有可回放的 D0。 */
static uint8_t prv_replay(uint32_t id) {
    if (id == 0U) {
        return STAND_NO_RECORD;
    }
    const stand_group_t* group = prv_group(id);
    if (group != NULL) {
        if (!group->acknowledged) {
            return STAND_BUSY;
        }
        const stand_event_t accepted = { .request = group->request, .phase = STAND_ACCEPTED };
        return prv_queue(accepted, false) ? STAND_OK : STAND_BUSY;
    }
    if (s_stand.upload.header.id == id) {
        return STAND_BUSY;
    }
    for (uint8_t i = STAND_EVENTS - s_stand.stop_count; i < STAND_EVENTS; ++i) {
        if (s_stand.slots[i].stop.request.id == id) {
            return STAND_BUSY;
        }
    }
    for (uint8_t i = 0; i < STAND_HISTORY; ++i) {
        const stand_event_t* event = &s_stand.history[i];
        if ((event->request.id == id) && (event->request.sid == s_stand.sid)) {
            return prv_queue(*event, false) ? STAND_OK : STAND_BUSY;
        }
    }
    return STAND_NO_RECORD;
}

/* 发现电机故障、反馈过期或零点失效时保留触发轴。 */
static uint8_t prv_axis_error(const stand_axis_t* axis) {
    const stand_snapshot_t* fb = &axis->feedback;
    if (fb->aligning || !axis->zero) {
        return STAND_ZERO_CHANGED;
    }
    if (fb->fault) {
        return fb->fault;
    }
    return fb->valid ? STAND_OK : STAND_FEEDBACK;
}

/* 组内任一后端故障覆盖主动中止原因，其他组不受影响。 */
static void prv_check_faults(stand_group_t* group) {
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* axis = &s_stand.axes[i];
        if (axis->owner != group) {
            continue;
        }
        uint8_t error = prv_axis_error(axis);
        if (!error && ((group->state == STAND_RUNNING) || (group->state == STAND_SETTLING))) {
            const stand_snapshot_t* fb = &axis->feedback;
            if (!fb->running || !(group->mode == STAND_VELOCITY ? fb->velocity : fb->position)) {
                error = STAND_DRIVE;
            }
        }
        /* 停机期间新发现的硬件故障也必须优先于会话、准备或运动超时。 */
        const bool hardware = (group->reason >= STAND_DRIVE && group->reason <= STAND_OVERCURRENT) ||
                              (group->reason == STAND_ZERO_CHANGED);
        if (error && !hardware) {
            group->phase = STAND_FAILED;
            group->reason = error;
            group->cause = axis->bit;
        } else if (error && (group->reason == error)) {
            group->cause |= axis->bit;
        }
    }
}

/* 按实际模式在后端结束，不以计划模式推测已切换成功。 */
static void prv_stop_axis(stand_axis_t* axis) {
    axis->holding = false;
    axis->stop_confirmed = false;
    axis->stop_token = prv_next_token();
    const foc_end_action_t action = axis->owner->phase == STAND_DONE ? FOC_END_ENDPOINT : FOC_END_MEASURED;
    if (axis->is_brushed || prv_axis_error(axis) ||
        (foc_motor_end_motion(axis->motor_id, action, axis->stop_token) != ESP_OK)) {
        prv_force_off(axis);
    }
}

/* 状态转换集中在此处。受理尚未提交时绝不能因取消而触碰电机。 */
static void prv_stop_group(stand_group_t* group, uint8_t reason, uint8_t cause) {
    if (group->state == STAND_STOPPING) {
        /* 已有显式中止或硬件故障不被覆盖，收尾期间不重置期限。 */
        const bool global = (reason == STAND_HEARTBEAT_TIMEOUT) || (reason == STAND_LINK_LOST) ||
                            (reason == STAND_RX_OVERFLOW);
        const bool local = (group->reason == STAND_AUTH_TIMEOUT) || (group->reason == STAND_INPUT_TIMEOUT);
        if (((group->phase != STAND_DONE) && !(global && local)) || (reason == STAND_OK)) {
            return;
        }
        group->phase = ((reason == STAND_STOPPED) || (reason == STAND_CLOSED)) ? STAND_CANCELLED : STAND_FAILED;
        group->reason = reason;
        group->cause = cause;
        for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
            stand_axis_t* axis = &s_stand.axes[i];
            if ((axis->owner == group) && !axis->is_brushed && (group->mode != STAND_VELOCITY)) {
                prv_stop_axis(axis);
            }
        }
        return;
    }
    if (!group->detached) {
        prv_drop_accepted(group->request);
    }
    if (!group->acknowledged) {
        if (!group->detached) {
            const uint8_t phase = reason == STAND_ACK_TIMEOUT ? STAND_FAILED : STAND_REJECTED;
            prv_result((stand_event_t){ .request = group->request, .phase = phase,
                                        .reason = reason, .cause = cause });
        }
        for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
            if (s_stand.axes[i].owner == group) {
                s_stand.axes[i].owner = NULL;
            }
        }
        memset(group, 0, sizeof(*group));
        return;
    }
    prv_check_faults(group);
    if (group->phase != STAND_FAILED) {
        const bool cancelled = (reason == STAND_STOPPED) || (reason == STAND_CLOSED);
        group->phase = reason == STAND_OK ? STAND_DONE : (cancelled ? STAND_CANCELLED : STAND_FAILED);
        group->reason = reason;
        group->cause = cause;
    }
    group->state = STAND_STOPPING;
    group->phase_us = esp_timer_get_time();
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        if (s_stand.axes[i].owner == group) {
            prv_stop_axis(&s_stand.axes[i]);
        }
    }
}

/* 旧 CLOSE 只能撤销原会话。 */
static void prv_finish_stop(stand_header_t request, uint8_t failed) {
    prv_result((stand_event_t){ .request = request, .phase = failed ? STAND_FAILED : STAND_DONE,
                                .reason = failed ? STAND_STOP_UNCONFIRMED : STAND_OK, .cause = failed });
    if ((request.command == STAND_SESSION) && s_stand.closing && (s_stand.sid == request.sid)) {
        s_stand.closing = false;
        s_stand.sid = 0U;
    }
}

/* 每轮在所有组确认之后结算独立期限。隔离轴必须收到真实关断确认。 */
static void prv_complete_stops(int64_t now_us) {
    uint8_t waiting = 0U;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* axis = &s_stand.axes[i];
        if (axis->isolated || (axis->owner && (axis->owner->state == STAND_STOPPING))) {
            waiting |= axis->bit;
        }
    }
    uint8_t index = STAND_EVENTS;
    while (index > STAND_EVENTS - s_stand.stop_count) {
        stand_stop_t* stop = &s_stand.slots[index - 1U].stop;
        stop->pending &= waiting;
        if (stop->pending && ((uint32_t)now_us - stop->received_us < (uint32_t)STAND_WAIT_US)) {
            --index;
            continue;
        }
        /* 先归还自己的位置再排结果，移来的请求仍需本轮检查。 */
        const stand_stop_t complete = *stop;
        *stop = s_stand.slots[STAND_EVENTS - s_stand.stop_count].stop;
        --s_stand.stop_count;
        prv_finish_stop(complete.request, complete.pending);
    }
}

/* 必须看到停止之后的新遥测，不能用下发前缓存的 IDLE 冒充确认。 */
static void prv_confirm_stop(stand_group_t* group, int64_t now_us) {
    uint8_t pending = 0U;
    prv_check_faults(group);
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        if (axis->owner != group) {
            continue;
        }
        const stand_snapshot_t* fb = &axis->feedback;
        /* 旧遥测即使目标完全相同也不算确认。 */
        const uint32_t age_ms = fb->published_ms - (uint32_t)(group->phase_us / 1000LL);
        const bool timely = axis->stop_confirmed || (age_ms <= STAND_WAIT_MS);
        const bool consumed = timely && (fb->consumed == axis->stop_token) &&
                              (prv_now_ms() - fb->published_ms <= STAND_SAMPLE_GAP_MS);
        const bool held = !axis->is_brushed && fb->running && fb->enabled && fb->position &&
                          fb->valid && !fb->fault && isfinite(fb->target);
        if (!consumed || !(held || (!fb->running && !fb->enabled))) {
            pending |= axis->bit;
            continue;
        }
        axis->stop_confirmed = true;
        if (held) {
            axis->holding = true;
            axis->motor_target = fb->target;
            axis->demand = axis->sign * (fb->target - axis->zero_rad) * STAND_RAD_TO_CDEG;
        }
    }
    if (pending && (now_us - group->phase_us < STAND_WAIT_US)) {
        return;
    }
    if (pending && !((group->reason >= STAND_DRIVE && group->reason <= STAND_OVERCURRENT) ||
                     (group->reason == STAND_ZERO_CHANGED))) {
        group->phase = STAND_FAILED;
        group->reason = STAND_STOP_UNCONFIRMED;
        group->cause = pending;
    }
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        if (axis->owner == group) {
            axis->owner = NULL;
            if (axis->bit & pending) {
                axis->isolated = true;
                axis->holding = false;
                axis->stop_token = prv_next_token();
                prv_force_off(axis);
            }
        }
    }
    /* 保留原组结果，故障和超时低频记录一次，便于与主机事务号对照。 */
    if (group->phase == STAND_FAILED) {
        APP_LOGD(TAG, "group failed sid=%u id=%lu reason=%u cause=%u", (unsigned)group->request.sid,
                 (unsigned long)group->request.id, (unsigned)group->reason, (unsigned)group->cause);
    }
    if (!group->detached) {
        prv_drop_accepted(group->request);
        prv_result((stand_event_t){ .request = group->request, .phase = group->phase,
                                    .reason = group->reason, .cause = group->cause });
    }
    memset(group, 0, sizeof(*group));
}

/* 上传没有取得轴所有权，取消时不计入 STOP 实际范围。 */
static void prv_abort_upload(uint8_t reason, uint8_t mask) {
    const stand_header_t request = s_stand.upload.header;
    if (request.id && (request.mask & mask)) {
        s_stand.upload.header.id = 0U;
        prv_reject(request, reason, reason == STAND_STOPPED ? request.mask & mask : 0U);
    }
}

/* 已通过写入顺序预检的 STOP 抢先撤销已启动输出。涉及租约边界时按接收时间正式裁决。 */
void stand_motion_preempt(const stand_frame_t* stop, int64_t received_us) {
    const stand_header_t request = stop->header;
    if (!s_stand.sid || s_stand.closing || (request.sid != s_stand.sid) ||
        (request.id <= s_stand.last_id) || (received_us - s_stand.heartbeat_us >= STAND_LEASE_US)) {
        return;
    }
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_group_t* group = &s_stand.groups[i];
        const uint8_t cause = group->request.mask & request.mask;
        if (cause && group->acknowledged && (group->request.sid == request.sid) && !group->detached &&
            (!group->input_us || (received_us - group->input_us < STAND_LEASE_US))) {
            const bool stopping = group->state == STAND_STOPPING;
            prv_stop_group(group, STAND_STOPPED, cause);
            if (!stopping) {
                group->phase_us = received_us;
            }
        }
    }
}

/* 同拍先撤销命中组，再等待各自后端退出。停止票据耗尽也不能阻止停机。 */
static void prv_stop_request(stand_header_t request, int64_t received_us) {
    const bool close = request.command == STAND_SESSION;
    const uint8_t mask = close ? STAND_MASK_ALL : request.mask;
    const uint8_t reason = close ? STAND_CLOSED : STAND_STOPPED;
    uint8_t affected = 0U;
    uint8_t isolated = 0U;
    prv_abort_upload(reason, mask);
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        /* 先前停止超时的轴仍在关断，不能在再次全停时把它当作已确认空闲。 */
        if (s_stand.axes[i].isolated) {
            isolated |= s_stand.axes[i].bit & mask;
        }
        stand_group_t* group = &s_stand.groups[i];
        const uint8_t match = group->request.mask & mask;
        if (match) {
            if (group->acknowledged) {
                affected |= group->request.mask;
            }
            const bool stopping = group->state == STAND_STOPPING;
            prv_stop_group(group, reason, close ? 0U : match);
            if (!stopping && (group->state == STAND_STOPPING)) {
                group->phase_us = received_us;
            }
        }
    }
    /* 实际撤销始终先行。过载不伪造后端超时。 */
    const uint8_t pending = affected | isolated;
    if (!prv_room(1U)) {
        prv_reject(request, STAND_BUSY, 0U);
        if (close) {
            s_stand.sid = 0U;
        }
        return;
    }
    if (close) {
        s_stand.closing = true;
    } else {
        request.mask = pending;
    }
    if (!pending) {
        prv_finish_stop(request, 0U);
        return;
    }
    ++s_stand.stop_count;
    s_stand.slots[STAND_EVENTS - s_stand.stop_count].stop =
        (stand_stop_t){ .request = request, .pending = pending, .received_us = (uint32_t)received_us };
}

/* 全局失效先撤销控制权限，仍在停止中的组保留原所有权直到确认。 */
static void prv_invalidate(uint8_t reason) {
    prv_abort_upload(reason, STAND_MASK_ALL);
    s_stand.sid = 0U;
    s_stand.closing = false;
    s_stand.beat = 0U;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_group_t* group = &s_stand.groups[i];
        if (group->request.id) {
            group->input_us = 0;
            group->sample = 0U;
            group->batch_token = 0U;
            prv_stop_group(group, reason, 0U);
        }
    }
}

/* 先判断接收当时是否已到期，再决定能否续期，迟到帧不能复活会话。 */
static void prv_expire(int64_t now_us) {
    if (!s_stand.sid || s_stand.closing) {
        return;
    }
    if (now_us - s_stand.heartbeat_us >= STAND_LEASE_US) {
        prv_invalidate(STAND_HEARTBEAT_TIMEOUT);
        return;
    }
    if (s_stand.upload.header.id && (now_us - s_stand.fragment_us >= STAND_WAIT_US)) {
        prv_abort_upload(STAND_FRAG_TIMEOUT, STAND_MASK_ALL);
    }
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_group_t* group = &s_stand.groups[i];
        if (!group->request.id || (group->state == STAND_STOPPING)) {
            continue;
        }
        if (!group->acknowledged && (now_us - group->phase_us >= STAND_WAIT_US)) {
            prv_stop_group(group, STAND_ACK_TIMEOUT, 0U);
        } else if (group->input_us && (now_us - group->input_us >= STAND_LEASE_US)) {
            prv_stop_group(group, group->mode == STAND_TRACK ? STAND_INPUT_TIMEOUT : STAND_AUTH_TIMEOUT, 0U);
        }
    }
}

/* 心跳只对列出的持续调速组续期。定时速度、位置和跟踪均不从列表续期。 */
static void prv_beat(const stand_frame_t* frame, int64_t received_us) {
    if (frame->header.id <= s_stand.beat) {
        return;
    }
    s_stand.beat = frame->header.id;
    s_stand.heartbeat_us = received_us;
    for (size_t i = 0; i < frame->size; i += 4U) {
        stand_group_t* group = prv_group(stand_read_u32(frame->body + i));
        if (group && (group->state == STAND_RUNNING) && (group->mode == STAND_VELOCITY) &&
            !group->duration_ms) {
            group->input_us = received_us;
        }
    }
}

/* 先校验全部速度，避免部分轴被同一份无效样本更新。 */
static uint8_t prv_bad_speeds(const stand_frame_t* frame) {
    const uint8_t* data = frame->body + 5U;
    uint8_t invalid = 0U;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* axis = &s_stand.axes[i];
        if (frame->header.mask & axis->bit) {
            const int32_t rpm = stand_read_i16(data);
            if (!rpm || (rpm > axis->limit) || (rpm < -(int32_t)axis->limit)) {
                invalid |= axis->bit;
            }
            data += 2U;
        }
    }
    return invalid;
}

/* 用旧偏差积分到新样本边界。多份样本到达同一拍时不丢失分段时间。 */
static void prv_integrate_track(stand_group_t* group, int64_t until_us) {
    if ((group->state != STAND_RUNNING) || (until_us <= group->previous_us)) {
        return;
    }
    const double seconds = (double)(until_us - group->previous_us) / 1000000.0;
    group->previous_us = until_us;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        const double offset = axis->input;
        if ((axis->owner != group) || !group->sample || (fabs(offset) <= 700.0)) {
            continue;
        }
        const double cap = fmin(3800.0, axis->limit * 600.0);
        /* 跟踪偏差方向独立于电机坐标映射，pitch 取反后仍保持 offY>0 抬头。 */
        const double speed = fmax(-cap, fmin(cap, axis->track_sign * 2.5 * offset));
        axis->track_cdeg += speed * seconds;
    }
}

/* 样本只在完整校验通过后替换，未确认的后端批次不被覆盖。 */
static void prv_update(const stand_frame_t* frame, int64_t received_us) {
    stand_group_t* group = prv_group(frame->header.id);
    const uint32_t number = stand_read_u32(frame->body + 1U);
    const bool speed = frame->body[0] == STAND_VELOCITY;
    if (!group || !group->acknowledged || (group->state == STAND_STOPPING) ||
        (group->request.mask != frame->header.mask) || (group->mode != frame->body[0]) ||
        (number <= group->sample) || (speed && prv_bad_speeds(frame))) {
        return;
    }
    if (!speed) {
        prv_integrate_track(group, received_us);
    }
    const uint8_t* data = frame->body + 5U;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        if (axis->owner == group) {
            axis->input = speed ? stand_read_i16(data) : stand_read_i32(data);
            data += speed ? 2U : 4U;
        }
    }
    group->sample = number;
    if (!speed) {
        group->input_us = received_us;
    }
}

/* 每条切线只在入组时饱和一次。 */
static int32_t prv_tangent(const uint8_t* bytes, int32_t limit) {
    const int32_t value = stand_read_i32(bytes);
    return value > limit ? limit : (value < -limit ? -limit : value);
}

/* 解交错共享关键帧，0 号点由受理时的实测角生成。 */
static void prv_points(stand_axis_t* axis, uint8_t order) {
    const stand_upload_t* upload = &s_stand.upload;
    const size_t width = 4U + 12U * stand_axis_count(upload->header.mask);
    const int32_t limit = (int32_t)axis->limit * 600;
    axis->count = upload->data[0] + 1U;
    for (uint8_t i = 1; i < axis->count; ++i) {
        const uint8_t* point = upload->data + 1U + (i - 1U) * width;
        const uint8_t* data = point + 4U + order * 12U;
        axis->points[i] = (stand_keyframe_t){
            .delta_ms = stand_read_u32(point), .position_cdeg = stand_read_i32(data),
            .tangent_in = prv_tangent(data + 4U, limit), .tangent_out = prv_tangent(data + 8U, limit),
        };
    }
}

/* 暂存到未占用轴的点表。全部轴通过后才绑定所有权，不改旧保持目标。 */
static bool prv_plan_axis(stand_axis_t* axis, const stand_frame_t* frame, uint8_t order) {
    const uint8_t* body = frame->body;
    axis->input = 0;
    axis->stable = false;
    axis->configured = false;
    if (body[0] == STAND_VELOCITY) {
        axis->input = stand_read_i16(body + 5U + order * 2U);
    } else if (body[0] <= STAND_TRAJECTORY) {
        const double initial = prv_measured(axis);
        axis->points[0] = (stand_keyframe_t){ .position_cdeg = (int32_t)round(initial) };
        if (body[0] == STAND_POSITION) {
            const double target = stand_read_i32(body + 6U + order * 4U) + (body[1] ? initial : 0.0);
            if (!prv_representable(target)) {
                return false;
            }
            axis->count = 2U;
            axis->points[1] = (stand_keyframe_t){ .delta_ms = stand_read_u32(body + 2U),
                                                  .position_cdeg = (int32_t)round(target) };
        } else {
            prv_points(axis, order);
        }
    }
    return true;
}

/* 整组准入，冲突优先于就绪检查，先给出全部重叠位。 */
static void prv_accept(const stand_frame_t* frame) {
    const stand_header_t request = frame->header;
    stand_group_t* group = NULL;
    uint8_t busy = 0U;
    uint8_t unavailable = 0U;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* axis = &s_stand.axes[i];
        if (!s_stand.groups[i].request.id) {
            group = &s_stand.groups[i];
        }
        if (request.mask & axis->bit) {
            if (axis->owner || (axis->feedback.running && !axis->holding)) {
                busy |= axis->bit;
            } else if (!prv_ready(axis)) {
                unavailable |= axis->bit;
            }
        }
    }
    if (busy || !group || !prv_room(2U + STAND_CONTROL_RESERVE)) {
        prv_reject(request, STAND_BUSY, busy);
        return;
    }
    if (unavailable) {
        prv_reject(request, STAND_NOT_READY, unavailable);
        return;
    }
    const uint8_t mode = frame->body[0];
    uint8_t invalid = mode == STAND_VELOCITY ? prv_bad_speeds(frame) : 0U;
    uint8_t order = 0U;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        if ((request.mask & axis->bit) && !prv_plan_axis(axis, frame, order++)) {
            invalid |= axis->bit;
        }
    }
    if (invalid) {
        prv_reject(request, STAND_RANGE, invalid);
        return;
    }
    *group = (stand_group_t){ .request = request, .mode = mode, .state = STAND_PREPARING,
                              .phase_us = esp_timer_get_time() };
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        if (request.mask & axis->bit) {
            axis->owner = group;
            if (mode <= STAND_TRAJECTORY) {
                group->duration_ms = axis->points[axis->count - 1U].delta_ms;
            } else if (mode == STAND_VELOCITY) {
                group->duration_ms = stand_read_u32(frame->body + 1U);
            }
        }
    }
    /* 预留受理和终态后才绑定运动。若订阅已撤销，禁止进入准备。 */
    if (!prv_queue((stand_event_t){ .request = request, .phase = STAND_ACCEPTED }, true)) {
        prv_stop_group(group, STAND_ACK_TIMEOUT, 0U);
    }
}

/* 完成最后一片才允许进行运动准入。其他上传不能挤掉正在等待的原编号。 */
static void prv_fragment(const stand_frame_t* frame, int64_t received_us) {
    stand_upload_t* upload = &s_stand.upload;
    if (!upload->header.id && !prv_room(1U + STAND_CONTROL_RESERVE)) {
        prv_reject(frame->header, STAND_BUSY, 0U);
        return;
    }
    if (upload->header.id && (upload->header.id != frame->header.id)) {
        prv_reject(frame->header, STAND_BUSY, 0U);
        return;
    }
    if (!stand_upload_append(upload, frame)) {
        const stand_header_t request = upload->header.id ? upload->header : frame->header;
        upload->header.id = 0U;
        prv_reject(request, STAND_FRAGMENT, 0U);
        return;
    }
    s_stand.fragment_us = received_us;
    if (upload->filled == upload->total) {
        if (stand_upload_valid(upload)) {
            prv_accept(frame);
        } else {
            /* 片本身合法，重组后的点表或时间顺序有误属于正文格式错误。 */
            prv_reject(upload->header, STAND_FORMAT, 0U);
        }
        upload->header.id = 0U;
    }
}

/* 按轴校验并下发恢复动作：FOC 重新探测对齐，M3 清除可恢复故障。 */
static void prv_recover(const stand_frame_t* frame) {
    const stand_header_t request = frame->header;
    uint8_t busy = 0U;
    uint8_t unavailable = 0U;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* axis = &s_stand.axes[i];
        if (!(request.mask & axis->bit)) {
            continue;
        }
        const stand_snapshot_t* fb = &axis->feedback;
        if (axis->owner || axis->isolated || fb->aligning || (fb->running && !axis->holding)) {
            busy |= axis->bit;
        } else if (!prv_ready(axis) && axis->is_brushed &&
                   ((fb->fault == 0U) || (fb->fault == STAND_FEEDBACK))) {
            /* 有刷轴没有对齐步骤，仅故障码可由 STOP 清除；反馈无效时清状态也无法恢复。 */
            unavailable |= axis->bit;
        }
    }
    /* 冲突或容量不足优先，整笔请求不触发任何轴。 */
    if (busy || !prv_room(2U + STAND_CONTROL_RESERVE)) {
        prv_reject(request, STAND_BUSY, busy);
        return;
    }
    if (unavailable) {
        prv_reject(request, STAND_NOT_READY, unavailable);
        return;
    }
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        if (!(request.mask & axis->bit) || prv_ready(axis)) {
            continue;
        }
        axis->holding = false;
        if (axis->is_brushed) {
            /* 与串口 M3 STOP 共用路径，电流回落后才允许清故障。 */
            brushed_motor_stop();
        } else {
            /* 立即作废旧零点，对齐成功后由采样任务重新捕获。 */
            axis->zero = false;
            foc_motor_request_align(axis->motor_id);
        }
    }
    APP_LOGI(TAG, "recover requested id=%lu mask=%u", (unsigned long)request.id, (unsigned)request.mask);
    prv_result((stand_event_t){ .request = request, .phase = STAND_DONE });
}

/* 写配置只影响单轴。后端成功后重新读取实际值用于 D2。 */
static void prv_configure(const stand_frame_t* frame) {
    const stand_header_t request = frame->header;
    stand_axis_t* axis = prv_axis(request.mask);
    /* 成功时需要容纳 D0 和 D2，队列拥塞时不得悄悄写参数。 */
    if (!prv_room(2U + STAND_CONTROL_RESERVE)) {
        prv_reject(request, STAND_BUSY, 0U);
        return;
    }
    if (frame->body[0] == 2U) {
        const uint16_t rpm = stand_read_u16(frame->body + 1U);
        if (!rpm || (rpm > (axis->is_brushed ? 21U : 3000U))) {
            prv_reject(request, STAND_RANGE, axis->bit);
            return;
        }
        if (!prv_ready(axis)) {
            prv_reject(request, axis->owner ? STAND_BUSY : STAND_NOT_READY, axis->bit);
            return;
        }
        esp_err_t result;
        if (axis->is_brushed) {
            result = brushed_motor_set_velocity_limit_rpm(rpm);
        } else {
            foc_params_t params = {0};
            foc_motor_get_params(axis->motor_id, &params);
            result = foc_motor_set_limits(axis->motor_id, params.voltage_limit_v, rpm);
        }
        if (result != ESP_OK) {
            prv_reject(request, STAND_DRIVE, axis->bit);
            return;
        }
        axis->limit = prv_limit(axis);
    }
    prv_result((stand_event_t){ .request = request, .phase = STAND_DONE });
    if (!prv_detail(request, 2U)) {
        prv_note_drop(request.id);
    }
}

/* OPEN 在同次订阅中不复用 sid。接收编号在 CLOSE 后继续递增。 */
static void prv_open(stand_header_t request, int64_t received_us) {
    /* 断订阅的组也要等后端确认或超时隔离，避免旧收尾跨入新会话。 */
    bool draining = s_stand.stop_count != 0U;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        draining = draining || (s_stand.groups[i].request.id != 0U);
    }
    if (s_stand.sid || draining || (s_stand.issued == UINT16_MAX) || !prv_room(2U + STAND_CONTROL_RESERVE)) {
        prv_reject(request, STAND_BUSY, 0U);
        return;
    }
    memset(s_stand.history, 0, sizeof(s_stand.history));
    s_stand.history_next = 0U;
    s_stand.open_id = request.id;
    s_stand.sid = ++s_stand.issued;
    s_stand.heartbeat_us = received_us;
    s_stand.beat = 0U;
    request.sid = s_stand.sid;
    prv_result((stand_event_t){ .request = request, .phase = STAND_DONE });
    if (!prv_detail(request, 1U)) {
        prv_note_drop(request.id);
    }
    APP_LOGD(TAG, "session opened sid=%u id=%lu", (unsigned)request.sid, (unsigned long)request.id);
}

/* 同一编号只允许继续在途轨迹或回放原结果。错误会话的回放不能泄漏当前 sid。 */
static bool prv_register(const stand_frame_t* frame, bool open) {
    const stand_header_t request = frame->header;
    if (request.id > s_stand.last_id) {
        s_stand.last_id = request.id;
        return true;
    }
    if (open && (request.id == s_stand.open_id) && s_stand.sid && !s_stand.closing) {
        stand_header_t original = request;
        original.sid = s_stand.sid;
        original.mask = 0U;
        if (!prv_queue((stand_event_t){ .request = original, .phase = STAND_DONE }, false)) {
            prv_note_drop(original.id);
        }
        return false;
    }
    /* 非本会话不得回放活动结果。无会话全停只在当前订阅内按原号去重。 */
    if ((request.sid == s_stand.sid) && s_stand.sid) {
        if ((request.command == STAND_MOVE) && (request.id == s_stand.upload.header.id)) {
            return true;
        }
        /* 已回放或暂时无法回放的请求都不能再拒绝，只有查无记录的旧号才返回 STALE_ID。 */
        if (prv_replay(request.id) != STAND_NO_RECORD) {
            return false;
        }
    }
    if (!prv_queue((stand_event_t){ .request = request, .phase = STAND_REJECTED,
                                    .reason = STAND_STALE_ID }, false)) {
        prv_note_drop(request.id);
    }
    return false;
}

/* 预扫描和正式登记共用会话边界，错误会话绝不贡献事务号。 */
bool stand_motion_owns_transaction(const stand_frame_t* frame) {
    if (!frame || !s_stand.subscribed || !frame->header.id) {
        return false;
    }
    const stand_header_t request = frame->header;
    if ((request.command == STAND_HEARTBEAT) || (request.command == STAND_UPDATE)) {
        return false;
    }
    if ((request.command == STAND_SESSION) && frame->size && frame->body && (frame->body[0] == 1U)) {
        return request.sid == 0U;
    }
    if (!s_stand.sid) {
        return !request.sid && (request.command == STAND_STOP) && (request.mask == STAND_MASK_ALL);
    }
    return (request.sid == s_stand.sid) && !s_stand.closing;
}

/* 一包只走一个入口。心跳和更新不参与事务编号，也不产生拒绝通知。 */
void stand_motion_handle_frame(const stand_frame_t* frame, int64_t received_us) {
    const stand_header_t request = frame->header;
    const uint8_t command = request.command;
    if (!s_stand.subscribed || (command < STAND_SESSION) || (command > STAND_RECOVER)) {
        return;
    }
    prv_expire(received_us);
    const uint8_t reason = stand_frame_validate(frame);
    const bool active = s_stand.sid && (request.sid == s_stand.sid) && !s_stand.closing;
    if ((command == STAND_HEARTBEAT) || (command == STAND_UPDATE)) {
        if (active && !reason) {
            if (command == STAND_HEARTBEAT) {
                prv_beat(frame, received_us);
            } else {
                prv_update(frame, received_us);
            }
        }
        return;
    }
    const uint8_t op = frame->size ? frame->body[0] : 0U;
    const bool open = (command == STAND_SESSION) && (op == 1U);
    if (!request.id) {
        prv_reject(request, STAND_FORMAT, 0U);
        return;
    }
    if (!stand_motion_owns_transaction(frame)) {
        /* 只回显来包 sid，不触碰历史、上传或正在生效的会话。 */
        if (!prv_queue((stand_event_t){ .request = request, .phase = STAND_REJECTED,
                                       .reason = STAND_BAD_SESSION }, false)) {
            prv_note_drop(request.id);
        }
        return;
    }
    if (!prv_register(frame, open && !reason)) {
        return;
    }
    if ((command == STAND_MOVE) && (request.id == s_stand.upload.header.id) && request.id &&
        (reason || (op != STAND_TRAJECTORY) || !active)) {
        prv_abort_upload(STAND_FRAGMENT, STAND_MASK_ALL);
    } else if (reason) {
        prv_reject(request, reason, reason == STAND_UNSUPPORTED ? request.mask & 4U : 0U);
    } else if (open) {
        prv_open(request, received_us);
    } else if ((command == STAND_SESSION) || (command == STAND_STOP)) {
        prv_stop_request(request, received_us);
    } else if (!s_stand.beat && ((command == STAND_MOVE) || ((command == STAND_LIMIT) && (op == 2U)) ||
                                 (command == STAND_RECOVER))) {
        prv_reject(request, STAND_BAD_SESSION, 0U);
    } else if ((command == STAND_MOVE) && (op == STAND_TRAJECTORY)) {
        prv_fragment(frame, received_us);
    } else if (command == STAND_MOVE) {
        prv_accept(frame);
    } else if (command == STAND_LIMIT) {
        prv_configure(frame);
    } else if (command == STAND_RECOVER) {
        prv_recover(frame);
    } else if (op == 3U) {
        const uint8_t result = prv_replay(stand_read_u32(frame->body + 1U));
        if (result != STAND_OK) {
            prv_reject(request, result, 0U);
        }
    } else if (!prv_detail(request, op)) {
        prv_reject(request, STAND_BUSY, 0U);
    }
}

/* 模式切换时 FOC 必须先回到空闲。准备目标始终为零速或当前位置。 */
static esp_err_t prv_prepare_axis(stand_axis_t* axis) {
    const stand_snapshot_t* fb = &axis->feedback;
    const bool speed = axis->owner->mode == STAND_VELOCITY;
    if (fb->running && !(speed ? fb->velocity : fb->position)) {
        prv_disable(axis);
        return ESP_OK;
    }
    axis->holding = false;
    axis->demand = speed ? 0.0 : prv_measured(axis);
    axis->motor_target = speed ? 0.0 : fb->angle_rad;
    esp_err_t result;
    if (axis->is_brushed) {
        result = brushed_motor_set_mode(speed ? BRUSHED_MODE_VELOCITY : BRUSHED_MODE_POSITION,
                                        axis->motor_target);
    } else {
        result = foc_motor_set_mode(axis->motor_id, speed ? FOC_MODE_VELOCITY : FOC_MODE_POSITION,
                                    axis->motor_target);
    }
    if ((result == ESP_OK) && !fb->running) {
        result = prv_axis_enable(axis);
    }
    axis->configured = result == ESP_OK;
    return result;
}

/* 先检查整组准备结果，全部后端实际消费后才建立唯一的起点。 */
static bool prv_prepare(stand_group_t* group, int64_t now_us) {
    uint8_t pending = 0U;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        if (axis->owner != group) {
            continue;
        }
        const stand_snapshot_t* fb = &axis->feedback;
        const bool mode = group->mode == STAND_VELOCITY ? fb->velocity : fb->position;
        if (axis->configured && fb->running && mode && (fabs(fb->target - axis->motor_target) < 1.0e-8)) {
            continue;
        }
        pending |= axis->bit;
        if (!axis->configured && (now_us - group->phase_us < STAND_WAIT_US) &&
            (prv_prepare_axis(axis) != ESP_OK)) {
            prv_stop_group(group, STAND_DRIVE, axis->bit);
            return false;
        }
    }
    if (now_us - group->phase_us >= STAND_WAIT_US) {
        prv_stop_group(group, STAND_PREP_TIMEOUT, pending);
        return false;
    }
    if (pending) {
        return false;
    }
    group->state = STAND_RUNNING;
    group->start_us = now_us;
    group->previous_us = now_us;
    if (!group->input_us && !group->duration_ms) {
        group->input_us = now_us;
    }
    return true;
}

/* 一个目标批次可以跨越多个 stand 周期，不阻塞抢停、超时或其他组。 */
static bool prv_batch_consumed(stand_group_t* group) {
    if (!group->batch_token) {
        return true;
    }
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* axis = &s_stand.axes[i];
        if ((axis->owner == group) && (axis->feedback.consumed != group->batch_token)) {
            return false;
        }
    }
    group->applied = group->submitted;
    group->batch_token = 0U;
    return true;
}

/* 全组共享 now_us。目标越界或后端拒绝时立即走整组停止路径。 */
static bool prv_apply_axis(stand_axis_t* axis, int64_t now_us, bool endpoint) {
    const stand_group_t* group = axis->owner;
    if (group->mode == STAND_VELOCITY) {
        axis->demand = axis->input;
        axis->motor_target = axis->sign * axis->demand;
        return prv_axis_update_target(axis, axis->motor_target) == ESP_OK;
    }
    if (group->mode == STAND_TRACK) {
        axis->demand = axis->track_cdeg;
    } else {
        const double elapsed_ms = (double)(now_us - group->start_us) / 1000.0;
        axis->demand = endpoint ? axis->points[axis->count - 1U].position_cdeg :
                       prv_hermite_position(axis->points, axis->count, elapsed_ms);
    }
    if (!prv_representable(axis->demand)) {
        return false;
    }
    axis->motor_target = axis->zero_rad + axis->sign * axis->demand * STAND_CDEG_TO_RAD;
    if (endpoint && axis->is_brushed) {
        return brushed_motor_set_precision_target(axis->motor_target) == ESP_OK;
    }
    return prv_axis_update_target(axis, axis->motor_target) == ESP_OK;
}

/* 取各轴稳定区间的交集。只有不同采样时间才能延长区间，滑行时 M3 才可能通过。 */
static void prv_settle(stand_group_t* group, int64_t now_us) {
    const uint32_t now_ms = prv_now_ms();
    uint32_t shortest = UINT32_MAX;
    uint32_t oldest = 0U;
    uint8_t late = 0U;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        if (axis->owner != group) {
            continue;
        }
        const stand_snapshot_t* fb = &axis->feedback;
        const bool applied = fabs(fb->target - axis->motor_target) < 1.0e-8;
        if (!applied || (axis->is_brushed && fb->enabled) ||
            (fabs(prv_measured(axis) - axis->demand) > BRUSHED_PRECISION_TOLERANCE_CDEG)) {
            axis->stable = false;
            late |= axis->bit;
            continue;
        }
        if (!axis->stable || (fb->sample_ms - axis->last_sample_ms > STAND_SAMPLE_GAP_MS)) {
            axis->stable_ms = fb->sample_ms;
            axis->stable = true;
        }
        axis->last_sample_ms = fb->sample_ms;
        const uint32_t span = now_ms - axis->stable_ms;
        const uint32_t age = now_ms - fb->sample_ms;
        shortest = span < shortest ? span : shortest;
        oldest = age > oldest ? age : oldest;
        if (fb->sample_ms - axis->stable_ms < STAND_SETTLE_MS) {
            late |= axis->bit;
        }
    }
    const int64_t deadline_ms = (int64_t)group->estimate_ms + STAND_TAIL_MS;
    if (now_us - group->start_us >= deadline_ms * 1000LL) {
        prv_stop_group(group, STAND_MOVE_TIMEOUT, late);
    } else if (!late && (shortest >= oldest + STAND_SETTLE_MS)) {
        prv_stop_group(group, STAND_OK, 0U);
    }
}

/* 单组一次推进。调速只在起点和新样本时提交，定时到期绝不延长。 */
static void prv_advance(stand_group_t* group, int64_t now_us) {
    if (group->state == STAND_STOPPING) {
        prv_confirm_stop(group, now_us);
        return;
    }
    if (group->detached || !s_stand.sid || s_stand.closing || (group->request.sid != s_stand.sid)) {
        prv_stop_group(group, STAND_LINK_LOST, 0U);
        return;
    }
    if (!group->acknowledged) {
        return;
    }
    prv_check_faults(group);
    if (group->phase == STAND_FAILED) {
        prv_stop_group(group, group->reason, group->cause);
        return;
    }
    const bool first = group->state == STAND_PREPARING;
    if (first && !prv_prepare(group, now_us)) {
        return;
    }
    if (group->state == STAND_SETTLING) {
        prv_settle(group, now_us);
        return;
    }
    const bool endpoint = group->duration_ms && (now_us - group->start_us >= group->duration_ms * 1000LL);
    if (group->mode == STAND_VELOCITY) {
        if (endpoint) {
            prv_stop_group(group, STAND_OK, 0U);
            return;
        }
    }
    if (group->mode == STAND_TRACK) {
        if (first) {
            for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
                stand_axis_t* axis = &s_stand.axes[i];
                if (axis->owner == group) {
                    axis->track_cdeg = prv_measured(axis);
                }
            }
        }
        prv_integrate_track(group, now_us);
    }
    if (!prv_batch_consumed(group)) {
        return;
    }
    if ((group->mode == STAND_VELOCITY) && !first && (group->sample == group->applied)) {
        return;
    }
    if (group->sample != group->applied) {
        group->submitted = group->sample;
        group->batch_token = prv_next_token();
    }
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        if ((axis->owner == group) && !prv_apply_axis(axis, now_us, endpoint)) {
            prv_stop_group(group, STAND_DRIVE, axis->bit);
            return;
        }
    }
    if (endpoint) {
        group->state = STAND_SETTLING;
    }
}

/* 活动时状态来自组，终止后区分无电保持、健康闭环保持和禁止启动的故障。 */
static uint8_t prv_state(const stand_axis_t* axis) {
    if (axis->owner != NULL) {
        return axis->owner->state;
    }
    if (axis->isolated || axis->feedback.fault || (axis->zero && !axis->feedback.valid)) {
        return STAND_FAULT;
    }
    return axis->holding ? STAND_HOLDING : STAND_IDLE;
}

/* 用离散状态的组合判断是否需要主动 D2，位置、转速与样本号不触发逐拍排队。 */
static void prv_changes(stand_axis_t* axis) {
    const stand_snapshot_t* fb = &axis->feedback;
    const uint32_t mode = axis->owner ? axis->owner->mode : 0U;
    const uint32_t signature = prv_state(axis) | (mode << 3U) | ((uint32_t)fb->enabled << 6U) |
        ((uint32_t)axis->zero << 7U) | ((uint32_t)fb->fault << 8U) | ((uint32_t)axis->limit << 16U);
    if (s_stand.sid && (signature != axis->signature) &&
        (s_stand.event_count + s_stand.stop_count < STAND_EVENTS - STAND_CONTROL_RESERVE)) {
        const stand_header_t request = { .sid = s_stand.sid, .mask = axis->bit };
        for (uint8_t i = 0; i < s_stand.event_count; ++i) {
            const stand_event_t* event = &s_stand.slots[i].event;
            if (event->detail && !event->request.id && (event->request.sid == request.sid) &&
                (event->request.mask == axis->bit)) {
                axis->signature = signature;
                return;
            }
        }
        if (prv_detail(request, 2U)) {
            axis->signature = signature;
        }
    }
}

/* 底层心跳仅续有效组和健康保持。断链后仍要确认停机与维持 FOC 保持。 */
void stand_motion_tick(int64_t now_us) {
    prv_expire(now_us);
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        if (s_stand.groups[i].request.id) {
            prv_advance(&s_stand.groups[i], now_us);
        }
    }
    prv_complete_stops(now_us);
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        const stand_group_t* group = axis->owner;
        const bool active = group && !group->detached && group->acknowledged && s_stand.sid &&
                            (group->request.sid == s_stand.sid) && !s_stand.closing &&
                            (group->state != STAND_STOPPING);
        if (axis->holding || active) {
            prv_axis_heartbeat(axis);
        }
        prv_changes(axis);
    }
}

/* 数据区对应协议 §13.1，每个 16 位能力值都按小端写入。 */
static size_t prv_caps(uint8_t* body) {
    static const uint16_t values[] = {
        STAND_BEAT_MS, STAND_LEASE_MS, STAND_LEASE_MS, STAND_WAIT_MS,
        STAND_UPLOAD_BYTES, 1U, 3000U, 1U, 21U, 1U, 3000U,
    };
    body[0] = 1U;
    body[1] = STAND_VERSION;
    body[2] = STAND_MASK_TRACK;
    body[3] = STAND_MAX_POINTS;
    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i) {
        stand_write_u16(body + 4U + i * 2U, values[i]);
    }
    return 4U + sizeof(values);
}

/* D2 的计划时间不包含末端验收和停止确认。 */
static uint32_t prv_remaining(const stand_group_t* group) {
    if (group->state == STAND_PREPARING) {
        return group->duration_ms;
    }
    if (group->state != STAND_RUNNING) {
        return 0U;
    }
    const int64_t elapsed = (esp_timer_get_time() - group->start_us) / 1000LL;
    return elapsed < group->duration_ms ? group->duration_ms - (uint32_t)elapsed : 0U;
}

/* D2 目标是当前已下发值。无效字段写零，由 flags 判断可用性。 */
static size_t prv_axis_detail(uint8_t* body, const stand_axis_t* axis) {
    const stand_group_t* group = axis->owner;
    const stand_snapshot_t* fb = &axis->feedback;
    /* 速度组准备前可能仍处于旧位置保持，不能把旧角度作为 RPM 回报。 */
    const bool held = axis->holding && (!group || (group->mode != STAND_VELOCITY));
    const bool target = held || (group && group->acknowledged && axis->configured &&
                        (group->state != STAND_STOPPING) && prv_representable(axis->demand));
    const bool timed = group && group->duration_ms;
    body[0] = 2U;
    body[1] = prv_state(axis);
    body[2] = group ? group->mode : 0U;
    body[3] = group ? group->request.mask : 0U;
    body[4] = (fb->valid ? 1U : 0U) | (fb->speed_valid ? 2U : 0U) | (target ? 4U : 0U) |
              (fb->enabled ? 8U : 0U) | (axis->zero ? 16U : 0U) | (prv_ready(axis) ? 32U : 0U) |
              (timed ? 64U : 0U);
    body[5] = axis->isolated ? STAND_STOP_UNCONFIRMED : fb->fault;
    if ((body[1] == STAND_FAULT) && !body[5]) {
        body[5] = STAND_FEEDBACK;
    }
    stand_write_u32(body + 6U, group ? group->request.id : 0U);
    stand_write_u32(body + 10U, target ? (uint32_t)(int32_t)round(axis->demand) : 0U);
    stand_write_u32(body + 14U, fb->speed_valid ? (uint32_t)(int32_t)round(axis->sign * fb->rpm * 1000.0) : 0U);
    stand_write_u16(body + 18U, axis->limit);
    stand_write_u32(body + 20U, timed ? prv_remaining(group) : 0U);
    stand_write_u32(body + 24U, group ? group->applied : 0U);
    return 28U;
}

/* 通知前再次检查受理提交期限，防止拥塞解除后旧请求突然执行。 */
size_t stand_motion_peek_event(stand_notification_t* out) {
    prv_expire(esp_timer_get_time());
    /* D2 由发送时的状态生成，旧会话不能读到新会话的轴详情。 */
    while (s_stand.event_count && s_stand.slots[0].event.detail &&
           (s_stand.slots[0].event.request.sid != s_stand.sid)) {
        prv_remove_event(0U);
    }
    if (!s_stand.event_count) {
        return 0U;
    }
    const stand_event_t* event = &s_stand.slots[0].event;
    stand_header_t header = event->request;
    uint8_t* body = out->bytes + STAND_HEAD;
    size_t length = 4U;
    if (event->detail) {
        header.command = STAND_DETAIL;
        length = event->detail == 1U ? prv_caps(body) : prv_axis_detail(body, prv_axis(header.mask));
    } else {
        header.command = STAND_RESULT;
        body[0] = event->request.command;
        body[1] = event->phase;
        body[2] = event->reason;
        body[3] = event->cause;
    }
    return stand_frame_encode(out, &header, length);
}

/* 只在第一次受理提交成功后开放准备，重复回放不重置计时。 */
void stand_motion_pop_event(void) {
    if (!s_stand.event_count) {
        return;
    }
    const stand_event_t event = s_stand.slots[0].event;
    prv_remove_event(0U);
    if (event.phase != STAND_ACCEPTED) {
        return;
    }
    stand_group_t* group = prv_group(event.request.id);
    if (!group || group->acknowledged || (group->request.sid != event.request.sid)) {
        return;
    }
    const int64_t now_us = esp_timer_get_time();
    if (now_us - group->phase_us >= STAND_WAIT_US) {
        prv_stop_group(group, STAND_ACK_TIMEOUT, 0U);
        return;
    }
    group->acknowledged = true;
    group->phase_us = now_us;
    group->estimate_ms = group->duration_ms;
    if (group->mode <= STAND_TRAJECTORY) {
        for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
            const stand_axis_t* axis = &s_stand.axes[i];
            if (axis->owner == group) {
                const uint32_t estimate = prv_estimate_ms(axis);
                if (estimate > group->estimate_ms) {
                    group->estimate_ms = estimate;
                }
            }
        }
    }
}

/* D1.id 只回显心跳，各轴 ownerId 独立，禁止用运动号冒充心跳。 */
size_t stand_motion_build_feedback(stand_notification_t* out) {
    if (!s_stand.sid) {
        return 0U;
    }
    stand_header_t header = { .command = STAND_STATE, .sid = s_stand.sid, .id = s_stand.beat };
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* axis = &s_stand.axes[i];
        uint8_t* slot = out->bytes + STAND_HEAD + i * 9U;
        if (axis->feedback.valid) {
            header.mask |= axis->bit;
        }
        stand_write_u32(slot, axis->feedback.valid ? (uint32_t)(int32_t)round(prv_measured(axis)) : 0U);
        stand_write_u32(slot + 4U, axis->owner ? axis->owner->request.id : 0U);
        slot[8] = prv_state(axis);
    }
    return stand_frame_encode(out, &header, 27U);
}

/* 订阅代次变化丢弃旧通知与历史；同订阅溢出仍保留事务高水位并尽力报告原号。 */
void stand_motion_set_link(bool subscribed, bool overflow) {
    s_stand.subscribed = subscribed;
    if (overflow) {
        /* 同次订阅只保留仍可交付的终态，旧 OPEN、详情和受理不再有效。 */
        for (uint8_t i = s_stand.event_count; i > 0U; --i) {
            const stand_event_t* event = &s_stand.slots[i - 1U].event;
            if (event->detail || (event->phase == STAND_ACCEPTED) ||
                ((event->request.command == STAND_SESSION) && (event->request.id == s_stand.open_id))) {
                prv_remove_event(i - 1U);
            }
        }
    } else {
        s_stand.event_count = 0U;
        s_stand.last_id = 0U;
        s_stand.issued = 0U;
        s_stand.upload.header.id = 0U;
        s_stand.stop_count = 0U;
        memset(s_stand.history, 0, sizeof(s_stand.history));
        for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
            s_stand.groups[i].detached = true;
        }
    }
    prv_invalidate(overflow ? STAND_RX_OVERFLOW : STAND_LINK_LOST);
    APP_LOGD(TAG, "session reset subscribed=%u overflow=%u", (unsigned)subscribed, (unsigned)overflow);
}

/* 固定轴映射，不因 OPEN、CLOSE 或重连而重建。 */
esp_err_t stand_motion_init(void) {
    if (!s_stand.initialized) {
        /* 静态区已清零，只填硬件映射，避免在栈上产生整轴临时副本。 */
        s_stand.axes[0].bit = 1U;
        s_stand.axes[0].sign = -1;
        s_stand.axes[0].track_sign = -1;
        s_stand.axes[1].bit = 2U;
        s_stand.axes[1].is_brushed = true;
        /* M3 控制层已统一正方向为抬头，BLE pitch 直接映射命令与反馈。 */
        s_stand.axes[1].sign = 1;
        s_stand.axes[1].track_sign = 1;
        s_stand.axes[2].bit = 4U;
        s_stand.axes[2].motor_id = 1U;
        s_stand.axes[2].sign = 1;
        s_stand.axes[2].track_sign = 1;
        s_stand.initialized = true;
        /* 只在初始化时记录回放容量，避免重复请求触发高频打印。 */
        APP_LOGD(TAG, "Duplicate request replay enabled, terminal history=%u", (unsigned)STAND_HISTORY);
        APP_LOGI(TAG, "BLE v3 groups ready, static bytes=%u axis signs=%d/%d/%d",
                 (unsigned)sizeof(s_stand), s_stand.axes[0].sign, s_stand.axes[1].sign,
                 s_stand.axes[2].sign);
    }
    return ESP_OK;
}
