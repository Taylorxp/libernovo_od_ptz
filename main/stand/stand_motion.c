/**
 * @file stand_motion.c
 * @brief 支架运控层实现：A6 伺服外环、A0 Hermite 关键帧轨迹、会话看门狗。
 *
 * 三电机混合驱动：axis0(yaw)与 axis2(roll)由 FOC 电机位置闭环执行；
 * axis1(pitch)由 YF-80 有刷电机执行（180B 编码器实测位置闭环）。
 * 伺服把偏移按动态特性积分成位置目标，轨迹每节拍直接下发曲线位置；
 * 目标位置统一经软件包络限幅。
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
#include "foc_motor.h"

static const char* TAG = "[stand_motion]";

/* 协议轴数量：axis0=yaw、axis1=pitch、axis2=roll。 */
enum {
    STAND_AXIS_COUNT = 3,
};

/* rad 与 cdeg 换算：1 rad = 18000/pi cdeg。 */
#define STAND_RAD_TO_CDEG (18000.0 / M_PI)
#define STAND_CDEG_TO_RAD (M_PI / 18000.0)

/* A6 伺服外环参数（参考实测：死区 600~800、斜率 2~3、上限 3500~4000）。 */
#define STAND_SERVO_DEADBAND_CDEG 700.0
#define STAND_SERVO_GAIN_CDPS_PER_CDEG 2.5
#define STAND_SERVO_SPEED_CAP_CDPS 3800.0

/* keepalive 超时：参考 0x81 约 700 ms 周期，留 300 ms 余量。 */
#define STAND_SESSION_TIMEOUT_US (1000 * 1000)

/* A1 预计时长收尾时间（抓包推断语义：末帧 dtMs + 约 900 ms）。 */
#define STAND_TRAJECTORY_TAIL_MS 900

/* 反馈流 MCU 时钟标称标度：约 341 ticks/ms。 */
#define STAND_MCU_TICKS_PER_MS 341

/* 发出使能请求后的过渡宽限时间：FOC 控制任务需至少一拍消费命令并发布遥测。 */
#define STAND_OUTPUT_REENABLE_GRACE_US 50000

/** 单轴运控状态。 */
typedef struct {
    uint8_t axis_id;            /*!< 协议轴编号（0=yaw，1=pitch，2=roll）。 */
    uint8_t motor_id;           /*!< FOC 电机编号（仅 is_brushed=false 时有效）。 */
    bool is_brushed;            /*!< 本轴是否由有刷电机 3（编码器位置闭环）执行。 */
    int axis_sign;              /*!< 协议轴到电机角度的符号：axis0=-1，axis1/axis2=+1。 */
    int16_t min_cdeg;           /*!< 软件安全包络下限。 */
    int16_t max_cdeg;           /*!< 软件安全包络上限。 */
    bool zero_valid;            /*!< 零点是否已捕获。 */
    double zero_rad;            /*!< 协议零点对应的电机角度，单位 rad。 */
    double hold_target_rad;     /*!< 当前位置目标（电机坐标系），单位 rad。 */
    bool output_enabled;        /*!< 本轴输出是否已使能。 */
    int64_t enable_request_us;  /*!< 最近一次使能请求时刻，用于区分使能过渡与电机侧停机。 */
    /* A6 伺服。 */
    double servo_target_cdeg;   /*!< 伺服积分出的协议轴目标位置，单位 cdeg。 */
    bool servo_active;          /*!< A6 伺服本拍正在驱动电机（超过死区）。 */
    /* A0 轨迹。 */
    bool traj_active;           /*!< 轨迹执行中。 */
    uint8_t traj_seq;           /*!< 在途轨迹的 seq。 */
    int64_t traj_start_us;      /*!< 轨迹起点时间，单位 us。 */
    stand_keyframe_t keyframes[STAND_TRAJECTORY_KEYFRAME_CAPACITY]; /*!< 当前轨迹关键帧。 */
    uint8_t keyframe_count;     /*!< 当前轨迹关键帧数。 */
    bool pending_valid;         /*!< 存在已确认的续传排队轨迹。 */
    uint8_t pending_seq;        /*!< 排队轨迹的 seq。 */
    stand_keyframe_t pending_keyframes[STAND_TRAJECTORY_KEYFRAME_CAPACITY]; /*!< 排队轨迹关键帧。 */
    uint8_t pending_count;      /*!< 排队轨迹关键帧数。 */
} stand_axis_t;

/** 轴后端统一快照：屏蔽 FOC 与有刷电机的状态/遥测差异。 */
typedef struct {
    bool running;    /*!< 执行中（FOC RUNNING / 有刷 RUNNING）。 */
    bool idle;       /*!< 空闲（FOC IDLE / 有刷 IDLE）。 */
    bool fault;      /*!< 故障。 */
    bool aligning;   /*!< 对齐中（仅 FOC）。 */
    bool zero_ready; /*!< 零点捕获条件是否满足（FOC 对齐+反馈有效 / 有刷驱动就绪）。 */
    double angle_rad; /*!< 当前位置：FOC 编码器角度 / 有刷编码器实测位置。 */
} stand_axis_snapshot_t;

/** 通知事件队列条目（编码后的完整帧）。 */
typedef struct {
    uint8_t bytes[STAND_FRAME_MAX_SIZE];
    uint8_t length;
} stand_event_t;

/** 运控层全局状态。 */
static struct {
    SemaphoreHandle_t lock;     /*!< 互斥锁，保护本结构体全部字段。 */
    bool link_up;               /*!< BLE 已连接。 */
    bool enabled_latch;         /*!< 0x9A 使能锁存，断连清除。 */
    bool session_active;        /*!< 0x81 跟踪会话生效中。 */
    int64_t session_last_us;    /*!< 最近一次会话保活时间（0x81 或 A6），单位 us。 */
    bool offset_valid;          /*!< 已收到过 A6 偏移。 */
    int16_t offset_x_cdeg;      /*!< 最新 offsetX。 */
    int16_t offset_y_cdeg;      /*!< 最新 offsetY。 */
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
        brushed_telemetry_t telemetry;
        brushed_motor_get_telemetry(&telemetry);
        out->running = (telemetry.state == BRUSHED_STATE_RUNNING);
        out->idle = (telemetry.state == BRUSHED_STATE_IDLE);
        out->fault = (telemetry.state == BRUSHED_STATE_FAULT);
        out->zero_ready = telemetry.driver_ok && !out->fault;
        out->angle_rad = telemetry.position_rad;
    } else {
        foc_telemetry_t telemetry;
        foc_motor_get_telemetry(axis->motor_id, &telemetry);
        out->running = (telemetry.state == FOC_STATE_RUNNING);
        out->idle = (telemetry.state == FOC_STATE_IDLE);
        out->fault = (telemetry.state == FOC_STATE_FAULT);
        out->aligning = (telemetry.state == FOC_STATE_ALIGNING);
        out->zero_ready = telemetry.aligned && telemetry.feedback_valid;
        out->angle_rad = telemetry.angle_rad;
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
    if (!axis->zero_valid && snapshot->zero_ready) {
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
 * @brief 把协议轴位置限幅到软件安全包络内。
 *
 * @param[in] axis 轴状态。
 * @param[in] position_cdeg 协议轴位置，单位 cdeg。
 * @return 限幅后的协议轴位置，单位 cdeg。
 */
static double prv_clamp_to_envelope(const stand_axis_t* axis, double position_cdeg) {
    if (position_cdeg < (double)axis->min_cdeg) {
        return (double)axis->min_cdeg;
    }
    if (position_cdeg > (double)axis->max_cdeg) {
        return (double)axis->max_cdeg;
    }
    return position_cdeg;
}

/**
 * @brief 通知事件入队：队满时丢弃最旧事件，保证最新确认优先送达。
 *
 * @param[in] bytes 编码后的完整帧。
 * @param[in] length 帧字节数。
 */
static void prv_push_event(const uint8_t* bytes, uint8_t length) {
    stand_event_t* slot = &s_stand.events[s_stand.event_head];
    memcpy(slot->bytes, bytes, length);
    slot->length = length;
    s_stand.event_head = (uint8_t)((s_stand.event_head + 1) % STAND_EVENT_QUEUE_DEPTH);
    if (s_stand.event_head == s_stand.event_tail) {
        s_stand.event_tail = (uint8_t)((s_stand.event_tail + 1) % STAND_EVENT_QUEUE_DEPTH);
    }
}

/**
 * @brief 使能指定轴的位置输出：以当前角度为初始目标，失败记录日志。
 *
 * @param[in,out] axis 轴状态。
 * @param[in] snapshot 轴后端快照。
 */
static void prv_enable_output(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot) {
    if (axis->output_enabled || !axis->zero_valid) {
        return;
    }
    /* 伺服积分基准从当前实测位置重新开始，避免陈旧目标引起跳变。 */
    axis->servo_target_cdeg = prv_clamp_to_envelope(axis,
                                                    prv_motor_rad_to_axis_cdeg(axis, snapshot->angle_rad));
    axis->hold_target_rad = snapshot->angle_rad;
    esp_err_t err = prv_axis_configure_position(axis, snapshot->angle_rad);
    if (err == ESP_ERR_INVALID_STATE) {
        /* 电机运行在其他模式：先请求停止，下一节拍再重试配置与使能。 */
        prv_axis_stop(axis);
        return;
    }
    if (err == ESP_OK) {
        err = prv_axis_enable(axis);
    }
    if (err == ESP_OK) {
        axis->output_enabled = true;
        axis->enable_request_us = esp_timer_get_time();
        APP_LOGI(TAG, "axis output enabled, axis=%u", (unsigned)axis->axis_id);
    } else {
        APP_LOGW(TAG, "axis enable failed, axis=%u err=%d", (unsigned)axis->axis_id, (int)err);
    }
}

/**
 * @brief 保持当前姿态：把位置目标钉在当前实测角度并同步伺服积分基准。
 *
 * @param[in,out] axis 轴状态。
 * @param[in] snapshot 轴后端快照。
 */
static void prv_hold_position(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot) {
    axis->traj_active = false;
    axis->pending_valid = false;
    axis->servo_active = false;
    if (axis->zero_valid) {
        axis->servo_target_cdeg = prv_clamp_to_envelope(axis,
                                                        prv_motor_rad_to_axis_cdeg(axis, snapshot->angle_rad));
    }
    if (axis->output_enabled) {
        axis->hold_target_rad = snapshot->angle_rad;
        (void)prv_axis_update_target(axis, axis->hold_target_rad);
    }
}

/**
 * @brief 停止轴输出并清伺服/轨迹状态（保持姿态语义由调用方先钉住目标）。
 *
 * 故障态电机已由后端保护停机，不再下发停止命令以免清掉故障态。
 * 有刷轴停止为滑行态（无带电保持）。
 *
 * @param[in,out] axis 轴状态。
 * @param[in] snapshot 轴后端快照。
 */
static void prv_disable_output(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot) {
    if (axis->output_enabled && !snapshot->fault) {
        prv_axis_stop(axis);
    }
    axis->output_enabled = false;
    axis->traj_active = false;
    axis->pending_valid = false;
    axis->servo_active = false;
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
static double prv_hermite_position(const stand_keyframe_t* keyframes, uint8_t count, float t_ms) {
    if (count == 0) {
        return 0.0;
    }
    if (count == 1 || t_ms <= (float)keyframes[0].delta_ms) {
        return (double)keyframes[0].position_cdeg;
    }
    for (uint8_t i = 0; i + 1 < count; ++i) {
        const stand_keyframe_t* k0 = &keyframes[i];
        const stand_keyframe_t* k1 = &keyframes[i + 1];
        const float t0 = (float)k0->delta_ms;
        const float t1 = (float)k1->delta_ms;
        if (t_ms < t1 || i + 2 == count) {
            const float dt = t1 - t0;
            if (dt <= 0.0f) {
                return (double)k1->position_cdeg;
            }
            const float h = (t_ms - t0) / dt;
            const float h2 = h * h;
            const float h3 = h2 * h;
            /* 切线为 cdps，换算成本段 cdeg 量纲后做标准 Hermite 基函数组合。 */
            const double m0 = (double)k0->tangent_out * (double)dt / 1000.0;
            const double m1 = (double)k1->tangent_in * (double)dt / 1000.0;
            return (2.0 * h3 - 3.0 * h2 + 1.0) * (double)k0->position_cdeg +
                   (h3 - 2.0 * h2 + h) * m0 + (-2.0 * h3 + 3.0 * h2) * (double)k1->position_cdeg +
                   (h3 - h2) * m1;
        }
    }
    return (double)keyframes[count - 1].position_cdeg;
}

/**
 * @brief 计算在途轨迹剩余毫秒数；无在途轨迹返回 0。
 *
 * @param[in] axis 轴状态。
 * @param[in] now_us 当前单调时间，单位 us。
 * @return 剩余毫秒数。
 */
static uint16_t prv_traj_remaining_ms(const stand_axis_t* axis, int64_t now_us) {
    if (!axis->traj_active || axis->keyframe_count == 0) {
        return 0;
    }
    const uint16_t last_ms = axis->keyframes[axis->keyframe_count - 1].delta_ms;
    const int64_t elapsed_ms = (now_us - axis->traj_start_us) / 1000;
    if (elapsed_ms >= (int64_t)last_ms) {
        return 0;
    }
    return (uint16_t)((int64_t)last_ms - elapsed_ms);
}

/**
 * @brief 轨迹推进：到点则保持末帧位置并推 0xA7，随后接管排队续传。
 *
 * @param[in,out] axis 轴状态。
 * @param[in] snapshot 轴后端快照。
 * @param[in] now_us 当前单调时间，单位 us。
 */
static void prv_tick_trajectory(stand_axis_t* axis, const stand_axis_snapshot_t* snapshot, int64_t now_us) {
    if (!axis->traj_active) {
        return;
    }
    const uint16_t last_ms = axis->keyframes[axis->keyframe_count - 1].delta_ms;
    const float t_ms = (float)((now_us - axis->traj_start_us) / 1000);
    if (t_ms >= (float)last_ms) {
        const double final_cdeg = prv_clamp_to_envelope(axis, (double)axis->keyframes[axis->keyframe_count - 1].position_cdeg);
        axis->servo_target_cdeg = final_cdeg;
        if (axis->output_enabled) {
            axis->hold_target_rad = prv_axis_cdeg_to_motor_rad(axis, final_cdeg);
            (void)prv_axis_update_target(axis, axis->hold_target_rad);
        }
        uint8_t out[STAND_FRAME_MAX_SIZE];
        const size_t len = stand_frame_build_axis_done(out, axis->traj_seq, (uint8_t)(0x01 << axis->axis_id));
        prv_push_event(out, (uint8_t)len);
        APP_LOGI(TAG, "trajectory done, seq=%u axis=%u", (unsigned)axis->traj_seq,
                 (unsigned)axis->axis_id);
        axis->traj_active = false;
        /* 接管已确认的续传轨迹。 */
        if (axis->pending_valid) {
            memcpy(axis->keyframes, axis->pending_keyframes, sizeof(axis->pending_keyframes));
            axis->keyframe_count = axis->pending_count;
            axis->traj_seq = axis->pending_seq;
            axis->pending_valid = false;
            axis->traj_active = true;
            axis->traj_start_us = now_us;
        }
        return;
    }
    const double position_cdeg = prv_clamp_to_envelope(axis, prv_hermite_position(axis->keyframes, axis->keyframe_count, t_ms));
    axis->servo_target_cdeg = position_cdeg;
    if (axis->output_enabled) {
        axis->hold_target_rad = prv_axis_cdeg_to_motor_rad(axis, position_cdeg);
        (void)prv_axis_update_target(axis, axis->hold_target_rad);
    }
}

/**
 * @brief A6 伺服节拍输入：本轴偏移、租约有效性与节拍周期。
 */
typedef struct {
    int16_t offset_cdeg; /*!< 本轴偏移，单位 cdeg。 */
    bool lease_active;   /*!< 本轴租约位是否置位。 */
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
    if (!input->lease_active) {
        return;
    }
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
    axis->servo_target_cdeg =
        prv_clamp_to_envelope(axis, axis->servo_target_cdeg + velocity_cdps * (double)input->dt_s);
}

/**
 * @brief 处理 0x86 心跳：应答 ready 状态（入队，任务上下文发送）。
 */
static void prv_handle_heartbeat(void) {
    uint8_t payload[STAND_HEARTBEAT_REPLY_LEN] = {stand_motion_is_ready() ? 0x01 : 0x00, 0x00};
    uint8_t out[STAND_FRAME_MAX_SIZE];
    const size_t len = stand_frame_encode(out, STAND_CMD_HEARTBEAT, payload, sizeof(payload));
    prv_push_event(out, (uint8_t)len);
}

/**
 * @brief 处理 0x9A 使能指令：置使能锁存。
 */
static void prv_handle_enable(void) {
    s_stand.enabled_latch = true;
    APP_LOGI(TAG, "protocol enable latched");
}

/**
 * @brief 处理 0x81 会话开关或 'AC' 回显命令。
 *
 * @param[in] frame 帧。
 */
static void prv_handle_session(const stand_frame_t* frame) {
    bool enabled = false;
    if (stand_frame_parse_session(frame, &enabled)) {
        s_stand.session_active = enabled;
        s_stand.session_last_us = esp_timer_get_time();
        /* 每次会话切换都清除上一会话的偏移目标，避免陈旧目标残留。 */
        s_stand.offset_valid = false;
        s_stand.offset_x_cdeg = 0;
        s_stand.offset_y_cdeg = 0;
        if (!enabled) {
            /* 退出会话：伺服停止并保持姿态。 */
            for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
                stand_axis_snapshot_t snapshot;
                prv_axis_snapshot(&s_stand.axes[i], &snapshot);
                prv_hold_position(&s_stand.axes[i], &snapshot);
            }
        }
        APP_LOGI(TAG, "tracking session %s", enabled ? "started" : "stopped");
        return;
    }
    stand_attention_t attention;
    if (stand_frame_parse_attention(frame, &attention)) {
        uint8_t out[STAND_FRAME_MAX_SIZE];
        const size_t len = stand_frame_build_attention_echo(out, &attention);
        prv_push_event(out, (uint8_t)len);
    }
}

/**
 * @brief 处理 0xA6 偏移帧：刷新会话与伺服目标。
 *
 * @param[in] frame 帧。
 */
static void prv_handle_track_offset(const stand_frame_t* frame) {
    stand_track_offset_t offset;
    if (!stand_frame_parse_track_offset(frame, &offset)) {
        return;
    }
    s_stand.offset_valid = true;
    s_stand.offset_lease = offset.lease;
    s_stand.offset_x_cdeg = offset.offset_x_cdeg;
    s_stand.offset_y_cdeg = offset.offset_y_cdeg;
    if (s_stand.session_active) {
        s_stand.session_last_us = esp_timer_get_time();
    }
}

/**
 * @brief 处理 A0 停止帧：清在途与排队轨迹，电机保持当前姿态。
 *
 * @param[in] sequence 帧 seq。
 */
static void prv_handle_trajectory_stop(uint8_t sequence) {
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_snapshot_t snapshot;
        prv_axis_snapshot(&s_stand.axes[i], &snapshot);
        prv_hold_position(&s_stand.axes[i], &snapshot);
    }
    APP_LOGI(TAG, "trajectory cleared by stop frame, seq=%u", (unsigned)sequence);
}

/**
 * @brief 处理 A0 轨迹帧：校验、装填或排队，并按轴回 0xA1。
 *
 * @param[in] frame 帧。
 * @param[in] now_us 当前时间，单位 us。
 */
static void prv_handle_trajectory(const stand_frame_t* frame, int64_t now_us) {
    stand_trajectory_header_t header;
    if (!stand_frame_parse_trajectory_header(frame, &header)) {
        return;
    }
    if (header.is_stop) {
        prv_handle_trajectory_stop(header.sequence);
        return;
    }
    if (!s_stand.enabled_latch || !stand_motion_is_ready()) {
        return; /* 未使能或未就绪：忽略，不回确认。 */
    }
    bool first_axis = true;
    stand_block_cursor_t cursor = {.offset = 0};
    for (;;) {
        stand_trajectory_block_t block;
        if (!stand_frame_next_trajectory_block(frame, &cursor, &block)) {
            break;
        }
        const uint8_t axis_id = block.axis_id;
        const uint8_t count = block.count;
        if (axis_id >= STAND_AXIS_COUNT) {
            continue; /* 轴编号超出三轴范围：忽略，不回确认。 */
        }
        stand_axis_t* axis = &s_stand.axes[axis_id];
        if (count < 2) {
            continue; /* 单关键帧不构成轨迹，忽略。 */
        }
        /* 切线饱和 ±6000 cdps。 */
        for (uint8_t k = 0; k < count; ++k) {
            if (block.keyframes[k].tangent_in > 6000) {
                block.keyframes[k].tangent_in = 6000;
            } else if (block.keyframes[k].tangent_in < -6000) {
                block.keyframes[k].tangent_in = -6000;
            }
            if (block.keyframes[k].tangent_out > 6000) {
                block.keyframes[k].tangent_out = 6000;
            } else if (block.keyframes[k].tangent_out < -6000) {
                block.keyframes[k].tangent_out = -6000;
            }
        }
        const bool queue_behind = (header.continuation != 0) && axis->traj_active;
        stand_keyframe_t* dest = axis->keyframes;
        uint8_t* dest_count = &axis->keyframe_count;
        uint8_t* dest_seq = &axis->traj_seq;
        bool* dest_active = &axis->traj_active;
        int64_t* dest_start = &axis->traj_start_us;
        if (queue_behind) {
            if (axis->pending_valid || count > STAND_TRAJECTORY_KEYFRAME_CAPACITY) {
                continue; /* 排队位已满，丢弃该轴续传。 */
            }
            dest = axis->pending_keyframes;
            dest_count = &axis->pending_count;
            dest_seq = &axis->pending_seq;
            dest_active = &axis->pending_valid;
            dest_start = NULL;
        } else if (count > STAND_TRAJECTORY_KEYFRAME_CAPACITY) {
            continue; /* 超出本地容量，忽略。 */
        }
        memcpy(dest, block.keyframes, sizeof(stand_keyframe_t) * count);
        *dest_count = count;
        *dest_seq = header.sequence;
        *dest_active = true;
        if (dest_start != NULL) {
            *dest_start = now_us;
        }
        /* 回 0xA1：首条 durMs=末帧+900ms，后续条 0（抓包推断语义）。 */
        const uint16_t duration_ms =
            first_axis ? (uint16_t)(block.keyframes[count - 1].delta_ms + STAND_TRAJECTORY_TAIL_MS) : 0;
        first_axis = false;
        uint8_t out[STAND_FRAME_MAX_SIZE];
        const size_t len = stand_frame_build_trajectory_ack(out, header.sequence, duration_ms);
        prv_push_event(out, (uint8_t)len);
        APP_LOGI(TAG, "trajectory accepted, seq=%u axis=%u kf=%u queued=%d", (unsigned)header.sequence,
                 (unsigned)axis_id, (unsigned)count, queue_behind ? 1 : 0);
        /* 使能该轴输出以执行轨迹。 */
        stand_axis_snapshot_t snapshot;
        prv_axis_snapshot(axis, &snapshot);
        prv_enable_output(axis, &snapshot);
    }
}

esp_err_t stand_motion_init(void) {
    memset(&s_stand, 0, sizeof(s_stand));
    /* axis0=yaw -> M1（FOC pan，符号取反），包络 ±90°。 */
    s_stand.axes[0].axis_id = 0;
    s_stand.axes[0].motor_id = 0;
    s_stand.axes[0].is_brushed = false;
    s_stand.axes[0].axis_sign = -1;
    s_stand.axes[0].min_cdeg = -9000;
    s_stand.axes[0].max_cdeg = 9000;
    /* axis1=pitch -> M3（YF-80 有刷 tilt，编码器实测位置闭环），包络维持 −12°~+6°。 */
    s_stand.axes[1].axis_id = 1;
    s_stand.axes[1].is_brushed = true;
    s_stand.axes[1].axis_sign = +1;
    s_stand.axes[1].min_cdeg = -1200;
    s_stand.axes[1].max_cdeg = 600;
    /* axis2=roll -> M2（FOC roll，直接映射），包络含负横屏保持态。 */
    s_stand.axes[2].axis_id = 2;
    s_stand.axes[2].motor_id = 1;
    s_stand.axes[2].is_brushed = false;
    s_stand.axes[2].axis_sign = +1;
    s_stand.axes[2].min_cdeg = -10000;
    s_stand.axes[2].max_cdeg = 9000;
    s_stand.lock = xSemaphoreCreateMutex();
    if (s_stand.lock == NULL) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void stand_motion_handle_frame(const stand_frame_t* frame) {
    if (frame == NULL) {
        return;
    }
    xSemaphoreTake(s_stand.lock, portMAX_DELAY);
    const int64_t now_us = esp_timer_get_time();
    switch (frame->command) {
    case STAND_CMD_HEARTBEAT:
        prv_handle_heartbeat();
        break;
    case STAND_CMD_ENABLE:
        prv_handle_enable();
        break;
    case STAND_CMD_SESSION:
        prv_handle_session(frame);
        break;
    case STAND_CMD_TRACK_OFFSET:
        if (s_stand.enabled_latch) {
            prv_handle_track_offset(frame);
        }
        break;
    case STAND_CMD_TRAJECTORY:
        prv_handle_trajectory(frame, now_us);
        break;
    default:
        break;
    }
    xSemaphoreGive(s_stand.lock);
}

void stand_motion_tick(const stand_tick_input_t* input) {
    if (input == NULL) {
        return;
    }
    xSemaphoreTake(s_stand.lock, portMAX_DELAY);
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_t* axis = &s_stand.axes[i];
        stand_axis_snapshot_t snapshot;
        prv_axis_snapshot(axis, &snapshot);
        prv_capture_zero(axis, &snapshot);
        if (snapshot.fault) {
            if (axis->output_enabled || axis->traj_active) {
                APP_LOGW(TAG, "axis fault detected, hold state cleared, axis=%u",
                         (unsigned)axis->axis_id);
            }
            prv_disable_output(axis, &snapshot);
            continue;
        }
        if (axis->output_enabled) {
            if (snapshot.running) {
                /* 电机运行中 1.5 s 无心跳即停机；stand 任务作为本地控制器每拍续期。 */
                prv_axis_heartbeat(axis);
            } else if (snapshot.idle &&
                       ((input->now_us - axis->enable_request_us) > STAND_OUTPUT_REENABLE_GRACE_US)) {
                /* 电机侧已停机（如外部 STOP）：清除标记，使后续运动命令可重新使能。 */
                APP_LOGW(TAG, "axis output stopped by motor, re-arm, axis=%u", (unsigned)axis->axis_id);
                axis->output_enabled = false;
            }
        }
        if (axis->traj_active) {
            /* 轨迹执行需要输出：零点就绪后自动使能。 */
            prv_enable_output(axis, &snapshot);
        }
        prv_tick_trajectory(axis, &snapshot, input->now_us);
        /* A6 伺服：会话生效、无在途轨迹、对应轴租约位置位时驱动。
         * 协议仅提供 offsetX/offsetY：axis0(yaw) 消费 offsetX、axis1(pitch) 消费 offsetY；
         * axis2(roll) 无偏移字段，仅由 0xA0 轨迹驱动。 */
        const bool servo_allowed =
            s_stand.enabled_latch && s_stand.session_active && !axis->traj_active && axis->zero_valid;
        if (servo_allowed && s_stand.offset_valid && (i <= 1)) {
            const stand_servo_input_t servo_input = {
                .offset_cdeg = (i == 0) ? s_stand.offset_x_cdeg : s_stand.offset_y_cdeg,
                .lease_active = (s_stand.offset_lease & ((i == 0) ? STAND_LEASE_YAW : STAND_LEASE_PITCH)) != 0,
                .dt_s = input->dt_s,
            };
            prv_tick_servo(axis, &servo_input);
            prv_enable_output(axis, &snapshot);
            if (axis->output_enabled) {
                axis->hold_target_rad = prv_axis_cdeg_to_motor_rad(axis, axis->servo_target_cdeg);
                (void)prv_axis_update_target(axis, axis->hold_target_rad);
            }
        }
    }
    /* 会话看门狗：0x81 与 A6 均静默超过阈值即失效，停止运动并保持姿态。 */
    if (s_stand.session_active && s_stand.session_last_us > 0 &&
        (input->now_us - s_stand.session_last_us) > STAND_SESSION_TIMEOUT_US) {
        s_stand.session_active = false;
        s_stand.offset_valid = false;
        s_stand.offset_x_cdeg = 0;
        s_stand.offset_y_cdeg = 0;
        for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
            stand_axis_snapshot_t snapshot;
            prv_axis_snapshot(&s_stand.axes[i], &snapshot);
            prv_hold_position(&s_stand.axes[i], &snapshot);
        }
        APP_LOGI(TAG, "tracking session timeout, hold position");
    }
    xSemaphoreGive(s_stand.lock);
}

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
        s_stand.event_tail = (uint8_t)((s_stand.event_tail + 1) % STAND_EVENT_QUEUE_DEPTH);
    }
    xSemaphoreGive(s_stand.lock);
    return has_event;
}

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
    uint16_t queue_remaining_ms = 0;
    bool moving = false;
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        const stand_axis_t* axis = &s_stand.axes[i];
        if (axis->zero_valid) {
            stand_axis_snapshot_t snapshot;
            prv_axis_snapshot(axis, &snapshot);
            double position_cdeg = prv_motor_rad_to_axis_cdeg(axis, snapshot.angle_rad);
            if (position_cdeg > 32767.0) {
                position_cdeg = 32767.0;
            } else if (position_cdeg < -32768.0) {
                position_cdeg = -32768.0;
            }
            feedback.measured_cdeg[i] = (int16_t)position_cdeg;
            double target = axis->servo_target_cdeg;
            if (target > 32767.0) {
                target = 32767.0;
            } else if (target < -32768.0) {
                target = -32768.0;
            }
            feedback.target_cdeg[i] = (int16_t)target;
        }
        const uint16_t remaining = prv_traj_remaining_ms(axis, now_us);
        if (remaining > queue_remaining_ms) {
            queue_remaining_ms = remaining;
        }
        if (axis->traj_active || axis->servo_active) {
            moving = true;
        }
    }
    feedback.queue_remaining_ms = queue_remaining_ms;
    feedback.status = moving ? STAND_STATUS_MOVING : STAND_STATUS_READY;
    feedback.mcu_clock = (uint32_t)((uint64_t)now_us * STAND_MCU_TICKS_PER_MS / 1000ULL);
    const size_t len = stand_frame_build_feedback(out, &feedback);
    xSemaphoreGive(s_stand.lock);
    return len;
}

void stand_motion_set_link(bool connected) {
    xSemaphoreTake(s_stand.lock, portMAX_DELAY);
    if (s_stand.link_up && !connected) {
        /* 断连：停止轨迹与伺服，保持位置闭环并把目标钉在当前实测角度
         * （不关断输出，与 keepalive 超时路径一致），清使能锁存、会话与陈目标。 */
        s_stand.enabled_latch = false;
        s_stand.session_active = false;
        s_stand.offset_valid = false;
        s_stand.offset_x_cdeg = 0;
        s_stand.offset_y_cdeg = 0;
        for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
            stand_axis_snapshot_t snapshot;
            prv_axis_snapshot(&s_stand.axes[i], &snapshot);
            prv_hold_position(&s_stand.axes[i], &snapshot);
        }
        APP_LOGI(TAG, "link down, motion stopped and position held");
    }
    s_stand.link_up = connected;
    xSemaphoreGive(s_stand.lock);
}

bool stand_motion_is_ready(void) {
    /* 两路 FOC 电机需对齐且反馈有效；有刷电机 3 需驱动就绪且无故障。 */
    for (uint8_t i = 0; i < STAND_AXIS_COUNT; ++i) {
        stand_axis_snapshot_t snapshot;
        prv_axis_snapshot(&s_stand.axes[i], &snapshot);
        if (snapshot.fault || snapshot.aligning || !snapshot.zero_ready) {
            return false;
        }
    }
    return true;
}
