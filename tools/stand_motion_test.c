/**
 * @file stand_motion_test.c
 * @brief 在主机上直接测试 stand 状态机。仅时间、电机及日志被替代，不进入固件构建。
 * 引入真实实现以观察内部占用、通知预留和执行序号，无需给量产代码增加测试接口。
 */
#include <assert.h>
#include <stdio.h>

#include "../main/stand/stand_motion.c"

static int64_t s_now_us;
static foc_telemetry_t s_foc[2];
static brushed_telemetry_t s_brushed;
static uint32_t s_pending[3];
static uint32_t s_end_count[3];
static uint32_t s_heartbeats[3];
static uint32_t s_align_count[2];
static uint32_t s_brushed_stop_count;

/* 控制时间由测试显式推进，避免依赖宿主调度。 */
int64_t esp_timer_get_time(void) {
    return s_now_us;
}

/* 将两个 FOC 后端映射回 yaw 和 roll 槽。 */
static uint8_t prv_index(uint8_t motor_id) {
    assert(motor_id < 2U);
    return motor_id == 0U ? 0U : 2U;
}

/* 模拟各控制器每拍发布新遥测，消费序号需要独立更新。 */
void foc_motor_get_telemetry(uint8_t motor_id, foc_telemetry_t* out) {
    *out = s_foc[motor_id];
    out->timestamp_ms = prv_now_ms();
}

/* 滑行输出与运行标志分别测试。 */
void brushed_motor_get_telemetry(brushed_telemetry_t* out) {
    *out = s_brushed;
    out->timestamp_ms = prv_now_ms();
    out->sample_ms = out->timestamp_ms;
}

/* 提供合法速度和加速度。 */
void foc_motor_get_params(uint8_t motor_id, foc_params_t* params) {
    assert(motor_id < 2U);
    params->velocity_limit_rpm = 382.0f;
    params->acceleration_rpm_s = 60.0f;
}

/* 使用 M3 默认限速。 */
esp_err_t brushed_motor_get_velocity_limit_rpm(float* rpm) {
    *rpm = 16.0f;
    return ESP_OK;
}

/* 用例不涉及实际持久化。 */
esp_err_t foc_motor_set_limits(uint8_t motor_id, float voltage, float rpm) {
    assert((motor_id < 2U) && (voltage >= 0.0f) && (rpm > 0.0f));
    return ESP_OK;
}

/* 只接受有效配置。 */
esp_err_t brushed_motor_set_velocity_limit_rpm(float rpm) {
    assert(rpm > 0.0f);
    return ESP_OK;
}

/* 准备阶段立即接收模式。 */
esp_err_t foc_motor_set_mode(uint8_t motor_id, foc_mode_t mode, double target) {
    s_foc[motor_id].mode = mode;
    s_foc[motor_id].target = target;
    return ESP_OK;
}

/* 准备阶段立即接收 M3 模式。 */
esp_err_t brushed_motor_set_mode(brushed_mode_t mode, double target) {
    s_brushed.mode = mode;
    s_brushed.target = target;
    return ESP_OK;
}

/* 模拟普通 FOC 使能。 */
esp_err_t foc_motor_set_enabled(uint8_t motor_id, bool enabled) {
    s_foc[motor_id].state = enabled ? FOC_STATE_RUNNING : FOC_STATE_IDLE;
    s_foc[motor_id].is_enabled = enabled;
    return ESP_OK;
}

/* 模拟普通 M3 使能及桥输出。 */
esp_err_t brushed_motor_set_enabled(bool enabled) {
    s_brushed.state = enabled ? BRUSHED_STATE_RUNNING : BRUSHED_STATE_IDLE;
    s_brushed.is_enabled = enabled;
    s_brushed.drive_enabled = enabled;
    return ESP_OK;
}

/* 记录未经确认的普通目标。 */
esp_err_t foc_motor_set_target(uint8_t motor_id, double target) {
    s_foc[motor_id].target = target;
    return ESP_OK;
}

/* 记录 M3 当前指令。 */
esp_err_t brushed_motor_set_target(double target) {
    s_brushed.target = target;
    return ESP_OK;
}

/* 精定位不影响这些测试的消费时间。 */
esp_err_t brushed_motor_set_precision_target(double target) {
    return brushed_motor_set_target(target);
}

/* 只记录排队序号，模拟控制任务尚未消费。 */
esp_err_t foc_motor_submit_target(uint8_t motor_id, double target, uint32_t token) {
    s_pending[prv_index(motor_id)] = token;
    return foc_motor_set_target(motor_id, target);
}

/* 用例主动延迟 M3 的消费。 */
esp_err_t brushed_motor_submit_target(double target, uint32_t token) {
    s_pending[1] = token;
    return brushed_motor_set_target(target);
}

/* 模拟实际模式决定保持或关闭，确认序号仍需手动回传。 */
esp_err_t foc_motor_end_motion(uint8_t motor_id, foc_end_action_t action, uint32_t token) {
    const uint8_t index = prv_index(motor_id);
    ++s_end_count[index];
    s_pending[index] = token;
    if ((action == FOC_END_DISABLE) || (s_foc[motor_id].mode == FOC_MODE_VELOCITY)) {
        return foc_motor_set_enabled(motor_id, false);
    }
    if (action == FOC_END_MEASURED) {
        s_foc[motor_id].target = s_foc[motor_id].angle_rad;
    }
    return ESP_OK;
}

/* 记录 C7 触发的 FOC 重新对齐请求。 */
void foc_motor_request_align(uint8_t motor_id) {
    assert(motor_id < 2U);
    ++s_align_count[motor_id];
}

/* 记录 C7 触发的 M3 故障清除请求，与串口 STOP 共用同一路径。 */
void brushed_motor_stop(void) {
    ++s_brushed_stop_count;
}

/* 仅记下 M3 关断请求。 */
esp_err_t brushed_motor_end_motion(uint32_t token) {
    ++s_end_count[1];
    s_pending[1] = token;
    return brushed_motor_set_enabled(false);
}

/* 计数便于检查是否仍在刷新失效任务。 */
void foc_motor_heartbeat(uint8_t motor_id) {
    ++s_heartbeats[prv_index(motor_id)];
}

/* 记录 M3 内部续期。 */
void brushed_motor_heartbeat(void) {
    ++s_heartbeats[1];
}

/* 按当前时刻发送一笔已完成 CRC 校验的请求。 */
static void prv_send(stand_header_t header, const uint8_t* body, size_t size) {
    const stand_frame_t frame = { .header = header, .body = body, .size = size };
    stand_motion_handle_frame(&frame, s_now_us);
}

/* 以真实协议入口开启会话。 */
static void prv_session_open(uint32_t id) {
    const uint8_t open[] = { 1U, STAND_VERSION };
    prv_send((stand_header_t){ .command = STAND_SESSION, .id = id }, open, sizeof(open));
}

/* 通过实际通知提交入口解锁准备阶段。 */
static void prv_drain(void) {
    stand_notification_t packet;
    while (stand_motion_peek_event(&packet)) {
        stand_motion_pop_event();
    }
}

/* 读取未发的业务回执，主动 D2 不参与判断。 */
static stand_event_t prv_find_result(uint32_t id) {
    stand_event_t found = {0};
    for (uint8_t i = 0; i < s_stand.event_count; ++i) {
        const stand_event_t* event = &s_stand.slots[i].event;
        if (!event->detail && (event->request.id == id)) {
            assert(found.request.id == 0U);
            found = *event;
        }
    }
    return found;
}

/* 每个用例都从新订阅及有效首个心跳开始。 */
static void prv_begin(void) {
    memset(&s_stand, 0, sizeof(s_stand));
    memset(s_pending, 0, sizeof(s_pending));
    memset(s_end_count, 0, sizeof(s_end_count));
    memset(s_heartbeats, 0, sizeof(s_heartbeats));
    memset(s_align_count, 0, sizeof(s_align_count));
    s_brushed_stop_count = 0U;
    s_now_us = 1000000;
    s_brushed = (brushed_telemetry_t){ .driver_ok = true, .encoder_ok = true };
    s_foc[0] = (foc_telemetry_t){ .sensor_present = true, .aligned = true, .feedback_valid = true,
                                 .foc_ok = true, .magnet_status = 0x20U };
    s_foc[1] = s_foc[0];
    assert(stand_motion_init() == ESP_OK);
    stand_motion_set_link(true, false);
    stand_motion_sample();
    prv_session_open(1U);
    assert(s_stand.sid == 1U);
    prv_send((stand_header_t){ .command = STAND_HEARTBEAT, .sid = 1U, .id = 1U }, (const uint8_t[]){0}, 0U);
    prv_drain();
}

/* 只推进一轮采样与调度，不模拟通知自动送达。 */
static void prv_tick(int64_t elapsed_us) {
    s_now_us += elapsed_us;
    stand_motion_sample();
    stand_motion_tick(s_now_us);
}

/* 申请运动并完成受理和准备，模式仅用于跟踪或持续速度。 */
static void prv_run_group(uint32_t id, uint8_t mask, uint8_t mode) {
    const uint8_t body[] = { mode, 0U, 0U, 0U, 0U, 1U, 0U, 1U, 0U, 1U, 0U };
    const size_t size = mode == STAND_TRACK ? 1U : 5U + 2U * stand_axis_count(mask);
    prv_send((stand_header_t){ .command = STAND_MOVE, .sid = 1U, .id = id, .mask = mask }, body, size);
    assert(prv_find_result(id).phase == STAND_ACCEPTED);
    prv_drain();
    prv_tick(5000);
    prv_tick(5000);
    assert(prv_group(id) && (prv_group(id)->state == STAND_RUNNING));
    prv_drain();
}

/* 停止只带公共头，空正文依然需提供有效视图。 */
static void prv_request_stop(uint32_t id, uint8_t mask) {
    prv_send((stand_header_t){ .command = STAND_STOP, .sid = 1U, .id = id, .mask = mask },
             (const uint8_t[]){0}, 0U);
}

/* 从受理到停机重发同一请求。prv_find_result 同时检查该编号只有一条待发回执。 */
static void prv_check_duplicate_requests(void) {
    prv_begin();
    const stand_header_t move = { .command = STAND_MOVE, .sid = 1U, .id = 2U, .mask = 1U };
    const uint8_t body[] = { STAND_TRACK };
    prv_send(move, body, sizeof(body));
    prv_send(move, body, sizeof(body));
    assert(prv_find_result(move.id).phase == STAND_ACCEPTED);
    prv_drain();
    prv_tick(5000);
    prv_tick(5000);
    prv_drain();

    /* 活动组只回放受理，不能重新进入准备阶段。 */
    prv_send(move, body, sizeof(body));
    assert(prv_find_result(move.id).phase == STAND_ACCEPTED);
    const stand_group_t* active = prv_group(move.id);
    assert((active != NULL) && (active->state == STAND_RUNNING));
    prv_drain();
    prv_request_stop(3U, 1U);
    prv_request_stop(3U, 1U);
    assert(prv_find_result(3U).phase == 0U);
    assert(s_end_count[0] == 1U);
    s_foc[0].ble_consumed = s_pending[0];
    prv_tick(5000);
    assert(prv_find_result(move.id).phase == STAND_CANCELLED);
    assert(prv_find_result(3U).phase == STAND_DONE);
    prv_drain();

    /* 同一轴已接新任务，旧 STOP 只回放原范围，旧 MOVE 只回放原取消原因。 */
    prv_run_group(4U, 1U, STAND_TRACK);
    prv_request_stop(3U, 1U);
    prv_send(move, body, sizeof(body));
    const stand_event_t stopped = prv_find_result(3U);
    const stand_event_t cancelled = prv_find_result(move.id);
    assert((stopped.phase == STAND_DONE) && (stopped.request.mask == 1U));
    assert((cancelled.phase == STAND_CANCELLED) && (cancelled.reason == STAND_STOPPED));
    const stand_group_t* next = prv_group(4U);
    assert((next != NULL) && (next->state == STAND_RUNNING) && (s_end_count[0] == 1U));
    prv_drain();

    /* 新号查询仍按原运动号返回结果。 */
    const stand_header_t query = { .command = STAND_QUERY, .sid = 1U, .id = 5U };
    const uint8_t lookup[] = { 3U, 2U, 0U, 0U, 0U };
    prv_send(query, lookup, sizeof(lookup));
    assert(prv_find_result(move.id).phase == STAND_CANCELLED);
    assert(prv_find_result(query.id).phase == 0U);
}

/* 首片之后允许插入独立请求。续片沿用旧号，只有终态被淘汰后才拒绝该编号。 */
static void prv_check_replay_history(void) {
    prv_begin();
    const stand_header_t move = { .command = STAND_MOVE, .sid = 1U, .id = 2U, .mask = 1U };
    /* 单轴单点共 17 字节，第一片仅传点数，第二片传 100 ms 时刻和全零位置、切线。 */
    const uint8_t first[] = { STAND_TRAJECTORY, 17U, 0U, 0U, 0U, 1U };
    const uint8_t last[21] = { STAND_TRAJECTORY, 17U, 0U, 1U, 0U, 100U };
    prv_send(move, first, sizeof(first));
    assert(prv_find_result(move.id).phase == 0U);
    prv_request_stop(3U, 4U);
    prv_send(move, last, sizeof(last));
    assert(prv_find_result(move.id).phase == STAND_ACCEPTED);
    prv_request_stop(4U, 1U);
    assert(prv_find_result(move.id).reason == STAND_STOPPED);
    prv_drain();

    /* 用独立的空闲停止事务覆盖历史，迟到的首片不能重新开传。 */
    for (uint32_t id = 5U; id < 5U + STAND_HISTORY; ++id) {
        prv_request_stop(id, 1U);
        prv_drain();
    }
    prv_send(move, first, sizeof(first));
    const stand_event_t stale = prv_find_result(move.id);
    assert((stale.phase == STAND_REJECTED) && (stale.reason == STAND_STALE_ID));
    assert(s_stand.upload.header.id == 0U);
}

/* 错号不能抢占登记，五次停止共用后端确认，独立 roll 始终继续。 */
static void prv_check_overlap(void) {
    prv_begin();
    prv_run_group(2U, 3U, STAND_VELOCITY);
    prv_run_group(3U, 4U, STAND_VELOCITY);
    prv_send((stand_header_t){ .command = STAND_STOP, .sid = 8U, .id = 100U, .mask = 7U },
             (const uint8_t[]){0}, 0U);
    assert(prv_find_result(100U).reason == STAND_BAD_SESSION);
    for (uint32_t id = 4U; id <= 8U; ++id) {
        prv_request_stop(id, 2U);
    }
    assert((s_end_count[0] == 1U) && (s_end_count[1] == 1U) && (s_end_count[2] == 0U));
    prv_tick(5000);
    assert(!prv_find_result(4U).phase);
    s_foc[0].ble_consumed = s_pending[0];
    s_brushed.ble_consumed = s_pending[1];
    s_brushed.drive_enabled = true;
    prv_tick(5000);
    assert(!prv_find_result(4U).phase);
    s_brushed.drive_enabled = false;
    prv_tick(5000);
    assert(prv_find_result(2U).phase == STAND_CANCELLED);
    assert(prv_find_result(2U).cause == 2U);
    for (uint32_t id = 4U; id <= 8U; ++id) {
        const stand_event_t result = prv_find_result(id);
        assert((result.phase == STAND_DONE) && (result.request.mask == 3U));
    }
    assert(prv_group(3U)->state == STAND_RUNNING);
    prv_request_stop(9U, 1U);
    assert(prv_find_result(9U).request.mask == 0U);
}

/* 旧 CLOSE 在接收溢出后只能收尾，新 OPEN 需等待。 */
static void prv_check_generation(void) {
    prv_begin();
    prv_run_group(2U, 1U, STAND_VELOCITY);
    const uint32_t before = s_heartbeats[0];
    prv_send((stand_header_t){ .command = STAND_SESSION, .sid = 1U, .id = 3U }, (const uint8_t[]){2U}, 1U);
    stand_motion_set_link(true, true);
    prv_session_open(4U);
    assert(prv_find_result(4U).reason == STAND_BUSY);
    s_foc[0].ble_consumed = s_pending[0];
    prv_tick(5000);
    assert(s_heartbeats[0] == before);
    prv_session_open(5U);
    assert(s_stand.sid == 2U);
    prv_tick(1000000);
    assert(s_stand.sid == 0U);
}

/* 自然收尾被主动停止命中，未回传序号必须等待完整期限。 */
static void prv_check_deadlines(void) {
    prv_begin();
    prv_run_group(2U, 3U, STAND_VELOCITY);
    prv_stop_group(prv_group(2U), STAND_OK, 0U);
    prv_request_stop(3U, 2U);
    assert(prv_group(2U)->phase == STAND_CANCELLED);
    s_foc[0].ble_consumed = s_pending[0];
    prv_tick(499999);
    assert(prv_find_result(3U).phase == 0U);
    prv_tick(1);
    assert(prv_find_result(3U).reason == STAND_STOP_UNCONFIRMED);
    assert(prv_find_result(3U).cause == 2U);
    assert(s_stand.axes[1].isolated);
    assert(!s_stand.axes[0].isolated);
    s_brushed.ble_consumed = s_pending[1];
    prv_tick(5000);
    assert(!s_stand.axes[1].isolated);
}

/* 相邻样本分段积分，同组两个后端都消费后才能回显第一份样本。 */
static void prv_check_tracking(void) {
    prv_begin();
    prv_run_group(2U, 3U, STAND_TRACK);
    const stand_header_t header = { .command = STAND_UPDATE, .sid = 1U, .id = 2U, .mask = 3U };
    uint8_t body[13] = { STAND_TRACK, 1U };
    stand_write_u32(body + 5U, 800U);
    stand_write_u32(body + 9U, 800U);
    s_now_us += 4000;
    prv_send(header, body, sizeof(body));
    prv_tick(1000);
    const uint32_t first = s_pending[1];
    assert(first && (s_pending[0] == first));
    s_foc[0].ble_consumed = first;
    s_now_us += 4000;
    body[1] = 2U;
    prv_send(header, body, sizeof(body));
    prv_tick(1000);
    assert(!prv_group(2U)->applied && (s_pending[1] == first));
    s_brushed.ble_consumed = first;
    prv_tick(5000);
    assert(prv_group(2U)->applied == 1U);
    assert(s_pending[1] != first);
    assert(fabs(s_stand.axes[1].demand - 22.0) < 0.001);
    assert(fabs(s_stand.axes[0].demand + 22.0) < 0.001);
}

/* 通知拥塞不得提交迟到的受理，也不能把失败回放当成功。 */
static void prv_check_capacity(void) {
    prv_begin();
    /* 拥塞前后重发完全相同的请求，核对原始超时结果。 */
    const stand_header_t move = { .command = STAND_MOVE, .sid = 1U, .id = 2U, .mask = 1U };
    const uint8_t body[] = { STAND_TRACK };
    prv_send(move, body, sizeof(body));
    prv_tick(500000);
    assert(prv_find_result(2U).reason == STAND_ACK_TIMEOUT);
    assert(s_end_count[0] == 0U);
    prv_drain();
    const stand_header_t query = { .command = STAND_QUERY, .sid = 1U, .id = 3U, .mask = 1U };
    while (prv_detail(query, 2U)) {
        assert(s_stand.event_count <= STAND_EVENTS);
    }
    assert(prv_replay(2U) == STAND_BUSY);
    /* 拥塞仅阻止回放，不能把已记录的超时改判为旧号或挤占停止名额。 */
    const uint32_t dropped = s_stand.dropped;
    prv_send(move, body, sizeof(body));
    assert((prv_find_result(move.id).phase == 0U) && (s_stand.dropped == dropped));
    prv_request_stop(4U, 1U);
    assert(prv_find_result(4U).phase == STAND_DONE);
    prv_drain();
    prv_send(move, body, sizeof(body));
    assert(prv_find_result(move.id).reason == STAND_ACK_TIMEOUT);
}

/* 单组授权和全局心跳分别到期，迟到的同号心跳不得复活会话。 */
static void prv_check_leases(void) {
    prv_begin();
    prv_run_group(2U, 1U, STAND_VELOCITY);
    prv_run_group(3U, 4U, STAND_VELOCITY);
    const stand_header_t beat = { .command = STAND_HEARTBEAT, .sid = 1U, .id = 2U };
    const uint8_t keep[] = {3U, 0U, 0U, 0U};
    s_now_us += 490000;
    prv_send(beat, keep, sizeof(keep));
    prv_tick(499999);
    assert(prv_group(2U)->state == STAND_RUNNING);
    prv_tick(1);
    assert(prv_group(2U)->reason == STAND_AUTH_TIMEOUT);
    assert(prv_group(3U)->state == STAND_RUNNING);
    s_foc[0].ble_consumed = s_pending[0];
    prv_tick(5000);
    assert(prv_find_result(2U).reason == STAND_AUTH_TIMEOUT);
    prv_tick(495000);
    assert(s_stand.sid == 0U);
    assert(s_stand.axes[2].owner->reason == STAND_HEARTBEAT_TIMEOUT);
    prv_send(beat, keep, sizeof(keep));
    assert(!s_stand.sid);
}

/* 局部故障优先于 STOP，正常保持和孤立组不受影响。 */
static void prv_check_fault_and_hold(void) {
    prv_begin();
    prv_run_group(2U, 3U, STAND_TRACK);
    prv_run_group(3U, 4U, STAND_VELOCITY);
    s_foc[0].angle_rad = 0.6;
    s_brushed.state = BRUSHED_STATE_FAULT;
    stand_motion_sample();
    prv_request_stop(4U, 1U);
    assert(prv_group(2U)->reason == STAND_DRIVE);
    s_foc[0].ble_consumed = s_pending[0];
    s_brushed.ble_consumed = s_pending[1];
    prv_tick(5000);
    assert(prv_find_result(2U).phase == STAND_FAILED);
    assert(prv_find_result(2U).cause == 2U);
    assert(prv_find_result(4U).phase == STAND_DONE);
    assert(s_stand.axes[0].holding);
    assert(fabs(s_stand.axes[0].motor_target - 0.6) < 0.001);
    assert(prv_group(3U)->state == STAND_RUNNING);
}

/* 未提交 ACCEPTED 的请求被抢停时，不能触达电机或在通知解堵后重启。 */
static void prv_check_preparation_cancel(void) {
    prv_begin();
    const stand_header_t move = { .command = STAND_MOVE, .sid = 1U, .id = 2U, .mask = 3U };
    prv_send(move, (const uint8_t[]){STAND_TRACK}, 1U);
    prv_request_stop(3U, 2U);
    const stand_event_t cancelled = prv_find_result(2U);
    assert((cancelled.phase == STAND_REJECTED) && (cancelled.reason == STAND_STOPPED));
    assert(prv_find_result(3U).request.mask == 0U);
    prv_drain();
    prv_tick(5000);
    assert(!s_stand.axes[0].owner && !s_stand.axes[1].owner);
    assert(!s_end_count[0] && !s_end_count[1]);
    assert(!s_foc[0].is_enabled && !s_brushed.is_enabled);
}


/* C7 恢复按轴下发：FOC 重新对齐并作废旧零点，M3 清故障，整批校验不误触发。 */
static void prv_check_recover(void) {
    /* FOC 故障触发一次对齐，零点立即失效，重复号只回放原结果。 */
    prv_begin();
    s_foc[0] = (foc_telemetry_t){ .sensor_present = true, .state = FOC_STATE_FAULT };
    stand_motion_sample();
    assert(!prv_ready(&s_stand.axes[0]));
    const stand_header_t recover = { .command = STAND_RECOVER, .sid = 1U, .id = 2U, .mask = 1U };
    prv_send(recover, (const uint8_t[]){0}, 0U);
    assert((prv_find_result(2U).phase == STAND_DONE) && (prv_find_result(2U).request.mask == 1U));
    assert((s_align_count[0] == 1U) && !s_stand.axes[0].zero);
    prv_drain();
    prv_send(recover, (const uint8_t[]){0}, 0U);
    assert(prv_find_result(2U).phase == STAND_DONE);
    assert(s_align_count[0] == 1U);
    prv_drain();

    /* 对齐中再次恢复或发起运动都必须拒绝，完成后重新捕获零点恢复就绪。 */
    s_foc[0] = (foc_telemetry_t){ .sensor_present = true, .state = FOC_STATE_ALIGNING };
    prv_tick(5000);
    assert(s_stand.axes[0].feedback.aligning);
    prv_send((stand_header_t){ .command = STAND_RECOVER, .sid = 1U, .id = 3U, .mask = 1U },
             (const uint8_t[]){0}, 0U);
    assert((prv_find_result(3U).phase == STAND_REJECTED) && (prv_find_result(3U).reason == STAND_BUSY) &&
           (prv_find_result(3U).cause == 1U));
    assert(s_align_count[0] == 1U);
    prv_drain();
    const uint8_t track[] = { STAND_TRACK };
    prv_send((stand_header_t){ .command = STAND_MOVE, .sid = 1U, .id = 4U, .mask = 1U }, track, 1U);
    assert((prv_find_result(4U).phase == STAND_REJECTED) && (prv_find_result(4U).reason == STAND_NOT_READY));
    prv_drain();
    s_foc[0] = (foc_telemetry_t){ .sensor_present = true, .aligned = true, .feedback_valid = true,
                                 .foc_ok = true, .magnet_status = 0x20U };
    prv_tick(5000);
    assert(s_stand.axes[0].zero && prv_ready(&s_stand.axes[0]));
    /* 健康轴恢复为空操作，不重复触发对齐。 */
    prv_send((stand_header_t){ .command = STAND_RECOVER, .sid = 1U, .id = 5U, .mask = 1U },
             (const uint8_t[]){0}, 0U);
    assert(prv_find_result(5U).phase == STAND_DONE);
    assert(s_align_count[0] == 1U);
    prv_drain();

    /* M3 驱动故障通过 STOP 清除；反馈类故障无法由恢复命令修复。 */
    prv_begin();
    s_brushed.state = BRUSHED_STATE_FAULT;
    stand_motion_sample();
    assert(!prv_ready(&s_stand.axes[1]));
    prv_send((stand_header_t){ .command = STAND_RECOVER, .sid = 1U, .id = 2U, .mask = 2U },
             (const uint8_t[]){0}, 0U);
    assert(prv_find_result(2U).phase == STAND_DONE);
    assert(s_brushed_stop_count == 1U);
    prv_drain();
    s_brushed.state = BRUSHED_STATE_IDLE;
    prv_tick(5000);
    assert(prv_ready(&s_stand.axes[1]));
    s_brushed.state = BRUSHED_STATE_FAULT;
    s_brushed.encoder_ok = false;
    stand_motion_sample();
    assert(s_stand.axes[1].feedback.fault == STAND_FEEDBACK);
    prv_send((stand_header_t){ .command = STAND_RECOVER, .sid = 1U, .id = 3U, .mask = 2U },
             (const uint8_t[]){0}, 0U);
    assert((prv_find_result(3U).phase == STAND_REJECTED) &&
           (prv_find_result(3U).reason == STAND_NOT_READY) && (prv_find_result(3U).cause == 2U));
    assert(s_brushed_stop_count == 1U);
    prv_drain();

    /* 选中轴被运动组占用时整笔拒绝，不触发其他轴的恢复动作。 */
    prv_begin();
    prv_run_group(2U, 1U, STAND_VELOCITY);
    s_brushed.state = BRUSHED_STATE_FAULT;
    stand_motion_sample();
    prv_send((stand_header_t){ .command = STAND_RECOVER, .sid = 1U, .id = 3U, .mask = 3U },
             (const uint8_t[]){0}, 0U);
    assert((prv_find_result(3U).phase == STAND_REJECTED) && (prv_find_result(3U).reason == STAND_BUSY) &&
           (prv_find_result(3U).cause == 1U));
    assert((s_align_count[0] == 0U) && (s_brushed_stop_count == 0U));
    prv_drain();

    /* 首个有效心跳前与非法正文都拒绝。 */
    prv_begin();
    s_stand.beat = 0U;
    prv_send((stand_header_t){ .command = STAND_RECOVER, .sid = 1U, .id = 2U, .mask = 7U },
             (const uint8_t[]){0}, 0U);
    assert((prv_find_result(2U).phase == STAND_REJECTED) &&
           (prv_find_result(2U).reason == STAND_BAD_SESSION));
    prv_drain();
    s_stand.beat = 1U;
    prv_send((stand_header_t){ .command = STAND_RECOVER, .sid = 1U, .id = 3U, .mask = 1U },
             (const uint8_t[]){1U}, 1U);
    assert((prv_find_result(3U).phase == STAND_REJECTED) && (prv_find_result(3U).reason == STAND_FORMAT));
    prv_drain();
}

/* M3 内部正方向已统一为抬头，BLE pitch 必须直接映射命令与反馈。 */
static void prv_check_pitch_direction(void) {
    const int32_t targets_cdeg[] = { 3000, -3000 };
    const double motor_targets_rad[] = { 0.5235987756, -0.5235987756 };
    for (uint8_t i = 0U; i < 2U; ++i) {
        prv_begin();
        uint8_t body[10] = { STAND_POSITION, 1U, 100U, 0U, 0U, 0U };
        stand_write_u32(body + 6U, (uint32_t)targets_cdeg[i]);
        prv_send((stand_header_t){ .command = STAND_MOVE, .sid = 1U, .id = 2U, .mask = 2U },
                 body, sizeof(body));
        assert(prv_find_result(2U).phase == STAND_ACCEPTED);
        prv_drain();
        prv_tick(5000);
        prv_tick(5000);
        assert(prv_group(2U) && (prv_group(2U)->state == STAND_RUNNING));
        prv_tick(100000);
        assert(fabs(s_stand.axes[1].demand - targets_cdeg[i]) < 0.001);
        assert(fabs(s_brushed.target - motor_targets_rad[i]) < 1.0e-6);
        s_brushed.position_rad = motor_targets_rad[i];
        stand_motion_sample();
        assert(fabs(prv_measured(&s_stand.axes[1]) - targets_cdeg[i]) < 0.001);
    }
}

/* 每个用例重置模拟时钟、控制端和后端。 */
int main(void) {
    /* 先核对原号回放和历史淘汰，再验证其他运动路径。 */
    prv_check_duplicate_requests();
    prv_check_replay_history();
    APP_LOGI(TAG, "%s\n", "BLE v3 duplicate request and replay history checks passed");
    prv_check_pitch_direction();
    prv_check_overlap();
    prv_check_generation();
    prv_check_deadlines();
    prv_check_tracking();
    prv_check_capacity();
    prv_check_leases();
    prv_check_fault_and_hold();
    prv_check_preparation_cancel();
    prv_check_recover();
    APP_LOGI(TAG, "%s\n", "BLE v3 motion tests passed");
    return 0;
}
