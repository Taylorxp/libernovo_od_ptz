/**
 * @file stand_ble.c
 * @brief 支架 BLE 通道实现：NimBLE NUS 服务、广播、RX 环形缓冲与 stand 周期任务。
 *
 * 每次 NUS Write 校验为独立帧。普通环形缓冲与短控制帧保留区共用接收时序，
 * 每轮先撤销失效或被停止的组，再推进其他运动。只有 stand 任务访问运动状态机。
 */

#include "stand_ble.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_system.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nimble/ble.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "os/os_mbuf.h"
#include "host/ble_hs.h"
#include "host/ble_att.h"
#include "host/ble_hs_adv.h"
#include "host/ble_gatt.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "app_log.h"
#include "brushed_motor.h"
#include "stand_frame.h"
#include "stand_motion.h"

static const char* TAG = "[stand_ble]";

/* stand 周期任务：5 ms 节拍，3 拍一次 D1 上报（66 Hz）。 */
enum {
    STAND_TASK_STACK_BYTES = 3072,
    STAND_TASK_PRIORITY = 3,
    STAND_TASK_PERIOD_MS = 5,
    STAND_FEEDBACK_EVERY_TICKS = 3,
    STAND_RX_RING_BYTES = 256,
    /* 一个满长上传包也不能堵住四条 STOP 和一个最大心跳。 */
    STAND_CONTROL_BYTES = 4 * STAND_OVERHEAD + STAND_OVERHEAD + 12,
    STAND_RX_PACKETS = (STAND_RX_RING_BYTES + STAND_CONTROL_BYTES) / STAND_OVERHEAD,
    STAND_WATERMARK_LOG_PERIOD_MS = 60000,
};

/* NUS 128 位 UUID（小端字节序）：6E400001/2/3-B5A3-F393-E0A9-E50E24DCCA9E。 */
/* BLE_UUID128_INIT 按小端字节序传入，B5A3-F393 对应 0x93,0xf3；旧实现误写 0xf3,0x93 得到 93F3 错误 UUID。 */
static const ble_uuid128_t STAND_NUS_SERVICE_UUID =
    BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00,
                     0x40, 0x6e);
static const ble_uuid128_t STAND_NUS_WRITE_UUID =
    BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00,
                     0x40, 0x6e);
static const ble_uuid128_t STAND_NUS_NOTIFY_UUID =
    BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, 0x03, 0x00,
                     0x40, 0x6e);

/* 只保护连接代号和短缓冲拷贝，临界区外调用电机和蓝牙接口。 */
static portMUX_TYPE s_rx_lock = portMUX_INITIALIZER_UNLOCKED;

/* 参考 iOS 端扫描过滤使用的 16 位 Service UUID，广播中同时携带。 */
#define STAND_ADV_UUID16 0xFEF5

/* 广播设备名。 */
#define STAND_ADV_DEVICE_NAME "OD-PTZ"

/** GATT 特征值句柄（注册服务时回填）。 */
typedef struct {
    uint16_t notify_handle; /*!< TX（Notify）特征 value handle。 */
} stand_gatt_handles_t;

/* 扩展广播实例编号与使用标志（SDK 开启 EXT_ADV 后旧版广播 API 不可用）。 */
#define STAND_ADV_INSTANCE 0

/** 两个固定页轮换使用。长度由已验 CRC 的包头给出，时间按写入顺序记录。 */
typedef struct {
    uint32_t received_us[STAND_RX_PACKETS];
    uint8_t data[STAND_RX_RING_BYTES + STAND_CONTROL_BYTES];
    uint16_t used;
    uint16_t ordinary;
    uint8_t count;
    bool urgent;
} stand_rx_page_t;

/** BLE 通道全局状态。 */
static struct {
    stand_gatt_handles_t gatt;
    uint16_t conn_handle;   /*!< 当前连接句柄，0xFFFF 表示未连接。 */
    bool notify_ready;      /*!< 对端已订阅 TX Notify。 */
    bool adv_configured;    /*!< 扩展广播实例已完成配置（数据与扫描响应已写入）。 */
    uint32_t generation;    /*!< 使重连前的残帧失效。 */
    stand_rx_page_t pages[2]; /*!< 双页环形缓冲，每次交换只移交一页所有权。 */
    uint8_t producer;
    bool overflow;
    bool changed;
    TaskHandle_t task;
} s_ble = {
    .conn_handle = BLE_HS_CONN_HANDLE_NONE,
};

/* 清除写页描述符，另一页可能正被 stand 任务读取。 */
static void prv_clear_rx(void) {
    stand_rx_page_t* page = &s_ble.pages[s_ble.producer];
    page->count = 0U;
    page->used = 0U;
    page->ordinary = 0U;
    page->urgent = false;
}

/* Host 不调用电机接口。即使在两拍之间已重新订阅也要通知 stand 清理旧状态。 */
static void prv_set_link(uint16_t handle, bool subscribed) {
    portENTER_CRITICAL(&s_rx_lock);
    s_ble.conn_handle = handle;
    s_ble.notify_ready = subscribed;
    s_ble.changed = true;
    s_ble.overflow = false;
    ++s_ble.generation;
    prv_clear_rx();
    portEXIT_CRITICAL(&s_rx_lock);
}

/* NimBLE 的固定回调签名。按完整 Write 校验，错误包不挤占有效帧的容量。 */
static int prv_on_nus_write(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt* ctxt,
                            void* arg) {
    (void)attr_handle;
    (void)arg;
    static uint8_t incoming[STAND_MAX_WRITE];
    const uint32_t received_us = (uint32_t)esp_timer_get_time();
    const uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    const uint16_t mtu = ble_att_mtu(conn_handle);
    if ((mtu < STAND_MIN_MTU) || (len > mtu - 3U) || (len > sizeof(incoming))) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    stand_frame_t frame;
    if ((os_mbuf_copydata(ctxt->om, 0, len, incoming) != 0) ||
        !stand_frame_decode(incoming, len, &frame) ||
        (frame.header.command < STAND_SESSION) || (frame.header.command > STAND_RECOVER)) {
        return 0;
    }
    const bool stop = (frame.header.command == STAND_STOP) && !stand_frame_validate(&frame);
    const bool control = stop || ((frame.header.command == STAND_HEARTBEAT) && !stand_frame_validate(&frame));
    portENTER_CRITICAL(&s_rx_lock);
    if (!s_ble.notify_ready || (conn_handle != s_ble.conn_handle)) {
        portEXIT_CRITICAL(&s_rx_lock);
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }
    stand_rx_page_t* page = &s_ble.pages[s_ble.producer];
    const bool full = (page->count >= STAND_RX_PACKETS) || (page->used + len > sizeof(page->data)) ||
                      (!control && (page->ordinary + len > STAND_RX_RING_BYTES));
    if (full) {
        prv_clear_rx();
        s_ble.overflow = true;
        ++s_ble.generation;
    } else {
        memcpy(page->data + page->used, incoming, len);
        page->received_us[page->count++] = received_us;
        page->used += len;
        page->ordinary += control ? 0U : len;
        /* 恰在分发期间到达的心跳也要先检查接收时间，不能因本轮到期判定而丢失。 */
        page->urgent |= control;
    }
    portEXIT_CRITICAL(&s_rx_lock);
    return full ? BLE_ATT_ERR_INSUFFICIENT_RES : 0;
}

/* NUS GATT 服务定义：RX（Write/Write No Response）+ TX（Notify）。 */
/* TX 特征仅通知、无读写操作，访问回调返回成功即可。 */
static int prv_on_nus_notify_access(uint16_t conn_handle, uint16_t attr_handle,
                                    struct ble_gatt_access_ctxt* ctxt, void* arg) {
    (void)conn_handle;
    (void)attr_handle;
    (void)ctxt;
    (void)arg;
    return 0;
}

static const struct ble_gatt_chr_def STAND_NUS_CHRS[] = {
    {
        .uuid = &STAND_NUS_WRITE_UUID.u,
        .access_cb = prv_on_nus_write,
        .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
    },
    {
        .uuid = &STAND_NUS_NOTIFY_UUID.u,
        .access_cb = prv_on_nus_notify_access,
        .flags = BLE_GATT_CHR_F_NOTIFY,
        .val_handle = &s_ble.gatt.notify_handle,
    },
    {
        .uuid = NULL,
    },
};

static const struct ble_gatt_svc_def STAND_NUS_SVCS[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &STAND_NUS_SERVICE_UUID.u,
        .characteristics = STAND_NUS_CHRS,
    },
    {
        .type = BLE_GATT_SVC_TYPE_END,
    },
};

/**
 * @brief 向对端发送一帧 Notify；未订阅或拥塞时返回 false。
 *
 * @param[in] bytes 完整线协议帧。
 * @param[in] len 帧字节数。
 * @param[in] generation 本轮取包时的连接代号。
 * @return true 表示已提交协议栈。
 */
static bool prv_notify(const uint8_t* bytes, uint8_t len, uint32_t generation) {
    portENTER_CRITICAL(&s_rx_lock);
    const uint16_t handle = s_ble.conn_handle;
    const bool ready = s_ble.notify_ready && (generation == s_ble.generation);
    portEXIT_CRITICAL(&s_rx_lock);
    if ((handle == BLE_HS_CONN_HANDLE_NONE) || !ready || (len == 0U)) {
        return false;
    }
    struct os_mbuf* om = ble_hs_mbuf_from_flat(bytes, len);
    if (om == NULL) {
        return false;
    }
    const int rc = ble_gatts_notify_custom(handle, s_ble.gatt.notify_handle, om);
    return rc == 0;
}

static int prv_on_gap_event(struct ble_gap_event* event, void* arg);

/**
 * @brief 把 AD 字段编码后写入扩展广播实例的广播数据或扫描响应。
 *
 * @param[in] instance 扩展广播实例编号。
 * @param[in] fields AD 字段定义。
 * @param[in] scan_rsp true 写入扫描响应，false 写入广播数据。
 * @return 0 表示成功。
 */
static int prv_set_adv_fields(uint8_t instance, const struct ble_hs_adv_fields* fields, bool scan_rsp) {
    uint8_t buf[BLE_HS_ADV_MAX_SZ];
    uint8_t buf_len = 0;
    int rc = ble_hs_adv_set_fields(fields, buf, &buf_len, sizeof(buf));
    if (rc != 0) {
        return rc;
    }
    struct os_mbuf* om = ble_hs_mbuf_from_flat(buf, buf_len);
    if (om == NULL) {
        return BLE_HS_ENOMEM;
    }
    if (scan_rsp) {
        rc = ble_gap_ext_adv_rsp_set_data(instance, om);
    } else {
        rc = ble_gap_ext_adv_set_data(instance, om);
    }
    return rc;
}

/**
 * @brief 配置广播与扫描响应数据并开启通用广播。
 *
 * 广播携带 flags、16-bit 0xFEF5（参考 iOS 扫描过滤）与设备名；
 * NUS 128 位 Service UUID 放入扫描响应（31 字节预算放不下全部字段）。
 * sdkconfig 开启了 BLE_EXT_ADV，旧版 ble_gap_adv_set_fields 会返回 ENOTSUP，
 * 因此统一使用扩展广播实例 + legacy PDU。
 */
static void prv_advertise(void) {
    if (ble_gap_ext_adv_active(STAND_ADV_INSTANCE)) {
        return;
    }
    int rc = 0;
    if (!s_ble.adv_configured) {
        const struct ble_gap_ext_adv_params params = {
            .connectable = 1,
            .scannable = 1,
            .legacy_pdu = 1,
            .itvl_min = BLE_GAP_ADV_FAST_INTERVAL1_MIN,
            .itvl_max = BLE_GAP_ADV_FAST_INTERVAL1_MAX,
            .own_addr_type = BLE_OWN_ADDR_PUBLIC,
        };
        rc = ble_gap_ext_adv_configure(STAND_ADV_INSTANCE, &params, NULL, prv_on_gap_event, NULL);
        if (rc != 0) {
            APP_LOGE(TAG, "advertise configure failed, rc=%d", rc);
            return;
        }
        struct ble_hs_adv_fields fields;
        memset(&fields, 0, sizeof(fields));
        fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
        fields.uuids16 = (const ble_uuid16_t[]){BLE_UUID16_INIT(STAND_ADV_UUID16)};
        fields.num_uuids16 = 1;
        fields.uuids16_is_complete = 1;
        fields.name = (const uint8_t*)STAND_ADV_DEVICE_NAME;
        fields.name_len = strlen(STAND_ADV_DEVICE_NAME);
        fields.name_is_complete = 1;
        rc = prv_set_adv_fields(STAND_ADV_INSTANCE, &fields, false);
        if (rc != 0) {
            APP_LOGE(TAG, "advertise data set failed, rc=%d", rc);
            return;
        }
        struct ble_hs_adv_fields rsp;
        memset(&rsp, 0, sizeof(rsp));
        rsp.uuids128 = &STAND_NUS_SERVICE_UUID;
        rsp.num_uuids128 = 1;
        rsp.uuids128_is_complete = 1;
        rc = prv_set_adv_fields(STAND_ADV_INSTANCE, &rsp, true);
        if (rc != 0) {
            APP_LOGE(TAG, "advertise rsp set failed, rc=%d", rc);
            return;
        }
        s_ble.adv_configured = true;
    }
    rc = ble_gap_ext_adv_start(STAND_ADV_INSTANCE, 0, 0);
    if (rc != 0) {
        APP_LOGE(TAG, "advertise start failed, rc=%d", rc);
    }
}

/**
 * @brief 请求 15~30 ms 连接间隔，支撑 66 Hz 反馈上报的实际空口速率。
 *
 * @param[in] conn_handle 连接句柄。
 */
static void prv_request_conn_params(uint16_t conn_handle) {
    const struct ble_gap_upd_params params = {
        .itvl_min = 12,           /* 12 * 1.25 ms = 15 ms */
        .itvl_max = 24,           /* 24 * 1.25 ms = 30 ms */
        .latency = 0,
        .supervision_timeout = 400, /* 400 * 10 ms = 4 s */
        .min_ce_len = 0,
        .max_ce_len = 0,
    };
    const int rc = ble_gap_update_params(conn_handle, &params);
    if (rc != 0) {
        APP_LOGW(TAG, "conn params update request failed, rc=%d", rc);
    }
}

/**
 * @brief GAP 事件处理：连接/断开/订阅变化驱动连接状态与广播恢复。
 *
 * @param[in] event 事件类型。
 * @param[in] ctxt 事件上下文。
 * @return 0 表示成功。
 */
static int prv_on_gap_event(struct ble_gap_event* event, void* arg) {
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            /* 只允许当前控制端订阅，不能由第二条连接覆盖旧会话。 */
            if (s_ble.conn_handle != BLE_HS_CONN_HANDLE_NONE) {
                (void)ble_gap_terminate(event->connect.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
                break;
            }
            prv_set_link(event->connect.conn_handle, false);
            APP_LOGI(TAG, "central connected");
            prv_request_conn_params(event->connect.conn_handle);
        } else {
            prv_set_link(BLE_HS_CONN_HANDLE_NONE, false);
            prv_advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        if (event->disconnect.conn.conn_handle != s_ble.conn_handle) {
            break;
        }
        prv_set_link(BLE_HS_CONN_HANDLE_NONE, false);
        APP_LOGI(TAG, "central disconnected, reason=0x%x", event->disconnect.reason);
        prv_advertise();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if ((event->subscribe.conn_handle == s_ble.conn_handle) &&
            (event->subscribe.attr_handle == s_ble.gatt.notify_handle)) {
            const bool subscribed = event->subscribe.cur_notify != 0;
            if (subscribed != s_ble.notify_ready) {
                prv_set_link(event->subscribe.conn_handle, subscribed);
            }
            APP_LOGI(TAG, "notify subscription %s", s_ble.notify_ready ? "on" : "off");
        }
        break;
    case BLE_GAP_EVENT_MTU:
        APP_LOGI(TAG, "mtu updated, mtu=%d", event->mtu.value);
        break;
    default:
        break;
    }
    return 0;
}

/**
 * @brief NimBLE Host 同步回调：Host 启动完成后仅开启广播。
 *
 * GATT 服务必须在 Host 启动（ble_gatts_start）之前注册，见 stand_ble_start()；
 * 此处只做广播，并输出已分配的 Notify 特征句柄用于确认 NUS 服务已生效。
 */
static void prv_on_ble_sync(void) {
    APP_LOGI(TAG, "ble synced, notify handle=%u", (unsigned)s_ble.gatt.notify_handle);
    prv_advertise();
}

/**
 * @brief NimBLE Host 复位回调：清理连接状态并重新广播。
 */
static void prv_on_ble_reset(int reason) {
    APP_LOGE(TAG, "ble stack reset, reason=%d", reason);
    prv_set_link(BLE_HS_CONN_HANDLE_NONE, false);
    s_ble.adv_configured = false;
}

/* 从低 32 位还原写入时刻，跨越微秒计数回绕时仍取正确的时间差。 */
static int64_t prv_received_us(uint32_t stamp) {
    const int64_t now_us = esp_timer_get_time();
    return now_us - ((uint32_t)now_us - stamp);
}

/* 只扫描已验包头，跳过普通正文。更早的会话切换是屏障，旧号 STOP 不能抢占。 */
static void prv_preempt_stops(const stand_rx_page_t* page) {
    const uint8_t* data = page->data;
    uint32_t highest = 0U;
    for (uint8_t i = 0; i < page->count; ++i) {
        const size_t length = data[2] + 4U;
        stand_frame_t frame;
        if (stand_frame_decode(data, length, &frame) && stand_motion_owns_transaction(&frame)) {
            /* 只允许本会话的合法切换成为抢占屏障，其他 sid 不参与排序。 */
            if ((frame.header.command == STAND_SESSION) && (stand_frame_validate(&frame) == STAND_OK)) {
                break;
            }
            if (frame.header.id > highest) {
                highest = frame.header.id;
                if ((frame.header.command == STAND_STOP) && (stand_frame_validate(&frame) == STAND_OK)) {
                    stand_motion_preempt(&frame, prv_received_us(page->received_us[i]));
                }
            }
        }
        data += length;
    }
}

/* 原子交接接收页。先登记事务顺序，整页都处理完才允许产生新的电机输出或受理通知。 */
static uint32_t prv_dispatch_rx(void) {
    portENTER_CRITICAL(&s_rx_lock);
    const uint32_t generation = s_ble.generation;
    const bool subscribed = s_ble.notify_ready;
    const bool changed = s_ble.changed;
    const bool overflow = s_ble.overflow;
    s_ble.changed = false;
    s_ble.overflow = false;
    const stand_rx_page_t* page = &s_ble.pages[s_ble.producer];
    s_ble.producer ^= 1U;
    prv_clear_rx();
    portEXIT_CRITICAL(&s_rx_lock);
    if (changed || overflow) {
        stand_motion_set_link(subscribed, overflow && !changed);
    }
    if (page->urgent) {
        prv_preempt_stops(page);
    }
    const uint8_t* data = page->data;
    for (uint8_t i = 0; i < page->count; ++i) {
        const size_t length = data[2] + 4U;
        const int64_t received_us = prv_received_us(page->received_us[i]);
        stand_frame_t frame;
        if (stand_frame_decode(data, length, &frame)) {
            stand_motion_handle_frame(&frame, received_us);
        }
        data += length;
    }
    return generation;
}

/* 分发期间到达的 STOP 和断链优先于本拍运动推进，不等下一次普通队列调度。 */
static bool prv_urgent(uint32_t generation) {
    portENTER_CRITICAL(&s_rx_lock);
    const bool pending = (generation != s_ble.generation) || s_ble.pages[s_ble.producer].urgent;
    portEXIT_CRITICAL(&s_rx_lock);
    return pending;
}

/* 每拍至多提交一个可靠事件，拥塞时保留队首并丢弃低优先级快照。 */
static void prv_send_notifications(uint32_t generation, bool feedback) {
    static stand_notification_t packet;
    const size_t length = stand_motion_peek_event(&packet);
    if (length) {
        if (!prv_notify(packet.bytes, (uint8_t)length, generation)) {
            return;
        }
        stand_motion_pop_event();
    }
    if (feedback) {
        const size_t size = stand_motion_build_feedback(&packet);
        if (size) {
            (void)prv_notify(packet.bytes, (uint8_t)size, generation);
        }
    }
}

/* 五毫秒独占运控任务。第二轮仍遇到紧急帧时先收尾，再回到下一拍，避免无界循环。 */
static void prv_stand_task(void* param) {
    (void)param;
    uint32_t tick_count = 0U;
    int64_t last_wm_log_us = esp_timer_get_time();
    for (;;) {
        TickType_t last_wake = xTaskGetTickCount();
        stand_motion_sample();
        uint32_t generation = prv_dispatch_rx();
        if (prv_urgent(generation)) {
            generation = prv_dispatch_rx();
        }
        const int64_t now_us = esp_timer_get_time();
        if (!prv_urgent(generation)) {
            stand_motion_tick(now_us);
            if (!prv_urgent(generation)) {
                prv_send_notifications(generation, (++tick_count % STAND_FEEDBACK_EVERY_TICKS) == 0U);
            }
        }
        /* 每分钟记录一次本任务栈高水位，便于内存风险核查。 */
        if ((now_us - last_wm_log_us) >= STAND_WATERMARK_LOG_PERIOD_MS * 1000LL) {
            last_wm_log_us = now_us;
            /* 两个任务的最低栈余量和堆统计共用原有的分钟周期。 */
            APP_LOGI(TAG, "stand_hwm=%u brushed_hwm=%u heap=%u heap_min=%u",
                     (unsigned)stand_ble_get_stack_high_water_mark(),
                     (unsigned)brushed_motor_get_stack_high_water_mark(),
                     (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size());
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(STAND_TASK_PERIOD_MS));
    }
}

/* 未启动时返回零，定期日志继续记录内部任务栈和堆余量。 */
uint32_t stand_ble_get_stack_high_water_mark(void) {
    if (s_ble.task == NULL) {
        return 0;
    }
    return (uint32_t)uxTaskGetStackHighWaterMark(s_ble.task);
}

/**
 * @brief NimBLE Host 任务入口：运行协议栈事件循环，直到协议栈停止。
 *
 * @param[in] param 未使用。
 */
static void prv_ble_host_task(void* param) {
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

/* 注册服务或创建任务失败时，Host 尚未启动，释放本次已初始化的 NimBLE 资源。 */
static esp_err_t prv_rollback_ble_start(esp_err_t error) {
    const esp_err_t result = nimble_port_deinit();
    if (result != ESP_OK) {
        APP_LOGE(TAG, "NimBLE rollback failed, err=%d", (int)result);
    }
    return error;
}

/* 重复启动复用已有任务；先初始化静态运控状态再开启 BLE 命令入口。 */
esp_err_t stand_ble_start(void) {
    if (s_ble.task != NULL) {
        return ESP_OK;
    }
    if (stand_motion_init() != ESP_OK) {
        return ESP_ERR_NO_MEM;
    }
    /* NimBLE NVS 存储（CONFIG_BT_NIMBLE_NVS_PERSIST）要求先初始化 NVS。 */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        (void)nvs_flash_erase();
        nvs_err = nvs_flash_init();
    }
    if (nvs_err != ESP_OK) {
        APP_LOGW(TAG, "nvs init failed, err=%d, ble store unavailable", (int)nvs_err);
    }
    esp_err_t rc = nimble_port_init();
    if (rc != ESP_OK) {
        APP_LOGE(TAG, "nimble port init failed, rc=%d", (int)rc);
        return ESP_FAIL;
    }
    ble_hs_cfg.sync_cb = prv_on_ble_sync;
    ble_hs_cfg.reset_cb = prv_on_ble_reset;
    ble_hs_cfg.gatts_register_cb = NULL;
    /* GATT 服务必须在 Host 任务启动（ble_gatts_start）之前注册，否则不会进入 ATT 数据库。 */
    ble_svc_gap_init();
    ble_svc_gatt_init();
    int gatt_rc = ble_gatts_count_cfg(STAND_NUS_SVCS);
    if (gatt_rc != 0) {
        APP_LOGE(TAG, "gatt service count failed, rc=%d", gatt_rc);
        return prv_rollback_ble_start(ESP_FAIL);
    }
    gatt_rc = ble_gatts_add_svcs(STAND_NUS_SVCS);
    if (gatt_rc != 0) {
        APP_LOGE(TAG, "gatt service add failed, rc=%d", gatt_rc);
        return prv_rollback_ble_start(ESP_FAIL);
    }
    gatt_rc = ble_svc_gap_device_name_set(STAND_ADV_DEVICE_NAME);
    if (gatt_rc != 0) {
        APP_LOGE(TAG, "device name set failed, rc=%d", gatt_rc);
        return prv_rollback_ble_start(ESP_FAIL);
    }
    BaseType_t task_ok = xTaskCreate(prv_stand_task, "stand", STAND_TASK_STACK_BYTES, NULL,
                                     STAND_TASK_PRIORITY, &s_ble.task);
    if (task_ok != pdPASS) {
        APP_LOGE(TAG, "stand task create failed");
        return prv_rollback_ble_start(ESP_ERR_NO_MEM);
    }
    /* NimBLE Host 任务由协议栈自带，应用任务不得占用其栈。 */
    nimble_port_freertos_init(prv_ble_host_task);
    APP_LOGI(TAG, "stand BLE v3 started, device=%s rx_page=%u", STAND_ADV_DEVICE_NAME, (unsigned)sizeof(stand_rx_page_t));
    APP_LOGI(TAG, "nus service uuid configured as 6e400001-b5a3-f393-e0a9-e50e24dcca9e");
    return ESP_OK;
}
