/**
 * @file stand_ble.c
 * @brief 支架 BLE 通道实现：NimBLE NUS 服务、广播、RX 环形缓冲与 stand 周期任务。
 *
 * 数据路径：写特征回调把原始字节放入 RX 环形缓冲（任务安全）；
 * stand 任务每 5 ms 解码并分发到 stand_motion，随后推进运控、
 * 发送通知事件（0xA1/0xA7/0xA8/0x9B/0x86 应答）并按 66 Hz 上报 0x85 反馈。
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

/* stand 周期任务：5 ms 节拍，3 拍一次 0x85 上报（66 Hz）。 */
enum {
    STAND_TASK_STACK_BYTES = 3072,
    STAND_TASK_PRIORITY = 3,
    STAND_TASK_PERIOD_MS = 5,
    STAND_FEEDBACK_EVERY_TICKS = 3,
    STAND_RX_RING_BYTES = 256,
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

/** BLE 通道全局状态。 */
static struct {
    stand_gatt_handles_t gatt;
    uint16_t conn_handle;   /*!< 当前连接句柄，0xFFFF 表示未连接。 */
    bool notify_ready;      /*!< 对端已订阅 TX Notify。 */
    bool adv_configured;    /*!< 扩展广播实例已完成配置（数据与扫描响应已写入）。 */
    uint32_t generation;    /*!< 使重连前的残帧失效。 */
    uint16_t rx_head; /*!< RX 环形缓冲写指针（写回调/Host 任务上下文更新）。 */
    uint16_t rx_tail; /*!< RX 环形缓冲读指针（stand 任务上下文更新）。 */
    uint8_t rx_ring[STAND_RX_RING_BYTES]; /*!< 写特征原始字节缓冲，单生产者单消费者。 */
    TaskHandle_t task;      /*!< stand 周期任务句柄。 */
} s_ble = {
    .conn_handle = BLE_HS_CONN_HANDLE_NONE,
};

/* 仅 Host 任务切换连接代号，清空环形区，并通知运控层使旧会话失效。 */
static void prv_set_link(uint16_t handle, bool subscribed) {
    portENTER_CRITICAL(&s_rx_lock);
    s_ble.conn_handle = handle;
    s_ble.notify_ready = subscribed;
    s_ble.rx_head = 0U;
    s_ble.rx_tail = 0U;
    const uint32_t generation = ++s_ble.generation;
    portEXIT_CRITICAL(&s_rx_lock);
    stand_motion_set_link(subscribed, generation);
}

/* 单生产者先写空闲区，最后发布 head。容量不足时终止旧运动，避免拼接被截断的指令。 */
static int prv_on_nus_write(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt* ctxt,
                            void* arg) {
    (void)attr_handle;
    (void)arg;
    const uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    portENTER_CRITICAL(&s_rx_lock);
    const bool active = s_ble.notify_ready && (conn_handle == s_ble.conn_handle);
    const uint16_t head = s_ble.rx_head;
    const uint16_t free_bytes = (s_ble.rx_tail + STAND_RX_RING_BYTES - head - 1U) % STAND_RX_RING_BYTES;
    portEXIT_CRITICAL(&s_rx_lock);
    if (!active || (len == 0U)) {
        return 0;
    }
    const uint16_t first = len < STAND_RX_RING_BYTES - head ? len : STAND_RX_RING_BYTES - head;
    if ((len > free_bytes) || (os_mbuf_copydata(ctxt->om, 0, first, &s_ble.rx_ring[head]) != 0) ||
        ((len > first) && (os_mbuf_copydata(ctxt->om, first, len - first, s_ble.rx_ring) != 0))) {
        /* 保留当前订阅以便上报原请求失败，但切换接收代号丢弃残帧。 */
        prv_set_link(conn_handle, true);
        APP_LOGW(TAG, "RX overflow, motion cancelled and enable reset, bytes=%u", (unsigned)len);
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    portENTER_CRITICAL(&s_rx_lock);
    s_ble.rx_head = (uint16_t)((head + len) % STAND_RX_RING_BYTES);
    portEXIT_CRITICAL(&s_rx_lock);
    return 0;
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
            /* 订阅后再接收运动命令，保证存在回执通道。 */
            prv_set_link(event->connect.conn_handle, false);
            APP_LOGI(TAG, "central connected");
            prv_request_conn_params(event->connect.conn_handle);
        } else {
            prv_set_link(BLE_HS_CONN_HANDLE_NONE, false);
            prv_advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        prv_set_link(BLE_HS_CONN_HANDLE_NONE, false);
        APP_LOGI(TAG, "central disconnected, reason=0x%x", event->disconnect.reason);
        prv_advertise();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_ble.gatt.notify_handle) {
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

/* 取包与连接代号在同一个临界区内读取，避免新旧连接之间拼帧。 */
static uint16_t prv_rx_dequeue(uint8_t* out, uint32_t* generation) {
    uint16_t count = 0U;
    portENTER_CRITICAL(&s_rx_lock);
    *generation = s_ble.generation;
    while (s_ble.rx_tail != s_ble.rx_head) {
        out[count++] = s_ble.rx_ring[s_ble.rx_tail];
        s_ble.rx_tail = (uint16_t)((s_ble.rx_tail + 1U) % STAND_RX_RING_BYTES);
    }
    portEXIT_CRITICAL(&s_rx_lock);
    return count;
}

/* 单帧复用解码缓冲，满批后按实际消费字节继续，尾部 STOP 不受前八帧数量限制。 */
static uint32_t prv_dispatch_rx(void) {
    static stand_decoder_t decoder;
    static stand_frame_t frame;
    static uint8_t chunk[STAND_RX_RING_BYTES];
    static uint32_t last_generation;
    uint32_t generation = 0U;
    const uint16_t n = prv_rx_dequeue(chunk, &generation);
    if (last_generation != generation) {
        stand_decoder_reset(&decoder);
        last_generation = generation;
    }
    stand_decode_input_t input = {.data = chunk, .len = n};
    stand_decode_output_t output = {.frames = &frame, .capacity = 1U};
    do {
        stand_decoder_receive(&decoder, &input, &output);
        if (output.count != 0U) {
            stand_motion_handle_frame(&frame, generation);
        }
        input.data += output.consumed;
        input.len -= output.consumed;
    } while (output.count != 0U);
    return generation;
}

/**
 * @brief stand 周期任务：解码分发、运控节拍、事件与反馈上报。
 *
 * @param[in] param 未使用。
 */
static void prv_stand_task(void* param) {
    (void)param;
    static TickType_t last_wake;
    int64_t last_tick_us = esp_timer_get_time();
    uint32_t tick_count = 0;
    int64_t last_wm_log_us = last_tick_us;
    last_wake = xTaskGetTickCount();
    for (;;) {
        last_wake = xTaskGetTickCount();
        /* 先处理本轮全部指令，再以当前单调时间推进 5 ms 运控节拍。 */
        const uint32_t generation = prv_dispatch_rx();
        const int64_t now_us = esp_timer_get_time();
        const stand_tick_input_t input = {.now_us = now_us, .dt_s = (float)((now_us - last_tick_us) / 1000000.0)};
        last_tick_us = now_us;
        stand_motion_tick(&input);
        /* 3) 通知事件优先发送：先查看队列头，发送成功后再丢弃。 */
        portENTER_CRITICAL(&s_rx_lock);
        const bool subscribed = s_ble.notify_ready && (generation == s_ble.generation);
        portEXIT_CRITICAL(&s_rx_lock);
        if (subscribed) {
            static stand_frame_t event;
            if (stand_motion_peek_event(&event)) {
                static uint8_t frame_bytes[STAND_FRAME_MAX_SIZE];
                const size_t len = stand_frame_encode(frame_bytes, event.command, event.payload, event.length);
                if (prv_notify(frame_bytes, (uint8_t)len, generation)) {
                    (void)stand_motion_pop_event(&event);
                } else {
                    APP_LOGD(TAG, "event notify deferred");
                }
            }
            /* 4) 每 3 拍上报一次 0x85（66 Hz）。 */
            ++tick_count;
            if (tick_count % STAND_FEEDBACK_EVERY_TICKS == 0) {
                static uint8_t feedback[STAND_FRAME_MAX_SIZE];
                const size_t len = stand_motion_build_feedback(feedback, now_us);
                if (len > 0) {
                    (void)prv_notify(feedback, (uint8_t)len, generation);
                }
            }
        }
        /* 每分钟记录一次本任务栈高水位，便于内存风险核查。 */
        if ((now_us - last_wm_log_us) >= STAND_WATERMARK_LOG_PERIOD_MS * 1000LL) {
            last_wm_log_us = now_us;
            /* 两个任务的最低栈余量和堆统计共用原有的分钟周期。 */
            APP_LOGD(TAG, "stand_hwm=%u brushed_hwm=%u heap=%u heap_min=%u",
                     (unsigned)stand_ble_get_stack_high_water_mark(),
                     (unsigned)brushed_motor_get_stack_high_water_mark(),
                     (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size());
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(STAND_TASK_PERIOD_MS));
    }
}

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

/* 重复启动复用已有任务；没有运控锁时禁止启动 BLE 命令入口。 */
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
    APP_LOGI(TAG, "stand ble started, device name %s", STAND_ADV_DEVICE_NAME);
    APP_LOGI(TAG, "nus service uuid configured as 6e400001-b5a3-f393-e0a9-e50e24dcca9e");
    return ESP_OK;
}
