/**
 * @file stand_ble.c
 * @brief 支架 BLE 通道实现：NimBLE NUS 服务、广播、RX 环形缓冲与 stand 周期任务。
 *
 * 数据路径：写特征回调把原始字节放入 RX 环形缓冲（任务安全）；
 * stand 任务每 5 ms 解码并分发到 stand_motion，随后推进运控、
 * 发送通知事件（0xA1/0xA7/0x9B/0x86 应答）并按 66 Hz 上报 0x85 反馈。
 */

#include "stand_ble.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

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
    volatile uint16_t rx_head; /*!< RX 环形缓冲写指针（写回调/Host 任务上下文更新）。 */
    volatile uint16_t rx_tail; /*!< RX 环形缓冲读指针（stand 任务上下文更新）。 */
    uint8_t rx_ring[STAND_RX_RING_BYTES]; /*!< 写特征原始字节缓冲，单生产者单消费者。 */
    TaskHandle_t task;      /*!< stand 周期任务句柄。 */
} s_ble = {
    .conn_handle = BLE_HS_CONN_HANDLE_NONE,
};

/**
 * @brief 写特征访问回调：原始字节放入 RX 环形缓冲，队满丢弃最旧数据。
 *
 * @param[in] attr 属性回调参数。
 * @return 0 表示成功。
 */
static int prv_on_nus_write(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt* ctxt,
                            void* arg) {
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;
    const uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len == 0 || len > STAND_RX_RING_BYTES) {
        return 0;
    }
    for (uint16_t i = 0; i < len; ++i) {
        uint8_t byte = 0;
        if (os_mbuf_copydata(ctxt->om, i, 1, &byte) != 0) {
            break;
        }
        const uint16_t next = (uint16_t)((s_ble.rx_head + 1) % STAND_RX_RING_BYTES);
        if (next == s_ble.rx_tail) {
            s_ble.rx_tail = (uint16_t)((s_ble.rx_tail + 1) % STAND_RX_RING_BYTES); /* 覆盖最旧字节。 */
        }
        s_ble.rx_ring[s_ble.rx_head] = byte;
        s_ble.rx_head = next;
    }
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
 * @return true 表示已提交协议栈。
 */
static bool prv_notify(const uint8_t* bytes, uint8_t len) {
    if (s_ble.conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_ble.notify_ready || len == 0) {
        return false;
    }
    struct os_mbuf* om = ble_hs_mbuf_from_flat(bytes, len);
    if (om == NULL) {
        return false;
    }
    const int rc = ble_gatts_notify_custom(s_ble.conn_handle, s_ble.gatt.notify_handle, om);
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
            s_ble.conn_handle = event->connect.conn_handle;
            s_ble.notify_ready = false;
            stand_motion_set_link(true);
            APP_LOGI(TAG, "central connected");
            prv_request_conn_params(event->connect.conn_handle);
        } else {
            s_ble.conn_handle = BLE_HS_CONN_HANDLE_NONE;
            prv_advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        s_ble.conn_handle = BLE_HS_CONN_HANDLE_NONE;
        s_ble.notify_ready = false;
        stand_motion_set_link(false);
        APP_LOGI(TAG, "central disconnected, reason=0x%x", event->disconnect.reason);
        prv_advertise();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_ble.gatt.notify_handle) {
            s_ble.notify_ready = event->subscribe.cur_notify != 0;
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
    s_ble.conn_handle = BLE_HS_CONN_HANDLE_NONE;
    s_ble.notify_ready = false;
    s_ble.adv_configured = false;
    stand_motion_set_link(false);
}

/**
 * @brief 从 RX 环形缓冲取走一段字节。
 *
 * @param[out] out 输出缓冲。
 * @param[in] max_len 最大取走字节数。
 * @return 实际取走字节数。
 */
static uint16_t prv_rx_dequeue(uint8_t* out, uint16_t max_len) {
    uint16_t count = 0;
    while (s_ble.rx_tail != s_ble.rx_head && count < max_len) {
        out[count++] = s_ble.rx_ring[s_ble.rx_tail];
        s_ble.rx_tail = (uint16_t)((s_ble.rx_tail + 1) % STAND_RX_RING_BYTES);
    }
    return count;
}

/**
 * @brief stand 周期任务：解码分发、运控节拍、事件与反馈上报。
 *
 * @param[in] param 未使用。
 */
static void prv_stand_task(void* param) {
    (void)param;
    static stand_decoder_t decoder;
    static uint8_t chunk[STAND_RX_RING_BYTES];
    static TickType_t last_wake;
    int64_t last_tick_us = esp_timer_get_time();
    uint32_t tick_count = 0;
    int64_t last_wm_log_us = last_tick_us;
    last_wake = xTaskGetTickCount();
    stand_decoder_reset(&decoder);
    for (;;) {
        last_wake = xTaskGetTickCount();
        const int64_t now_us = esp_timer_get_time();
        /* 1) 解码 RX 字节并分发。 */
        const uint16_t n = prv_rx_dequeue(chunk, sizeof(chunk));
        if (n > 0) {
            static stand_frame_t frames[8];
            stand_decode_input_t decode_input = {.data = chunk, .len = n};
            stand_decode_output_t decode_output = {.frames = frames, .capacity = 8, .count = 0};
            stand_decoder_receive(&decoder, &decode_input, &decode_output);
            for (size_t i = 0; i < decode_output.count && i < 8; ++i) {
                stand_motion_handle_frame(&frames[i]);
            }
        }
        /* 2) 运控节拍（100 Hz 伺服 / 轨迹插值，由本任务 5 ms 周期提供）。 */
        const stand_tick_input_t input = {.now_us = now_us, .dt_s = (float)((now_us - last_tick_us) / 1000000.0)};
        last_tick_us = now_us;
        stand_motion_tick(&input);
        /* 3) 通知事件优先发送：先查看队列头，发送成功后再丢弃。 */
        if (s_ble.notify_ready) {
            static stand_frame_t event;
            if (stand_motion_peek_event(&event)) {
                static uint8_t frame_bytes[STAND_FRAME_MAX_SIZE];
                const size_t len = stand_frame_encode(frame_bytes, event.command, event.payload, event.length);
                if (prv_notify(frame_bytes, (uint8_t)len)) {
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
                    (void)prv_notify(feedback, (uint8_t)len);
                }
            }
        }
        /* 每分钟记录一次本任务栈高水位，便于内存风险核查。 */
        if ((now_us - last_wm_log_us) >= STAND_WATERMARK_LOG_PERIOD_MS * 1000LL) {
            last_wm_log_us = now_us;
            APP_LOGI(TAG, "stand task stack hwm=%u bytes", (unsigned)stand_ble_get_stack_high_water_mark());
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

esp_err_t stand_ble_start(void) {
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
        return ESP_FAIL;
    }
    gatt_rc = ble_gatts_add_svcs(STAND_NUS_SVCS);
    if (gatt_rc != 0) {
        APP_LOGE(TAG, "gatt service add failed, rc=%d", gatt_rc);
        return ESP_FAIL;
    }
    gatt_rc = ble_svc_gap_device_name_set(STAND_ADV_DEVICE_NAME);
    if (gatt_rc != 0) {
        APP_LOGE(TAG, "device name set failed, rc=%d", gatt_rc);
        return ESP_FAIL;
    }
    BaseType_t task_ok = xTaskCreate(prv_stand_task, "stand", STAND_TASK_STACK_BYTES, NULL,
                                     STAND_TASK_PRIORITY, &s_ble.task);
    if (task_ok != pdPASS) {
        APP_LOGE(TAG, "stand task create failed");
        return ESP_ERR_NO_MEM;
    }
    /* NimBLE Host 任务由协议栈自带，应用任务不得占用其栈。 */
    nimble_port_freertos_init(prv_ble_host_task);
    APP_LOGI(TAG, "stand ble started, device name %s", STAND_ADV_DEVICE_NAME);
    APP_LOGI(TAG, "nus service uuid configured as 6e400001-b5a3-f393-e0a9-e50e24dcca9e");
    return ESP_OK;
}
