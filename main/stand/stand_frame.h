#ifndef OD_PTZ_STAND_FRAME_H
#define OD_PTZ_STAND_FRAME_H

/**
 * @file stand_frame.h
 * @brief BLE v3 单次写入帧、运动请求和通知的公共线格式。偏移从正文第一个字节开始。
 * 详见 docs/PTZ_STAND_BLE_3AXIS.md。本层不依赖 ESP-IDF，供主机向量测试复用。
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 单次写入最多 253 B，三轴轨迹最多 1 + 8 × (4 + 3 × 12) B。 */
enum {
    STAND_VERSION = 3,
    STAND_SYNC = 0xA5,
    STAND_HEAD = 10,
    STAND_OVERHEAD = 11,
    STAND_MAX_WRITE = 253,
    STAND_MAX_TX = 39,
    STAND_AXIS_COUNT = 3,
    STAND_MASK_ALL = 7,
    STAND_MASK_TRACK = 3,
    STAND_MAX_POINTS = 8,
    STAND_UPLOAD_BYTES = 321,
    STAND_BEAT_MS = 250,
    STAND_LEASE_MS = 1000,
    STAND_WAIT_MS = 500,
    STAND_MIN_MTU = 43,
};

/** C0～C7 由主机写入，D0～D2 由设备通知。 */
enum {
    STAND_SESSION = 0xC0,
    STAND_HEARTBEAT,
    STAND_MOVE,
    STAND_UPDATE,
    STAND_STOP,
    STAND_LIMIT,
    STAND_QUERY,
    STAND_RECOVER,
    STAND_RESULT = 0xD0,
    STAND_STATE,
    STAND_DETAIL,
};

/** 运动和在线样本共用模式号。 */
enum {
    STAND_POSITION = 1,
    STAND_TRAJECTORY,
    STAND_VELOCITY,
    STAND_TRACK,
};

/** D0 的五个阶段，受理后最多只有一个终态。 */
enum {
    STAND_ACCEPTED = 1,
    STAND_DONE,
    STAND_REJECTED,
    STAND_FAILED,
    STAND_CANCELLED,
};

/** D0 原因码与 D2 当前故障码，数值固定为协议 §11.2 的顺序。 */
enum {
    STAND_OK = 0,
    STAND_FORMAT,
    STAND_RANGE,
    STAND_BAD_VERSION,
    STAND_BAD_SESSION,
    STAND_NOT_READY,
    STAND_BUSY,
    STAND_UNSUPPORTED,
    STAND_STALE_ID,
    STAND_NO_RECORD,
    STAND_RX_OVERFLOW,
    STAND_FRAGMENT,
    STAND_FRAG_TIMEOUT,
    STAND_ACK_TIMEOUT,
    STAND_PREP_TIMEOUT,
    STAND_DRIVE,
    STAND_FEEDBACK,
    STAND_STALL,
    STAND_OVERCURRENT,
    STAND_MOVE_TIMEOUT,
    STAND_HEARTBEAT_TIMEOUT,
    STAND_AUTH_TIMEOUT,
    STAND_INPUT_TIMEOUT,
    STAND_STOPPED,
    STAND_CLOSED,
    STAND_STOP_UNCONFIRMED,
    STAND_ZERO_CHANGED,
    STAND_LINK_LOST,
};

/** 公共头的主机表示，禁止直接按内存布局发送。 */
typedef struct {
    uint32_t id;     /*!< 事务号、心跳计数或原运动号。 */
    uint16_t sid;    /*!< 当前会话号，OPEN 请求使用零。 */
    uint8_t command; /*!< 命令字。 */
    uint8_t mask;    /*!< yaw、pitch、roll 分别占低三位。 */
} stand_header_t;

/** 只读正文视图，仅在调用方保留原始写入包期间有效。 */
typedef struct {
    stand_header_t header; /*!< 已解码的公共头。 */
    const uint8_t* body;   /*!< 正文首字节，不含 CRC。 */
    size_t size;           /*!< 正文字节数。 */
} stand_frame_t;

/** 固定容量通知缓冲，先填写偏移 10 起的正文，再封装公共头。 */
typedef struct {
    uint8_t bytes[STAND_MAX_TX]; /*!< 完整通知，实际长度由封包函数返回。 */
} stand_notification_t;

/** 轨迹重组器，一个订阅端只有一次在途上传。 */
typedef struct {
    stand_header_t header;             /*!< id 为零表示无上传。 */
    uint16_t total;                    /*!< 逻辑数据总长。 */
    uint16_t filled;                   /*!< 已收连续字节数。 */
    uint8_t data[STAND_UPLOAD_BYTES];  /*!< 点数和各时间点数据，未收齐禁止执行。 */
} stand_upload_t;

/** @brief 从已检查长度的两个字节读取小端 u16。 */
uint16_t stand_read_u16(const uint8_t* data);
/** @brief 从已检查长度的两个字节读取小端有符号 RPM。 */
int16_t stand_read_i16(const uint8_t* data);
/** @brief 从已检查长度的四个字节读取小端 u32。 */
uint32_t stand_read_u32(const uint8_t* data);
/** @brief 从已检查长度的四个字节读取小端补码角度或切线。 */
int32_t stand_read_i32(const uint8_t* data);
/** @brief 将 value 按小端写入调用者提供的两个字节。 */
void stand_write_u16(uint8_t* data, uint16_t value);
/** @brief 将 value 按小端写入调用者提供的四个字节。 */
void stand_write_u32(uint8_t* data, uint32_t value);
/** @brief 计算 data 前 length 字节的 CRC-8/MAXIM，空指针返回 0。 */
uint8_t stand_frame_crc8(const uint8_t* data, size_t length);
/** @brief 校验一包 bytes，成功时 frame 引用其正文。错误包不留残片。 */
bool stand_frame_decode(const uint8_t* bytes, size_t length, stand_frame_t* frame);
/** @brief 检查已解码上行帧的字段边界和枚举，返回 D0 原因码。 */
uint8_t stand_frame_validate(const stand_frame_t* frame);
/** @brief 对 out 内的正文补全 header 和 CRC，返回整帧长度，失败返回 0。 */
size_t stand_frame_encode(stand_notification_t* out, const stand_header_t* header, size_t body_size);
/** @brief 将一片合法轨迹追加到 upload，失败由调用方终止该次上传。 */
bool stand_upload_append(stand_upload_t* upload, const stand_frame_t* frame);
/** @brief 检查重组完成的点数、时间顺序和末点出切线。 */
bool stand_upload_valid(const stand_upload_t* upload);
/** @brief 返回三轴集合中置位的数量。 */
uint8_t stand_axis_count(uint8_t mask);

#ifdef __cplusplus
}
#endif
#endif /* OD_PTZ_STAND_FRAME_H */
