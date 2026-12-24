#ifndef OD_PTZ_STAND_FRAME_H
#define OD_PTZ_STAND_FRAME_H

/**
 * @file stand_frame.h
 * @brief 支架 BLE 线协议纯编解码层：帧格式 [0xA5][cmd][len][payload][crc8]，
 *        CRC-8/MAXIM（反射多项式 0x8C、初值 0、无最终异或）。
 *
 * 本层不依赖任何 ESP-IDF 头文件，可在 PC 主机侧编译并与参考包
 * StandProtocolTests / StandUARTFrameTests 的抓包向量对拍。
 * 字节布局与语义见 docs/PTZ_STAND_BLE_2AXIS.md。
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 帧常量：同步头、命令字与 payload 长度。 */
enum {
    STAND_FRAME_SYNC = 0xA5,
    STAND_FRAME_MAX_PAYLOAD = 255,
    STAND_FRAME_MAX_SIZE = STAND_FRAME_MAX_PAYLOAD + 4,
    STAND_CMD_HEARTBEAT = 0x86,
    STAND_CMD_ENABLE = 0x9A,
    STAND_CMD_SESSION = 0x81,
    STAND_CMD_ATTENTION_ECHO = 0x9B,
    STAND_CMD_TRACK_OFFSET = 0xA6,
    STAND_CMD_TRAJECTORY = 0xA0,
    STAND_CMD_TRAJECTORY_ACK = 0xA1,
    STAND_CMD_AXIS_DONE = 0xA7,
    STAND_CMD_FEEDBACK = 0x85,
    STAND_TRAJECTORY_MAX_KEYFRAMES = 9,
    STAND_FEEDBACK_PAYLOAD_LEN = 21,
    STAND_HEARTBEAT_REPLY_LEN = 2,
    STAND_SESSION_PAYLOAD_LEN = 4,
    STAND_ATTENTION_PAYLOAD_LEN = 10,
    STAND_ATTENTION_ECHO_PAYLOAD_LEN = 11,
    STAND_ACK_PAYLOAD_LEN = 7,
    STAND_DONE_PAYLOAD_LEN = 5,
    STAND_TRAJECTORY_STOP_PAYLOAD_LEN = 4,
    STAND_TRAJECTORY_HEADER_LEN = 4,
    STAND_TRAJECTORY_BLOCK_HEADER_LEN = 2,
    STAND_KEYFRAME_LEN = 8,
    STAND_TRAJECTORY_FRAME_FLAG = 0x01,
    STAND_TRAJECTORY_STOP_FLAG = 0x00,
};

/* 0xA6 租约位掩码：bit1=yaw、bit3=pitch、bit4=roll、bit0=切换标记。 */
enum {
    STAND_LEASE_SWITCH_MARKER = 0x01,
    STAND_LEASE_YAW = 0x02,
    STAND_LEASE_PITCH = 0x08,
    STAND_LEASE_ROLL = 0x10,
};

/* 0x85 反馈字节 14 的状态位：静止就绪值落在参考 App 判据 {17, 33} 内。 */
enum {
    STAND_STATUS_MOVING = 0x01,
    STAND_STATUS_READY = 0x11,
};

/** 单条解码后的帧。 */
typedef struct {
    uint8_t command;                          /*!< 命令字。 */
    uint8_t payload[STAND_FRAME_MAX_PAYLOAD]; /*!< payload 字节。 */
    uint8_t length;                           /*!< payload 字节数。 */
} stand_frame_t;

/** 增量式帧解码器：容忍任意分片、噪声与 CRC 错误后的重新同步。 */
typedef struct {
    uint8_t pending[STAND_FRAME_MAX_SIZE]; /*!< 未完成的接收缓冲，以单帧长度为界。 */
    uint16_t pending_len;                  /*!< 缓冲内有效字节数。 */
    uint32_t checksum_failures;            /*!< CRC 校验失败累计次数。 */
} stand_decoder_t;

/** 解码输入：待解码的一段接收字节。 */
typedef struct {
    const uint8_t* data; /*!< 接收字节。 */
    size_t len;          /*!< 字节数。 */
} stand_decode_input_t;

/** 解码输出：帧数组、容量与实际解码条数。 */
typedef struct {
    stand_frame_t* frames; /*!< 输出帧数组。 */
    size_t capacity;       /*!< 数组容量。 */
    size_t count;          /*!< 实际解码条数。 */
} stand_decode_output_t;

/** A0 轨迹关键帧：[dtMs, posCdeg, tanInCdps, tanOutCdps]。 */
typedef struct {
    uint16_t delta_ms;     /*!< 相对轨迹起点的绝对时刻，单位 ms。 */
    int16_t position_cdeg; /*!< 绝对位置，单位 cdeg。 */
    int16_t tangent_in;    /*!< 入切线，单位 cdps。 */
    int16_t tangent_out;   /*!< 出切线，单位 cdps。 */
} stand_keyframe_t;

/** 0xA6 偏移帧解析结果。 */
typedef struct {
    uint16_t lease;        /*!< 租约位掩码。 */
    int16_t offset_x_cdeg; /*!< 水平偏移，单位 cdeg。 */
    int16_t offset_y_cdeg; /*!< 垂直偏移，单位 cdeg。 */
} stand_track_offset_t;

/** 0x81 'AC' 目标命令解析结果与 0x9B 回显组包输入。 */
typedef struct {
    bool is_switch; /*!< 目标切换标记。 */
    int16_t field_a; /*!< 字段 A（语义未证实，回显用）。 */
    int16_t field_b; /*!< 字段 B（语义未证实，回显用）。 */
} stand_attention_t;

/** A0 帧头解析结果。 */
typedef struct {
    bool is_stop;       /*!< true 表示 4 字节停止/清空帧。 */
    uint8_t sequence;   /*!< seq，0xA1/0xA7 回执对应。 */
    uint8_t axis_mask;  /*!< completionAxisMask。 */
    uint8_t continuation; /*!< 续传标记。 */
} stand_trajectory_header_t;

/** A0 轴块遍历游标：首次遍历前置 0。 */
typedef struct {
    uint8_t offset; /*!< 相对轴块区起点的字节偏移。 */
} stand_block_cursor_t;

/** A0 单个轴块解析结果。 */
typedef struct {
    uint8_t axis_id; /*!< 轴编号。 */
    uint8_t count;   /*!< 关键帧数。 */
    stand_keyframe_t keyframes[STAND_TRAJECTORY_MAX_KEYFRAMES]; /*!< 关键帧序列。 */
} stand_trajectory_block_t;

/** 0x85 反馈组包输入。 */
typedef struct {
    int16_t measured_cdeg[3];     /*!< 三轴实测位置，roll 由调用方给 0。 */
    int16_t target_cdeg[3];       /*!< 三轴目标位置，roll 由调用方给 0。 */
    uint16_t queue_remaining_ms;  /*!< 运动队列剩余毫秒数。 */
    uint8_t status;               /*!< 状态字节（STAND_STATUS_*）。 */
    uint32_t mcu_clock;           /*!< MCU 单调时钟 ticks。 */
} stand_feedback_t;

/**
 * @brief 计算 CRC-8/MAXIM，覆盖除末尾 CRC 外全部字节。
 *
 * @param[in] data 输入字节序列。
 * @param[in] len 字节数。
 * @return CRC-8 校验值。
 */
uint8_t stand_frame_crc8(const uint8_t* data, size_t len);

/**
 * @brief 组包一条完整帧到输出缓冲。
 *
 * @param[out] out 输出缓冲，至少 len + 4 字节。
 * @param[in] command 命令字。
 * @param[in] payload payload 字节，可空（len=0）。
 * @param[in] len payload 字节数，范围 0~255。
 * @return 完整帧字节数；参数非法返回 0。
 */
size_t stand_frame_encode(uint8_t* out, uint8_t command, const uint8_t* payload, uint8_t len);

/**
 * @brief 解码器复位：清空缓冲与校验失败计数。
 *
 * @param[in,out] decoder 解码器状态。
 */
void stand_decoder_reset(stand_decoder_t* decoder);

/**
 * @brief 送入一段接收字节，完整帧写入输出数组。
 *
 * 坏帧被丢弃并滑动重新同步，不阻塞后续帧；解码条数超过容量时
 * 只保留前 capacity 条，output->count 记录实际条数。
 *
 * @param[in,out] decoder 解码器状态。
 * @param[in] input 待解码字节段。
 * @param[in,out] output 帧数组、容量与实际条数。
 */
void stand_decoder_receive(stand_decoder_t* decoder, const stand_decode_input_t* input,
                           stand_decode_output_t* output);

/**
 * @brief 解析 0x81 会话开关帧 payload。
 *
 * @param[in] frame 帧。
 * @param[out] enabled 会话使能输出。
 * @return true 表示为合法的 4 字节会话开关帧。
 */
bool stand_frame_parse_session(const stand_frame_t* frame, bool* enabled);

/**
 * @brief 解析 0x81 'AC' 目标命令 payload（10 字节）。
 *
 * @param[in] frame 帧。
 * @param[out] attention 解析结果输出。
 * @return true 表示为合法的 'AC' 帧。
 */
bool stand_frame_parse_attention(const stand_frame_t* frame, stand_attention_t* attention);

/**
 * @brief 组包 0x9B 'AC' 回显应答。
 *
 * @param[out] out 输出缓冲，至少 11 + 4 字节。
 * @param[in] attention 回显内容。
 * @return 完整帧字节数。
 */
size_t stand_frame_build_attention_echo(uint8_t* out, const stand_attention_t* attention);

/**
 * @brief 解析 0xA6 跟踪偏移帧 payload（7 字节）。
 *
 * @param[in] frame 帧。
 * @param[out] offset 解析结果输出。
 * @return true 表示为合法 A6 帧。
 */
bool stand_frame_parse_track_offset(const stand_frame_t* frame, stand_track_offset_t* offset);

/**
 * @brief 解析 A0 轨迹帧帧头。
 *
 * @param[in] frame 帧。
 * @param[out] header 帧头解析结果输出。
 * @return true 表示帧头合法。
 */
bool stand_frame_parse_trajectory_header(const stand_frame_t* frame, stand_trajectory_header_t* header);

/**
 * @brief 按序提取 A0 帧中的下一个轴块。
 *
 * 调用前把 cursor->offset 置 0，之后重复调用直到返回 false；
 * 帧内布局非法时返回 false 并终止遍历。
 *
 * @param[in] frame 帧。
 * @param[in,out] cursor 轴块游标。
 * @param[out] block 轴块解析结果输出。
 * @return true 表示取到一个合法轴块；false 表示遍历结束或帧内布局非法。
 */
bool stand_frame_next_trajectory_block(const stand_frame_t* frame, stand_block_cursor_t* cursor,
                                       stand_trajectory_block_t* block);

/**
 * @brief 组包 0xA1 轨迹确认应答。
 *
 * @param[out] out 输出缓冲，至少 7 + 4 字节。
 * @param[in] sequence seq。
 * @param[in] duration_ms 预计执行时长。
 * @return 完整帧字节数。
 */
size_t stand_frame_build_trajectory_ack(uint8_t* out, uint8_t sequence, uint16_t duration_ms);

/**
 * @brief 组包 0xA7 按轴完成通知。
 *
 * @param[out] out 输出缓冲，至少 5 + 4 字节。
 * @param[in] sequence seq。
 * @param[in] axis_or_mask 完成轴或掩码。
 * @return 完整帧字节数。
 */
size_t stand_frame_build_axis_done(uint8_t* out, uint8_t sequence, uint8_t axis_or_mask);

/**
 * @brief 组包 0x85 电机状态反馈（21 字节 payload）。
 *
 * @param[out] out 输出缓冲，至少 21 + 4 字节。
 * @param[in] feedback 反馈内容。
 * @return 完整帧字节数。
 */
size_t stand_frame_build_feedback(uint8_t* out, const stand_feedback_t* feedback);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_STAND_FRAME_H */
