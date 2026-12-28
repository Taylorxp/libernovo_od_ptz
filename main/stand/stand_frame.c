/**
 * @file stand_frame.c
 * @brief 支架 BLE 线协议纯编解码层实现：CRC-8/MAXIM、帧组包与增量解码。
 *
 * 解码语义与参考包 StandUARTDecoder 对齐：任意分片重组、噪声滑动丢弃、
 * CRC 错误后从下一个同步头重新同步、缓冲以单帧长度为界。
 */

#include "stand_frame.h"

#include <string.h>

/* CRC-8/MAXIM：逐字节反射移位，多项式 0x8C、初值 0、无最终异或。 */
uint8_t stand_frame_crc8(const uint8_t* data, size_t len) {
    uint8_t value = 0;
    for (size_t i = 0; i < len; ++i) {
        value ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            value = (value >> 1) ^ ((value & 0x01) ? 0x8C : 0x00);
        }
    }
    return value;
}

size_t stand_frame_encode(uint8_t* out, uint8_t command, const uint8_t* payload, uint8_t len) {
    if (out == NULL || (payload == NULL && len > 0)) {
        return 0;
    }
    out[0] = STAND_FRAME_SYNC;
    out[1] = command;
    out[2] = len;
    if (len > 0) {
        memcpy(&out[3], payload, len);
    }
    out[3 + len] = stand_frame_crc8(out, (size_t)len + 3);
    return (size_t)len + 4;
}

void stand_decoder_reset(stand_decoder_t* decoder) {
    if (decoder == NULL) {
        return;
    }
    decoder->pending_len = 0;
    decoder->checksum_failures = 0;
}

/* 把 pending 中首个同步头之前的噪声字节丢弃，滑动窗口。 */
static void prv_slide_to_sync(stand_decoder_t* decoder) {
    uint16_t start = 0;
    while (start < decoder->pending_len && decoder->pending[start] != STAND_FRAME_SYNC) {
        ++start;
    }
    if (start > 0) {
        memmove(decoder->pending, &decoder->pending[start], decoder->pending_len - start);
        decoder->pending_len -= start;
    }
}

void stand_decoder_receive(stand_decoder_t* decoder, const stand_decode_input_t* input,
                           stand_decode_output_t* output) {
    if (decoder == NULL || input == NULL || output == NULL || output->frames == NULL) {
        return;
    }
    /* 每次最多交付 capacity 帧，调用方可复用小缓冲，不丢弃同一批中的停止帧。 */
    output->count = 0;
    output->consumed = 0;
    if ((input->data == NULL) && (input->len != 0U)) {
        return;
    }
    while (output->count < output->capacity) {
        prv_slide_to_sync(decoder);
        if (decoder->pending_len >= 3U) {
            const uint16_t frame_len = (uint16_t)decoder->pending[2] + 4;
            if (decoder->pending_len >= frame_len) {
                uint16_t removed = 1U;
                if (stand_frame_crc8(decoder->pending, frame_len - 1U) == decoder->pending[frame_len - 1U]) {
                    stand_frame_t* frame = &output->frames[output->count];
                    frame->command = decoder->pending[1];
                    frame->length = decoder->pending[2];
                    memcpy(frame->payload, &decoder->pending[3], frame->length);
                    ++output->count;
                    removed = frame_len;
                } else {
                    ++decoder->checksum_failures;
                }
                decoder->pending_len -= removed;
                memmove(decoder->pending, &decoder->pending[removed], decoder->pending_len);
                continue;
            }
        }
        /* len 为 u8，完整帧最多 259 字节，满帧一定已在上方消费。 */
        if (output->consumed == input->len) {
            break;
        }
        decoder->pending[decoder->pending_len++] = input->data[output->consumed++];
    }
}

/* 读取小端 u16。 */
static uint16_t prv_read_le16(const uint8_t* p) {
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

/* 写入小端 i16。 */
static void prv_write_le16(uint8_t* p, int16_t value) {
    p[0] = (uint8_t)((uint16_t)value & 0xFF);
    p[1] = (uint8_t)(((uint16_t)value >> 8) & 0xFF);
}

/* 读取小端 u32。 */
static uint32_t prv_read_le32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* 写入小端 u32。 */
static void prv_write_le32(uint8_t* p, uint32_t value) {
    p[0] = (uint8_t)(value & 0xFF);
    p[1] = (uint8_t)((value >> 8) & 0xFF);
    p[2] = (uint8_t)((value >> 16) & 0xFF);
    p[3] = (uint8_t)((value >> 24) & 0xFF);
}

bool stand_frame_parse_session(const stand_frame_t* frame, bool* enabled) {
    if (frame == NULL || enabled == NULL || frame->command != STAND_CMD_SESSION ||
        frame->length != STAND_SESSION_PAYLOAD_LEN) {
        return false;
    }
    if (prv_read_le16(&frame->payload[0]) != 1) {
        return false;
    }
    /* 只接收协议定义的关闭和开启值。 */
    const uint16_t value = prv_read_le16(&frame->payload[2]);
    if (value > 1U) {
        return false;
    }
    *enabled = value == 1U;
    return true;
}

bool stand_frame_parse_attention(const stand_frame_t* frame, stand_attention_t* attention) {
    if (frame == NULL || attention == NULL || frame->command != STAND_CMD_SESSION ||
        frame->length != STAND_ATTENTION_PAYLOAD_LEN) {
        return false;
    }
    if (prv_read_le16(&frame->payload[0]) != 1 || frame->payload[4] != 0x41 || frame->payload[5] != 0x43) {
        return false;
    }
    attention->is_switch = prv_read_le16(&frame->payload[2]) != 0;
    attention->field_a = (int16_t)prv_read_le16(&frame->payload[6]);
    attention->field_b = (int16_t)prv_read_le16(&frame->payload[8]);
    return true;
}

size_t stand_frame_build_attention_echo(uint8_t* out, const stand_attention_t* attention) {
    uint8_t payload[STAND_ATTENTION_ECHO_PAYLOAD_LEN];
    payload[0] = 0x41;
    payload[1] = 0x43;
    payload[2] = attention->is_switch ? 0x01 : 0x00;
    payload[3] = 0x00;
    payload[4] = 0x00;
    payload[5] = 0x00;
    prv_write_le16(&payload[6], attention->field_a);
    prv_write_le16(&payload[8], attention->field_b);
    payload[10] = 0x00;
    return stand_frame_encode(out, STAND_CMD_ATTENTION_ECHO, payload, sizeof(payload));
}

bool stand_frame_parse_direct_angle(const stand_frame_t* frame, stand_direct_angle_t* command) {
    if (frame == NULL || command == NULL || frame->command != STAND_CMD_DIRECT_ANGLE ||
        frame->length != STAND_DIRECT_ANGLE_PAYLOAD_LEN) {
        return false;
    }
    const uint8_t axis = frame->payload[1];
    const uint8_t flags = frame->payload[2];
    if ((axis >= STAND_DIRECT_AXIS_COUNT) || ((flags & (uint8_t)~STAND_DIRECT_ANGLE_FLAG_RELATIVE) != 0U)) {
        return false;
    }
    command->sequence = frame->payload[0];
    command->axis_id = axis;
    command->relative = (flags & STAND_DIRECT_ANGLE_FLAG_RELATIVE) != 0U;
    command->value_cdeg = (int32_t)prv_read_le32(&frame->payload[3]);
    command->duration_ms = prv_read_le32(&frame->payload[7]);
    return true;
}

bool stand_frame_parse_direct_speed(const stand_frame_t* frame, stand_direct_speed_t* command) {
    if (frame == NULL || command == NULL || frame->command != STAND_CMD_DIRECT_SPEED ||
        frame->length != STAND_DIRECT_SPEED_PAYLOAD_LEN) {
        return false;
    }
    const uint8_t axis = frame->payload[1];
    if (axis >= STAND_DIRECT_AXIS_COUNT) {
        return false;
    }
    command->sequence = frame->payload[0];
    command->axis_id = axis;
    command->rpm = (int16_t)prv_read_le16(&frame->payload[2]);
    command->duration_ms = prv_read_le32(&frame->payload[4]);
    return true;
}

bool stand_frame_parse_speed_limit(const stand_frame_t* frame, stand_speed_limit_t* command) {
    if (frame == NULL || command == NULL || frame->command != STAND_CMD_SPEED_LIMIT ||
        frame->length != STAND_SPEED_LIMIT_PAYLOAD_LEN) {
        return false;
    }
    const uint8_t axis = frame->payload[1];
    if (axis >= STAND_DIRECT_AXIS_COUNT) {
        return false;
    }
    command->sequence = frame->payload[0];
    command->axis_id = axis;
    command->limit_rpm = prv_read_le16(&frame->payload[2]);
    return true;
}

size_t stand_frame_build_speed_limit_ack(uint8_t* out, const stand_speed_limit_t* command) {
    if (out == NULL || command == NULL) {
        return 0U;
    }
    uint8_t payload[STAND_SPEED_LIMIT_PAYLOAD_LEN];
    payload[0] = command->sequence;
    payload[1] = command->axis_id;
    prv_write_le16(&payload[2], (int16_t)command->limit_rpm);
    return stand_frame_encode(out, STAND_CMD_SPEED_LIMIT_ACK, payload, sizeof(payload));
}

bool stand_frame_parse_track_offset(const stand_frame_t* frame, stand_track_offset_t* offset) {
    if (frame == NULL || offset == NULL || frame->command != STAND_CMD_TRACK_OFFSET ||
        frame->length != STAND_TRACK_OFFSET_PAYLOAD_LEN) {
        return false;
    }
    offset->lease = prv_read_le16(&frame->payload[0]);
    offset->offset_x_cdeg = (int32_t)prv_read_le32(&frame->payload[2]);
    offset->offset_y_cdeg = (int32_t)prv_read_le32(&frame->payload[6]);
    return true;
}

bool stand_frame_parse_trajectory_header(const stand_frame_t* frame, stand_trajectory_header_t* header) {
    if (frame == NULL || header == NULL || frame->command != STAND_CMD_TRAJECTORY) {
        return false;
    }
    if (frame->length == STAND_TRAJECTORY_STOP_PAYLOAD_LEN && frame->payload[0] == STAND_TRAJECTORY_STOP_FLAG) {
        header->is_stop = true;
        header->sequence = frame->payload[1];
        header->axis_mask = frame->payload[2];
        header->continuation = frame->payload[3];
        return true;
    }
    if (frame->length < STAND_TRAJECTORY_HEADER_LEN + STAND_TRAJECTORY_BLOCK_HEADER_LEN ||
        frame->payload[0] != STAND_TRAJECTORY_FRAME_FLAG) {
        return false;
    }
    header->is_stop = false;
    header->sequence = frame->payload[1];
    header->axis_mask = frame->payload[2];
    header->continuation = frame->payload[3];
    return true;
}

bool stand_frame_next_trajectory_block(const stand_frame_t* frame, stand_block_cursor_t* cursor,
                                       stand_trajectory_block_t* block) {
    if (frame == NULL || cursor == NULL || block == NULL || frame->command != STAND_CMD_TRAJECTORY ||
        frame->payload[0] != STAND_TRAJECTORY_FRAME_FLAG) {
        return false;
    }
    const uint8_t* p = frame->payload;
    const uint8_t total = frame->length;
    if (total < STAND_TRAJECTORY_HEADER_LEN) {
        return false;
    }
    /* 游标与帧头相加后再比较，避免 u8 回绕。 */
    const size_t pos = STAND_TRAJECTORY_HEADER_LEN + (size_t)cursor->offset;
    if (pos == total) {
        return false; /* 正常遍历结束。 */
    }
    if (pos + STAND_TRAJECTORY_BLOCK_HEADER_LEN > total) {
        return false; /* 帧内布局非法：轴块头不完整。 */
    }
    const uint8_t block_axis = p[pos];
    const uint8_t block_count = p[pos + 1];
    const size_t block_len =
        (size_t)STAND_TRAJECTORY_BLOCK_HEADER_LEN + (size_t)block_count * STAND_KEYFRAME_LEN;
    if (pos + block_len > total || block_count > STAND_TRAJECTORY_MAX_KEYFRAMES) {
        return false; /* 帧内布局非法：关键帧越界或超出单帧容量。 */
    }
    size_t kf_pos = pos + STAND_TRAJECTORY_BLOCK_HEADER_LEN;
    for (uint8_t i = 0; i < block_count; ++i) {
        block->keyframes[i].delta_ms = prv_read_le32(&p[kf_pos]);
        block->keyframes[i].position_cdeg = (int32_t)prv_read_le32(&p[kf_pos + 4]);
        block->keyframes[i].tangent_in = (int32_t)prv_read_le32(&p[kf_pos + 8]);
        block->keyframes[i].tangent_out = (int32_t)prv_read_le32(&p[kf_pos + 12]);
        kf_pos += STAND_KEYFRAME_LEN;
    }
    cursor->offset = (uint8_t)(cursor->offset + block_len);
    block->axis_id = block_axis;
    block->count = block_count;
    return true;
}

/* 校验全部轴之后才允许上层装填，游标必须恰好抵达帧尾。 */
bool stand_frame_validate_trajectory(const stand_frame_t* frame, stand_trajectory_header_t* header) {
    if (!stand_frame_parse_trajectory_header(frame, header)) {
        return false;
    }
    if (header->is_stop) {
        return (header->axis_mask == 0U) && (header->continuation == 0U);
    }
    if ((header->axis_mask == 0U) || (header->axis_mask > 7U) || (header->continuation > 1U)) {
        return false;
    }
    stand_block_cursor_t cursor = {0};
    stand_trajectory_block_t block;
    uint8_t seen = 0U;
    while (stand_frame_next_trajectory_block(frame, &cursor, &block)) {
        if ((block.axis_id >= 3U) || (block.count < 2U) || (block.keyframes[0].delta_ms != 0U)) {
            return false;
        }
        const uint8_t bit = (uint8_t)(1U << block.axis_id);
        if ((seen & bit) != 0U) {
            return false;
        }
        seen |= bit;
        for (uint8_t i = 1U; i < block.count; ++i) {
            if (block.keyframes[i].delta_ms <= block.keyframes[i - 1U].delta_ms) {
                return false;
            }
        }
    }
    return (seen == header->axis_mask) && (cursor.offset + STAND_TRAJECTORY_HEADER_LEN == frame->length);
}

/* 受理回执：seq + 2 字节保留 + u32 预计时长 + 2 字节保留。 */
size_t stand_frame_build_trajectory_ack(uint8_t* out, uint8_t sequence, uint32_t duration_ms) {
    uint8_t payload[STAND_ACK_PAYLOAD_LEN] = {sequence, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    prv_write_le32(&payload[3], duration_ms);
    return stand_frame_encode(out, STAND_CMD_TRAJECTORY_ACK, payload, sizeof(payload));
}

size_t stand_frame_build_axis_done(uint8_t* out, uint8_t sequence, uint8_t axis_or_mask) {
    uint8_t payload[STAND_DONE_PAYLOAD_LEN] = {sequence, 0x00, 0x00, axis_or_mask, 0x00};
    return stand_frame_encode(out, STAND_CMD_AXIS_DONE, payload, sizeof(payload));
}

/* 原序号、请求掩码、阶段、原因、触发掩码均占一个字节。 */
size_t stand_frame_build_motion_error(uint8_t* out, const stand_motion_failure_t* failure) {
    if ((out == NULL) || (failure == NULL) || (failure->reason <= STAND_ERROR_NONE) ||
        (failure->reason > STAND_ERROR_RX_OVERFLOW)) {
        return 0U;
    }
    const uint8_t payload[STAND_MOTION_ERROR_LEN] = {
        failure->sequence, failure->mask, failure->accepted ? 1U : 0U, (uint8_t)failure->reason, failure->cause_mask,
    };
    return stand_frame_encode(out, STAND_CMD_MOTION_ERROR, payload, sizeof(payload));
}

/* 0x85 反馈：三轴 i32 角度 + u32 剩余时间 + 状态/时钟，支持多圈。 */
size_t stand_frame_build_feedback(uint8_t* out, const stand_feedback_t* feedback) {
    if (out == NULL || feedback == NULL) {
        return 0U;
    }
    uint8_t payload[STAND_FEEDBACK_PAYLOAD_LEN];
    for (uint8_t axis = 0; axis < 3; ++axis) {
        prv_write_le32(&payload[axis * 4], (uint32_t)feedback->measured_cdeg[axis]);
        prv_write_le32(&payload[12 + axis * 4], (uint32_t)feedback->target_cdeg[axis]);
    }
    prv_write_le32(&payload[24], feedback->queue_remaining_ms);
    payload[28] = feedback->status;
    payload[29] = 0x00;
    prv_write_le32(&payload[30], feedback->mcu_clock);
    payload[34] = 0x00;
    return stand_frame_encode(out, STAND_CMD_FEEDBACK, payload, sizeof(payload));
}
