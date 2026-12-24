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
    output->count = 0;
    for (size_t i = 0; i < input->len; ++i) {
        /* 缓冲以单帧长度为界，敌对噪声下不增长。 */
        if (decoder->pending_len >= STAND_FRAME_MAX_SIZE) {
            prv_slide_to_sync(decoder);
            if (decoder->pending_len >= STAND_FRAME_MAX_SIZE) {
                decoder->pending_len = 0;
            }
        }
        decoder->pending[decoder->pending_len++] = input->data[i];
        for (;;) {
            prv_slide_to_sync(decoder);
            if (decoder->pending_len < 3) {
                break;
            }
            const uint16_t frame_len = (uint16_t)decoder->pending[2] + 4;
            if (decoder->pending_len < frame_len) {
                break;
            }
            if (stand_frame_crc8(decoder->pending, (size_t)frame_len - 1) == decoder->pending[frame_len - 1]) {
                if (output->count < output->capacity) {
                    stand_frame_t* frame = &output->frames[output->count];
                    frame->command = decoder->pending[1];
                    frame->length = decoder->pending[2];
                    memcpy(frame->payload, &decoder->pending[3], decoder->pending[2]);
                }
                ++output->count;
                memmove(decoder->pending, &decoder->pending[frame_len], decoder->pending_len - frame_len);
                decoder->pending_len -= frame_len;
            } else {
                ++decoder->checksum_failures;
                /* 只丢弃同步头一字节，让滑动窗口找到下一个 0xA5。 */
                memmove(decoder->pending, &decoder->pending[1], decoder->pending_len - 1);
                --decoder->pending_len;
            }
        }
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

bool stand_frame_parse_session(const stand_frame_t* frame, bool* enabled) {
    if (frame == NULL || enabled == NULL || frame->command != STAND_CMD_SESSION ||
        frame->length != STAND_SESSION_PAYLOAD_LEN) {
        return false;
    }
    if (prv_read_le16(&frame->payload[0]) != 1) {
        return false;
    }
    *enabled = prv_read_le16(&frame->payload[2]) != 0;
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

bool stand_frame_parse_track_offset(const stand_frame_t* frame, stand_track_offset_t* offset) {
    if (frame == NULL || offset == NULL || frame->command != STAND_CMD_TRACK_OFFSET || frame->length != 7) {
        return false;
    }
    offset->lease = prv_read_le16(&frame->payload[0]);
    offset->offset_x_cdeg = (int16_t)prv_read_le16(&frame->payload[2]);
    offset->offset_y_cdeg = (int16_t)prv_read_le16(&frame->payload[4]);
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
    const uint8_t pos = (uint8_t)(STAND_TRAJECTORY_HEADER_LEN + cursor->offset);
    if (pos == total) {
        return false; /* 正常遍历结束。 */
    }
    if (pos + STAND_TRAJECTORY_BLOCK_HEADER_LEN > total) {
        return false; /* 帧内布局非法：轴块头不完整。 */
    }
    const uint8_t block_axis = p[pos];
    const uint8_t block_count = p[pos + 1];
    const uint16_t block_len =
        (uint16_t)STAND_TRAJECTORY_BLOCK_HEADER_LEN + (uint16_t)block_count * STAND_KEYFRAME_LEN;
    if (pos + block_len > total || block_count > STAND_TRAJECTORY_MAX_KEYFRAMES) {
        return false; /* 帧内布局非法：关键帧越界或超出单帧容量。 */
    }
    uint8_t kf_pos = (uint8_t)(pos + STAND_TRAJECTORY_BLOCK_HEADER_LEN);
    for (uint8_t i = 0; i < block_count; ++i) {
        block->keyframes[i].delta_ms = prv_read_le16(&p[kf_pos]);
        block->keyframes[i].position_cdeg = (int16_t)prv_read_le16(&p[kf_pos + 2]);
        block->keyframes[i].tangent_in = (int16_t)prv_read_le16(&p[kf_pos + 4]);
        block->keyframes[i].tangent_out = (int16_t)prv_read_le16(&p[kf_pos + 6]);
        kf_pos = (uint8_t)(kf_pos + STAND_KEYFRAME_LEN);
    }
    cursor->offset = (uint8_t)(cursor->offset + block_len);
    block->axis_id = block_axis;
    block->count = block_count;
    return true;
}

size_t stand_frame_build_trajectory_ack(uint8_t* out, uint8_t sequence, uint16_t duration_ms) {
    uint8_t payload[STAND_ACK_PAYLOAD_LEN] = {sequence, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    payload[3] = (uint8_t)(duration_ms & 0xFF);
    payload[4] = (uint8_t)((duration_ms >> 8) & 0xFF);
    return stand_frame_encode(out, STAND_CMD_TRAJECTORY_ACK, payload, sizeof(payload));
}

size_t stand_frame_build_axis_done(uint8_t* out, uint8_t sequence, uint8_t axis_or_mask) {
    uint8_t payload[STAND_DONE_PAYLOAD_LEN] = {sequence, 0x00, 0x00, axis_or_mask, 0x00};
    return stand_frame_encode(out, STAND_CMD_AXIS_DONE, payload, sizeof(payload));
}

size_t stand_frame_build_feedback(uint8_t* out, const stand_feedback_t* feedback) {
    uint8_t payload[STAND_FEEDBACK_PAYLOAD_LEN];
    for (uint8_t axis = 0; axis < 3; ++axis) {
        prv_write_le16(&payload[axis * 2], feedback->measured_cdeg[axis]);
        prv_write_le16(&payload[6 + axis * 2], feedback->target_cdeg[axis]);
    }
    payload[12] = (uint8_t)(feedback->queue_remaining_ms & 0xFF);
    payload[13] = (uint8_t)((feedback->queue_remaining_ms >> 8) & 0xFF);
    payload[14] = feedback->status;
    payload[15] = 0x00;
    payload[16] = (uint8_t)(feedback->mcu_clock & 0xFF);
    payload[17] = (uint8_t)((feedback->mcu_clock >> 8) & 0xFF);
    payload[18] = (uint8_t)((feedback->mcu_clock >> 16) & 0xFF);
    payload[19] = (uint8_t)((feedback->mcu_clock >> 24) & 0xFF);
    payload[20] = 0x00;
    return stand_frame_encode(out, STAND_CMD_FEEDBACK, payload, sizeof(payload));
}
