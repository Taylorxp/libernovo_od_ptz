/**
 * @file stand_frame_test.c
 * @brief BLE v3 独立线协议测试。使用主协议原始字节，主机运行不依赖 ESP-IDF。
 * 手工验证命令见 State/current.md。
 */
#include "stand_frame.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* 文档第 1、4～12 节的固定向量，不调用待测编码器生成期望值。 */
static const uint8_t s_open[] = {
    0xA5, 0xC0, 0x09, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x03,
    0xA9,
};
static const uint8_t s_beat[] = {
    0xA5, 0xC1, 0x0F, 0x34, 0x12, 0x09, 0x00, 0x00, 0x00, 0x00, 0x1F, 0x00,
    0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0xA0,
};
static const uint8_t s_move[] = {
    0xA5, 0xC2, 0x19, 0x34, 0x12, 0x0B, 0x00, 0x00, 0x00, 0x07, 0x01, 0x00,
    0xE8, 0x03, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x9C, 0xFF, 0xFF, 0xFF,
    0xC8, 0x00, 0x00, 0x00, 0xA6,
};
static const uint8_t s_update[] = {
    0xA5, 0xC3, 0x0E, 0x34, 0x12, 0x0E, 0x00, 0x00, 0x00, 0x04, 0x03, 0x01,
    0x00, 0x00, 0x00, 0xFD, 0xFF, 0xCA,
};
static const uint8_t s_stop[] = {
    0xA5, 0xC4, 0x07, 0x34, 0x12, 0xCB, 0x00, 0x00, 0x00, 0x02, 0x29,
};
static const uint8_t s_limit[] = {
    0xA5, 0xC5, 0x0A, 0x34, 0x12, 0x2A, 0x00, 0x00, 0x00, 0x02, 0x02, 0x0C,
    0x00, 0x14,
};
static const uint8_t s_query[] = {
    0xA5, 0xC6, 0x0C, 0x34, 0x12, 0x35, 0x00, 0x00, 0x00, 0x00, 0x03, 0x0B,
    0x00, 0x00, 0x00, 0x4D,
};
static const uint8_t s_result[] = {
    0xA5, 0xD0, 0x0B, 0x34, 0x12, 0x03, 0x00, 0x00, 0x00, 0x01, 0xC2, 0x01,
    0x00, 0x00, 0xE4,
};
static const uint8_t s_state[] = {
    0xA5, 0xD1, 0x22, 0x34, 0x12, 0x09, 0x00, 0x00, 0x00, 0x07, 0x64, 0x00,
    0x00, 0x00, 0x1F, 0x00, 0x00, 0x00, 0x02, 0xCE, 0xFF, 0xFF, 0xFF, 0x1F,
    0x00, 0x00, 0x00, 0x02, 0x14, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00,
    0x02, 0x88,
};
static const uint8_t s_caps[] = {
    0xA5, 0xD2, 0x21, 0x34, 0x12, 0x01, 0x00, 0x00, 0x00, 0x07, 0x01, 0x03,
    0x03, 0x08, 0xFA, 0x00, 0xE8, 0x03, 0xE8, 0x03, 0xF4, 0x01, 0x41, 0x01,
    0x01, 0x00, 0xB8, 0x0B, 0x01, 0x00, 0x15, 0x00, 0x01, 0x00, 0xB8, 0x0B,
    0xCA,
};
static const uint8_t s_axis[] = {
    0xA5, 0xD2, 0x23, 0x34, 0x12, 0x10, 0x00, 0x00, 0x00, 0x04, 0x02, 0x02,
    0x03, 0x04, 0x1F, 0x00, 0x0E, 0x00, 0x00, 0x00, 0xFD, 0xFF, 0xFF, 0xFF,
    0x3C, 0xF6, 0xFF, 0xFF, 0x7E, 0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00,
    0x00, 0x00, 0xDB,
};
static const uint8_t s_first[] = {
    0xA5, 0xC2, 0x24, 0x34, 0x12, 0x0C, 0x00, 0x00, 0x00, 0x03, 0x02, 0x39,
    0x00, 0x00, 0x00, 0x02, 0xE8, 0x03, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x9C, 0xFF, 0xFF, 0xFF,
    0x00, 0x00, 0x00, 0x89,
};
static const uint8_t s_middle[] = {
    0xA5, 0xC2, 0x24, 0x34, 0x12, 0x0C, 0x00, 0x00, 0x00, 0x03, 0x02, 0x39,
    0x00, 0x18, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xD0, 0x07, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x43,
};
static const uint8_t s_last[] = {
    0xA5, 0xC2, 0x15, 0x34, 0x12, 0x0C, 0x00, 0x00, 0x00, 0x03, 0x02, 0x39,
    0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x6A,
};

/* 可信事务正文应通过字段校验。 */
static stand_frame_t prv_decode(const uint8_t* bytes, size_t length) {
    stand_frame_t frame = {0};
    assert(stand_frame_decode(bytes, length, &frame));
    assert(stand_frame_validate(&frame) == STAND_OK);
    return frame;
}

/* 通知反向编码后必须与完整原包一致。 */
static void prv_check_notify(const uint8_t* bytes, size_t length) {
    stand_notification_t packet = {0};
    stand_frame_t frame = {0};
    assert(stand_frame_decode(bytes, length, &frame));
    memcpy(packet.bytes + STAND_HEAD, frame.body, frame.size);
    assert(stand_frame_encode(&packet, &frame.header, frame.size) == length);
    assert(memcmp(packet.bytes, bytes, length) == 0);
}

/* 丢弃截断、粘包、错误 CRC；后一条 STOP 能独立解码。 */
static void prv_check_writes(void) {
    stand_frame_t frame = prv_decode(s_open, sizeof(s_open));
    assert(frame.header.sid == 0U && frame.header.id == 1U && frame.body[1] == STAND_VERSION);
    assert(stand_frame_crc8((const uint8_t*)"123456789", 9U) == 0xA1U);
    assert(!stand_frame_decode(s_move, sizeof(s_move) - 1U, &frame));
    uint8_t invalid[sizeof(s_move) + sizeof(s_stop)];
    memcpy(invalid, s_move, sizeof(s_move));
    memcpy(invalid + sizeof(s_move), s_stop, sizeof(s_stop));
    assert(!stand_frame_decode(invalid, sizeof(invalid), &frame));
    invalid[3] ^= 1U;
    assert(!stand_frame_decode(invalid, sizeof(s_move), &frame));
    frame = prv_decode(s_stop, sizeof(s_stop));
    assert(frame.header.command == STAND_STOP && frame.size == 0U);
    frame = prv_decode(s_move, sizeof(s_move));
    assert(frame.header.mask == 7U && stand_read_i32(frame.body + 10U) == -100);
    frame = prv_decode(s_update, sizeof(s_update));
    assert(stand_read_i16(frame.body + 5U) == -3);
    frame = prv_decode(s_beat, sizeof(s_beat));
    assert(stand_read_u32(frame.body) == 31U && stand_read_u32(frame.body + 4U) == 32U);
    frame.body = (const uint8_t[]){1,0,0,0,1,0,0,0};
    assert(stand_frame_validate(&frame) == STAND_FORMAT);
    frame = prv_decode(s_limit, sizeof(s_limit));
    assert(stand_read_u16(frame.body + 1U) == 12U);
    frame = prv_decode(s_query, sizeof(s_query));
    assert(frame.body[0] == 3U);
}

/* 两轴 57 字节分三片，重复、乱序、换组和末点非法不得执行。 */
static void prv_check_upload(void) {
    stand_upload_t upload = {0};
    const stand_frame_t first = prv_decode(s_first, sizeof(s_first));
    stand_frame_t middle = prv_decode(s_middle, sizeof(s_middle));
    const stand_frame_t last = prv_decode(s_last, sizeof(s_last));
    assert(!stand_upload_append(&upload, &middle));
    assert(stand_upload_append(&upload, &first));
    assert(!stand_upload_append(&upload, &first));
    assert(!stand_upload_append(&upload, &last));
    middle.header.mask = 1U;
    assert(!stand_upload_append(&upload, &middle));
    middle.header.mask = 3U;
    assert(stand_upload_append(&upload, &middle));
    assert(!stand_upload_valid(&upload));
    assert(stand_upload_append(&upload, &last));
    assert(stand_upload_valid(&upload) && upload.filled == 57U);
    assert(stand_read_i32(upload.data + 17U) == -100);
    upload.data[56] = 1U;
    assert(!stand_upload_valid(&upload));
    upload.data[56] = 0U;
    stand_write_u32(upload.data + 29U, 1000U);
    assert(!stand_upload_valid(&upload));
}

/* 最大逻辑点表、整数极值及无效跟踪掩码。 */
static void prv_check_ranges(void) {
    stand_upload_t upload = { .header = { .id = 1U, .mask = 7U }, .total = 321U, .filled = 321U };
    upload.data[0] = 8U;
    for (uint32_t i = 0; i < 8U; ++i) {
        stand_write_u32(upload.data + 1U + i * 40U, i + 1U);
    }
    assert(stand_upload_valid(&upload));
    stand_write_u32(upload.data, (uint32_t)INT32_MIN);
    assert(stand_read_i32(upload.data) == INT32_MIN);
    stand_write_u32(upload.data, UINT32_MAX);
    assert(stand_read_u32(upload.data) == UINT32_MAX && stand_read_i32(upload.data) == -1);
    stand_frame_t frame = prv_decode(s_move, sizeof(s_move));
    frame.body = (const uint8_t[]){STAND_TRACK};
    frame.size = 1U;
    assert(stand_frame_validate(&frame) == STAND_UNSUPPORTED);
    frame.header.mask = STAND_MASK_TRACK;
    assert(stand_frame_validate(&frame) == STAND_OK);
}

/* 所有合法 STOP 都无正文。心跳与更新使用自己的编号，拒绝无效列表和样本。 */
static void prv_check_control_frames(void) {
    stand_frame_t frame = prv_decode(s_stop, sizeof(s_stop));
    for (uint8_t mask = 0U; mask <= 8U; ++mask) {
        frame.header.mask = mask;
        const bool valid = (mask > 0U) && (mask <= STAND_MASK_ALL);
        assert((stand_frame_validate(&frame) == STAND_OK) == valid);
    }
    frame.header.mask = 7U;
    frame.size = 1U;
    assert(stand_frame_validate(&frame) == STAND_FORMAT);

    frame = prv_decode(s_beat, sizeof(s_beat));
    uint8_t body[12] = {0};
    frame.body = body;
    frame.size = sizeof(body);
    stand_write_u32(body, 1U);
    stand_write_u32(body + 4U, 2U);
    stand_write_u32(body + 8U, 2U);
    assert(stand_frame_validate(&frame) == STAND_FORMAT);
    stand_write_u32(body + 8U, 3U);
    assert(stand_frame_validate(&frame) == STAND_OK);
    frame = prv_decode(s_update, sizeof(s_update));
    frame.body = body;
    body[0] = STAND_VELOCITY;
    stand_write_u32(body + 1U, 0U);
    assert(stand_frame_validate(&frame) == STAND_FORMAT);
}

/* 所有断言通过才输出成功日志。 */
int main(void) {
    prv_check_writes();
    prv_check_upload();
    prv_check_ranges();
    prv_check_control_frames();
    prv_check_notify(s_result, sizeof(s_result));
    prv_check_notify(s_state, sizeof(s_state));
    prv_check_notify(s_caps, sizeof(s_caps));
    prv_check_notify(s_axis, sizeof(s_axis));
    printf("BLE v%u frame tests passed\n", (unsigned)STAND_VERSION);
    return 0;
}
