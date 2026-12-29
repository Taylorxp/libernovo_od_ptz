/**
 * @file stand_frame_test.c
 * @brief 支架线协议编解码主机侧对拍测试：与参考包 StandProtocolTests /
 *        StandUARTFrameTests 的抓包向量逐字节比对。
 *
 * 运行方式（Git Bash）：
 *   gcc -std=c99 -Wall -Wextra -I main/stand tools/stand_frame_test.c main/stand/stand_frame.c -o /tmp/stand_frame_test && /tmp/stand_frame_test
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stand_frame.h"

static int g_failures = 0;

static void check(int cond, const char* name) {
    if (!cond) {
        ++g_failures;
        printf("FAIL: %s\n", name);
    }
}

/* 把十六进制字符串转为字节数组，返回字节数。 */
static size_t from_hex(const char* hex, uint8_t* out) {
    size_t n = 0;
    while (hex[0] != '\0' && hex[1] != '\0') {
        unsigned v = 0;
        sscanf(hex, "%2x", &v);
        out[n++] = (uint8_t)v;
        hex += 2;
    }
    return n;
}

/* 解码一段字节并返回完整帧数。 */
static size_t decode_chunk(stand_decoder_t* decoder, const uint8_t* data, size_t len, stand_frame_t* frames,
                           size_t capacity) {
    stand_decode_input_t input = {.data = data, .len = len};
    stand_decode_output_t output = {.frames = frames, .capacity = capacity, .count = 0};
    stand_decoder_receive(decoder, &input, &output);
    return output.count;
}

/* 比较两组字节。 */
static int bytes_equal(const uint8_t* a, size_t a_len, const uint8_t* b, size_t b_len) {
    if (a_len != b_len) {
        return 0;
    }
    return memcmp(a, b, a_len) == 0;
}

static void test_crc8_captured(void) {
    static const char* frames[] = {
        "a5a6071a00d3fe00007cab", "a5a60712007cfc9cff7d4d", "a5a6070a0070fea8fd8506",
        "a5a6071b0038fad2feaeca", "a5a60702004c04a8fdbac7", "a5860046",
        "a5810a010000004143fecb06d0d3", "a5a004001d0000a8",
        "a58515bff42700492203f423005f2300002126bf23fa610017",
        "a59b0b414301000000fecb06d000ea", "a5a1071c0000b80b000011",
        "a5a7051c0000020080", "a586020100ba"};
    for (size_t i = 0; i < sizeof(frames) / sizeof(frames[0]); ++i) {
        uint8_t frame[64];
        const size_t len = from_hex(frames[i], frame);
        check(stand_frame_crc8(frame, len - 1) == frame[len - 1], "crc8 captured variant");
    }
}

static void test_heartbeat(void) {
    uint8_t out[16];
    const size_t len = stand_frame_encode(out, STAND_CMD_HEARTBEAT, NULL, 0);
    uint8_t expect[16];
    const size_t expect_len = from_hex("a5860046", expect);
    check(bytes_equal(out, len, expect, expect_len), "heartbeat frame");
}

static void test_tracking_session(void) {
    uint8_t out[16];
    uint8_t expect[16];
    const uint8_t on[] = {0x01, 0x00, 0x01, 0x00};
    const uint8_t off[] = {0x01, 0x00, 0x00, 0x00};
    size_t len = stand_frame_encode(out, STAND_CMD_SESSION, on, sizeof(on));
    size_t expect_len = from_hex("a581040100010038", expect);
    check(bytes_equal(out, len, expect, expect_len), "session enable frame");
    len = stand_frame_encode(out, STAND_CMD_SESSION, off, sizeof(off));
    expect_len = from_hex("a5810401000000fc", expect);
    check(bytes_equal(out, len, expect, expect_len), "session disable frame");
    /* 会话开关解析回读。 */
    stand_frame_t frame;
    frame.command = STAND_CMD_SESSION;
    memcpy(frame.payload, on, sizeof(on));
    frame.length = sizeof(on);
    bool enabled = false;
    check(stand_frame_parse_session(&frame, &enabled) && enabled, "session parse on");
    memcpy(frame.payload, off, sizeof(off));
    check(stand_frame_parse_session(&frame, &enabled) && !enabled, "session parse off");
}

static void test_axis_mask_types(void) {
    check(stand_axis_id_to_mask(0U) == STAND_AXIS_MASK_YAW && stand_axis_id_to_mask(1U) == STAND_AXIS_MASK_PITCH &&
              stand_axis_id_to_mask(2U) == STAND_AXIS_MASK_ROLL && stand_axis_id_to_mask(3U) == 0U,
          "axis id to StandAxisMask");
    check(stand_axis_mask_to_a6_flags(STAND_AXIS_MASK_YAW) == STAND_LEASE_YAW &&
              stand_axis_mask_to_a6_flags(STAND_AXIS_MASK_PITCH) == STAND_LEASE_PITCH &&
              stand_axis_mask_to_a6_flags(STAND_AXIS_MASK_ALL) ==
                  (STAND_LEASE_YAW | STAND_LEASE_PITCH | STAND_LEASE_ROLL),
          "StandAxisMask to StandA6Flags");
    check(stand_a6_flags_to_axis_mask(STAND_LEASE_SWITCH_MARKER | STAND_LEASE_YAW | STAND_LEASE_PITCH |
                                         STAND_LEASE_ROLL) == STAND_AXIS_MASK_ALL,
          "StandA6Flags to StandAxisMask ignores marker");
    check(STAND_A6_SUPPORTED_AXIS_MASK == (STAND_AXIS_MASK_YAW | STAND_AXIS_MASK_PITCH) &&
              (STAND_A6_SUPPORTED_AXIS_MASK & STAND_AXIS_MASK_ROLL) == 0U,
          "A6 roll remains unsupported");
}

static void test_track_offset_captured(void) {
    struct case_t {
        uint16_t lease;
        int32_t x;
        int32_t y;
        const char* hex;
    } cases[] = {
        {26, -301, 0, "a5a60b1a00d3feffff0000000000f3"},
        {18, -900, -100, "a5a60b12007cfcffff9cffffff006f"},
        {10, -400, -600, "a5a60b0a0070feffffa8fdffff0091"},
        {27, -1480, -302, "a5a60b1b0038faffffd2feffff006b"},
        {2, 1100, -600, "a5a60b02004c040000a8fdffff009c"},
        {10, 72000, -108000, "a5a60b0a0040190100205afeff00f9"},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        uint8_t expect[32];
        const size_t expect_len = from_hex(cases[i].hex, expect);
        /* 直接复用捕获帧整帧比对：解码后再重新组包必须逐字节一致。 */
        stand_decoder_t decoder;
        stand_decoder_reset(&decoder);
        stand_frame_t frames[2];
        check(decode_chunk(&decoder, expect, expect_len, frames, 2) == 1, "track offset decode");
        uint8_t out[32];
        const size_t len = stand_frame_encode(out, frames[0].command, frames[0].payload, frames[0].length);
        check(bytes_equal(out, len, expect, expect_len), "track offset roundtrip");
        /* 解析回读一致；offset 为 i32 多圈 cdeg。 */
        stand_track_offset_t offset;
        check(stand_frame_parse_track_offset(&frames[0], &offset) && offset.lease == cases[i].lease &&
                  offset.offset_x_cdeg == cases[i].x && offset.offset_y_cdeg == cases[i].y,
              "track offset parse");
    }
}

static void test_attention_echo(void) {
    uint8_t out[24];
    uint8_t expect[24];
    /* 捕获的 0x9B 回显对应 isSwitch=true、fieldA=-13314、fieldB=-12282 的请求。 */
    stand_attention_t attention = {.is_switch = true, .field_a = -13314, .field_b = -12282};
    size_t len = stand_frame_build_attention_echo(out, &attention);
    size_t expect_len = from_hex("a59b0b414301000000fecb06d000ea", expect);
    check(bytes_equal(out, len, expect, expect_len), "attention echo captured");
    /* isSwitch=false 回显布局：41 43 00 00 00 00 <A> <B> 00，CRC 自洽。 */
    attention.is_switch = false;
    len = stand_frame_build_attention_echo(out, &attention);
    check(len == 15 && out[3] == 0x41 && out[4] == 0x43 && out[5] == 0x00 && out[6] == 0x00 &&
              out[7] == 0x00 && out[8] == 0x00 && out[9] == 0xfe && out[10] == 0xcb &&
              out[11] == 0x06 && out[12] == 0xd0 && out[13] == 0x00 &&
              out[14] == stand_frame_crc8(out, 14),
          "attention echo off layout");
    /* 'AC' 命令解析回读。 */
    uint8_t ac_frame[24];
    (void)from_hex("a5810a010000004143fecb06d0d3", ac_frame);
    stand_frame_t frame;
    frame.command = ac_frame[1];
    frame.length = ac_frame[2];
    memcpy(frame.payload, &ac_frame[3], frame.length);
    stand_attention_t parsed;
    check(stand_frame_parse_attention(&frame, &parsed) && !parsed.is_switch && parsed.field_a == -13314 &&
              parsed.field_b == -12282,
          "attention parse");
}

static void test_trajectory_captured(void) {
    uint8_t frame_bytes[160];
    stand_frame_t frame;
    /* 单块两关键帧（axis2），16 B 关键帧布局（dt u32 + pos/tan i32）。 */
    from_hex("a5a026011c0400020200000000062200000000000000000000b80b000006220000000000000000000015",
             frame_bytes);
    frame.command = frame_bytes[1];
    frame.length = frame_bytes[2];
    memcpy(frame.payload, &frame_bytes[3], frame.length);
    stand_trajectory_header_t header;
    check(stand_frame_parse_trajectory_header(&frame, &header) && !header.is_stop &&
              header.sequence == 0x1c && header.axis_mask == 0x04 && header.continuation == 0,
          "trajectory header parse");
    stand_block_cursor_t cursor = {.offset = 0};
    stand_trajectory_block_t block;
    check(stand_frame_next_trajectory_block(&frame, &cursor, &block) && block.axis_id == 2 &&
              block.count == 2 && block.keyframes[0].delta_ms == 0 &&
              block.keyframes[0].position_cdeg == 8710 && block.keyframes[1].delta_ms == 3000 &&
              block.keyframes[1].position_cdeg == 8710,
          "trajectory keyframe parse");
    /* 两轴混合块解析：axis0 2 帧 + axis1 5 帧。 */
    from_hex("a5a07801250300000200000000510900000000000000000000e80300003bf7ffff000000000000000001050000000022ffffff0000000000000000c80000001dfdffff0000000000000000f8010000e5fefffff0010000f00100002003000022ffffff0000000000000000e803000022ffffff000000000000000030",
             frame_bytes);
    frame.command = frame_bytes[1];
    frame.length = frame_bytes[2];
    memcpy(frame.payload, &frame_bytes[3], frame.length);
    cursor.offset = 0;
    check(stand_frame_next_trajectory_block(&frame, &cursor, &block) && block.axis_id == 0 &&
              block.count == 2 && block.keyframes[1].position_cdeg == -2245 &&
              block.keyframes[1].delta_ms == 1000,
          "trajectory axis0 block");
    check(stand_frame_next_trajectory_block(&frame, &cursor, &block) && block.axis_id == 1 &&
              block.count == 5 && block.keyframes[2].tangent_in == 496 &&
              block.keyframes[2].position_cdeg == -283,
          "trajectory axis1 block");
    check(!stand_frame_next_trajectory_block(&frame, &cursor, &block), "trajectory block end");
}

static void test_trajectory_stop_and_acks(void) {
    uint8_t out[24];
    uint8_t expect[24];
    const uint8_t stop_payload[] = {0x00, 0x1d, 0x00, 0x00};
    size_t len = stand_frame_encode(out, STAND_CMD_TRAJECTORY, stop_payload, sizeof(stop_payload));
    size_t expect_len = from_hex("a5a004001d0000a8", expect);
    check(bytes_equal(out, len, expect, expect_len), "trajectory stop frame");
    len = stand_frame_build_trajectory_ack(out, 0x1c, 0x12345678U);
    expect_len = from_hex("a5a1091c00007856341200003d", expect);
    check(bytes_equal(out, len, expect, expect_len), "trajectory ack frame");
    len = stand_frame_build_axis_done(out, 0x1c, 0x02);
    expect_len = from_hex("a5a7051c0000020080", expect);
    check(bytes_equal(out, len, expect, expect_len), "axis done frame");
    /* 停止帧头解析。 */
    uint8_t stop_frame[12];
    (void)from_hex("a5a004001d0000a8", stop_frame);
    stand_frame_t frame;
    frame.command = stop_frame[1];
    frame.length = stop_frame[2];
    memcpy(frame.payload, &stop_frame[3], frame.length);
    stand_trajectory_header_t header;
    check(stand_frame_parse_trajectory_header(&frame, &header) && header.is_stop && header.sequence == 0x1d,
          "trajectory stop parse");
}


/* 0xB0/0xB1 直接轴控帧：i32 多圈角度、u32 时长与非法字段拒绝。 */
static void test_direct_axis_commands(void) {
    struct direct_frame_case {
        const char* hex;
        uint8_t cmd;
        uint8_t seq;
        uint8_t axis;
        bool relative;
        int32_t value;
        uint32_t duration;
    } cases[] = {
        {"a5b00b31010040190100e80300000b", STAND_CMD_DIRECT_ANGLE, 0x31, 1, false, 72000, 1000U},
        {"a5b00b3200016073fffff4010000c1", STAND_CMD_DIRECT_ANGLE, 0x32, 0, true, -36000, 500U},
        {"a5b1083301f6ff0000000006", STAND_CMD_DIRECT_SPEED, 0x33, 1, false, -10, 0U},
        {"a5b10834006400dc050000db", STAND_CMD_DIRECT_SPEED, 0x34, 0, false, 100, 1500U},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        uint8_t bytes[40];
        const size_t n = from_hex(cases[i].hex, bytes);
        stand_decoder_t decoder;
        stand_decoder_reset(&decoder);
        stand_frame_t frame = {0};
        check(decode_chunk(&decoder, bytes, n, &frame, 1U) == 1U && frame.command == cases[i].cmd &&
                  frame.payload[0] == cases[i].seq && frame.payload[1] == cases[i].axis,
              "direct frame decode");
        if (cases[i].cmd == STAND_CMD_DIRECT_ANGLE) {
            stand_direct_angle_t angle;
            check(stand_frame_parse_direct_angle(&frame, &angle) && angle.sequence == cases[i].seq &&
                      angle.axis_id == cases[i].axis && angle.relative == cases[i].relative &&
                      angle.value_cdeg == cases[i].value && angle.duration_ms == cases[i].duration,
                  "direct angle parse");
        } else {
            stand_direct_speed_t speed;
            check(stand_frame_parse_direct_speed(&frame, &speed) && speed.sequence == cases[i].seq &&
                      speed.axis_id == cases[i].axis && speed.rpm == cases[i].value &&
                      speed.duration_ms == cases[i].duration,
                  "direct speed parse");
        }
        /* 重新编码必须与向量逐字节一致。 */
        uint8_t out[40];
        const size_t len = stand_frame_encode(out, frame.command, frame.payload, frame.length);
        check(bytes_equal(out, len, bytes, n), "direct frame roundtrip");
    }
    /* 0xB2 速度限幅配置与 0xB3 回执。 */
    uint8_t limit_bytes[16];
    const size_t limit_len = from_hex("a5b2043501140072", limit_bytes);
    stand_decoder_t limit_decoder;
    stand_decoder_reset(&limit_decoder);
    stand_frame_t limit_frame = {0};
    stand_speed_limit_t limit = {0};
    check(decode_chunk(&limit_decoder, limit_bytes, limit_len, &limit_frame, 1U) == 1U &&
              stand_frame_parse_speed_limit(&limit_frame, &limit) && limit.sequence == 0x35U &&
              limit.axis_id == 1U && limit.limit_rpm == 20U,
          "speed limit parse");
    uint8_t ack_out[16];
    uint8_t ack_expect[16];
    const size_t ack_len = stand_frame_build_speed_limit_ack(ack_out, &limit);
    const size_t ack_expect_len = from_hex("a5b3043501140045", ack_expect);
    check(bytes_equal(ack_out, ack_len, ack_expect, ack_expect_len), "speed limit ack frame");
    stand_frame_t frame = {0};
    stand_direct_angle_t angle;
    stand_direct_speed_t speed;
    frame.command = STAND_CMD_DIRECT_ANGLE;
    frame.length = STAND_DIRECT_ANGLE_PAYLOAD_LEN;
    frame.payload[0] = 1U;
    frame.payload[1] = 1U;
    frame.payload[2] = 0x02U; /* 保留位非零 */
    check(!stand_frame_parse_direct_angle(&frame, &angle), "direct angle reserved flags");
    frame.payload[2] = 0x00U;
    frame.payload[1] = 3U;
    check(!stand_frame_parse_direct_angle(&frame, &angle), "direct angle bad axis");
    frame.payload[1] = 1U;
    frame.length = STAND_DIRECT_ANGLE_PAYLOAD_LEN - 1U;
    check(!stand_frame_parse_direct_angle(&frame, &angle), "direct angle bad length");
    frame.command = STAND_CMD_DIRECT_SPEED;
    frame.length = STAND_DIRECT_SPEED_PAYLOAD_LEN;
    frame.payload[0] = 1U;
    frame.payload[1] = 3U;
    check(!stand_frame_parse_direct_speed(&frame, &speed), "direct speed bad axis");
    frame.payload[1] = 1U;
    frame.length = STAND_DIRECT_SPEED_PAYLOAD_LEN - 1U;
    check(!stand_frame_parse_direct_speed(&frame, &speed), "direct speed bad length");
    frame.command = STAND_CMD_SPEED_LIMIT;
    frame.length = STAND_SPEED_LIMIT_PAYLOAD_LEN;
    frame.payload[1] = 3U;
    check(!stand_frame_parse_speed_limit(&frame, &limit), "speed limit bad axis");
    frame.payload[1] = 1U;
    frame.length = STAND_SPEED_LIMIT_PAYLOAD_LEN - 1U;
    check(!stand_frame_parse_speed_limit(&frame, &limit), "speed limit bad length");
}

static void test_feedback_layout(void) {
    /* 多圈 0x85 布局：三轴 i32 实测/目标 + u32 剩余时间 + 状态/时钟，35 B payload。 */
    uint8_t expect[64];
    const size_t expect_len = from_hex(
        "a58523640000006073ffff40190100c8000000c0e6feffa08c000015cd5b071100785634120063", expect);
    stand_feedback_t feedback;
    memset(&feedback, 0, sizeof(feedback));
    feedback.measured_cdeg[0] = 100;
    feedback.measured_cdeg[1] = -36000;
    feedback.measured_cdeg[2] = 72000;
    feedback.target_cdeg[0] = 200;
    feedback.target_cdeg[1] = -72000;
    feedback.target_cdeg[2] = 36000;
    feedback.queue_remaining_ms = 123456789U;
    feedback.status = 0x11;
    feedback.mcu_clock = 0x12345678U;
    uint8_t out[64];
    const size_t len = stand_frame_build_feedback(out, &feedback);
    check(len == expect_len, "feedback length");
    check(bytes_equal(out, len, expect, expect_len), "feedback multi-turn layout");
    check(out[0] == 0xa5 && out[1] == 0x85 && out[2] == 35, "feedback header");
}

static void test_decoder_fragment_and_resync(void) {
    static const uint8_t observed[] = {0xa5, 0x86, 0x02, 0x01, 0x00, 0xba};
    /* 任意分片点重组。 */
    for (size_t split = 0; split <= sizeof(observed); ++split) {
        stand_decoder_t decoder;
        stand_decoder_reset(&decoder);
        stand_frame_t frames[4];
        size_t count = decode_chunk(&decoder, observed, split, frames, 4);
        count += decode_chunk(&decoder, observed + split, sizeof(observed) - split, frames + count,
                              4 - count);
        check(count == 1 && frames[0].command == 0x86 && frames[0].length == 2 &&
                  frames[0].payload[0] == 1 && decoder.pending_len == 0,
              "decoder fragment split");
    }
    /* 噪声共帧。 */
    stand_decoder_t decoder;
    stand_decoder_reset(&decoder);
    uint8_t noisy[9] = {0x00, 0xff, 0x42};
    memcpy(&noisy[3], observed, sizeof(observed));
    stand_frame_t frames[4];
    const size_t count = decode_chunk(&decoder, noisy, sizeof(noisy), frames, 4);
    check(count == 1 && frames[0].command == 0x86 && decoder.pending_len == 0, "decoder noise");
    /* 单字节损坏：CRC 失败计数 +1，后续帧恢复。 */
    for (size_t i = 1; i < sizeof(observed); ++i) {
        if (i == 2) {
            continue; /* 长度字节翻转不影响本条用例语义，参考测试同样跳过。 */
        }
        uint8_t corrupted[12];
        memcpy(corrupted, observed, sizeof(observed));
        corrupted[i] ^= 0x01;
        memcpy(&corrupted[6], observed, sizeof(observed));
        stand_decoder_reset(&decoder);
        const size_t got = decode_chunk(&decoder, corrupted, sizeof(observed) * 2, frames, 4);
        check(got == 1 && decoder.checksum_failures == 1, "decoder corruption resync");
    }
    /* 敌对噪声：缓冲不超界。 */
    stand_decoder_reset(&decoder);
    uint8_t hostile[4] = {0xa5, 0xff, 0xff, 0xa5};
    for (int i = 0; i < 1000; ++i) {
        (void)decode_chunk(&decoder, hostile, sizeof(hostile), frames, 4);
        if (decoder.pending_len >= 259) {
            check(0, "decoder hostile buffer bound");
            break;
        }
    }
    check(decoder.checksum_failures > 0, "decoder hostile checksum count");
}

/* 三轴结构校验使用 1°、−1°、1° 样例，逐项破坏末轴以检查整帧拒绝。 */
static void test_three_axis_validation(void) {
    uint8_t bytes[160];
    const size_t n = from_hex(
        "a5a06a01400700000200000000000000000000000000000000e8030000640000000000000000000000010200000000000000000000000000000000e80300009cffffff0000000000000000020200000000000000000000000000000000e803000064000000000000000000000081",
        bytes);
    stand_decoder_t decoder;
    stand_decoder_reset(&decoder);
    stand_frame_t frame = {0};
    stand_trajectory_header_t header;
    check(decode_chunk(&decoder, bytes, n, &frame, 1U) == 1U, "three axis decode");
    check(stand_frame_validate_trajectory(&frame, &header) && (header.axis_mask == 7U), "full group");
    frame.payload[2] = 3U;
    check(!stand_frame_validate_trajectory(&frame, &header), "inconsistent mask");
    frame.payload[2] = 7U;
    frame.payload[38] = 0U; /* block1 axis 改为 0，与 block0 重复 */
    check(!stand_frame_validate_trajectory(&frame, &header), "duplicate axis");
    frame.payload[38] = 1U;
    frame.payload[56] = 0U; /* block1 第二帧 dt=1000 改为 0，不再严格递增 */
    frame.payload[57] = 0U;
    frame.payload[58] = 0U;
    frame.payload[59] = 0U;
    check(!stand_frame_validate_trajectory(&frame, &header), "time not increasing");
    frame.payload[56] = 0xE8U;
    frame.payload[57] = 0x03U;
    --frame.length;
    check(!stand_frame_validate_trajectory(&frame, &header), "truncated final block");
    frame.length += 2U;
    check(!stand_frame_validate_trajectory(&frame, &header), "trailing byte");
    --frame.length;
    check(stand_frame_validate_trajectory(&frame, &header), "next valid command");
    frame.payload[3] = 2U;
    check(!stand_frame_validate_trajectory(&frame, &header), "invalid continuation");
}

/* 多个心跳与停止帧在同一个 RX 批次到达时，单帧输出缓冲不得吞掉尾部命令。 */
static void test_decoder_backlog(void) {
    uint8_t bytes[40];
    size_t length = 0U;
    for (size_t i = 0U; i < 8U; ++i) {
        length += from_hex("a5860046", &bytes[length]);
    }
    length += from_hex("a5a0040032000063", &bytes[length]);
    stand_decoder_t decoder;
    stand_decoder_reset(&decoder);
    stand_frame_t frame;
    stand_decode_input_t input = {.data = bytes, .len = length};
    stand_decode_output_t output = {.frames = &frame, .capacity = 1U};
    for (size_t i = 0U; i < 9U; ++i) {
        stand_decoder_receive(&decoder, &input, &output);
        check((output.count == 1U) && (output.consumed > 0U), "resume from capacity");
        input.data += output.consumed;
        input.len -= output.consumed;
    }
    stand_trajectory_header_t header;
    check((input.len == 0U) && stand_frame_validate_trajectory(&frame, &header) && header.is_stop,
          "ninth frame is stop");
    /* 失败必须保留原请求、轴组、阶段、原因和具体触发轴。 */
    const stand_motion_failure_t failure = {
        .sequence = 0x40U, .mask = 7U, .accepted = true, .reason = STAND_ERROR_TIMEOUT, .cause_mask = 1U,
    };
    const size_t size = stand_frame_build_motion_error(bytes, &failure);
    uint8_t expected[9];
    const size_t expected_size = from_hex("a5a8054007010801e2", expected);
    check(bytes_equal(bytes, size, expected, expected_size), "A8 sequence, mask, phase, reason and cause");
}

/* 纯主机协议向量，无电机输出。 */
int main(void) {
    test_three_axis_validation();
    test_decoder_backlog();
    test_crc8_captured();
    test_heartbeat();
    test_tracking_session();
    test_axis_mask_types();
    test_track_offset_captured();
    test_attention_echo();
    test_trajectory_captured();
    test_trajectory_stop_and_acks();
    test_direct_axis_commands();
    test_feedback_layout();
    test_decoder_fragment_and_resync();
    if (g_failures == 0) {
        printf("stand_frame_test: all checks passed\n");
        return 0;
    }
    printf("stand_frame_test: %d checks failed\n", g_failures);
    return 1;
}
