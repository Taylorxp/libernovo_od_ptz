/**
 * @file stand_frame.c
 * @brief v3 线协议。每次写入独立校验，只有显式的 C2 轨迹片才能跨包重组。
 */
#include "stand_frame.h"

#include <string.h>

/* 取无符号小端短整数，调用方保证源字段长度。 */
uint16_t stand_read_u16(const uint8_t* data) {
    return data == NULL ? 0U : (uint16_t)(data[0] | ((uint16_t)data[1] << 8U));
}

/* 在有符号宽类型中完成补码换算。 */
int16_t stand_read_i16(const uint8_t* data) {
    const uint16_t raw = stand_read_u16(data);
    return raw <= INT16_MAX ? (int16_t)raw : (int16_t)((int32_t)raw - 65536);
}

/* 取小端长整数，避免依赖结构体对齐。 */
uint32_t stand_read_u32(const uint8_t* data) {
    if (data == NULL) {
        return 0U;
    }
    return (uint32_t)stand_read_u16(data) | ((uint32_t)stand_read_u16(data + 2U) << 16U);
}

/* 保留 i32 两端的完整数值范围。 */
int32_t stand_read_i32(const uint8_t* data) {
    const uint32_t raw = stand_read_u32(data);
    return raw <= INT32_MAX ? (int32_t)raw : -1 - (int32_t)(UINT32_MAX - raw);
}

/* 写入低字节和高字节。 */
void stand_write_u16(uint8_t* data, uint16_t value) {
    if (data != NULL) {
        data[0] = (uint8_t)(value & 0xFFU);
        data[1] = (uint8_t)(value >> 8U);
    }
}

/* 低 16 位在前。 */
void stand_write_u32(uint8_t* data, uint32_t value) {
    if (data != NULL) {
        stand_write_u16(data, (uint16_t)(value & 0xFFFFU));
        stand_write_u16(data + 2U, (uint16_t)(value >> 16U));
    }
}

/* CRC 覆盖从同步头开始的全部字节，末尾校验字节除外。 */
uint8_t stand_frame_crc8(const uint8_t* data, size_t length) {
    uint8_t crc = 0U;
    if (data == NULL) {
        return crc;
    }
    for (size_t i = 0U; i < length; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (uint8_t)((crc >> 1U) ^ (((crc & 1U) != 0U) ? 0x8CU : 0U));
        }
    }
    return crc;
}

/* 单包失败立即放弃，不在包内搜索第二个同步头。 */
bool stand_frame_decode(const uint8_t* bytes, size_t length, stand_frame_t* frame) {
    if ((bytes == NULL) || (frame == NULL) || (length < STAND_OVERHEAD) ||
        (length > STAND_MAX_WRITE) || (bytes[0] != STAND_SYNC) ||
        ((size_t)bytes[2] + 4U != length) || (stand_frame_crc8(bytes, length - 1U) != bytes[length - 1U])) {
        return false;
    }
    frame->header = (stand_header_t){
        .command = bytes[1], .sid = stand_read_u16(bytes + 3U),
        .id = stand_read_u32(bytes + 5U), .mask = bytes[9],
    };
    frame->size = length - STAND_OVERHEAD;
    frame->body = bytes + STAND_HEAD;
    return true;
}

/* 设备只构造 D0、D1、D2 三种通知。 */
size_t stand_frame_encode(stand_notification_t* out, const stand_header_t* header, size_t body_size) {
    if ((out == NULL) || (header == NULL) || (body_size > STAND_MAX_TX - STAND_OVERHEAD) ||
        (header->command < STAND_RESULT) || (header->command > STAND_DETAIL)) {
        return 0U;
    }
    uint8_t* bytes = out->bytes;
    const size_t length = STAND_OVERHEAD + body_size;
    bytes[0] = STAND_SYNC;
    bytes[1] = header->command;
    bytes[2] = (uint8_t)(length - 4U);
    stand_write_u16(bytes + 3U, header->sid);
    stand_write_u32(bytes + 5U, header->id);
    bytes[9] = header->mask;
    bytes[length - 1U] = stand_frame_crc8(bytes, length - 1U);
    return length;
}

/* 所有变长轴数组只遍历低三位。 */
uint8_t stand_axis_count(uint8_t mask) {
    return (uint8_t)((mask & 1U) + ((mask >> 1U) & 1U) + ((mask >> 2U) & 1U));
}

/* 持续速度授权按请求号列出，不能有重复、零号或半个编号。 */
static bool prv_valid_heartbeat(const stand_frame_t* frame) {
    if ((frame->header.mask != 0U) || (frame->size > 12U) || ((frame->size % 4U) != 0U)) {
        return false;
    }
    for (size_t i = 0U; i < frame->size; i += 4U) {
        const uint32_t id = stand_read_u32(frame->body + i);
        if (id == 0U) {
            return false;
        }
        for (size_t j = 0U; j < i; j += 4U) {
            if (stand_read_u32(frame->body + j) == id) {
                return false;
            }
        }
    }
    return true;
}

/* 在访问目标数组前一次校验整组长度。 */
static uint8_t prv_motion_fields(const stand_frame_t* frame, size_t axes) {
    const uint8_t* body = frame->body;
    const size_t length = frame->size;
    if ((axes == 0U) || (length == 0U)) {
        return STAND_FORMAT;
    }
    if (frame->header.command == STAND_UPDATE) {
        if ((length < 5U) || (stand_read_u32(body + 1U) == 0U)) {
            return STAND_FORMAT;
        }
        const bool velocity = (body[0] == STAND_VELOCITY) && (length == 5U + axes * 2U);
        const bool track = (body[0] == STAND_TRACK) && (length == 5U + axes * 4U);
        return (velocity || track) ? STAND_OK : STAND_FORMAT;
    }
    switch (body[0]) {
        case STAND_POSITION:
            if ((length != 6U + axes * 4U) || (body[1] > 1U)) {
                return STAND_FORMAT;
            }
            return stand_read_u32(body + 2U) == 0U ? STAND_RANGE : STAND_OK;
        case STAND_TRAJECTORY:
            return length > 5U ? STAND_OK : STAND_FRAGMENT;
        case STAND_VELOCITY:
            return length == 5U + axes * 2U ? STAND_OK : STAND_FORMAT;
        case STAND_TRACK:
            if (length != 1U) {
                return STAND_FORMAT;
            }
            return frame->header.mask <= STAND_MASK_TRACK ? STAND_OK : STAND_UNSUPPORTED;
        default:
            return STAND_FORMAT;
    }
}

/* 全局命令只能使用零掩码，轴详情与限速只能选择一个轴。 */
uint8_t stand_frame_validate(const stand_frame_t* frame) {
    if ((frame == NULL) || (frame->body == NULL) || (frame->header.id == 0U) ||
        (frame->header.mask > STAND_MASK_ALL) || (frame->size > STAND_MAX_WRITE - STAND_OVERHEAD)) {
        return STAND_FORMAT;
    }
    const size_t axes = stand_axis_count(frame->header.mask);
    const size_t length = frame->size;
    const uint8_t op = length == 0U ? 0U : frame->body[0];
    switch (frame->header.command) {
        case STAND_SESSION:
            if ((axes == 0U) && (op == 1U) && (length == 2U) && (frame->header.sid == 0U)) {
                return frame->body[1] == STAND_VERSION ? STAND_OK : STAND_BAD_VERSION;
            }
            return ((axes == 0U) && (op == 2U) && (length == 1U)) ? STAND_OK : STAND_FORMAT;
        case STAND_HEARTBEAT:
            return prv_valid_heartbeat(frame) ? STAND_OK : STAND_FORMAT;
        case STAND_MOVE:
        case STAND_UPDATE:
            return prv_motion_fields(frame, axes);
        case STAND_STOP:
            return ((axes != 0U) && (length == 0U)) ? STAND_OK : STAND_FORMAT;
        case STAND_LIMIT:
            return ((axes == 1U) && (((op == 1U) && (length == 1U)) ||
                    ((op == 2U) && (length == 3U)))) ? STAND_OK : STAND_FORMAT;
        case STAND_RECOVER:
            /* 恢复只携带轴掩码，正文必须为空。 */
            return ((axes != 0U) && (length == 0U)) ? STAND_OK : STAND_FORMAT;
        case STAND_QUERY:
            if ((length == 1U) && (((op == 1U) && (axes == 0U)) || ((op == 2U) && (axes == 1U)))) {
                return STAND_OK;
            }
            return ((op == 3U) && (length == 5U) && (axes == 0U) &&
                    (stand_read_u32(frame->body + 1U) != 0U)) ? STAND_OK : STAND_FORMAT;
        default:
            return STAND_UNSUPPORTED;
    }
}

/* 总长、组和偏移均匹配才写入静态暂存区，不允许回退覆盖旧数据。 */
bool stand_upload_append(stand_upload_t* upload, const stand_frame_t* frame) {
    if ((upload == NULL) || (stand_frame_validate(frame) != STAND_OK) ||
        (frame->header.command != STAND_MOVE) || (frame->body[0] != STAND_TRAJECTORY)) {
        return false;
    }
    const uint16_t total = stand_read_u16(frame->body + 1U);
    const uint16_t offset = stand_read_u16(frame->body + 3U);
    const size_t size = frame->size - 5U;
    if ((total > sizeof(upload->data)) || ((size_t)offset + size > total)) {
        return false;
    }
    if (upload->header.id == 0U) {
        if (offset != 0U) {
            return false;
        }
        upload->header = frame->header;
        upload->total = total;
        upload->filled = 0U;
    }
    if ((upload->header.id != frame->header.id) || (upload->header.mask != frame->header.mask) ||
        (upload->header.sid != frame->header.sid) || (upload->total != total) || (upload->filled != offset)) {
        return false;
    }
    memcpy(upload->data + offset, frame->body + 5U, size);
    upload->filled = (uint16_t)(offset + size);
    return true;
}

/* 所有轴共享时间点；最后一点没有下一段，出切线必须为零。 */
bool stand_upload_valid(const stand_upload_t* upload) {
    if ((upload == NULL) || (upload->header.id == 0U) || (upload->filled != upload->total) ||
        (upload->header.mask == 0U) || (upload->header.mask > STAND_MASK_ALL)) {
        return false;
    }
    const size_t width = 4U + 12U * stand_axis_count(upload->header.mask);
    const uint8_t count = upload->data[0];
    if ((count == 0U) || (count > STAND_MAX_POINTS) || (1U + width * count != upload->total)) {
        return false;
    }
    uint32_t previous = 0U;
    for (size_t i = 1U; i < upload->total; i += width) {
        const uint32_t at = stand_read_u32(upload->data + i);
        if (at <= previous) {
            return false;
        }
        previous = at;
    }
    for (size_t i = upload->total - width + 12U; i < upload->total; i += 12U) {
        if (stand_read_u32(upload->data + i) != 0U) {
            return false;
        }
    }
    return true;
}
