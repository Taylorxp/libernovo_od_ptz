/**
 * @file firmware_version.c
 * @brief 固件版本信息实现：将 CMake 注入的版本号、编译宏与构建提交号整理为只读快照。
 */

#include "firmware_version.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* 版本号与短提交号由根目录 VERSION 和 CMake 构建配置注入。 */
#ifndef OD_PTZ_VERSION_STRING
#error "OD_PTZ_VERSION_STRING must be defined by CMake from VERSION"
#endif
#ifndef OD_PTZ_GIT_COMMIT_STRING
#error "OD_PTZ_GIT_COMMIT_STRING must be defined by CMake"
#endif

/* 固件标识产品前缀，后接 VERSION 文件中的语义化版本号。 */
#define OD_PTZ_FIRMWARE_ID_PREFIX "od_ptz-dual-foc-"

/* 版本信息格式化参数：ISO 日期长度与英文月份缩写长度。 */
enum {
    FIRMWARE_VERSION_DATE_LENGTH = sizeof("YYYY-MM-DD"),
    FIRMWARE_VERSION_MONTH_LENGTH = 3,
};

/* 编译日期原始文本（__DATE__）形如 "Dec 24 2026"，解析失败时使用的占位值。 */
static const char* const s_unknown_text = "unknown";

static bool s_is_initialized;
static char s_build_date[FIRMWARE_VERSION_DATE_LENGTH];
static firmware_version_info_t s_info;

/* 将英文月份缩写转换为 1~12 的月份编号；仅解析前 3 个字符，失败返回 false。 */
static bool prv_parse_month(const char* month_text, uint8_t* month) {
    static const char* const month_names[12] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                                "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
    for (uint8_t index = 0U; index < 12U; ++index) {
        if (strncmp(month_text, month_names[index], FIRMWARE_VERSION_MONTH_LENGTH) == 0) {
            *month = (uint8_t)(index + 1U);
            return true;
        }
    }
    return false;
}

/* 将编译器日期宏 "Mmm dd yyyy" 转换为 "YYYY-MM-DD"；调用前需保证输出缓冲区至少 FIRMWARE_VERSION_DATE_LENGTH 字节。 */
static void prv_format_build_date(const char* raw_date, char* output, size_t output_size) {
    uint8_t month = 0U;
    unsigned int day = 0U;
    unsigned int year = 0U;
    int parsed = 0;

    if ((raw_date == NULL) || (output == NULL) || (output_size < FIRMWARE_VERSION_DATE_LENGTH)) {
        if ((output != NULL) && (output_size > 0U)) {
            (void)snprintf(output, output_size, "%s", s_unknown_text);
        }
        return;
    }

    parsed = sscanf(raw_date + FIRMWARE_VERSION_MONTH_LENGTH, "%u %u", &day, &year);
    if (!prv_parse_month(raw_date, &month) || (parsed != 2) || (day == 0U) || (day > 31U) || (year > 9999U)) {
        (void)snprintf(output, output_size, "%s", s_unknown_text);
        return;
    }
    (void)snprintf(output, output_size, "%04u-%02u-%02u", year, (unsigned)month, day);
}

/* 首次调用时初始化静态版本快照；初始化后只读，可被任务重复调用。 */
const firmware_version_info_t* firmware_version_get(void) {
    if (s_is_initialized) {
        return &s_info;
    }

    prv_format_build_date(__DATE__, s_build_date, sizeof(s_build_date));
    s_info.firmware_id = OD_PTZ_FIRMWARE_ID_PREFIX OD_PTZ_VERSION_STRING;
    s_info.version = OD_PTZ_VERSION_STRING;
    s_info.build_date = s_build_date;
    s_info.build_time = __TIME__;
    s_info.git_commit = OD_PTZ_GIT_COMMIT_STRING;
    s_is_initialized = true;
    return &s_info;
}
