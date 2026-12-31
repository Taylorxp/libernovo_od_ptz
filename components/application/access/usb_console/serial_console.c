/**
 * @file serial_console.c
 * @brief 串口调试控制台实现：三电机 USB Serial/JTAG 文本命令解析、参数下发与遥测输出。
 *
 * 行协议：遥测行包含 vlim（当前速度限幅 RPM），供上位机对齐目标设置范围。
 * - 上位机发送以换行结尾的 ASCII 命令，运动/参数命令必须以电机前缀 `M1`/`M2`/`M3` 开头：
 *   `M1 MODE VELOCITY <rpm>`、`M1 MODE POSITION <rad>`、`M1 TARGET <rpm|rad>`、`M1 STOP`、`M1 ALIGN`、
 *   `M1 PID VEL <p> <i> <d>`、`M1 PID ANG <p> <i> <d>`、`M1 LIMIT <v> <vel_rpm>`、`M1 LPF <tc>`、
 *   `M1 ACCEL <rpm_s>`、`M1 MOTOR <pole_pairs> <supply_v>`、`M1 GET`；M2 同 M1。
 *   M3（YF-80 有刷，TILT，带编码器）：`M3 MODE VELOCITY <rpm>|POSITION <rad>`、`M3 TARGET <v>`、
 *   `M3 PID VEL <kp> <ki>`（速度闭环 PI 增益）、`M3 FWD <duty>`、`M3 REV <duty>`、
 *   `M3 ENABLE/DISABLE/STOP/BRAKE/HEARTBEAT`、`M3 CAL`（电流零偏）、
 *   `M3 ZERO`（空闲态显式清零编码器零参考）、`M3 ENC`（编码器计数/实测位置速度/极性）、
 *   `M3 ENCINV`（翻转编码器极性，运行时）、`M3 GET`；
 *   `M3 SPEED` 已退役并返回提示；FOC 专属命令对 M3 返回错误。位置/速度反馈为编码器实测；
 *   M3 速度目标与 `TELE id=3`/`M3 GET`/`M3 ENC` 的 `vel` 均使用 RPM，位置仍为 rad。
 * - 全局命令：`PTZ MOVE <pan_rad> <tilt_rad> [vel_rpm] [accel_rpm_s]`、`PTZ VEL <pan_rpm> <tilt_rpm>`、
 *   `PTZ GET`、`PTZ HEARTBEAT`、`PTZ STOP`、`TELEM <hz>`、`VER`、`STATS`、`HELP`。
 *   `VER` 返回 `OK VER fw=<固件标识> prot=<0|1> build=<YYYY-MM-DDTHH:MM:SS> commit=<短提交号>`。
 * - 固件返回 `OK ...`、`ERR ...` 应答行；`TELE id=<n> ...` 遥测行默认关闭，
 *   仅在收到 `TELEM <hz>`（hz>0）后按设定频率输出，`TELEM 0` 关闭。
 */

#include "serial_console.h"

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "app_log.h"
#include "brushed_encoder.h"
#include "brushed_motor.h"
#include "firmware_version.h"
#include "foc_config.h"
#include "foc_motor.h"
#include "ptz_motion.h"

static const char *const TAG = "[serial_console]";

/* 控制台任务周期：10 ms 轮询收发与遥测节拍。 */
enum {
    SERIAL_CONSOLE_POLL_MS = 10,
    SERIAL_CONSOLE_STATS_PERIOD_MS = 5000,
    SERIAL_CONSOLE_MAX_ARGS = 8,
    SERIAL_CONSOLE_FORMAT_BUFFER_BYTES = 320,
    /* 控制台电机前缀数量：M1/M2（FOC）+ M3（有刷）。 */
    SERIAL_CONSOLE_MOTOR_COUNT = 3,
};

/* 行缓冲与命令解析状态。 */
typedef struct serial_line_buffer {
    char line[FOC_CONSOLE_LINE_MAX_BYTES];
    size_t length;
    bool is_overflow;
} serial_line_buffer_t;

/* 串口控制台运行期状态（按所有权归组，保持单一可变静态对象）。 */
typedef struct serial_console_state {
    TaskHandle_t task;                                        /**< 控制台任务句柄。 */
    serial_line_buffer_t line_buffer;                         /**< 行接收缓冲与溢出状态。 */
    uint32_t telemetry_hz;                                    /**< 周期遥测频率，单位 Hz；0 表示关闭。 */
    char format_buffer[SERIAL_CONSOLE_FORMAT_BUFFER_BYTES];   /**< 命令回复与遥测格式化缓冲区。 */
    SemaphoreHandle_t tx_mutex;                               /**< 日志与命令回复共用的发送互斥锁。 */
    char log_buffer[SERIAL_CONSOLE_FORMAT_BUFFER_BYTES * 2U]; /**< 日志钩子 CRLF 展开缓冲区，仅持锁期间使用。 */
} serial_console_state_t;

static serial_console_state_t console_ = {
    .telemetry_hz = FOC_DEFAULT_TELEMETRY_HZ,
};

/* 通过 USB Serial/JTAG 驱动发送一行文本，持锁保证整行原子输出。 */
static void prv_write_line(const char* text) {
    if (text == NULL) {
        return;
    }

    const size_t length = strlen(text);
    if (console_.tx_mutex != NULL) {
        (void)xSemaphoreTake(console_.tx_mutex, portMAX_DELAY);
    }
    /* 阻塞等待短暂超时，避免无主机时卡死控制台任务。 */
    (void)usb_serial_jtag_write_bytes(text, length, pdMS_TO_TICKS(20));
    if (console_.tx_mutex != NULL) {
        xSemaphoreGive(console_.tx_mutex);
    }
}

/* 日志输出钩子：将 ESP_LOG 格式化后的整行内容走同一发送通道，避免与遥测行交错。
 * 日志为非关键输出：互斥与发送缓冲均非阻塞，忙或无主机读取时直接丢弃。
 * 直接写驱动绕过 VFS 的 LF→CRLF 转换，因此这里把 '\n' 原地展开为 "\r\n" 后再发送。
 * 控制任务等实时任务不能被 USB 输出阻塞，否则编码器采样间隔超过 10 ms
 * 保护阈值会误触发 encoder_measurement_gap。 */
static int prv_log_vprintf(const char* format, va_list args) {
    if (console_.tx_mutex == NULL) {
        return vprintf(format, args);
    }

    if (xSemaphoreTake(console_.tx_mutex, 0) != pdTRUE) {
        return 0;
    }
    /* 最多格式化 320 字节，展开后不超过 638 字节，可原地放入 640 字节静态缓冲区。 */
    const int written = vsnprintf(console_.log_buffer, SERIAL_CONSOLE_FORMAT_BUFFER_BYTES, format, args);
    if (written > 0) {
        const size_t raw_length = ((size_t)written < SERIAL_CONSOLE_FORMAT_BUFFER_BYTES)
                                      ? (size_t)written
                                      : (SERIAL_CONSOLE_FORMAT_BUFFER_BYTES - 1U);
        size_t newline_count = 0;
        for (size_t i = 0; i < raw_length; ++i) {
            if (console_.log_buffer[i] == '\n') {
                ++newline_count;
            }
        }
        /* 从后向前展开，保证写入位置不覆盖尚未读取的原始字符。 */
        const size_t out_length = raw_length + newline_count;
        size_t write_index = out_length;
        for (size_t i = raw_length; i > 0; --i) {
            const char ch = console_.log_buffer[i - 1U];
            if (ch == '\n') {
                console_.log_buffer[--write_index] = '\n';
                console_.log_buffer[--write_index] = '\r';
            } else {
                console_.log_buffer[--write_index] = ch;
            }
        }
        (void)usb_serial_jtag_write_bytes(console_.log_buffer, out_length, 0);
    }
    xSemaphoreGive(console_.tx_mutex);
    return written;
}

/* 使用受限缓冲区格式化回复行并发送，超长时截断保护。 */
static void prv_reply(const char* format, ...) {
    va_list args;
    va_start(args, format);
    const int written = vsnprintf(console_.format_buffer, sizeof(console_.format_buffer), format, args);
    va_end(args);
    if (written < 0) {
        return;
    }

    console_.format_buffer[sizeof(console_.format_buffer) - 1U] = '\0';
    prv_write_line(console_.format_buffer);
}

/* 将外部传入的 M1/M2/M3 前缀解析为内部电机编号（0/1/2）；格式非法或编号超出当前电机数量时返回 false。 */
static bool prv_parse_motor_prefix(const char* text, uint8_t* motor_id) {
    if ((text == NULL) || (motor_id == NULL) || (text[0] != 'M') || (text[1] == '\0') ||
        (text[2] != '\0')) {
        return false;
    }

    if ((text[1] < '1') || (text[1] > (char)('0' + SERIAL_CONSOLE_MOTOR_COUNT))) {
        return false;
    }

    *motor_id = (uint8_t)(text[1] - '1');
    return true;
}

/* 解析浮点数，必须完整消耗字符串且为有限值。 */
static bool prv_parse_float(const char* text, float* value) {
    if ((text == NULL) || (value == NULL)) {
        return false;
    }

    char* end = NULL;
    const float parsed = strtof(text, &end);
    if ((end == text) || (*end != '\0') || !isfinite(parsed)) {
        return false;
    }

    *value = parsed;
    return true;
}

/* 解析位置和速度目标，避免大角度位置命令在串口入口被舍入为单精度。 */
static bool prv_parse_double(const char* text, double* value) {
    if ((text == NULL) || (value == NULL)) {
        return false;
    }
    char* end = NULL;
    const double parsed = strtod(text, &end);
    if ((end == text) || (*end != '\0') || !isfinite(parsed)) {
        return false;
    }
    *value = parsed;
    return true;
}

/* 解析无符号整数，必须完整消耗字符串。 */
static bool prv_parse_u32(const char* text, uint32_t* value) {
    if ((text == NULL) || (value == NULL)) {
        return false;
    }

    char* end = NULL;
    const unsigned long parsed = strtoul(text, &end, 10);
    if ((end == text) || (*end != '\0')) {
        return false;
    }

    *value = (uint32_t)parsed;
    return true;
}

/* 输出指定电机的参数摘要行，供 GET 与连接后初始同步使用。 */
static void prv_reply_params(uint8_t motor_id) {
    foc_params_t params;
    foc_motor_get_params(motor_id, &params);
    prv_reply("OK M%u PARAMS pole_pairs=%u supply=%.3f vlim=%.3f vel_lim=%.3f align=%.3f lpf=%.4f "
              "vp=%.4f vi=%.4f vd=%.4f ap=%.4f ai=%.4f ad=%.4f accel=%.4f ramp=%.2f telem_hz=%u\r\n",
              (unsigned)(motor_id + 1U), (unsigned)params.pole_pairs, (double)params.supply_voltage_v,
              (double)params.voltage_limit_v, (double)params.velocity_limit_rpm,
              (double)params.align_voltage_v, (double)params.velocity_lpf_tc_s, (double)params.velocity_kp,
              (double)params.velocity_ki, (double)params.velocity_kd, (double)params.angle_kp,
              (double)params.angle_ki, (double)params.angle_kd, (double)params.acceleration_rpm_s,
              (double)params.velocity_ramp_v_s, (unsigned)console_.telemetry_hz);
}

/* 对外速度统一 RPM：有刷控制与遥测内部保持 rad/s，仅在串口输出边界换算。 */
static double prv_brushed_velocity_rpm(const brushed_telemetry_t* telemetry) {
    return (double)telemetry->velocity_rad_s * (double)FOC_RAD_S_TO_RPM;
}

/* 输出电机 3（有刷）参数摘要行，供 M3 GET 与连接后初始同步使用。 */
static void prv_reply_brushed_params(void) {
    brushed_telemetry_t telemetry = {0};
    brushed_motor_get_telemetry(&telemetry);
    prv_reply("OK M3 PARAMS state=%d mode=%d dir=%d duty=%.2f pos=%.4f vel=%.4f tgt=%.4f curr=%.3f "
              "curr_off=%.3f cnt=%d enc_ok=%d enc_inv=%d ovc=%.2f fault=%u stop=%s vp=%.4f vi=%.4f\r\n",
              (int)telemetry.state, (int)telemetry.mode, (int)telemetry.direction,
              (double)telemetry.duty_pct, telemetry.position_rad, prv_brushed_velocity_rpm(&telemetry),
              telemetry.target, (double)telemetry.current_a, (double)telemetry.current_offset_v,
              (int)telemetry.encoder_count, telemetry.encoder_ok ? 1 : 0,
              telemetry.encoder_inverted ? 1 : 0, (double)telemetry.current_limit_a,
              (unsigned)telemetry.fault_stops, telemetry.stop_reason,
              (double)telemetry.velocity_kp, (double)telemetry.velocity_ki);
}

/* 输出任务栈高水位与堆统计行。 */
static void prv_reply_stats(void) {
    const uint32_t control_hwm = foc_motor_get_stack_high_water_mark();
    const uint32_t console_hwm = serial_console_get_stack_high_water_mark();
    const uint32_t brushed_hwm = brushed_motor_get_stack_high_water_mark();
    const uint32_t free_heap = (uint32_t)esp_get_free_heap_size();
    const uint32_t min_free_heap = (uint32_t)esp_get_minimum_free_heap_size();
    prv_reply("OK STATS foc_hwm=%u console_hwm=%u brushed_hwm=%u heap=%u heap_min=%u\r\n",
              (unsigned)control_hwm, (unsigned)console_hwm, (unsigned)brushed_hwm,
              (unsigned)free_heap, (unsigned)min_free_heap);
}

/* 输出命令帮助说明。 */
static void prv_reply_help(void) {
    /* 三电机固件：M1/M2 走 FOC 命令集，M3 走有刷命令集，另有全局 PTZ 命令。 */
    prv_reply("OK HELP (M1/M2 foc): M<n> MODE VELOCITY/POSITION <v> | TARGET <v> | ENABLE/DISABLE | "
              "HEARTBEAT | STOP | ALIGN | PID VEL/ANG <p> <i> <d> | LIMIT <v> <rpm> | LPF <tc> | "
              "ACCEL <rpm_s> | RAMP <v_s> | MOTOR <pole_pairs> <supply_v> | GET\r\n"
              "OK HELP (M3 brushed): M3 MODE VELOCITY <rpm>/POSITION <rad> | TARGET <v> | PID VEL <p> <i> | "
              "FWD/REV <duty> | ENABLE/DISABLE | STOP | BRAKE | HEARTBEAT | CAL | ZERO | ENC | ENCINV | GET | "
              "PTZ MOVE/VEL/GET/HEARTBEAT/STOP | TELEM <0..%d> | VER | STATS | HELP\r\n",
              FOC_MAX_TELEMETRY_HZ);
}

/* 处理 PID 子命令：VEL 或 ANG。 */
static void prv_handle_pid_command(uint8_t motor_id, char* const args[], int argc) {
    if ((argc < 5) || (args[1] == NULL)) {
        prv_reply("ERR usage: PID VEL|ANG <p> <i> <d>\r\n");
        return;
    }

    foc_pid_gains_t gains = {0};
    if (!prv_parse_float(args[2], &gains.kp) || !prv_parse_float(args[3], &gains.ki) ||
        !prv_parse_float(args[4], &gains.kd)) {
        prv_reply("ERR invalid pid value\r\n");
        return;
    }

    esp_err_t err;
    if (strcmp(args[1], "VEL") == 0) {
        err = foc_motor_set_velocity_pid(motor_id, gains);
    } else if (strcmp(args[1], "ANG") == 0) {
        err = foc_motor_set_angle_pid(motor_id, gains);
    } else {
        prv_reply("ERR unknown pid loop\r\n");
        return;
    }

    if (err == ESP_OK) {
        prv_reply("OK M%u PID %s p=%.4f i=%.4f d=%.4f\r\n", (unsigned)(motor_id + 1U), args[1],
                  (double)gains.kp, (double)gains.ki, (double)gains.kd);
    } else {
        prv_reply("ERR pid set failed, code=%d\r\n", (int)err);
    }
}

/* 处理 MODE 子命令：切换速度/位置模式并下发目标。 */
static void prv_handle_mode_command(uint8_t motor_id, char* const args[], int argc) {
    if ((argc < 3) || (args[1] == NULL) || (args[2] == NULL)) {
        prv_reply("ERR usage: MODE VELOCITY|POSITION <target>\r\n");
        return;
    }

    foc_mode_t mode;
    if (strcmp(args[1], "VELOCITY") == 0) {
        mode = FOC_MODE_VELOCITY;
    } else if (strcmp(args[1], "POSITION") == 0) {
        mode = FOC_MODE_POSITION;
    } else {
        prv_reply("ERR unknown mode\r\n");
        return;
    }

    /* MODE 命令中的位置目标需保留多圈角度精度。 */
    double target = 0.0;
    if (!prv_parse_double(args[2], &target)) {
        prv_reply("ERR invalid target\r\n");
        return;
    }

    const esp_err_t err = foc_motor_set_mode(motor_id, mode, target);
    if (err == ESP_OK) {
        prv_reply("OK M%u MODE %s %.4f\r\n", (unsigned)(motor_id + 1U), args[1], (double)target);
    } else {
        prv_reply("ERR mode rejected, code=%d\r\n", (int)err);
    }
}

/* 处理 TARGET 命令：更新当前模式目标值。 */
static void prv_handle_target_command(uint8_t motor_id, char* const args[], int argc) {
    if ((argc < 2) || (args[1] == NULL)) {
        prv_reply("ERR usage: TARGET <value>\r\n");
        return;
    }

    /* 在线目标更新与 MODE 采用同样的双精度解析。 */
    double target = 0.0;
    if (!prv_parse_double(args[1], &target)) {
        prv_reply("ERR invalid target\r\n");
        return;
    }

    const esp_err_t err = foc_motor_set_target(motor_id, target);
    if (err == ESP_OK) {
        prv_reply("OK M%u TARGET %.4f\r\n", (unsigned)(motor_id + 1U), (double)target);
    } else {
        prv_reply("ERR target rejected, code=%d\r\n", (int)err);
    }
}

/* 处理单台电机的 LIMIT、LPF、MOTOR 等参数命令；args[0] 为命令字。 */
static void prv_handle_config_command(uint8_t motor_id, char* const args[], int argc) {
    if (strcmp(args[0], "LIMIT") == 0) {
        float voltage_limit = 0.0f;
        float velocity_limit = 0.0f;
        if ((argc < 3) || !prv_parse_float(args[1], &voltage_limit) ||
            !prv_parse_float(args[2], &velocity_limit)) {
            prv_reply("ERR usage: LIMIT <v_lim> <vel_lim_rpm>\r\n");
            return;
        }
        const esp_err_t err = foc_motor_set_limits(motor_id, voltage_limit, velocity_limit);
        if (err == ESP_OK) {
            prv_reply("OK M%u LIMIT v=%.3f vel=%.3f\r\n", (unsigned)(motor_id + 1U), (double)voltage_limit,
                      (double)velocity_limit);
        } else {
            prv_reply("ERR limit rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(args[0], "LPF") == 0) {
        float tc = 0.0f;
        if ((argc < 2) || !prv_parse_float(args[1], &tc)) {
            prv_reply("ERR usage: LPF <tc>\r\n");
            return;
        }
        const esp_err_t err = foc_motor_set_velocity_lpf(motor_id, tc);
        if (err == ESP_OK) {
            prv_reply("OK M%u LPF %.4f\r\n", (unsigned)(motor_id + 1U), (double)tc);
        } else {
            prv_reply("ERR lpf rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(args[0], "ACCEL") == 0) {
        float acceleration = 0.0f;
        if ((argc < 2) || !prv_parse_float(args[1], &acceleration)) {
            prv_reply("ERR usage: ACCEL <rpm_s>\r\n");
            return;
        }
        const esp_err_t err = foc_motor_set_acceleration(motor_id, acceleration);
        if (err == ESP_OK) {
            prv_reply("OK M%u ACCEL %.2f\r\n", (unsigned)(motor_id + 1U), (double)acceleration);
        } else {
            prv_reply("ERR accel rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(args[0], "RAMP") == 0) {
        float ramp = 0.0f;
        if ((argc < 2) || !prv_parse_float(args[1], &ramp)) {
            prv_reply("ERR usage: RAMP <v_s>\r\n");
            return;
        }
        const esp_err_t err = foc_motor_set_velocity_ramp(motor_id, ramp);
        if (err == ESP_OK) {
            prv_reply("OK M%u RAMP %.2f\r\n", (unsigned)(motor_id + 1U), (double)ramp);
        } else {
            prv_reply("ERR ramp rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(args[0], "MOTOR") == 0) {
        uint32_t pole_pairs = 0U;
        float supply = 0.0f;
        if ((argc < 3) || !prv_parse_u32(args[1], &pole_pairs) || !prv_parse_float(args[2], &supply) ||
            (pole_pairs == 0U) || (pole_pairs > 64U)) {
            prv_reply("ERR usage: MOTOR <pole_pairs> <supply_v>\r\n");
            return;
        }
        const esp_err_t err = foc_motor_set_motor_config(motor_id, (uint8_t)pole_pairs, supply);
        if (err == ESP_OK) {
            prv_reply("OK M%u MOTOR pole_pairs=%u supply=%.3f\r\n", (unsigned)(motor_id + 1U),
                      (unsigned)pole_pairs, (double)supply);
        } else {
            prv_reply("ERR motor config rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    prv_reply("ERR unknown command, type HELP\r\n");
}

/* 处理电机 3（有刷 TILT）命令；命令字位于 args[0]。 */
static void prv_dispatch_brushed_command(char* const args[], int argc) {
    if (argc < 1) {
        prv_reply("ERR missing motor command, type HELP\r\n");
        return;
    }

    const char* command = args[0];

    /* 任意合法的 M3 命令都视为该路上位机心跳，维持运行中的安全保护。 */
    brushed_motor_heartbeat();

    /* PTZ 协调流程占用期间只允许查询、心跳与停止，避免破坏双轴同步轨迹。 */
    if (ptz_motion_is_coordinating()) {
        if (strcmp(command, "STOP") == 0) {
            ptz_motion_stop();
            prv_reply("OK M3 STOP\r\n");
            return;
        }
        if ((strcmp(command, "GET") != 0) && (strcmp(command, "HEARTBEAT") != 0) &&
            (strcmp(command, "ENC") != 0)) {
            prv_reply("ERR PTZ motion active, use PTZ STOP first\r\n");
            return;
        }
    }

    if (strcmp(command, "MODE") == 0) {
        if ((argc < 3) || (args[1] == NULL) || (args[2] == NULL)) {
            prv_reply("ERR usage: MODE VELOCITY|POSITION <target>\r\n");
            return;
        }
        double target = 0.0;
        if (!prv_parse_double(args[2], &target)) {
            prv_reply("ERR invalid target\r\n");
            return;
        }
        esp_err_t err;
        if (strcmp(args[1], "VELOCITY") == 0) {
            err = brushed_motor_set_mode(BRUSHED_MODE_VELOCITY, target);
        } else if (strcmp(args[1], "POSITION") == 0) {
            err = brushed_motor_set_mode(BRUSHED_MODE_POSITION, target);
        } else {
            prv_reply("ERR unknown mode\r\n");
            return;
        }
        if (err == ESP_OK) {
            prv_reply("OK M3 MODE %s %.4f\r\n", args[1], target);
        } else {
            prv_reply("ERR mode rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(command, "TARGET") == 0) {
        if ((argc < 2) || (args[1] == NULL)) {
            prv_reply("ERR usage: TARGET <value>\r\n");
            return;
        }
        double target = 0.0;
        if (!prv_parse_double(args[1], &target)) {
            prv_reply("ERR invalid target\r\n");
            return;
        }
        const esp_err_t err = brushed_motor_set_target(target);
        if (err == ESP_OK) {
            prv_reply("OK M3 TARGET %.4f\r\n", target);
        } else {
            prv_reply("ERR target rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if ((strcmp(command, "FWD") == 0) || (strcmp(command, "REV") == 0)) {
        if ((argc < 2) || (args[1] == NULL)) {
            prv_reply("ERR usage: FWD|REV <duty_pct 0..97>\r\n");
            return;
        }
        float duty = 0.0f;
        if (!prv_parse_float(args[1], &duty) || (duty < 0.0f) || (duty > 100.0f)) {
            prv_reply("ERR invalid duty\r\n");
            return;
        }
        const int8_t direction = (command[0] == 'F') ? 1 : -1;
        const esp_err_t err = brushed_motor_set_duty(direction, duty);
        if (err == ESP_OK) {
            /* 就地复现限幅值回报，避免读到控制任务生效前的旧遥测。 */
            if (duty > 97.0f) {
                duty = 97.0f;
            }
            prv_reply("OK M3 %s duty=%.2f\r\n", command, (double)duty);
        } else {
            prv_reply("ERR duty rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(command, "ENABLE") == 0) {
        const esp_err_t err = brushed_motor_set_enabled(true);
        if (err == ESP_OK) {
            prv_reply("OK M3 ENABLE\r\n");
        } else {
            prv_reply("ERR enable rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(command, "DISABLE") == 0) {
        const esp_err_t err = brushed_motor_set_enabled(false);
        if (err == ESP_OK) {
            prv_reply("OK M3 DISABLE\r\n");
        } else {
            prv_reply("ERR disable rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(command, "STOP") == 0) {
        brushed_motor_stop();
        prv_reply("OK M3 STOP\r\n");
        return;
    }

    if (strcmp(command, "BRAKE") == 0) {
        brushed_motor_brake();
        prv_reply("OK M3 BRAKE\r\n");
        return;
    }

    if (strcmp(command, "HEARTBEAT") == 0) {
        prv_reply("OK M3 HEARTBEAT\r\n");
        return;
    }

    if (strcmp(command, "CAL") == 0) {
        const esp_err_t err = brushed_motor_calibrate_current();
        if (err == ESP_OK) {
            brushed_telemetry_t telemetry = {0};
            brushed_motor_get_telemetry(&telemetry);
            prv_reply("OK M3 CAL offset=%.3fV\r\n", (double)telemetry.current_offset_v);
        } else {
            prv_reply("ERR cal rejected (idle required), code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(command, "SPEED") == 0) {
        /* 编码器反馈启用后名义速度标定退役：不改变电机状态，返回明确提示。 */
        prv_reply("ERR command SPEED retired: encoder feedback enabled, measured speed in use\r\n");
        return;
    }

    if (strcmp(command, "ZERO") == 0) {
        /* 显式重建编码器零参考，运行中拒绝以避免位置目标跳变。 */
        const esp_err_t err = brushed_motor_zero_position();
        if (err == ESP_OK) {
            prv_reply("OK M3 ZERO\r\n");
        } else {
            prv_reply("ERR zero rejected (idle required), code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(command, "ENC") == 0) {
        brushed_telemetry_t telemetry = {0};
        brushed_motor_get_telemetry(&telemetry);
        prv_reply("OK M3 ENC cnt=%d pos=%.4f vel=%.4f inv=%d enc_ok=%d\r\n",
                  (int)telemetry.encoder_count, telemetry.position_rad,
                  prv_brushed_velocity_rpm(&telemetry), telemetry.encoder_inverted ? 1 : 0,
                  telemetry.encoder_ok ? 1 : 0);
        return;
    }

    if (strcmp(command, "ENCINV") == 0) {
        /* 一键翻转极性：运行时生效、不持久化（上电恢复 inv=0，M3 FWD 抬头且计数增加）。 */
        const bool next = !brushed_encoder_is_inverted();
        brushed_encoder_set_inverted(next);
        prv_reply("OK M3 ENCINV inv=%d\r\n", next ? 1 : 0);
        return;
    }

    if (strcmp(command, "PID") == 0) {
        if ((argc < 4) || (args[1] == NULL) || (args[2] == NULL) || (args[3] == NULL) ||
            (strcmp(args[1], "VEL") != 0)) {
            prv_reply("ERR usage: M3 PID VEL <kp> <ki>\r\n");
            return;
        }
        float kp = 0.0f;
        float ki = 0.0f;
        if (!prv_parse_float(args[2], &kp) || !prv_parse_float(args[3], &ki)) {
            prv_reply("ERR invalid velocity pi value\r\n");
            return;
        }
        const esp_err_t err = brushed_motor_set_velocity_pi(kp, ki);
        if (err == ESP_OK) {
            prv_reply("OK M3 PID VEL p=%.4f i=%.4f\r\n", (double)kp, (double)ki);
        } else {
            prv_reply("ERR velocity pi rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(command, "GET") == 0) {
        prv_reply_brushed_params();
        return;
    }

    /* FOC 专属命令对 M3 返回明确错误，便于发现前缀误用。 */
    if ((strcmp(command, "LIMIT") == 0) || (strcmp(command, "LPF") == 0) ||
        (strcmp(command, "ACCEL") == 0) || (strcmp(command, "RAMP") == 0) ||
        (strcmp(command, "MOTOR") == 0) || (strcmp(command, "ALIGN") == 0)) {
        prv_reply("ERR command %s not supported by M3 (foc only)\r\n", command);
        return;
    }

    prv_reply("ERR unknown command, type HELP\r\n");
}

/* 返回 PTZ 状态名称，用于 PTZ GET 应答。 */
static const char* prv_ptz_state_name(ptz_motion_state_t state) {
    switch (state) {
        case PTZ_MOTION_MOVING:
            return "moving";
        case PTZ_MOTION_HOLDING:
            return "holding";
        case PTZ_MOTION_FAULT:
            return "fault";
        case PTZ_MOTION_IDLE:
        default:
            return "idle";
    }
}

/* 处理全局 PTZ 命令：MOVE、VEL、GET、HEARTBEAT、STOP；所有 PTZ 命令刷新 pan/tilt 心跳。 */
static void prv_handle_ptz_command(char* const args[], int argc) {
    /* PTZ 轴映射：pan=M1（FOC）、tilt=M3（有刷）。 */
    foc_motor_heartbeat(0U);
    brushed_motor_heartbeat();

    if (argc < 2) {
        prv_reply("ERR usage: PTZ MOVE/VEL/GET/HEARTBEAT/STOP\r\n");
        return;
    }

    const char* subcommand = args[1];
    if (strcmp(subcommand, "MOVE") == 0) {
        if ((argc < 4) || (argc > 6)) {
            prv_reply("ERR usage: PTZ MOVE <pan_rad> <tilt_rad> [vel_rpm] [accel_rpm_s]\r\n");
            return;
        }
        ptz_move_command_t command = {0};
        float velocity_rpm = 0.0f;
        float acceleration_rpm_s = 0.0f;
        const bool parsed = prv_parse_double(args[2], &command.pan_rad) &&
                            prv_parse_double(args[3], &command.tilt_rad) &&
                            ((argc < 5) || prv_parse_float(args[4], &velocity_rpm)) &&
                            ((argc < 6) || prv_parse_float(args[5], &acceleration_rpm_s));
        if (!parsed) {
            prv_reply("ERR usage: PTZ MOVE <pan_rad> <tilt_rad> [vel_rpm] [accel_rpm_s]\r\n");
            return;
        }
        command.velocity_rpm = velocity_rpm;
        command.acceleration_rpm_s = acceleration_rpm_s;
        const esp_err_t err = ptz_motion_move_to(&command);
        if (err == ESP_OK) {
            ptz_motion_status_t status;
            (void)ptz_motion_get_status(&status);
            prv_reply("OK PTZ MOVE dur=%.3f k_pan=%.4f k_tilt=%.4f\r\n", status.duration_s, status.scale[0],
                      status.scale[1]);
        } else if (err == ESP_ERR_INVALID_ARG) {
            prv_reply("ERR usage: PTZ MOVE <pan_rad> <tilt_rad> [vel_rpm] [accel_rpm_s]\r\n");
        } else {
            prv_reply("ERR ptz move rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(subcommand, "VEL") == 0) {
        if (argc != 4) {
            prv_reply("ERR usage: PTZ VEL <pan_rpm> <tilt_rpm>\r\n");
            return;
        }
        ptz_velocity_command_t command = {0};
        if (!prv_parse_float(args[2], &command.pan_rpm) || !prv_parse_float(args[3], &command.tilt_rpm)) {
            prv_reply("ERR usage: PTZ VEL <pan_rpm> <tilt_rpm>\r\n");
            return;
        }
        const esp_err_t err = ptz_motion_set_velocity(&command);
        if (err == ESP_OK) {
            prv_reply("OK PTZ VEL pan=%.2f tilt=%.2f\r\n", (double)command.pan_rpm, (double)command.tilt_rpm);
        } else if (err == ESP_ERR_INVALID_ARG) {
            prv_reply("ERR usage: PTZ VEL <pan_rpm> <tilt_rpm>\r\n");
        } else {
            prv_reply("ERR ptz vel rejected, code=%d\r\n", (int)err);
        }
        return;
    }

    if (strcmp(subcommand, "GET") == 0) {
        ptz_motion_status_t status;
        (void)ptz_motion_get_status(&status);
        foc_telemetry_t pan = {0};
        foc_motor_get_telemetry(0U, &pan);
        brushed_telemetry_t tilt;
        brushed_motor_get_telemetry(&tilt);
        const double tilt_error = tilt.position_rad - status.target_rad[1];
        prv_reply("OK PTZ state=%s pan=%.4f tilt=%.4f tpan=%.4f ttilt=%.4f epan=%.4f etilt=%.4f "
                  "dur=%.3f k1=%.4f k2=%.4f\r\n",
                  prv_ptz_state_name(status.state), pan.angle_rad, tilt.position_rad,
                  status.target_rad[0], status.target_rad[1], (double)pan.tracking_error_rad, tilt_error,
                  status.duration_s, status.scale[0], status.scale[1]);
        return;
    }

    if (strcmp(subcommand, "HEARTBEAT") == 0) {
        prv_reply("OK PTZ HEARTBEAT\r\n");
        return;
    }

    if (strcmp(subcommand, "STOP") == 0) {
        ptz_motion_stop();
        prv_reply("OK PTZ STOP\r\n");
        return;
    }

    prv_reply("ERR unknown PTZ command, type HELP\r\n");
}

/* 处理全局命令：PTZ、TELEM、STATS、HELP、VER。返回值表示是否已处理。 */
static bool prv_handle_global_command(char* const args[], int argc) {
    if (strcmp(args[0], "PTZ") == 0) {
        prv_handle_ptz_command(args, argc);
        return true;
    }

    if (strcmp(args[0], "STATS") == 0) {
        prv_reply_stats();
        return true;
    }

    if (strcmp(args[0], "VER") == 0) {
        /* 返回固件版本、安全保护开关与构建信息，便于上位机识别固件版本和安全模式。 */
        const firmware_version_info_t* version = firmware_version_get();
        prv_reply("OK VER fw=%s prot=%d build=%sT%s commit=%s\r\n", version->firmware_id,
                  (FOC_MOTION_PROTECTIONS != 0) ? 1 : 0, version->build_date, version->build_time,
                  version->git_commit);
        return true;
    }

    if (strcmp(args[0], "HELP") == 0) {
        prv_reply_help();
        return true;
    }

    if (strcmp(args[0], "TELEM") == 0) {
        uint32_t hz = 0U;
        if ((argc < 2) || !prv_parse_u32(args[1], &hz) || (hz > (uint32_t)FOC_MAX_TELEMETRY_HZ)) {
            prv_reply("ERR usage: TELEM <0..%d>\r\n", FOC_MAX_TELEMETRY_HZ);
            return true;
        }
        console_.telemetry_hz = hz;
        prv_reply("OK TELEM %u\r\n", (unsigned)console_.telemetry_hz);
        return true;
    }

    return false;
}

/* 处理带电机前缀的单台电机命令；命令字位于 args[1]。 */
static void prv_dispatch_motor_command(uint8_t motor_id, char* const args[], int argc) {
    if (argc < 2) {
        prv_reply("ERR missing motor command, type HELP\r\n");
        return;
    }

    /* 以电机命令视图复用现有子处理函数：args[0] 视为电机命令字。 */
    char* const* motor_args = &args[1];
    const int motor_argc = argc - 1;
    const char* command = motor_args[0];

    /* 任意合法的 M1/M2 命令都视为该路上位机心跳，维持运行中的安全保护。 */
    foc_motor_heartbeat(motor_id);

    /* PTZ 协调流程占用期间只允许查询、心跳与停止，避免破坏双轴同步轨迹。 */
    if (ptz_motion_is_coordinating()) {
        if (strcmp(command, "STOP") == 0) {
            ptz_motion_stop();
            prv_reply("OK M%u STOP\r\n", (unsigned)(motor_id + 1U));
            return;
        }
        if ((strcmp(command, "GET") != 0) && (strcmp(command, "HEARTBEAT") != 0)) {
            prv_reply("ERR PTZ motion active, use PTZ STOP first\r\n");
            return;
        }
    }

    if (strcmp(command, "MODE") == 0) {
        prv_handle_mode_command(motor_id, motor_args, motor_argc);
    } else if (strcmp(command, "TARGET") == 0) {
        prv_handle_target_command(motor_id, motor_args, motor_argc);
    } else if (strcmp(command, "ENABLE") == 0) {
        const esp_err_t err = foc_motor_set_enabled(motor_id, true);
        if (err == ESP_OK) {
            prv_reply("OK M%u ENABLE\r\n", (unsigned)(motor_id + 1U));
        } else {
            prv_reply("ERR enable rejected, code=%d\r\n", (int)err);
        }
    } else if (strcmp(command, "DISABLE") == 0) {
        const esp_err_t err = foc_motor_set_enabled(motor_id, false);
        if (err == ESP_OK) {
            prv_reply("OK M%u DISABLE\r\n", (unsigned)(motor_id + 1U));
        } else {
            prv_reply("ERR disable rejected, code=%d\r\n", (int)err);
        }
    } else if (strcmp(command, "HEARTBEAT") == 0) {
        prv_reply("OK M%u HEARTBEAT\r\n", (unsigned)(motor_id + 1U));
    } else if (strcmp(command, "STOP") == 0) {
        foc_motor_stop(motor_id);
        prv_reply("OK M%u STOP\r\n", (unsigned)(motor_id + 1U));
    } else if (strcmp(command, "ALIGN") == 0) {
        foc_motor_request_align(motor_id);
        prv_reply("OK M%u ALIGN\r\n", (unsigned)(motor_id + 1U));
    } else if (strcmp(command, "PID") == 0) {
        prv_handle_pid_command(motor_id, motor_args, motor_argc);
    } else if (strcmp(command, "GET") == 0) {
        prv_reply_params(motor_id);
    } else if ((strcmp(command, "LIMIT") == 0) || (strcmp(command, "LPF") == 0) ||
               (strcmp(command, "ACCEL") == 0) || (strcmp(command, "RAMP") == 0) ||
               (strcmp(command, "MOTOR") == 0)) {
        prv_handle_config_command(motor_id, motor_args, motor_argc);
    } else {
        prv_reply("ERR unknown command, type HELP\r\n");
    }
}

/* 将一行命令按空格切分后分发执行；命令关键字大小写敏感（使用大写）。 */
static void prv_dispatch_line(char* line) {
    char* args[SERIAL_CONSOLE_MAX_ARGS] = {NULL};
    int argc = 0;
    char* cursor = line;
    while ((*cursor != '\0') && (argc < SERIAL_CONSOLE_MAX_ARGS)) {
        while ((*cursor == ' ') || (*cursor == '\t')) {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        args[argc++] = cursor;
        while ((*cursor != '\0') && (*cursor != ' ') && (*cursor != '\t')) {
            ++cursor;
        }
        if (*cursor != '\0') {
            *cursor = '\0';
            ++cursor;
        }
    }

    if (argc == 0) {
        return;
    }

    if (prv_handle_global_command(args, argc)) {
        return;
    }

    uint8_t motor_id = 0U;
    if (!prv_parse_motor_prefix(args[0], &motor_id)) {
        /* 三电机固件只识别 M1/M2/M3 前缀，便于调试时快速发现前缀写错。 */
        prv_reply("ERR motor prefix M1/M2/M3 required, type HELP\r\n");
        return;
    }

    if (motor_id == 2U) {
        /* M3（有刷 TILT）命令视图：args[0] 为前缀，命令字位于 args[1]。 */
        if (argc < 2) {
            prv_reply("ERR missing motor command, type HELP\r\n");
            return;
        }
        prv_dispatch_brushed_command(&args[1], argc - 1);
        return;
    }

    prv_dispatch_motor_command(motor_id, args, argc);
}

/* 将读入字节拼装为命令行，超长行丢弃并回报错误。 */
static void prv_feed_byte(uint8_t byte) {
    if ((byte == '\r') || (byte == '\n')) {
        if (console_.line_buffer.is_overflow) {
            prv_reply("ERR line too long\r\n");
        } else if (console_.line_buffer.length > 0U) {
            console_.line_buffer.line[console_.line_buffer.length] = '\0';
            prv_dispatch_line(console_.line_buffer.line);
        }
        console_.line_buffer.length = 0U;
        console_.line_buffer.is_overflow = false;
        return;
    }

    if (console_.line_buffer.length < (sizeof(console_.line_buffer.line) - 1U)) {
        console_.line_buffer.line[console_.line_buffer.length++] = (char)byte;
    } else {
        console_.line_buffer.is_overflow = true;
    }
}

/* 输出指定电机的一行遥测数据，供网页端解析并绘制曲线。 */
static void prv_publish_telemetry_line(uint8_t motor_id) {
    foc_telemetry_t telemetry;
    foc_motor_get_telemetry(motor_id, &telemetry);
    const char* mode_name = (telemetry.mode == FOC_MODE_VELOCITY) ? "v" : "p";
    const char* state_name = "idle";
    switch (telemetry.state) {
        case FOC_STATE_ALIGNING:
            state_name = "align";
            break;
        case FOC_STATE_RUNNING:
            state_name = "run";
            break;
        case FOC_STATE_FAULT:
            state_name = "fault";
            break;
        case FOC_STATE_IDLE:
        default:
            state_name = "idle";
            break;
    }

    /* 将停止原因中的空格替换为下划线，保证 key=value 字段可被逐词解析。 */
    char stop_token[FOC_STOP_REASON_MAX_BYTES] = {0};
    for (size_t index = 0; (index < (sizeof(stop_token) - 1U)) &&
         (telemetry.stop_reason[index] != '\0'); ++index) {
        stop_token[index] = (telemetry.stop_reason[index] == ' ') ? '_' : telemetry.stop_reason[index];
    }

    foc_params_t params;
    foc_motor_get_params(motor_id, &params);
    prv_reply("TELE id=%u t=%u mode=%s state=%s ang=%.4f vel=%.4f tgt=%.4f uq=%.4f ud=%.4f en=%d "
              "fb=%d foc=%d sp=%d mag=%u err=%u fault=%u age=%u cnt=%u dir=%d trj=%.4f terr=%.4f prot=%d "
              "vlim=%u stop=%s\r\n",
              (unsigned)(motor_id + 1U), (unsigned)telemetry.timestamp_ms, mode_name, state_name,
              (double)telemetry.angle_rad, (double)telemetry.velocity_rpm, (double)telemetry.target,
              (double)telemetry.uq_v, (double)telemetry.ud_v, telemetry.is_enabled ? 1 : 0,
              telemetry.feedback_valid ? 1 : 0, telemetry.foc_ok ? 1 : 0, telemetry.sensor_present ? 1 : 0,
              (unsigned)telemetry.magnet_status, (unsigned)telemetry.read_failures,
              (unsigned)telemetry.fault_stops, (unsigned)telemetry.last_sample_age_ms,
              (unsigned)telemetry.sample_count, (int)telemetry.sensor_direction,
              (double)telemetry.trajectory_rad, (double)telemetry.tracking_error_rad,
              (FOC_MOTION_PROTECTIONS != 0) ? 1 : 0, (unsigned)params.velocity_limit_rpm, stop_token);
}

/* 输出电机 3（有刷）的一行遥测数据，供网页端解析并绘制曲线。 */
static void prv_publish_brushed_telemetry_line(void) {
    brushed_telemetry_t telemetry = {0};
    brushed_motor_get_telemetry(&telemetry);
    const char* mode_name = "d";
    switch (telemetry.mode) {
        case BRUSHED_MODE_VELOCITY:
            mode_name = "v";
            break;
        case BRUSHED_MODE_POSITION:
            mode_name = "p";
            break;
        case BRUSHED_MODE_DUTY:
        default:
            mode_name = "d";
            break;
    }
    const char* state_name = "idle";
    switch (telemetry.state) {
        case BRUSHED_STATE_RUNNING:
            state_name = "run";
            break;
        case BRUSHED_STATE_FAULT:
            state_name = "fault";
            break;
        case BRUSHED_STATE_IDLE:
        default:
            state_name = "idle";
            break;
    }

    /* 将停止原因中的空格替换为下划线，保证 key=value 字段可被逐词解析。 */
    char stop_token[BRUSHED_STOP_REASON_MAX_BYTES] = {0};
    for (size_t index = 0; (index < (sizeof(stop_token) - 1U)) &&
         (telemetry.stop_reason[index] != '\0'); ++index) {
        stop_token[index] = (telemetry.stop_reason[index] == ' ') ? '_' : telemetry.stop_reason[index];
    }

    prv_reply("TELE id=3 t=%u mode=%s state=%s dir=%d duty=%.2f pos=%.4f vel=%.4f tgt=%.4f curr=%.3f "
              "cnt=%d enc=%d inv=%d en=%d drv=%d fault=%u stop=%s\r\n",
              (unsigned)telemetry.timestamp_ms, mode_name, state_name, (int)telemetry.direction,
              (double)telemetry.duty_pct, telemetry.position_rad, prv_brushed_velocity_rpm(&telemetry),
              telemetry.target, (double)telemetry.current_a, (int)telemetry.encoder_count,
              telemetry.encoder_ok ? 1 : 0, telemetry.encoder_inverted ? 1 : 0,
              telemetry.is_enabled ? 1 : 0, telemetry.driver_ok ? 1 : 0,
              (unsigned)telemetry.fault_stops, stop_token);
}

/* 串口控制台任务主循环：收命令、按节奏输出电机遥测与周期资源统计。 */
static void prv_console_task(void* argument) {
    (void)argument;
    uint8_t rx_buffer[64];
    uint32_t telemetry_accum_ms = 0U;
    uint32_t stats_accum_ms = 0U;
    uint32_t last_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
    prv_reply_help();
    for (uint8_t motor_id = 0U; motor_id < (uint8_t)FOC_MOTOR_COUNT; ++motor_id) {
        prv_reply_params(motor_id);
    }
    prv_reply_brushed_params();

    while (true) {
        const int bytes_read = usb_serial_jtag_read_bytes(rx_buffer, sizeof(rx_buffer),
                                                          pdMS_TO_TICKS(SERIAL_CONSOLE_POLL_MS));
        for (int index = 0; index < bytes_read; ++index) {
            prv_feed_byte(rx_buffer[index]);
        }

        /* 周期检查 PTZ 协调运动完成状态与双轴故障联动。 */
        ptz_motion_tick();

        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
        const uint32_t elapsed_ms = (now_ms >= last_ms) ? (now_ms - last_ms) : 0U;
        last_ms = now_ms;
        telemetry_accum_ms += elapsed_ms;
        stats_accum_ms += elapsed_ms;

        /* s_telemetry_hz 为 0 表示遥测关闭，仅在收到 TELEM <hz> 后输出。 */
        const uint32_t telemetry_period_ms = (console_.telemetry_hz > 0U) ? (1000U / console_.telemetry_hz) : 0U;
        if ((telemetry_period_ms > 0U) && (telemetry_accum_ms >= telemetry_period_ms)) {
            telemetry_accum_ms = 0U;
            for (uint8_t motor_id = 0U; motor_id < (uint8_t)FOC_MOTOR_COUNT; ++motor_id) {
                prv_publish_telemetry_line(motor_id);
            }
            prv_publish_brushed_telemetry_line();
        }

        if (stats_accum_ms >= (uint32_t)SERIAL_CONSOLE_STATS_PERIOD_MS) {
            stats_accum_ms = 0U;
            /* 周期资源统计使用 DEBUG 等级，默认 INFO 下不输出。 */
            APP_LOGD(TAG, "stats foc_hwm=%u console_hwm=%u heap=%u heap_min=%u",
                     (unsigned)foc_motor_get_stack_high_water_mark(),
                     (unsigned)serial_console_get_stack_high_water_mark(),
                     (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size());
        }
    }
}

/* 安装 USB Serial/JTAG 驱动并创建控制台任务。 */
esp_err_t serial_console_start(void) {
    usb_serial_jtag_driver_config_t driver_config = {
        .tx_buffer_size = FOC_CONSOLE_TX_BUFFER_BYTES,
        .rx_buffer_size = FOC_CONSOLE_RX_BUFFER_BYTES,
    };
    esp_err_t err = usb_serial_jtag_driver_install(&driver_config);
    if (err != ESP_OK) {
        APP_LOGE(TAG, "usb serial jtag driver install failed, err=%d", (int)err);
        return err;
    }

    console_.tx_mutex = xSemaphoreCreateMutex();
    if (console_.tx_mutex == NULL) {
        APP_LOGE(TAG, "tx mutex create failed");
        (void)usb_serial_jtag_driver_uninstall();
        return ESP_ERR_NO_MEM;
    }

    /* 先接管日志输出钩子，再创建任务，避免任务启动输出与日志输出交错。 */
    usb_serial_jtag_vfs_use_driver();
    (void)esp_log_set_vprintf(prv_log_vprintf);

    const BaseType_t created = xTaskCreate(prv_console_task, "serial_console", FOC_CONSOLE_TASK_STACK_BYTES,
                                           NULL, FOC_CONSOLE_TASK_PRIORITY, &console_.task);
    if (created != pdPASS) {
        APP_LOGE(TAG, "console task create failed");
        (void)esp_log_set_vprintf(vprintf);
        usb_serial_jtag_vfs_use_nonblocking();
        vSemaphoreDelete(console_.tx_mutex);
        console_.tx_mutex = NULL;
        (void)usb_serial_jtag_driver_uninstall();
        console_.task = NULL;
        return ESP_ERR_NO_MEM;
    }

    APP_LOGI(TAG, "serial console started, usb_serial_jtag ready");
    return ESP_OK;
}

/* 读取控制台任务栈高水位，单位字节。 */
uint32_t serial_console_get_stack_high_water_mark(void) {
    if (console_.task == NULL) {
        return 0U;
    }

    return (uint32_t)uxTaskGetStackHighWaterMark(console_.task);
}
