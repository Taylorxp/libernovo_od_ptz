#ifndef OD_PTZ_STAND_MOTION_H
#define OD_PTZ_STAND_MOTION_H

/**
 * @file stand_motion.h
 * @brief 支架运控层：协议轴映射、0xA6 伺服外环、0xA0 关键帧轨迹执行、
 *        会话看门狗与 0x85 反馈组装。
 *
 * 轴映射（三电机）：axis0/yaw -> M1(FOC pan)，符号取反；axis1/pitch ->
 * M3(YF-80 有刷 tilt，180B 编码器实测位置闭环)，直接映射；axis2/roll ->
 * M2(FOC roll)，直接映射。
 * 本层不创建任务：handle_frame 由 stand 任务解帧后调用，tick 与反馈组装由
 * stand_ble 的周期任务调用，内部用互斥锁保护共享状态。
 * 行为与参数见 docs/PTZ_STAND_BLE_3AXIS.md。
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#include "stand_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 反馈事件队列容量（A1/A7/A8/9B/心跳应答等通知帧）。 */
enum {
    STAND_EVENT_QUEUE_DEPTH = 32, /*!< 短帧队列，受理时为全部终态预留空间。 */
};

/* 主段与续传各占一个轴块，单块不超过协议上限。 */
enum {
    STAND_TRAJECTORY_KEYFRAME_CAPACITY = STAND_TRAJECTORY_MAX_KEYFRAMES,
};

/** 周期任务节拍输入：当前时间与任务周期。 */
typedef struct {
    int64_t now_us; /*!< 单调时间，单位 us。 */
    float dt_s;     /*!< 本节拍周期，单位 s。 */
} stand_tick_input_t;

/**
 * @brief 初始化支架运控层状态。
 *
 * 清零轴映射、伺服、轨迹与会话状态；不触碰电机硬件，电机由 foc 层管理。
 *
 * @return 成功返回 `ESP_OK`。
 */
esp_err_t stand_motion_init(void);

/**
 * @brief 处理一条已解码的协议帧，按命令分发并可能产生通知事件。
 *
 * 仅消费当前已订阅连接的帧，防止重连后执行旧命令。
 *
 * @param[in] frame 解码后的帧。
 * @param[in] generation 收包时的连接代号。
 */
void stand_motion_handle_frame(const stand_frame_t* frame, uint32_t generation);

/**
 * @brief 周期推进：伺服外环、轨迹插值、会话看门狗与零位捕获。
 *
 * @param[in] input 节拍时间与周期。
 */
void stand_motion_tick(const stand_tick_input_t* input);

/**
 * @brief 查看队列头事件但不取出（发送成功后再 pop_event 丢弃）。
 *
 * @param[in,out] frame 输出帧缓冲，非空。
 * @return true 表示队列存在事件。
 */
bool stand_motion_peek_event(stand_frame_t* frame);

/**
 * @brief 取走一条待通知主机的协议帧（0xA1/0xA7/0xA8/0x9B/0x86 应答）。
 *
 * @param[in,out] frame 输出帧缓冲，非空。
 * @return true 表示取到一条事件。
 */
bool stand_motion_pop_event(stand_frame_t* frame);

/**
 * @brief 组装一帧 0x85 电机状态反馈（帧内为完整线协议帧）。
 *
 * @param[in,out] out 输出缓冲，至少 39 字节（35 字节 payload + 4 字节帧头与 CRC）。
 * @param[in] now_us 当前单调时间，单位 us。
 * @return 完整帧字节数；连接未建立或协议未使能时返回 0（不发送）。
 */
size_t stand_motion_build_feedback(uint8_t* out, int64_t now_us);

/**
 * @brief 上报 BLE 连接状态变化：断连时停止运动并保持姿态、清除会话。
 *
 * @param[in] connected true 表示已订阅通知，false 表示链路失效。
 * @param[in] generation 接收缓冲区的连接代号。
 */
void stand_motion_set_link(bool connected, uint32_t generation);

/**
 * @brief 查询三路电机是否均已就绪（0x86 ready 语义）。
 *
 * 两路 FOC 电机已对齐且反馈有效，且有刷电机驱动及编码器均有效且无故障。
 *
 * @return true 表示 ready。
 */
bool stand_motion_is_ready(void);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_STAND_MOTION_H */
