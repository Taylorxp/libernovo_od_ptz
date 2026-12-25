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
 * 本层不创建任务：handle_frame 由 BLE 写回调调用，tick 与反馈组装由
 * stand_ble 的周期任务调用，内部用互斥锁保护共享状态。
 * 行为与参数见 docs/PTZ_STAND_BLE_2AXIS.md。
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#include "stand_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 反馈事件队列容量（A1/A7/9B/心跳应答等通知帧）。 */
enum {
    STAND_EVENT_QUEUE_DEPTH = 8,
};

/* 单条轴轨迹最大关键帧数（首帧 9 帧 + 续传追加）。 */
enum {
    STAND_TRAJECTORY_KEYFRAME_CAPACITY = 24,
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
 * 由 BLE 写回调上下文调用；A6/A0 在未使能或电机未就绪时被忽略。
 *
 * @param[in] frame 解码后的帧。
 */
void stand_motion_handle_frame(const stand_frame_t* frame);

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
 * @brief 取走一条待通知主机的协议帧（0xA1/0xA7/0x9B/0x86 应答）。
 *
 * @param[in,out] frame 输出帧缓冲，非空。
 * @return true 表示取到一条事件。
 */
bool stand_motion_pop_event(stand_frame_t* frame);

/**
 * @brief 组装一帧 0x85 电机状态反馈（帧内为完整线协议帧）。
 *
 * @param[in,out] out 输出缓冲，至少 25+4 字节。
 * @param[in] now_us 当前单调时间，单位 us。
 * @return 完整帧字节数；连接未建立或协议未使能时返回 0（不发送）。
 */
size_t stand_motion_build_feedback(uint8_t* out, int64_t now_us);

/**
 * @brief 上报 BLE 连接状态变化：断连时停止运动并保持姿态、清除会话。
 *
 * @param[in] connected true 表示已连接，false 表示断连。
 */
void stand_motion_set_link(bool connected);

/**
 * @brief 查询三路电机是否均已就绪（0x86 ready 语义）。
 *
 * 两路 FOC 电机已对齐且反馈有效，且有刷电机驱动已初始化且无故障。
 *
 * @return true 表示 ready。
 */
bool stand_motion_is_ready(void);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_STAND_MOTION_H */
