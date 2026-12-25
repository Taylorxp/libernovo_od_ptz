#ifndef OD_PTZ_PTZ_MOTION_H
#define OD_PTZ_PTZ_MOTION_H

/**
 * @file ptz_motion.h
 * @brief PTZ 双轴运动编排接口：pan/tilt 协调运动与故障联动。
 *
 * 轴映射：水平 pan = M1（FOC motor_id=0），俯仰 tilt = M3（YF-80 有刷，
 * 开环位置执行器 + 航位推算估计）。
 * 本模块不创建任务和队列，所有接口在串口控制台任务中调用。
 */

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** PTZ 轴数量与轴编号。 */
enum {
    PTZ_AXIS_COUNT = 2,
};

/** PTZ 逻辑轴编号，与机械轴语义对应。 */
typedef enum {
    PTZ_AXIS_PAN = 0,  /*!< 水平轴，对应 M1（motor_id=0）。 */
    PTZ_AXIS_TILT = 1, /*!< 俯仰轴，对应 M2（motor_id=1）。 */
} ptz_axis_t;

/** PTZ 运动编排状态。 */
typedef enum {
    PTZ_MOTION_IDLE = 0,    /*!< 空闲，等待命令。 */
    PTZ_MOTION_MOVING = 1,  /*!< 双轴协调位置运动进行中。 */
    PTZ_MOTION_HOLDING = 2, /*!< 双轴位置闭环保持，轨迹已到达目标。 */
    PTZ_MOTION_FAULT = 3,   /*!< 协调过程中有轴故障或中止，等待 PTZ STOP。 */
} ptz_motion_state_t;

/** 双轴协调位置运动命令：角度单位 rad，速度 RPM，加速度 RPM/s。 */
typedef struct {
    double pan_rad;            /*!< 水平轴目标角度，单位 rad。 */
    double tilt_rad;           /*!< 俯仰轴目标角度，单位 rad。 */
    float velocity_rpm;        /*!< 速度上限，0 表示使用两路当前速度限幅的较小值。 */
    float acceleration_rpm_s;  /*!< 加速度上限，0 表示使用两路当前加速度限幅的较小值。 */
} ptz_move_command_t;

/** 双轴独立速度命令，单位 RPM。 */
typedef struct {
    float pan_rpm;  /*!< 水平轴目标速度，单位 RPM。 */
    float tilt_rpm; /*!< 俯仰轴目标速度，单位 RPM。 */
} ptz_velocity_command_t;

/** PTZ 状态快照，供 PTZ GET 与诊断使用。 */
typedef struct {
    ptz_motion_state_t state;        /*!< 当前编排状态。 */
    double target_rad[PTZ_AXIS_COUNT]; /*!< 协调运动目标角度，单位 rad。 */
    double scale[PTZ_AXIS_COUNT];    /*!< 各轴轨迹时间缩放系数。 */
    double duration_s;               /*!< 公共运动总时长，单位 s。 */
    char reason[32];                 /*!< 最近一次停止/故障原因。 */
} ptz_motion_status_t;

/**
 * @brief 初始化 PTZ 运动编排层。
 *
 * 在两类电机初始化完成后调用，清零状态与规划参数，不重新初始化硬件。
 *
 * @return 成功返回 `ESP_OK`。
 */
esp_err_t ptz_motion_init(void);

/**
 * @brief 执行双轴协调位置运动：两轴同时启动、按公共总时长同时到达。
 *
 * 要求两路电机均处于 IDLE 且对齐、反馈、传感器与磁状态就绪；运动中或保持中再次调用返回忙错误。
 *
 * @param[in] command 协调运动命令，非空。
 * @return 成功返回 `ESP_OK`，参数非法返回 `ESP_ERR_INVALID_ARG`，
 *         状态或就绪条件不满足返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t ptz_motion_move_to(const ptz_move_command_t* command);

/**
 * @brief 同时配置两路电机进入独立速度闭环并使能。
 *
 * @param[in] command 双轴速度命令，非空。
 * @return 成功返回 `ESP_OK`，参数非法返回 `ESP_ERR_INVALID_ARG`，
 *         状态或就绪条件不满足返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t ptz_motion_set_velocity(const ptz_velocity_command_t* command);

/**
 * @brief 单轴独立位置运动便捷入口：配置位置模式、可选时间缩放并使能该轴。
 *
 * @param[in] axis 逻辑轴编号（pan 或 tilt）。
 * @param[in] target_rad 目标角度，单位 rad。
 * @param[in] velocity_rpm 速度上限，单位 RPM；0 表示使用该轴当前速度限幅。
 * @return 成功返回 `ESP_OK`，参数非法返回 `ESP_ERR_INVALID_ARG`，
 *         状态或就绪条件不满足返回 `ESP_ERR_INVALID_STATE`。
 */
esp_err_t ptz_motion_move_axis(ptz_axis_t axis, double target_rad, float velocity_rpm);

/**
 * @brief 读取当前 PTZ 编排状态。
 *
 * @param[out] state 状态输出地址，非空。
 * @return 成功返回 `ESP_OK`，参数为空返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t ptz_motion_get_state(ptz_motion_state_t* state);

/**
 * @brief 读取 PTZ 状态快照，包含目标、时间缩放与公共总时长。
 *
 * @param[out] status 状态快照输出地址，非空。
 * @return 成功返回 `ESP_OK`，参数为空返回 `ESP_ERR_INVALID_ARG`。
 */
esp_err_t ptz_motion_get_status(ptz_motion_status_t* status);

/**
 * @brief 查询当前是否处于 PTZ 协调流程（非 IDLE 状态）。
 *
 * @return true 表示 MOVING、HOLDING 或 FAULT，需要限制冲突的单轴运动命令，先执行 PTZ STOP。
 */
bool ptz_motion_is_coordinating(void);

/**
 * @brief 周期检查协调运动完成状态与双轴故障联动。
 *
 * 在串口控制台任务中周期调用；任一路 FAULT 或反馈失效时停止另一路并置 FAULT，
 * 两路轨迹均到达目标后置 HOLDING。
 */
void ptz_motion_tick(void);

/**
 * @brief 停止两路电机并复位 PTZ 编排状态为 IDLE。
 */
void ptz_motion_stop(void);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_PTZ_MOTION_H */
