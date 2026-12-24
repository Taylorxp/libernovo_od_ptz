#ifndef OD_PTZ_FOC_MOTION_H
#define OD_PTZ_FOC_MOTION_H

/**
 * @file foc_motion.h
 * @brief 运动轨迹规划：为位置模式提供速度/加速度限幅轨迹，为速度模式提供加速度斜坡。
 *
 * 目标值与轨迹分开保存，轨迹只在反馈有效时推进；停机、故障或切换模式后
 * 重新以当前轴角作为轨迹起点，避免旧目标导致大幅跳变。
 */

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 位置轨迹时间缩放范围：1.0 为原始速度，数值越小轨迹在时间轴上拉得越长。 */
#define FOC_MOTION_TIME_SCALE_MIN 0.01
#define FOC_MOTION_TIME_SCALE_MAX 1.0

/** 运动轨迹状态，所有角度均为控制坐标系多圈弧度。 */
typedef struct {
    double target_rad;          /*!< 最终目标位置，单位 rad。 */
    double trajectory_rad;      /*!< 带速度与加速度限幅的位置轨迹，单位 rad。 */
    double velocity_rad_s;      /*!< 速度参考/轨迹当前速度，单位 rad/s。 */
    bool position_active;       /*!< 位置模式轨迹是否已激活。 */
    bool position_seeded;       /*!< 位置轨迹是否已用当前位置播种。 */
    bool velocity_mode_active;  /*!< 速度模式是否已激活。 */
} foc_motion_t;

/** 单周期轨迹推进输入参数。 */
typedef struct {
    double target_rad;             /*!< 位置模式最终目标，单位 rad。 */
    double velocity_target_rad_s;  /*!< 速度模式目标速度，单位 rad/s。 */
    double shaft_rad;              /*!< 当前实测/控制轴角，单位 rad。 */
    double velocity_limit_rad_s;   /*!< 最大速度幅值，单位 rad/s。 */
    double acceleration_rad_s2;    /*!< 最大加速度，单位 rad/s²。 */
    bool velocity_mode;            /*!< true 为速度模式，false 为位置模式。 */
    bool feedback_valid;           /*!< 反馈是否有效，无效时轨迹复位到当前轴角。 */
    double time_scale;             /*!< 位置轨迹时间缩放系数 0.01~1.0，仅影响位置模式。 */
} foc_motion_command_t;

/**
 * @brief 将轨迹复位到当前轴角，清空速度与激活标志。
 *
 * @param[in,out] motion 轨迹状态。
 * @param[in] shaft_rad 当前轴角，单位 rad。
 */
void foc_motion_reset(foc_motion_t* motion, double shaft_rad);

/**
 * @brief 配置位置模式目标；首次播种时轨迹从当前轴角开始。
 *
 * @param[in,out] motion 轨迹状态。
 * @param[in] shaft_rad 当前轴角，单位 rad。
 * @param[in] target_rad 位置目标，单位 rad。
 */
void foc_motion_configure_position(foc_motion_t* motion, double shaft_rad, double target_rad);

/**
 * @brief 推进一个控制周期的轨迹并返回速度参考。
 *
 * 位置模式返回轨迹速度，位置结果写入 motion->trajectory_rad；
 * 速度模式返回加速度限幅后的速度参考并同步积分轨迹位置。
 *
 * @param[in,out] motion 轨迹状态。
 * @param[in] command 轨迹输入参数。
 * @param[in] dt_s 控制周期，单位 s。
 * @return 当前轨迹速度参考，单位 rad/s。
 */
double foc_motion_step(foc_motion_t* motion, const foc_motion_command_t* command, double dt_s);

/**
 * @brief 按梯形/三角形速度曲线估算单轴最短运动时间。
 *
 * 距离为 0 或限幅非正时返回 0；用于双轴协调运动计算公共总时长与时间缩放系数。
 *
 * @param[in] distance_rad 目标与当前轴角的距离绝对值，单位 rad。
 * @param[in] velocity_limit_rad_s 速度上限，单位 rad/s。
 * @param[in] acceleration_rad_s2 加速度上限，单位 rad/s²。
 * @return 估算运动时间，单位 s。
 */
double foc_motion_estimate_duration(double distance_rad, double velocity_limit_rad_s, double acceleration_rad_s2);

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_FOC_MOTION_H */
