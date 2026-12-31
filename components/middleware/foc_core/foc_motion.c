/**
 * @file foc_motion.c
 * @brief 运动轨迹规划实现：位置梯形轨迹与速度加速度斜坡。
 *
 * 算法移植自参考工程 gimbal_control.h 的 retargetPosition/stepMotion，
 * 使用双精度保存位置，避免长时间运行后 float 精度不足。
 */

#include "foc_motion.h"

#include <math.h>
#include <stddef.h>

/* 控制周期与加速度的防错边界。 */
static const double FOC_MOTION_MIN_DT_S = 0.00005;
static const double FOC_MOTION_MAX_DT_S = 0.05;
static const double FOC_MOTION_MIN_ACCEL_RAD_S2 = 0.001;
/* 估算最短运动时间时视为零距离的阈值。 */
static const double FOC_MOTION_MIN_DIST_RAD = 1.0e-12;

/* 将时间缩放系数限制在有效范围，非法值回退为 1.0 保持原始行为。 */
static double prv_clamp_time_scale(double time_scale) {
    if (!isfinite(time_scale) || !(time_scale > 0.0)) {
        return FOC_MOTION_TIME_SCALE_MAX;
    }
    if (time_scale < FOC_MOTION_TIME_SCALE_MIN) {
        return FOC_MOTION_TIME_SCALE_MIN;
    }
    if (time_scale > FOC_MOTION_TIME_SCALE_MAX) {
        return FOC_MOTION_TIME_SCALE_MAX;
    }
    return time_scale;
}

/* 将数值限制在 [min_value, max_value]。 */
static double prv_clamp(double value, double min_value, double max_value) {
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

/* 将轨迹复位到当前轴角并清空所有激活标志。 */
void foc_motion_reset(foc_motion_t* motion, double shaft_rad) {
    if (motion == NULL) {
        return;
    }

    motion->target_rad = shaft_rad;
    motion->trajectory_rad = shaft_rad;
    motion->velocity_rad_s = 0.0;
    motion->position_active = false;
    motion->position_seeded = false;
    motion->velocity_mode_active = false;
}

/* 配置位置目标；首次播种或从速度模式切回时以当前轴角作为轨迹起点。 */
void foc_motion_configure_position(foc_motion_t* motion, double shaft_rad, double target_rad) {
    if (motion == NULL) {
        return;
    }

    if (!motion->position_active || !motion->position_seeded) {
        motion->trajectory_rad = shaft_rad;
        motion->velocity_rad_s = 0.0;
        motion->position_seeded = true;
    }
    motion->target_rad = target_rad;
    motion->position_active = true;
    motion->velocity_mode_active = false;
}

/* 推进一个控制周期的位置或速度轨迹，返回速度参考。 */
double foc_motion_step(foc_motion_t* motion, const foc_motion_command_t* command, double dt_s) {
    if ((motion == NULL) || (command == NULL)) {
        return 0.0;
    }

    const double dt = prv_clamp(dt_s, FOC_MOTION_MIN_DT_S, FOC_MOTION_MAX_DT_S);
    /* 位置轨迹按时间缩放推进，速度模式仍使用实际周期。 */
    const double position_dt = dt * prv_clamp_time_scale(command->time_scale);
    const double max_velocity = fmax(command->velocity_limit_rad_s, 0.0);
    const double acceleration = fmax(command->acceleration_rad_s2, FOC_MOTION_MIN_ACCEL_RAD_S2);

    /* 反馈无效时停止轨迹推进并回到当前轴角，避免无反馈盲目累积目标。 */
    if (!command->feedback_valid) {
        foc_motion_reset(motion, command->shaft_rad);
        return 0.0;
    }

    if (command->velocity_mode) {
        /* 仅在进入速度模式的首个周期播种轨迹，避免每周期重置速度斜坡。 */
        if (!motion->velocity_mode_active) {
            motion->target_rad = command->shaft_rad;
            motion->trajectory_rad = command->shaft_rad;
            motion->velocity_mode_active = true;
            motion->position_active = false;
            motion->position_seeded = false;
            motion->velocity_rad_s = 0.0;
        }
        const double desired = prv_clamp(command->velocity_target_rad_s, -max_velocity, max_velocity);
        motion->velocity_rad_s += prv_clamp(desired - motion->velocity_rad_s, -acceleration * dt,
                                            acceleration * dt);
        motion->trajectory_rad += motion->velocity_rad_s * dt;
        return motion->velocity_rad_s;
    }

    motion->velocity_mode_active = false;
    /* 位置模式未配置目标时以当前轴角作为目标并锁定轨迹起点。 */
    if (!motion->position_active || !motion->position_seeded) {
        motion->target_rad = command->target_rad;
        motion->trajectory_rad = command->shaft_rad;
        motion->velocity_rad_s = 0.0;
        motion->position_active = true;
        motion->position_seeded = true;
    }

    const double error = motion->target_rad - motion->trajectory_rad;
    if (fabs(error) <= 1.0e-12) {
        motion->velocity_rad_s = 0.0;
        return 0.0;
    }

    /* 按剩余距离计算制动速度上限，并与最大速度和最小爬行速度取较优上限。 */
    const double stop_speed = sqrt(2.0 * acceleration * fabs(error));
    const double finish_speed = acceleration * position_dt;
    const double cap = fmax(fmin(max_velocity, stop_speed), fmin(max_velocity, finish_speed));
    const double wanted_velocity = copysign(cap, error);
    motion->velocity_rad_s += prv_clamp(wanted_velocity - motion->velocity_rad_s, -acceleration * position_dt,
                                        acceleration * position_dt);
    motion->velocity_rad_s = prv_clamp(motion->velocity_rad_s, -max_velocity, max_velocity);

    double step = motion->velocity_rad_s * position_dt;
    if (((error > 0.0) && (step > error)) || ((error < 0.0) && (step < error))) {
        /* 本周期跨过目标时按剩余距离和减速度收敛末端速度，避免速度突变。 */
        const double decel = fabs(wanted_velocity - motion->velocity_rad_s) / position_dt;
        motion->velocity_rad_s = copysign(fmin(fabs(error) / position_dt, decel), error);
        step = motion->velocity_rad_s * position_dt;
    }
    motion->trajectory_rad += step;
    return motion->velocity_rad_s;
}

/* 按梯形/三角形速度曲线估算单轴最短运动时间，供双轴协调运动计算公共总时长。 */
double foc_motion_estimate_duration(double distance_rad, double velocity_limit_rad_s, double acceleration_rad_s2) {
    if (!isfinite(distance_rad) || !isfinite(velocity_limit_rad_s) || !isfinite(acceleration_rad_s2)) {
        return 0.0;
    }

    const double distance = fabs(distance_rad);
    const double velocity_limit = fmax(velocity_limit_rad_s, 0.0);
    const double acceleration = fmax(acceleration_rad_s2, FOC_MOTION_MIN_ACCEL_RAD_S2);
    if ((distance <= FOC_MOTION_MIN_DIST_RAD) || (velocity_limit <= 0.0)) {
        return 0.0;
    }

    const double triangular_distance = (velocity_limit * velocity_limit) / acceleration;
    if (distance <= triangular_distance) {
        return 2.0 * sqrt(distance / acceleration);
    }
    return distance / velocity_limit + velocity_limit / acceleration;
}
