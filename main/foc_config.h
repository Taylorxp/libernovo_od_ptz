#ifndef OD_PTZ_FOC_CONFIG_H
#define OD_PTZ_FOC_CONFIG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file foc_config.h
 * @brief 双路 FOC 无刷电机的集中硬件与控制默认配置。
 *
 * 电机的 PWM 引脚、驱动使能引脚、AS5600 I2C 引脚及其使用的
 * MCPWM 组、I2C 端口集中定义在 g_foc_motor_hw_configs 中，便于按实际硬件调整。
 */

/* 电机数量：当前硬件包含两路 FOC 无刷电机控制实例。 */
enum {
    FOC_MOTOR_COUNT = 2,
};

/* 单台电机的硬件配置：三相 PWM 引脚、驱动使能、编码器 I2C 引脚与控制器资源。 */
typedef struct {
    int phase_u_gpio;        /*!< in1 相 PWM 引脚。 */
    int phase_v_gpio;        /*!< in2 相 PWM 引脚。 */
    int phase_w_gpio;        /*!< in3 相 PWM 引脚。 */
    int enable_gpio;         /*!< 驱动使能 en 引脚，上电默认输出低电平。 */
    int sda_gpio;            /*!< AS5600 I2C SDA 引脚。 */
    int scl_gpio;            /*!< AS5600 I2C SCL 引脚。 */
    int mcpwm_group_id;      /*!< MCPWM 组号，有效范围 0~1。 */
    int i2c_port;            /*!< I2C 控制器端口号，有效范围 0~1。 */
    uint16_t encoder_address;/*!< AS5600 7 位 I2C 地址。 */
} foc_motor_hw_config_t;

/* 电机硬件配置表，下标与 foc_motor_*() 的 motor_id 一致。 */
extern const foc_motor_hw_config_t g_foc_motor_hw_configs[FOC_MOTOR_COUNT];

/* AS5600 I2C 速率：两路电机各自使用 400 kHz。 */
enum {
    FOC_ENCODER_I2C_SPEED_HZ = 400000,
};

/* MCPWM 载波与计数配置：40 MHz 计数频率、20 kHz 中心对齐 PWM、峰值 1000。 */
enum {
    FOC_MCPWM_RESOLUTION_HZ = 40000000,
    FOC_MCPWM_PWM_FREQ_HZ = 20000,
    FOC_MCPWM_PERIOD_TICKS = FOC_MCPWM_RESOLUTION_HZ / FOC_MCPWM_PWM_FREQ_HZ,
    FOC_MCPWM_PEAK_TICKS = FOC_MCPWM_PERIOD_TICKS / 2,
};

/* 控制任务参数：1 kHz 闭环周期，任务栈使用内部 RAM。 */
enum {
    FOC_CONTROL_LOOP_HZ = 1000,
    FOC_CONTROL_TASK_STACK_BYTES = 4096,
    FOC_CONTROL_TASK_PRIORITY = 10,
    FOC_CONSOLE_TASK_STACK_BYTES = 4096,
    FOC_CONSOLE_TASK_PRIORITY = 5,
    FOC_CONSOLE_RX_BUFFER_BYTES = 1024,
    FOC_CONSOLE_TX_BUFFER_BYTES = 1024,
    FOC_CONSOLE_LINE_MAX_BYTES = 160,
};

/* 电机与控制器默认参数，可在调试页面在线调整。 */
enum {
    FOC_DEFAULT_POLE_PAIRS = 7,
    /* 默认关闭周期遥测输出，由上位机发送 `TELEM <hz>` 按需开启，避免无主机时刷屏。 */
    FOC_DEFAULT_TELEMETRY_HZ = 0,
    FOC_MAX_TELEMETRY_HZ = 100,
    FOC_MAX_I2C_FAIL_COUNT = 10,
    FOC_ALIGN_HOLD_MS = 300,
    FOC_ALIGN_SWEEP_MS = 1000,
    FOC_ALIGN_ZERO_HOLD_MS = 700,
};

/* 运动安全保护编译开关：默认启用，置 0 可编译仅用于固定台架的旁路版本。 */
#ifndef FOC_MOTION_PROTECTIONS
#define FOC_MOTION_PROTECTIONS 1
#endif

/* 固件版本文本统一由根目录 VERSION 文件生成，经 firmware_version_get() 获取。 */

/* 默认控制参数结构对应的常量值，使用 float 便于初始化结构体。 */
#define FOC_DEFAULT_SUPPLY_VOLTAGE_V        12.0f
/* 电压限幅默认 5 V，对应参考安全版默认最大 Vq 输出电压。 */
#define FOC_DEFAULT_VOLTAGE_LIMIT_V         5.0f
/* 对外速度与加速度统一使用 RPM、RPM/s；默认速度限幅 382 RPM 约等于 40 rad/s。 */
#define FOC_DEFAULT_VELOCITY_LIMIT_RPM      382.0f
#define FOC_DEFAULT_ACCELERATION_RPM_S      60.0f
/* 速度环输出斜坡默认 1000 V/s，与参考实现一致。 */
#define FOC_DEFAULT_VELOCITY_RAMP_V_S       1000.0f
/* RPM 到 rad/s 的换算系数：2*pi/60；反向换算为其倒数。 */
#define FOC_RPM_TO_RAD_S                    0.10471975511965977f
#define FOC_RAD_S_TO_RPM                    9.549296585513721f
/* 速度环增益按实机调参收敛：P=0.2、I=5、D=0.001，LPF 0.02 s，抑制低速量化抖动。 */
#define FOC_DEFAULT_VEL_LOOP_KP             0.2f
#define FOC_DEFAULT_VEL_LOOP_KI             5.0f
#define FOC_DEFAULT_VEL_LOOP_KD             0.001f
/* 位置环增益实机标定：P=8、D=0.1 稳定无饱和（默认 P=20/D=0.5 会抖振）。 */
#define FOC_DEFAULT_ANGLE_LOOP_KP           8.0f
#define FOC_DEFAULT_ANGLE_LOOP_KI           0.0f
#define FOC_DEFAULT_ANGLE_LOOP_KD           0.1f
#define FOC_DEFAULT_VELOCITY_LPF_TC_S       0.02f
#define FOC_DEFAULT_ALIGN_VOLTAGE_V         3.0f

#ifdef __cplusplus
}
#endif

#endif /* OD_PTZ_FOC_CONFIG_H */
