# PTZ 双无刷电机运动控制方案设计（借鉴 SimpleFOC）

## 1. 目标与范围

本文档给出在当前双路 FOC 无刷电机（M1、M2）基础上实现 PTZ 运动的方案，明确借鉴 SimpleFOC 的哪些设计、现有代码还需要补什么、接口如何划分以及分阶段落地与验证方法。本次仅做方案设计，不修改固件代码。

- 机械轴定义：电机 1（M1，`motor_id=0`）为水平轴（pan），电机 2（M2，`motor_id=1`）为俯仰轴（tilt）。
- 运动能力：
  1. 两路独立速度闭环（RPM）。
  2. 两路独立位置闭环（多圈 rad）。
  3. 双轴协调位置运动（同时启动、同时到达目标）。
- 实现路线：保留现有 MCPWM / I2C / 保护 / 串口协议，借鉴 SimpleFOC 的分层与运动控制思想，在现有 `foc_motor`、`foc_motion` 上做最小扩展，并新增 PTZ 双轴运动编排层。

不包含：直接引入 SimpleFOC 库替换现有控制核心、有刷电机、回零/软限位保护、电流采样与力矩模式。

## 2. 当前能力现状

### 2.1 硬件与控制实例

- 两路硬件配置集中在 `main/foc_config.h` 的 `foc_motor_hw_config_t` 与 `main/foc_config.c` 的 `g_foc_motor_hw_configs[FOC_MOTOR_COUNT]`（当前 `FOC_MOTOR_COUNT = 2`）：
  - M1：in1=GPIO16、in2=GPIO15、in3=GPIO7、en=GPIO6、SDA=GPIO5、SCL=GPIO4、MCPWM group 0、I2C port 0。
  - M2：in1=GPIO13、in2=GPIO12、in3=GPIO11、en=GPIO10、SDA=GPIO3、SCL=GPIO8、MCPWM group 1、I2C port 1。
- `main/app_main.c` 按 `FOC_MOTOR_COUNT` 循环调用 `foc_motor_init(motor_id)`，单路初始化失败只记录日志，不阻塞另一路。
- `main/foc/foc_motor.c` 中两路状态收拢为 `s_motors[FOC_MOTOR_COUNT]`，共用同一个 1 kHz 控制任务 `prv_control_task()`，每个周期依次调用 `prv_control_tick()` 处理所有已激活电机。
- 每路独立拥有 PWM 驱动、AS5600 编码器、PID、轨迹、保护与遥测状态，互不共享控制变量。

### 2.2 单轴控制链路（已有）

每路电机的控制链路自上而下为：

1. **编码器采样**（`main/drivers/as5600.c`）：读取 AS5600 原始 12 位角度，按 `as5600_angle_delta_counts()` 处理跨零，在 `main/foc/foc_motor.c` 中累计 64 位整数机械计数 `runtime.mech_count`，再换算为双精度多圈轴角 `runtime.control_angle`，避免长时间运行浮点累计误差。
2. **上电对齐**（`prv_start_alignment()` / `prv_align_tick()` / `prv_finish_alignment()`）：流程为 `HOLD 300 ms -> 正向扫场 1000 ms -> 反向扫场 1000 ms -> ZERO_HOLD 700 ms`，与 SimpleFOC `initFOC` / `alignSensor` 思路一致；对齐后记录零点 `zero_mech_count` 与方向 `direction`。
3. **运动轨迹**（`main/foc/foc_motion.c`）：
   - 位置模式：`foc_motion_step()` 生成带速度上限与加速度上限的梯形/制动轨迹，输出 `motion.trajectory_rad` 与速度参考。
   - 速度模式：对目标速度做加速度斜坡，并把速度积分到轨迹位置。
   - 反馈无效时 `foc_motion_reset()` 回到当前轴角，避免盲目累积。
4. **PID 与输出**（`main/foc/foc_pid.c`、`main/foc/foc_motor.c`）：
   - 速度模式：速度环 PID 直接输出 `uq_v`。
   - 位置模式：位置环 PID 以轨迹位置与实测角度误差为输入，输出速度目标，再进入速度环 PID。
   - 速度环带输出斜坡 `output_ramp`、输出限幅与积分限幅；速度超过 200 RPM 时按比例降低速度环 P/I。
5. **SVPWM 输出**（`main/foc/foc_math.c`）：`foc_math_dq_to_duties()` 完成反 Park、反 Clarke 与零序注入，经 `foc_pwm_driver_set_duty()` 写入 20 kHz 中心对齐 MCPWM。
6. **保护与状态**（`prv_run_tick()`、`prv_control_tick()`）：
   - 心跳超时 1500 ms 自动停机并保留对齐；
   - 反馈超时 50 ms、磁状态异常、角度跳变、实际超速（普通/严重门限）、位置扰动超过 200°、I2C 连续失败等进入 fault 并关闭 EN；
   - 故障后需 `STOP`/`ALIGN` 恢复。
7. **调试接口**（`main/debug/serial_console.c`、`tools/foc_debug.html`）：`M1`/`M2` 前缀命令可分别设置速度/位置模式、目标、PID、限幅、使能、停机、对齐，并输出 `TELE id=1`/`id=2` 遥测；网页可选择电机、心跳与 `STOP ALL`。

### 2.3 缺口分析

| 能力 | 当前状态 | 现有实现 | 缺口 |
| --- | --- | --- | --- |
| 独立速度闭环 | 已具备 | `M<n> MODE VELOCITY <rpm>` + `foc_motion` 速度斜坡 + 速度环 PID | 需在 PTZ 层提供统一状态与心跳管理 |
| 独立位置闭环 | 已具备 | `M<n> MODE POSITION <rad>` + `foc_motion` 位置轨迹 + 位置/速度双环 | 无 |
| 双轴协调位置运动 | 未实现 | 两路各自独立规划轨迹 | 缺少公共总时长、同步启动/同时到达、统一中止与故障联动 |
| PTZ 业务接口 | 未实现 | 仅按电机编号下发命令 | 缺少 pan/tilt 语义、组合命令与状态查询 |
| 双轴故障联动 | 未实现 | 单路故障只停该路 | 一路故障时另一路需同步停止并上报 |

## 3. SimpleFOC 借鉴映射

| SimpleFOC 概念 | 当前对应实现 | 本次方案中的处理 |
| --- | --- | --- |
| `FOCMotor` / `BLDCMotor` 实例，保存 `target`、`shaft_angle`、`shaft_velocity`、`voltage_limit`、`velocity_limit` | `foc_motor_instance_t`（`s_motors[]`）与 `foc_params_t` | 保持每轴一个实例；新增字段仅限同步轨迹所需的最小扩展 |
| `MotionControlType::velocity` / `angle` | `FOC_MODE_VELOCITY` / `FOC_MODE_POSITION` | 保持现有两种模式与串口语义不变 |
| `initFOC()` / `alignSensor()` 的 HOLD/SWEEP/ZERO 流程 | `prv_start_alignment()`、`prv_align_tick()`、`prv_finish_alignment()` | 不重写，仅复用对齐结果作为运动使能前提 |
| `Sensor`（AS5600）与 `zero_electric_angle`、`sensor_direction` | `as5600.c`、`runtime.zero_mech_count`、`runtime.direction`、整数计数换算电角度 | 保持现有精度更高的整数累计实现 |
| `PIDController`（含 `output_ramp`、限幅） | `foc_pid.c` 的 `foc_pid_t` | 不修改 PID 结构，复用现有位置/速度环 |
| `LowPassFilter` | `params.velocity_lpf_tc_s` 速度低通 | 保持现有参数与实现 |
| `voltage_limit` / `velocity_limit` / `acceleration` | `foc_params_t` 中 `voltage_limit_v`、`velocity_limit_rpm`、`acceleration_rpm_s` | 协调运动以每轴限幅为上限，不突破 |
| SVPWM / `foc_modulation` | `foc_math_dq_to_duties()`、`foc_pwm_driver` | 不改动 |
| 运动轨迹/加减速 | `foc_motion_step()` 位置梯形轨迹与速度斜坡 | 扩展位置轨迹时间缩放，支持双轴共用总时长 |
| 多轴协调 | SimpleFOC 不内置多轴同步 | 新增 `ptz_motion` 双轴运动编排层 |

不借鉴/不引入的部分：SimpleFOC 库依赖与本项目构建体系无关、当前硬件没有相电流采样所以不引入 current/torque 模式、不引入开环模式、不使用其通用传感器抽象替代现有 AS5600 驱动。

## 4. 总体架构

```text
+--------------------------------------------------------------+
| 应用 / 协议层                                                 |
|  serial_console.c（M1/M2 原有命令 + 新增 PTZ 命令）            |
|  tools/foc_debug.html（原有机电调试 + PTZ 联动区，后续阶段）    |
+------------------------------+-------------------------------+
                               | 调用
+------------------------------v-------------------------------+
| PTZ 双轴运动编排层（新增 main/ptz/ptz_motion.h/.c）            |
|  - 轴映射：pan=M1, tilt=M2                                    |
|  - 模式/状态机：IDLE / MOVING / HOLDING / FAULT                |
|  - 协调规划：公共总时长、每轴时间缩放、同步启动与完成判定       |
|  - 故障联动：任一路 fault 时停止两路；PTZ 心跳统一刷新两路      |
+------------------------------+-------------------------------+
                               | 复用现有公开接口（少量新增）
+------------------------------v-------------------------------+
| 单轴 SimpleFOC 风格控制核心（现有 main/foc/foc_motor.c）       |
|  per motor: 对齐、foc_motion 轨迹、位置环 PID、速度环 PID、    |
|             SVPWM、保护、遥测                                 |
+------------------------------+-------------------------------+
                               | 驱动
+------------------------------v-------------------------------+
| foc_pwm_driver（MCPWM） / as5600（I2C） / foc_math / foc_pid  |
+--------------------------------------------------------------+
```

设计原则：

1. **不新增 FreeRTOS 任务与队列**：运动轨迹仍在现有 1 kHz 控制任务中逐轴推进；`ptz_motion` 不承担硬实时计算，只在命令下发时计算规划参数，并周期检查双轴状态。
2. **不破坏单轴接口**：现有 `foc_motor_*` 与 `M1`/`M2` 命令行为保持不变；`ptz_motion` 基于现有接口组合实现。
3. **安全兜底不变**：每轴原有对齐前提、限幅、超速、反馈超时、扰动、心跳保护继续生效。

## 5. 模块与接口设计

### 5.1 新增 PTZ 运动编排模块

建议文件：

- `main/ptz/ptz_motion.h`
- `main/ptz/ptz_motion.c`
- 注册到 `main/CMakeLists.txt` 的 `SRCS` 与 `INCLUDE_DIRS`（实现阶段进行）。

职责：

- 维护 pan/tilt 到 `motor_id` 的固定映射（M1=pan=0，M2=tilt=1）。
- 管理 PTZ 运动状态机与当前目标/模式/规划参数。
- 在双轴协调位置运动开始时计算每轴时间缩放系数并下发两轴。
- 提供双轴独立速度/位置操作的便捷封装（内部仍调用 `foc_motor_*`）。
- 聚合双轴状态：任一路进入 fault/未就绪，停止另一路并清除运动状态。
- 为 PTZ 命令刷新两路心跳。

建议公开接口（后续实现时按项目规范保持参数不超过 3 个，复杂参数用结构体）：

```c
/* 轴编号：0=水平 pan(M1), 1=俯仰 tilt(M2)。 */
typedef enum {
    PTZ_AXIS_PAN = 0,
    PTZ_AXIS_TILT = 1,
    PTZ_AXIS_COUNT = 2,
} ptz_axis_t;

/* 运动状态。 */
typedef enum {
    PTZ_MOTION_IDLE = 0,     /* 两路未运行，等待命令 */
    PTZ_MOTION_MOVING = 1,   /* 协调位置运动进行中 */
    PTZ_MOTION_HOLDING = 2,  /* 位置模式运行中，轨迹已到位保持 */
    PTZ_MOTION_FAULT = 3,    /* 任一路故障或中止 */
} ptz_motion_state_t;

/* 协调位置运动命令：目标角度（rad）与全局限幅（RPM/RPM/s）。 */
typedef struct {
    double pan_rad;
    double tilt_rad;
    float velocity_rpm;        /* 0 表示使用两路当前速度限幅的较小值 */
    float acceleration_rpm_s;  /* 0 表示使用两路当前加速度限幅的较小值 */
} ptz_move_command_t;

/* 速度运动命令（独立速度模式也可继续使用 M1/M2 命令）。 */
typedef struct {
    float pan_rpm;
    float tilt_rpm;
} ptz_velocity_command_t;

esp_err_t ptz_motion_init(void);
esp_err_t ptz_motion_move_to(const ptz_move_command_t* command);
esp_err_t ptz_motion_set_velocity(const ptz_velocity_command_t* command);
esp_err_t ptz_motion_move_axis(uint8_t axis, double target_rad, float velocity_rpm);
esp_err_t ptz_motion_get_state(ptz_motion_state_t* state);
void ptz_motion_tick(void);  /* 周期检查故障联动与完成状态 */
void ptz_motion_stop(void);
```

说明：

- `ptz_motion_init()` 在 `app_main()` 初始化两路电机之后调用，只做状态清零与映射确认，不重新初始化硬件。
- `ptz_motion_move_axis()` 为独立位置控制的便捷入口；串口原 `M<n> MODE POSITION` 仍可直接使用。
- 所有返回 `esp_err_t` 的接口在参数非法时返回 `ESP_ERR_INVALID_ARG`，前置条件不满足（未对齐、反馈无效、忙等）返回 `ESP_ERR_INVALID_STATE`。

### 5.2 对现有 `foc_motion` / `foc_motor` 的最小扩展

为支持双轴同步到达，需要在现有位置轨迹上增加“时间缩放”能力，不改动 PID、SVPWM、保护算法和单位约定。

1. `main/foc/foc_motion.h/.c`：
   - 在 `foc_motion_t` 中增加时间缩放字段（建议 `double time_scale`，默认 1.0）。
   - 新增 `void foc_motion_set_time_scale(foc_motion_t* motion, double time_scale)`，内部限制在合理区间（如 `0.05 ~ 1.0` 或按最大同步倍率配置），1.0 表示原有行为。
   - `foc_motion_step()` 的位置模式分支中，以 `dt_effective = dt * time_scale` 推进轨迹；速度模式分支保持 `dt` 不变。由于 `foc_motion_step()` 的加速度与速度限幅按 `dt_effective` 计算，时间缩放只会拉伸轨迹时间，不会增大实际速度/加速度峰值。
   - 停止、故障、切换模式或独立位置命令重新配置目标时，将 `time_scale` 复位为 1.0，保证原有 `M1`/`M2` 位置行为完全不变。
2. `main/foc/foc_motor.h/.c`：
   - 新增 `esp_err_t foc_motor_set_position_time_scale(uint8_t motor_id, float time_scale)`，在实例锁内写入运行时字段，供 `prv_run_tick()` 构造 `foc_motion_command_t` 时使用。
   - 新增辅助接口 `double foc_motor_get_motion_target(uint8_t motor_id)` 或复用 `foc_motor_get_telemetry().trajectory_rad/target` 获取当前位置与轨迹；设计上优先复用已有 `foc_telemetry_t` 的 `angle_rad`、`velocity_rpm`、`target`、`trajectory_rad`、`state`、`feedback_valid`、`aligned`、`is_enabled`，不新增额外遥测字段。
   - `foc_motor_set_mode()`/`foc_motor_stop()`/故障分支中复位 `time_scale = 1.0`。

### 5.3 三种运动模式的具体实现

#### 5.3.1 独立速度闭环

- 直接复用现有能力：`M<n> MODE VELOCITY <rpm>`、`M<n> ENABLE`、`M<n> TARGET <rpm>`、`M<n> STOP`。
- 轨迹由 `foc_motion_step()` 的速度模式分支做加速度斜坡，速度环 PID 输出 `uq_v`。
- PTZ 层仅在需要时提供 `ptz_motion_set_velocity()` 包装：分别调用两路 `foc_motor_set_mode()` 与 `foc_motor_set_enabled()`；任一路使能失败则停止已使能的一路。
- 心跳：原有 `M1`/`M2` 命令各自刷新对应电机心跳；`PTZ` 命令统一刷新两路。

#### 5.3.2 独立位置闭环

- 直接复用现有能力：`M<n> MODE POSITION <rad>` + `M<n> ENABLE`；轨迹时间缩放保持 1.0，行为与改动前一致。
- `ptz_motion_move_axis()` 作为便捷封装，内部将轴编号映射为 `motor_id` 后调用现有 `foc_motor_set_mode/set_enabled`。
- 位置模式轨迹使用 `foc_motion_step()`，位置环输出速度目标，速度环闭环跟踪。

#### 5.3.3 双轴协调位置运动

触发条件（前置检查，任一不满足则拒绝并返回 `ESP_ERR_INVALID_STATE`）：

- 两路均已完成对齐（`aligned == true`、`foc_ok == true`）、`feedback_valid == true`、`sensor_present == true`；
- 两路均无 fault；允许在 IDLE 或位置保持（`HOLDING`）状态下发起；Phase 1 推荐在 IDLE 下发起（或内部先统一 `STOP` 再启动），确保两条位置轨迹都从当前轴角重新播种，避免旧轨迹残留；
- 运动中（`MOVING`）再次发起：拒绝并提示先 `PTZ STOP`（Phase 1 不做在线重规划，避免速度和轨迹不连续）。

流程：

1. 读取两路当前实测角度 `angle_rad` 与当前参数，计算各轴距离 `d_i = |target_i - angle_i|`。
2. 计算各轴在当前 `velocity_limit_rpm`、`acceleration_rpm_s` 下的最短运动时间 `T_i`（见第 6 节），令 `T_common = max(T_pan, T_tilt)`；若 `T_common` 小于最小运动时间（避免极小目标除零），取一个最小时长下限。
3. 计算每轴时间缩放系数 `k_i = T_i / T_common`（`T_i == 0` 时 `k_i = 1.0`，该轴保持不动）。
4. 两轴统一进入位置模式（Phase 1 推荐在停止态执行）：先调用 `foc_motor_set_mode(motor_id, FOC_MODE_POSITION, target)`，再调用 `foc_motor_set_position_time_scale(motor_id, k_i)`，最后在同一控制调度周期之前调用两路 `foc_motor_set_enabled(motor_id, true)`。因为两路共用同一个 1 kHz 控制任务，两路会在同一个 tick 开始推进轨迹。
5. `ptz_motion_tick()` 在命令循环/控制台任务（10 ms 周期）中检查两路状态：
   - 任一路进入 `FOC_STATE_FAULT` 或对齐/反馈失效：立即对另一路调用 `foc_motor_stop()`，状态置 `PTZ_MOTION_FAULT`，记录停止原因，要求 `PTZ STOP` 后重新对齐/使能。
   - 两路 `trajectory_rad` 均到达目标且实测误差在容差内：状态置 `PTZ_MOTION_HOLDING`，两路继续位置闭环保持。
6. `PTZ STOP` / `ptz_motion_stop()`：停止两路、复位 `time_scale` 与运动状态为 `IDLE`。

与现有命令的互斥：

- 当 `ptz_motion` 状态为 `MOVING` 时，串口直接发送 `M1`/`M2` 的 `MODE`、`TARGET`、`ENABLE`、`PID`、`LIMIT`、`ACCEL` 等命令应被拒绝并提示先 `PTZ STOP`，避免破坏同步轨迹；`M1 STOP`/`M2 STOP`/`STOP ALL` 允许并同时把 PTZ 状态置为 `IDLE`。
- 当 PTZ 状态非 `MOVING` 时，原有 `M1`/`M2` 命令保持完全可用。

### 5.4 串口协议扩展建议（实现阶段再落地）

在保留现有 `M1`/`M2` 命令和 `TELE` 字段不变的前提下，新增全局 `PTZ` 命令：

| 命令 | 说明 | 应答示例 |
| --- | --- | --- |
| `PTZ MOVE <pan_rad> <tilt_rad> [vel_rpm] [accel_rpm_s]` | 双轴协调位置运动；角度单位 rad；速度/加速度省略时取两路当前限幅较小值 | `OK PTZ MOVE t=0.812` 或 `ERR ...` |
| `PTZ VEL <pan_rpm> <tilt_rpm> [accel_rpm_s]` | 可选：双轴同时进入独立速度模式（也可继续用 M1/M2 分别下发） | `OK PTZ VEL` |
| `PTZ GET` | 返回 PTZ 状态、两轴目标/实测/误差、同步总时长与缩放系数 | `OK PTZ state=holding ...` |
| `PTZ HEARTBEAT` | 同时刷新两路心跳 | `OK PTZ HEARTBEAT` |
| `PTZ STOP` | 停止两路并复位 PTZ 状态 | `OK PTZ STOP` |

约束与兼容性：

- 现有 `SERIAL_CONSOLE_MAX_ARGS = 8`、`FOC_CONSOLE_LINE_MAX_BYTES = 160`、回复缓冲 320 字节足够容纳上述短命令，无需修改缓冲区大小。
- PTZ 命令刷新两路心跳：只要上层周期性发送 `PTZ HEARTBEAT`，两路 1500 ms 心跳超时不会触发。
- 调试网页后续可增加“PTZ 模式”区域（pan/tilt 目标输入、`PTZ MOVE`/`PTZ STOP` 按钮和双轴误差显示），Phase 1 可继续使用现有 M1/M2 页面手动验证。

## 6. 双轴协调运动算法

### 6.1 单轴最短运动时间

对单轴目标距离 `d = |target - current|`，当前速度上限 `v_max = velocity_limit_rpm * FOC_RPM_TO_RAD_S`，加速度上限 `a_max = acceleration_rpm_s * FOC_RPM_TO_RAD_S`：

- `d == 0`：`T = 0`。
- 三角形/梯形判定：
  - 若 `d <= v_max^2 / a_max`：`T = 2 * sqrt(d / a_max)`（未达到速度上限）。
  - 否则：`T = d / v_max + v_max / a_max`（先加速到 `v_max`，匀速，再减速）。

由于现有 `foc_motion_step()` 采用带制动速度上限 `sqrt(2*a*|error|)` 与加速度斜坡的离散实现，解析式与实际轨迹结束时间存在不超过若干控制周期的差异。实现阶段建议：

1. 用上述解析式作为初始估算，或
2. 在 `foc_motion` 中提供一个纯函数 `foc_motion_estimate_duration(...)`，在 1 ms 仿真步长下空跑同一算法得到精确 `T_i`（不修改实际轨迹状态），避免解析式与实现的离散偏差。

### 6.2 时间缩放实现同步

- `T_common = max(T_pan, T_tilt)`。
- `k_i = T_i / T_common`（`0 < k_i <= 1`）。
- 两轴在同一个 1 kHz 控制周期开始执行：`foc_motion_step()` 位置分支使用 `dt_effective = dt * k_i`。
- 效果等价于把较快轴的原轨迹在时间轴上均匀拉长 `1/k_i` 倍：
  - 两轴在 `t=0` 同时开始加速；
  - 两轴在 `t = T_common` 同时到达目标；
  - 速度峰值与加速度峰值保持不超过原 `v_max`、`a_max`（因为时间被拉长，而轨迹幅值不变）。
- 若某轴目标距离为 0：该轴 `k_i = 1.0`，目标等于当前角度，轨迹保持不动，与另一轴同步保持。

### 6.3 同步与限幅判据

- 启动同步：记录两路 `state` 变为 `run` 且 `trajectory_rad` 开始变化的时刻，启动时间差应在 1 个控制周期（1 ms）内。
- 到达同步：两路 `trajectory_rad` 达到目标的时间差应在 1~2 个控制周期内；实测角度进入并保持在目标容差（建议以现有位置闭环稳态误差 ±0.05 rad 为调试参考，最终按实机标定）的时间差不超过 `max(20 ms, 2% * T_common)`。
- 限幅：整个运动过程两路 `|vel|` 不得超过各自 `velocity_limit_rpm`，离散差分得到的加速度不得超过 `acceleration_rpm_s`（计一个控制周期离散误差）。
- 故障联动：任一路进入 fault 或心跳超时，另一路应在 `ptz_motion_tick()` 周期（10 ms）内停止；`PTZ STOP` 应立即停止两路。

## 7. 实施步骤

建议拆分为两个实现 change（本次仅方案，不执行）：

### 阶段 1：轨迹时间缩放与同步核心

1. `main/foc/foc_motion.h/.c`：增加 `time_scale` 字段与 setter，位置分支使用缩放后的 `dt`；默认 1.0 时行为与当前完全一致。
2. `main/foc/foc_motor.h/.c`：增加 `foc_motor_set_position_time_scale()`，在停止/切换模式/故障时复位；必要时增加 `foc_motion_estimate_duration()` 纯函数。
3. 更新注释与单元级验证（主机端脚本/测试验证梯形轨迹时间缩放后两轴结束时间一致、峰值不超限）。

### 阶段 2：PTZ 运动编排层与协议

1. 新增 `main/ptz/ptz_motion.h/.c`，实现轴映射、状态机、协调规划、独立模式包装、故障联动与 `ptz_motion_tick()`。
2. `main/app_main.c`：两路 `foc_motor_init()` 后调用 `ptz_motion_init()`。
3. `main/debug/serial_console.c`：新增 `PTZ` 全局命令分发与 `prv_publish_ptz_status_line()`（或在 `PTZ GET` 中输出状态）；主循环周期调用 `ptz_motion_tick()`；命令互斥检查。
4. `tools/foc_debug.html`：增加 PTZ 模式面板（可选，Phase 2 完成）。
5. 更新 `doc/FOC_DEBUG_GUIDE.md`、`State/current.md` 与 `State/pitfalls.md`（若发现并修复问题）。

## 8. 验证方案

### 8.1 静态检查

- `git diff --check` 无错误。
- 按项目约定由用户执行 `idf.py build`；确认无编译告警/错误。
- 若修改 `tools/foc_debug.html`，执行内联脚本 `node --check`。
- 检查新增函数参数数量（AGENTS 要求不超过 3 个，超出用结构体）、注释中文、日志英文。

### 8.2 主机仿真验证（不依赖硬件）

- 用 `foc_motion_step()` 的纯仿真程序验证：
  - `time_scale = 1.0` 与现有轨迹一致；
  - 两轴不同距离（例如 pan 1 rad、tilt 0.3 rad）在同一 `T_common` 下同时到达；
  - 轨迹全程速度/加速度峰值不超过设定限幅；
  - 零距离、极小距离、极大距离边界不除零、不溢出。

### 8.3 台架/实机验证

1. **回归**：原有 `M1`/`M2` 独立速度、位置、对齐、保护、遥测行为不变（重点确认 `time_scale` 默认 1.0 不影响原轨迹）。
2. **独立速度**：`M1 MODE VELOCITY`/`M2 MODE VELOCITY` 分别运行并观察 `TELE` 的 `vel`/`trj`/`tgt`。
3. **独立位置**：`M1 MODE POSITION`/`M2 MODE POSITION` 分别定位，确认稳态误差与改动前一致。
4. **双轴协调**：
   - 两轴同距离（如各 1 rad）与不同距离（如 pan 1.5 rad、tilt 0.4 rad）分别执行 `PTZ MOVE`；
   - 采集两路 `TELE id=1` 与 `id=2` 的 `trj`/`ang`/`vel`，验证同时启动、同时到达、目标误差达标；
   - 验证全程 `vel` 不超过 `vlim`，无 `fault`。
5. **边界与异常**：
   - 运动中 `PTZ STOP`、`M1 STOP`、`M2 STOP`、`STOP ALL` 能停止两路并清除 PTZ 状态；
   - 单轴未对齐/反馈无效/故障时 `PTZ MOVE` 被拒绝；
   - 运动中一路失联或心跳超时，另一路在 10 ms 内停止并上报故障；
   - 运动中下发冲突的 `M1`/`M2` 运动命令被拒绝并提示先 `PTZ STOP`。
6. **资源**：不新增任务/队列/动态内存；记录 `STATS` 连续两个周期的 `foc_hwm`、`console_hwm`、`heap`、`heap_min`，确认栈余量满足要求（预计新增状态静态 RAM 小于 128 字节）。

## 9. 风险与待标定项

1. **电机 2 硬件历史问题**：历史记录中旧 M2 硬件曾出现对齐期间无运动反馈；实机运动验证前需先确认 M2 能正常对齐并进入闭环，否则协调运动无法验收。
2. **位置零点为相对值**：AS5600 多圈角度基于对齐零点，掉电后零点可能变化；本方案不包含回零/绝对位置保存，不能直接映射为云台绝对角度。
3. **机械映射与减速比**：当前角度是电机轴弧度；若 pan/tilt 经过减速机构，需要在 PTZ 层做减速比与方向换算（建议在 `ptz_motion` 中预留每轴比例/方向配置，标定后写入配置）。
4. **同步是轨迹级而非闭环耦合**：两轴各自的位置/速度环独立抗扰，协调运动只保证规划轨迹同时启动/到达；若两轴机械耦合或负载差异大，实际轴角到位时间可能有差异，后续可考虑同步误差反馈或前馈。
5. **运动中改参**：同步缩放系数在发起时计算；运动中若修改单轴 PID/限幅/加速度会破坏同步，串口应在 `PTZ MOVING` 期间拒绝此类修改。
6. **保护阈值**：位置扰动保护 200° 比较 `trajectory_rad` 与实际轴角，时间缩放后轨迹仍连续；但大幅外力仍会触发保护，运动验证建议先空载、从小角度开始。
7. **实机标定**：方向符号、减速比、位置容差、最小运动时间、同步误差阈值需实机标定后固化到配置或文档。

## 10. 非目标

- 不直接引入 SimpleFOC 库替换现有 FOC 控制核心。
- 不实现有刷电机控制。
- 不实现回零、软限位、绝对位置保存。
- 不实现电流采样、力矩模式或开环模式。
- 本次提交不修改任何固件/网页实现代码，不执行编译、烧录与实机验证。
