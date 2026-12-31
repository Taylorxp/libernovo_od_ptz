# OD-PTZ 当前设备控制与引脚分配文档

> 本文档按当前 `main` 分支固件代码（`main/` 目录）整理，说明 OD-PTZ 三电机设备的全部引脚占用、电机/编码器硬件连接、控制通道、任务节拍与保护行为。引脚数值以源码常量为准，并标注对应来源文件，便于硬件核对与新人接手。

## 1. 设备概述

- 主控：ESP32-S3，固件目标 `od_ptz`（根目录 `VERSION` = `1.0.0`）。
- 执行器：
  - **M1**：FOC 无刷电机（AS5600 磁编码器，独立 I2C + MCPWM 三相 PWM），逻辑角色为 pan（水平）/协议 axis0 yaw。
  - **M2**：FOC 无刷电机（AS5600 磁编码器，独立 I2C + MCPWM 三相 PWM），逻辑角色为 roll（横滚）/协议 axis2 roll。
  - **M3**：YF-80 有刷直流电机（180B AB 相增量编码器，双路 LEDC PWM + EN + CURR ADC），逻辑角色为 tilt（俯仰）/协议 axis1 pitch。
- 通信通道：
  - USB Serial/JTAG（文本调试控制台，不承载 BLE 二进制协议）；
  - BLE NimBLE NUS 服务（`OD-PTZ`，二进制线协议，与 USB 调试通道相互独立）。
- 固件未使用任何 UART 外设引脚，也未使用 SPI。

```mermaid
flowchart LR
    Host["主机 / 调试网页"] -->|"USB Serial/JTAG 文本命令"| Console["serial_console 任务 10 ms"]
    Host -->|"BLE NUS 二进制帧"| BLE["stand_ble 任务 5 ms"]
    Console --> FOC["foc_motor 控制任务 1 kHz (M1/M2)"]
    Console --> BR["brushed_motor 控制任务 100 Hz (M3)"]
    Console --> PTZ["ptz_motion 双轴编排"]
    BLE --> SM["stand_motion 轴映射 / 会话 / 运动组"]
    SM --> FOC
    SM --> BR
    FOC --> M1["M1: FOC 无刷 + AS5600"]
    FOC --> M2["M2: FOC 无刷 + AS5600"]
    BR --> M3["M3: YF-80 有刷 + 180B 编码器"]
```

## 2. GPIO 引脚总表

| GPIO | 信号 / 功能 | 方向 | 外设资源 | 说明 | 代码来源 |
| --- | --- | --- | --- | --- | --- |
| GPIO1 | M3 编码器 ENC_A | 输入 | PCNT（通道 A 边沿） | 内部上拉；当前机构 PWM2 抬头时原始计数增加，上电默认 `inv=0` | `main/brushed/brushed_encoder.h` |
| GPIO2 | M3 编码器 ENC_B | 输入 | PCNT（通道 B 边沿） | 内部上拉，与 ENC_A 组成正交四倍频 | `main/brushed/brushed_encoder.h` |
| GPIO3 | M2 AS5600 I2C SDA | 双向 | I2C port 1 | 与 GPIO8 组成独立 I2C 总线，400 kHz，从地址 0x36 | `main/foc_config.c` |
| GPIO4 | M1 AS5600 I2C SCL | 输出 | I2C port 0 | 与 GPIO5 组成独立 I2C 总线，400 kHz，从地址 0x36 | `main/foc_config.c` |
| GPIO5 | M1 AS5600 I2C SDA | 双向 | I2C port 0 | M1 编码器数据线 | `main/foc_config.c` |
| GPIO6 | M1 驱动使能 EN | 输出 | GPIO | 高电平使能，上电默认低电平 | `main/foc_config.c` |
| GPIO7 | M1 三相 PWM W（in3） | 输出 | MCPWM group 0 | 20 kHz 中心对齐 PWM | `main/foc_config.c` |
| GPIO8 | M2 AS5600 I2C SCL | 输出 | I2C port 1 | M2 编码器时钟线 | `main/foc_config.c` |
| GPIO9 | M3 电流采样 CURR | 模拟输入 | ADC1_CH8 | 12 bit，12 dB 衰减；0–3.48 V ↔ 0–10 A，需 `M3 CAL` 校零偏 | `main/brushed/brushed_motor.c` |
| GPIO10 | M2 驱动使能 EN | 输出 | GPIO | 高电平使能，上电默认低电平 | `main/foc_config.c` |
| GPIO11 | M2 三相 PWM W（in3） | 输出 | MCPWM group 1 | 20 kHz 中心对齐 PWM | `main/foc_config.c` |
| GPIO12 | M2 三相 PWM V（in2） | 输出 | MCPWM group 1 | 20 kHz 中心对齐 PWM | `main/foc_config.c` |
| GPIO13 | M2 三相 PWM U（in1） | 输出 | MCPWM group 1 | 20 kHz 中心对齐 PWM | `main/foc_config.c` |
| GPIO15 | M1 三相 PWM V（in2） | 输出 | MCPWM group 0 | 20 kHz 中心对齐 PWM | `main/foc_config.c` |
| GPIO16 | M1 三相 PWM U（in1） | 输出 | MCPWM group 0 | 20 kHz 中心对齐 PWM | `main/foc_config.c` |
| GPIO19 | USB D−（内置 USB Serial/JTAG） | 双向 | USB Serial/JTAG | ESP32-S3 固定 USB 引脚，系统控制台占用 | `sdkconfig`（`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG`） |
| GPIO20 | USB D+（内置 USB Serial/JTAG） | 双向 | USB Serial/JTAG | 固定 USB 引脚，禁止复用；M3 编码器原提议 GPIO20 因此弃用 | `main/brushed/brushed_encoder.h` |
| GPIO40 | M3 驱动使能 EN | 输出 | GPIO | 高电平使能，上电默认低电平（滑行） | `main/brushed/brushed_motor.c` |
| GPIO41 | M3 反转 PWM2 | 输出 | LEDC low-speed mode，TIMER0 / CH1 | 8 kHz；与 EN=1 且 PWM1=0 时反转；占空比硬限 97% | `main/brushed/brushed_motor.c` |
| GPIO42 | M3 正转 PWM1 | 输出 | LEDC low-speed mode，TIMER0 / CH0 | 8 kHz；与 EN=1 且 PWM2=0 时正转；占空比硬限 97% | `main/brushed/brushed_motor.c` |

> 未被上表列出的 GPIO 当前固件未使用。仓库 `AGENTS.md` 中关于 OD2 新板（JCB35N、M0603B223、GN1650、TOF 等）的硬件约束在当前 `main` 固件代码中没有对应驱动实现，不纳入本表。

## 3. 电机与编码器硬件详情

### 3.1 M1 / M2：FOC 无刷电机

| 项目 | M1 | M2 |
| --- | --- | --- |
| 三相 PWM U / V / W（in1/in2/in3） | GPIO16 / GPIO15 / GPIO7 | GPIO13 / GPIO12 / GPIO11 |
| 驱动使能 EN | GPIO6（高有效，默认低） | GPIO10（高有效，默认低） |
| MCPWM 组 | group 0 | group 1 |
| AS5600 I2C | port 0：SDA GPIO5 / SCL GPIO4 | port 1：SDA GPIO3 / SCL GPIO8 |
| AS5600 7 位地址 | 0x36 | 0x36 |
| I2C 速率 | 400 kHz | 400 kHz |
| 逻辑角色 | pan（水平）/ BLE axis0 yaw | roll（横滚）/ BLE axis2 roll |
| 控制环 | 1 kHz 任务，FOC 电流/速度/位置环 | 同左 |

- PWM：MCPWM 计数频率 40 MHz、中心对齐 20 kHz、峰值 1000 ticks（`main/foc_config.h`）。
- 默认参数：7 极对、母线 12 V、电压限幅 5 V、速度限幅 382 RPM、加速度 60 RPM/s、对齐电压 3 V（`main/foc_config.h`）。
- 上电初始化后自动执行对齐：固定保持 300 ms → 正扫 1000 ms → 反扫 1000 ms → 零位保持 700 ms（`foc_config.h` / `foc_motor.c`）。
- 两路 AS5600 地址相同，因此各自使用独立 I2C 控制器，不能并联在同一总线。

### 3.2 M3：YF-80 有刷电机 + 180B 编码器

**驱动输出真值表（`main/drivers/brushed_driver.h`）**

| EN（GPIO40） | PWM1（GPIO42） | PWM2（GPIO41） | 电机状态 |
| --- | --- | --- | --- |
| 0 | 任意 | 任意 | 滑行（输出关断） |
| 1 | 占空比 D | 0 | 驱动正转（当前机构低头） |
| 1 | 0 | 占空比 D | 驱动反转（当前机构抬头） |
| 1 | 0 | 0 | 刹车 |

- PWM 频率 8 kHz（资料推荐 5–10 kHz），占空比范围 0–97%（硬限幅，不允许 100%）。
- 控制任务 100 Hz；支持 DUTY（直接占空比）、VELOCITY（编码器实测 RPM 闭环 PI：前馈×0.82 标定 + PI，默认 Kp=1.2、Ki=50.0，目标钳制 ±16 RPM，条件抗饱和 + 4 RPM 积分分离，输出 0~97%）、POSITION（编码器实测位置 P 闭环，Kp=8 /s，速度上限使用运行时速度限幅默认 16 RPM/最大 21 RPM，普通死区 0.005 rad，BLE 轨迹末段 ±0.20°，到位后滑行）三种模式。VELOCITY 速度反馈为实际采样时间 + 约 50 ms 滑动窗口（约 0.267 RPM/count）；目标 0/正反转/停止/关闭输出/故障/模式切换时滑行并复位积分；VELOCITY/POSITION 运行中编码器失效进入 `encoder unavailable` 故障滑行，DUTY 仍可开环。对外速度统一用 RPM（`M3 MODE VELOCITY`/`TARGET`、`TELE id=3`/`M3 GET`/`M3 ENC` 的 `vel`、调试网页速度磁贴），位置与角度仍用 rad；内部位置/速度环保持 rad/s。
- 编码器：180B AB 双相增量磁性霍尔，集电极开路 + 内部上拉，3 PPR × 374 减速比 × PCNT 四倍频 = **4488 counts/转**（输出轴约 0.08°/count）；毛刺滤波 1 µs。COM3 实机（默认 `Kp=1.2/Ki=50.0`，前馈×0.82，输出轴 RPM，100 Hz 遥测）速度闭环稳态误差 ≤0.06 RPM，阶跃首次进入 ±10% 稳态带约 0.063~0.091 s、≤0.17 s 内完全保持，瞬态过冲 0.70~1.56 RPM、无持续振荡。
- 控制层逻辑正方向统一为抬头：`M3 FWD`、正位置目标、正速度目标和正编码器计数均对应 PWM2 抬头；负方向对应 PWM1 低头。驱动真值表本身不变。
- 增量编码器无绝对零点：上电初始化或空闲态显式 `M3 ZERO` 时清零，运行与重新使能保留计数；上电默认 `inv=0`，`M3 ENCINV` 可在运行时翻转极性，不持久化。
- 电流采样：0–3.48 V ↔ 0–10 A 线性换算并扣除零偏；12 dB 衰减下约 8.9 A 以上饱和。

## 4. 控制通道

### 4.1 USB Serial/JTAG 文本调试控制台

- 物理接口：ESP32-S3 内置 USB Serial/JTAG（`sdkconfig`：`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y`，无 UART 控制台）。
- 任务：`serial_console` 10 ms 轮询，栈 4096 字节，优先级 5；命令以 `\r`/`\n` 结尾，大小写敏感；固件返回 `OK ...` / `ERR ...`；日志非阻塞输出并补齐 CRLF。
- 遥测：`TELEM <0..100>` 开启/关闭，输出 `TELE id=1/2/3 ...` 行；三路速度字段 `vel` 与速度目标统一为 RPM（位置字段为 rad）。

**命令分组（`main/debug/serial_console.c`）**

| 分组 | 命令 |
| --- | --- |
| FOC（M1 / M2） | `M<n> MODE VELOCITY|POSITION <v>`、`TARGET <v>`、`ENABLE` / `DISABLE`、`HEARTBEAT`、`STOP`、`ALIGN`、`PID VEL|ANG <p> <i> <d>`、`LIMIT <v> <rpm>`、`LPF <tc>`、`ACCEL <rpm_s>`、`RAMP <v_s>`、`MOTOR <pole_pairs> <supply_v>`、`GET` |
| 有刷（M3） | `M3 MODE VELOCITY <rpm>|POSITION <rad>`、`TARGET <v>`、`PID VEL <kp> <ki>`（速度环 PI，Kp 0~100、Ki 0~1000）、`FWD/REV <duty>`、`ENABLE` / `DISABLE`、`STOP`、`BRAKE`、`HEARTBEAT`、`CAL`、`ZERO`、`ENC`、`ENCINV`、`GET`（含 `vp`/`vi`）；`M3 SPEED` 已退役 |
| PTZ 协调 | `PTZ MOVE <pan_rad> <tilt_rad> [vel_rpm] [accel_rpm_s]`、`PTZ VEL <pan_rpm> <tilt_rpm>`、`PTZ GET`、`PTZ HEARTBEAT`、`PTZ STOP` |
| 全局 | `TELEM <0..100>`、`VER`、`STATS`（含 `foc_hwm`/`console_hwm`/`brushed_hwm`/`heap`/`heap_min`）、`HELP` |

- PTZ 协调流程占用期间，单轴运动命令被拒绝，只允许查询、心跳与 `STOP`（`STOP` 会中止 PTZ 流程）。
- 任意合法 `M1/M2/M3/PTZ` 命令均刷新对应电机心跳；运行中超过 1.5 s 无心跳触发保护停机。

### 4.2 BLE NimBLE 通道

- 广播设备名：`OD-PTZ`；广播携带 flags、16 位 Service UUID `0xFEF5` 与设备名，扫描响应携带 NUS Service UUID。
- 服务与特征（`main/ble/stand_ble.c`）：

| 项 | UUID | 方向 |
| --- | --- | --- |
| NUS Service | `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` | — |
| Write（RX） | `6E400002-B5A3-F393-E0A9-E50E24DCCA9E` | 主机 → 固件 |
| Notify（TX） | `6E400003-B5A3-F393-E0A9-E50E24DCCA9E` | 固件 → 主机 |

- `stand` 使用 5 ms 节拍、3072 B 栈、优先级 3，每 3 拍发送 D1 快照。接收采用双页环形缓冲，每页 256 B 普通写入容量，另留 67 B 给短停止和心跳。
- 连接参数：请求 15–30 ms 连接间隔（12–24 × 1.25 ms），支撑 66 Hz 通知。
- [BLE v3 协议](PTZ_STAND_BLE_3AXIS.md) 要求 ATT MTU ≥ 43。每次写入一整帧 `[A5][cmd][len][sid:u16][id:u32][mask][body][CRC-8/MAXIM]`，多字节字段用小端。长轨迹按 C2 显式分片。
- C0 管理会话，C1 每 250 ms 保活，C2 发起定位、轨迹、调速或跟踪，C3 按组更新，C4 停止，C5 读写限速，C6 查询。D0 报结果，D1 报三轴快照，D2 报能力和单轴详情。停止一个成员或局部故障会结束所属组，其他独立组继续。
- 断开、退订、接收溢出或会话超时撤销控制权并停止所有 BLE 组。健康且运行在位置模式的 FOC 按新鲜实测角保持，速度模式退出驱动，M3 滑行。停止不清除硬件故障。旧固件见 [v2.1 存档](PTZ_STAND_BLE_3AXIS_V2.md)。

## 5. 轴映射与运动范围

| 控制入口 | 逻辑轴 | 电机 | 符号 | 角度范围 |
| --- | --- | --- | --- | --- |
| 串口 PTZ | pan（水平） | M1（FOC，motor_id=0） | — | 任意有限 rad，由 FOC 限幅与保护约束 |
| 串口 PTZ | tilt（俯仰） | M3（YF-80 有刷，位置闭环） | +1（正值抬头） | 任意有限 rad，编码器多圈实测 |
| BLE 协议 | axis0 yaw | M1（FOC pan） | −1（`offX > 0` 驱动 yaw 负向） | i32 cdeg 多圈，无软件包络 |
| BLE 协议 | axis1 pitch | M3（有刷 tilt） | +1（`offY > 0` 抬头） | i32 cdeg 多圈，无软件包络 |
| BLE 协议 | axis2 roll | M2（FOC roll） | +1（直接映射） | i32 cdeg 多圈，无软件包络 |

- v3 角度使用 i32 cdeg，100 cdeg = 1°。时长使用 u32 ms。M1/M2 在对齐后、M3 在首次有效反馈后捕获零点。重连不归零。机械行程和线缆余量由主机保证。
- C5 单轴限速范围为 M1/M2 各 1～3000 RPM，默认 382，M3 为 1～21 RPM，默认 16。重启恢复默认，运行期写入被占用轴返回 BUSY。M3 的位置占空比仍按 16 RPM / 97% 基准折算，硬上限 97%。
- 跟踪支持 yaw、pitch，死区 700 cdeg，增益 2.5 cdps/cdeg，速度上限取 3800 cdps 与本轴 RPM × 600 的较小值。轨迹使用共用时间点和各轴位置、入切线、出切线，按 Hermite 插值。整组末点误差同时 ≤ 0.20° 并持续 200 ms，M3 无驱动输出，再确认停机路径后报告完成。
- 串口 `PTZ MOVE` 要求 pan（M1）与 tilt（M3）同时就绪，按公共总时长协调到达；任一轴故障或反馈失效时另一轴联动停止。

## 6. 任务与节拍

| 任务 / 模块 | 周期或频率 | 优先级 | 栈 | 职责 |
| --- | --- | --- | --- | --- |
| `foc_motor` 控制任务 | 1 kHz（1 ms） | 10 | 4096 B | M1/M2 FOC 电流/速度/位置环、对齐与保护 |
| `brushed_motor` 控制任务 | 100 Hz（10 ms） | 9 | 4096 B | M3 电流采样、编码器反馈、位置闭环与保护 |
| `serial_console` | 10 ms 轮询 | 5 | 4096 B | USB 文本命令解析、参数下发、遥测输出 |
| `stand`（BLE 运控） | 5 ms | 3 | 3072 B | RX 分发、运动组推进、约 66 Hz 的 D1 快照、D0 结果及 D2 详情 |
| NimBLE Host | 事件驱动 | — | — | GAP/GATT、广播、连接与通知 |

## 7. 上电默认状态与安全保护

**上电默认**

- M1/M2：EN 输出低电平（驱动器关闭），PWM 占空比清零；初始化后自动执行对齐，对齐完成前保持停止、等待显式使能。
- M3：EN 输出低电平（滑行），PWM1/PWM2 占空比为 0；编码器引脚配置内部上拉。
- BLE 启动后开始广播。订阅 Notify、OPEN 和首个有效心跳完成后才能运动。无会话时允许已订阅端以 sid=0、mask=07 请求全停。

**保护与停机条件**

| 对象 | 条件 | 行为 |
| --- | --- | --- |
| M1 / M2 | 运行中 > 1.5 s 无心跳 | 停止输出 |
| M1 / M2 | 超速、编码器采样间隔超限、角度跳变超限、磁状态无效、I2C 连续失败等 | 故障停机并上报停止原因 |
| M3 | 电流 > 8.0 A 持续 500 ms | 故障停机（滑行），电流回落后 `M3 STOP` 清故障再使能 |
| M3 | 占空比 ≥ 30% 持续 1 s 且位移 < 0.05 rad | 堵转故障停机（滑行），`M3 STOP` 恢复 |
| M3 | 运行中 > 1.5 s 无心跳 | 滑行停机 |
| PTZ 协调 | 任一轴故障或反馈失效 | 停止另一轴，编排进入 FAULT，等待 `PTZ STOP` |
| BLE | C1 会话心跳间隔达到 1000 ms | 停止所有 BLE 组并撤销会话 |
| BLE | 持续调速授权或跟踪样本达到 1000 ms 未更新 | 仅停止对应组 |
| BLE | 断开、退订或 RX 溢出 | 停止所有 BLE 组，清理未执行输入，重新接入须 OPEN |

## 8. 引脚复用与硬件核对注意事项

1. **GPIO19/20 归 USB Serial/JTAG 所有**，不可分配给外设；M3 编码器因此使用 GPIO1/2（原提议 GPIO20 已弃用）。
2. **M1/M2 的 AS5600 必须分属两个 I2C 控制器**（port 0 与 port 1）；器件地址固定 0x36，不能共用总线。
3. **M3 的 EN 与双 PWM 真值表**：上电/异常时必须 EN=0 保持滑行；占空比不得达到 100%（软件硬限 97%）。
4. **M3 电流采样使用 ADC1_CH8（GPIO9）**，与 AGENTS.md 中“GPIO16 固定用作压力膜”等旧板约束无关；当前固件未使用 GPIO16 作 ADC，而是 M1 的 PWM U 相。
5. **引脚核对以源码为准**：`main/foc_config.c`（M1/M2）、`main/brushed/brushed_motor.c` 与 `brushed_encoder.h`（M3）、`sdkconfig`（控制台）。修改硬件接线时需同步这些定义。
