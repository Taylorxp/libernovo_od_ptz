# 坑点记录

## 2026-12-21 编码器 I2C 配对交叉导致电机 1 上电对齐失败

- 现象：按原 `foc_config.c`（电机 1 用 I2C0 GPIO5/4，电机 2 用 I2C1 GPIO46/9）烧录后，电机 1 上电对齐 `sweep delta=0.0000` 进入 fault；电机 2 却“假对齐”成功但进入 run 后堵转饱和（`uq=3.0、vel=0`）。
- 直接证据：COM9 单通道实验（先 `M2 STOP` 再 `M1 ALIGN`）显示通道 0（GPIO16/15/7、EN6）的旋转磁场使 I2C1（GPIO46/9）编码器角度平滑变化 ±0.88 rad，而 I2C0 编码器不动；单独 `M2 ALIGN` 时两个编码器都不动。
- 解决过程：在 `main/foc_config.c` 中仅互换两台电机的编码器 I2C 引脚与端口（PWM/EN 引脚保持不变），重新编译烧录 COM9；上电后电机 1 对齐 `sweep_delta≈-0.885` 成功并自动进入速度闭环，不再 fault。
- 当前状态：电机 1 速度环与位置环均实机验证通过（见 `State/current.md`）；电机 2 仍对齐失败，按用户要求暂不处理。
- 遗留风险：`as5600 status=0x33`（`md=1 ml=1` 磁铁偏弱）仍存在，后续需复核磁铁气隙；电机 2 的通道 1（GPIO3/8/18、EN17）物理驱动路径待排查。

## 2026-12-21 位置环默认参数 P=20/I=0/D=0.5 抖振饱和

- 现象：切换到位置模式并使用默认 `P=20/I=0/D=0.5` 时，稳态 `uq` 反复达到 ±3 V 限幅（饱和），`vel_std≈19 rad/s`，位置标准差约 0.029 rad。
- 原因：位置环 `P`、`D` 配速度环默认增益过大，位置环输出速度目标在目标点附近来回过冲振荡。
- 解决过程：COM9 在线对比多组参数：`(20,0,0.5)` 饱和；`(10,0,0.2)` 尚可；`(8,0,0.1)` 稳定且 `uq` 不饱和；将默认宏 `FOC_DEFAULT_ANGLE_LOOP_KP/KI/KD` 改为 `8/0/0.1`，并同步 `tools/foc_debug.html` 默认值。重烧复测：位置稳态 `ang_std≤0.0008`、`uq 饱和 0`。
- 当前状态：已修复并烧录 COM9 验证通过。
- 遗留风险：不同负载/位置环增益需按实际机械重新标定；`doc/FOC_DEBUG_GUIDE.md` 已同步默认参数。

## 2026-12-21 电机 2 对齐失败：COM9 实测固件输出正常，故障在 MCU 之后

- 现象：上电后电机 1 正常对齐并 5 rad/s 运行；电机 2 对齐 3 秒报 `alignment failed: sweep delta=0.0000`，随后 `fault`、`en=0`，遥测 `ang` 恒 0.0000。
- 验证（直接证据）：在 `prv_update_measurement()` 中临时加入 GPIO 输入回读与 AS5600 原始寄存器日志（诊断后已全部移除）后烧录 COM9 实测：对齐阶段电机 2 的 GPIO13/12/11 占空比随 field_angle 正常变化（3 V 时 `0.682/0.302/0.302`（正向起点）→`0.304/0.679/0.678`（正向中点）→反向同理，6 V 时 `0.874/0.122/0.122`→`0.126/0.873/0.875`），边沿计数与电机 1 一致（20 kHz 级别），GPIO10 使能回读为 1；I2C1 上 AS5600 状态寄存器 0x33（MD=1、ML=1）、AGC=128、磁场幅值高字节=5，`raw` 角度全程 3072（仅偶发 ±1 LSB 抖动）；同期电机 1 raw 随对齐在 221/4038/3740 等值间平滑变化。
- 结论：`foc_motor` 状态机、MCPWM group 1 三相输出、I2C1 编码器读取路径均按预期工作，不存在只作用于电机 2 的固件分支缺陷。
- 后续单通道实验（新直接证据，用户反馈硬件检查没有问题后）：只执行 `M1 ALIGN` 时（临时先 `M2 STOP` 让电机 2 处于 idle 持续刷新遥测），`TELE id=2`（I2C1 编码器）角度随对齐扫场平滑变化 ±0.83 rad 后回到 0，`TELE id=1`（I2C0 编码器）不变；只执行 `M2 ALIGN` 时两个编码器均不变。说明当前接线为“通道 0（GPIO16/15/7、EN6）→ I2C1（GPIO3/8）编码器所在电机”，通道 1（GPIO13/12/11、EN10）没有驱动到任一编码器所在电机；上电两路同时对齐时电机 2 读到通道 0 驱动产生的转动而发生“假对齐”，进入闭环后因通道 0 已 fault 关闭而立即堵转饱和。与 `foc_config.c` 中“通道 0↔I2C0、通道 1↔I2C1”的一对一配对不一致。
- 当前状态：用户已恢复接线。恢复后 COM9 复测：电机 1 配对恢复并稳定运行（单通道 `M1 ALIGN` 仅 `TELE id=1` 变化 ±0.88 rad；上电对齐 delta=-0.8897、5 rad/s 稳定）；电机 2 单通道 `M2 ALIGN` 时 `TELE id=2` 仍只有 ±1 LSB 抖动，`sweep delta=0.0015` 进入 fault。
- 2026-12-21 电机 2 引脚更新（最新）：用户提供最新拓扑 `in1=GPIO3、in2=GPIO8、in3=GPIO18、en=GPIO17、SDA=GPIO46、SCL=GPIO9`，已更新 `main/foc_config.c` 并编译烧录 COM9。启动正常（GPIO3/GPIO46 strapping 不影响启动），I2C1 读出 AS5600 `status=0x33`、raw=731/732 抖动（编码器在线）；回读 GPIO3/8/18 占空比随对齐场正常旋转、GPIO17=1；反相驱动 GPIO17 也不转；临时把电机 2 对齐电压提高到 6 V，3 秒对齐期间编码器 raw 始终恒定（0.0000），排除 3 V 力矩不足。单独 `M1 ALIGN` 仅 `TELE id=1` 变化 ±0.88 rad、`TELE id=2` 不动，确认新引脚通道与编码器配对一致。`M2 ALIGN` 仍 `sweep delta=0.0000`、raw 不变。用户反馈驱动板三相输出正常；当前只能区分“电机 2 转子未转动”与“转子已转动但 AS5600 磁铁未随动/传感器未检测到转动”，需结合对齐窗口观察电机轴是否实际转动/手转电机轴看 `TELE id=2 ang` 是否变化。临时诊断/反相/6 V 测试已还原，干净固件运行在 COM9。
- 遗留风险：`as5600 status=0x33` 两台均为 `md=1 ml=1`（磁场偏弱），后续需复核磁铁气隙；之前通道 0 驱动 I2C1 编码器电机的交叉实验若能确认当时电机 2 相线临时接在通道 0 且编码器仍在 I2C1，则可直接判定通道 1 驱动板路径故障。

## 2026-12-21 对齐失败并非固件回归：旧版固件在当前硬件上同样失败

- 现象：官方 SimpleFOC 对齐流程移植后，3 V 对齐两台均报 `sweep delta≈0`；电机 1 角度在约 -0.005 与 +0.445 rad 间跳变（差值 0.449 rad = π/7，7 对极电机 π 电角度），跳变周期约 0.5 个电周期（1000 ms 扫描时约 500 ms）；电机 2 角度恒 0.0000。
- 对照实验：用 `git worktree` 在 `C:\Users\PC\AppData\Local\Temp\od_ptz_old_test` 检出并编译烧录上一个已知可用提交 `99a633d`（2 V / 800 ms 对齐，13:17 曾实测两台转速均值 5.05/5.34 rad/s），复位后抓取日志与遥测，结果与新版完全一致：两台 `alignment failed: delta=0`，电机 1 同样在 -0.0015/0.4449 rad 间按约 400 ms（800 ms 扫描的半个电周期）周期跳变，电机 2 角度恒 0。实验后已重新烧回新版固件到 COM9。
- 证据：`main/foc/foc_motor.c` 新旧对齐状态机；`99a633d` 工作树编译通过并 `idf.py -p COM9 flash` 成功；两次抓取日志与 `TELE` 角度序列一致；旧成功抓取文件 `C:\Users\PC\AppData\Local\Temp\foc_boot_capture.txt` 显示当时 2 V 下电机 1 平滑转过约 0.89 rad。
- 分析（推测性结论）：电机 1 在相隔 π 电角度的两个位置间周期翻转、电机 2 完全不动，符合“电机 1 缺相（单相脉振磁场，每半电周期翻转一次）＋电机 2 无相输出/未使能/无供电”的电气特征；也可能与 12 V 供电电流限幅或驱动保护有关。固件侧 PWM/数学驱动代码本次未改动。
- 当前状态：新版官方流程固件已烧录 COM9，待硬件状态（12 V 供电与限流、EN 使能、三相线/驱动板、必要时给驱动重新上电）确认后再复测对齐与速度/位置闭环。
- 遗留风险：`as5600 status=0x33` 打印 `md=1 ml=1`，提示磁铁偏弱，需结合磁铁气隙确认传感器读数稳定性。

## 2026-12-21 对齐判定只看终点差导致偶发误判无动作

- 现象：对齐阶段遥测角度实际从 0 变化到约 0.44 rad 后又被带回起点，`prv_finish_alignment()` 用终点减起点得 `delta≈0`，报 `alignment motion not detected` 进入 fault。
- 原因：`prv_finish_alignment()` 原先使用 `mech_angle - start_angle`（终点差）判断是否转动；对齐旋转一圈电角度回到 0 后，负载下转子回弹会令终点贴近起点。
- 解决过程：方案 A：`foc_align_runtime_t` 增加 `peak_delta`，`prv_align_tick()` 的 ROTATE 阶段每周期更新最大有符号位移；`prv_finish_alignment()` 改用 `peak_delta` 判断方向与阈值，阈值从 0.5×极距调整为 0.25×极距；零点仍取 SETTLE 结束时角度。同步调整对齐电压 2→3 V、旋转时间 800→1500 ms、默认电压限幅 2→3 V。
- 证据：`main/foc/foc_motor.c` 中 `foc_align_runtime_t`、`prv_align_tick`、`prv_finish_alignment`；`main/foc_config.h` 中 `FOC_DEFAULT_ALIGN_VOLTAGE_V`、`FOC_ALIGN_ROTATE_MS`、`FOC_DEFAULT_VOLTAGE_LIMIT_V`。
- 当前状态：方案 A 后续已被方式一的官方 SimpleFOC 双向扫描对齐流程替代（见上一条记录），`peak_delta` 方案已移除；当前固件对齐仍因硬件状态失败，待复测。
- 遗留风险：本记录仅保留历史问题分析；最终对齐逻辑以官方 `initFOC` 流程为准。

## 2026-12-21 速度环默认参数沿用参考例程导致振荡

- 现象：两台电机对齐后在目标 5 rad/s 下速度剧烈波动（实测 `vel` 在约 ±15 rad/s 间抖动，标准差约 8 rad/s，`uq` 频繁达到 ±2 V 输出限幅），电机抖动明显。
- 原因：参考例程（针对 Ipower 4008 电机）的默认速度环增益 P=0.2、I=20 对本机过大，积分项导致输出在限幅附近反复饱和振荡。
- 解决过程：通过串口在线调参实验（`M1/M2 PID VEL` 与 `LPF` 命令）量化比较：P=0.3/I=10、P=0.2/I=20 仍有约 12 rad/s 标准差；P=0.1/I=5/D=0、LPF=0.01 s 时标准差降到约 0.66 rad/s 且 `uq` 不再饱和。将 `main/foc_config.h` 默认宏改为 `FOC_DEFAULT_VEL_LOOP_KP=0.1f`、`FOC_DEFAULT_VEL_LOOP_KI=5.0f`、`FOC_DEFAULT_VEL_LOOP_KD=0.0f`，并同步 `tools/foc_debug.html` 输入框默认值。
- 证据：串口在线调参统计表与 2026-12-21 烧录后复位实测 `TELE`（电机 1 均值 5.05、std 0.69；电机 2 均值 5.34、std 0.68；`uq` 饱和 0 次）。
- 当前状态：已编译并烧录 COM9，实机验证速度稳定。
- 遗留风险：不同负载/供电下需重新标定；位置环尚未实机标定。

## 2026-12-21 双电机改造：串口参数数量上限与嵌套命令参数个数

- 现象/风险：原 `SERIAL_CONSOLE_MAX_ARGS=5` 仅够无前缀的 `PID VEL <p> <i> <d>`（5 个 token）；加入 `M1` 前缀后变为 6 个 token，解析会在第 5 个参数处截断，导致 kd 丢失并解析失败。另外 `prv_handle_config_command`/`prv_apply_mode_command` 在加电机编号后达到 4 个入参，违反“新增函数不超过 3 个入参”规范。
- 原因：命令前缀增加 token 数，且电机编号直接追加为第 4 个入参。
- 解决过程：`SERIAL_CONSOLE_MAX_ARGS` 提升到 8；`prv_handle_config_command` 去掉冗余 `command` 入参（改用 `args[0]`）；`prv_apply_mode_command` 改为传入 `foc_mode_target_t` 结构体；`prv_dispatch_motor_command` 用偏移视图复用子命令处理函数。
- 证据：`main/debug/serial_console.c` 中 `SERIAL_CONSOLE_MAX_ARGS`、`prv_handle_config_command`、`prv_apply_mode_command`。
- 当前状态：代码已完成，未经设备验证。
- 遗留风险：无。

## 2026-12-21 双电机共享控制任务与初始化竞态

- 现象/风险：两台电机共享一个 1 kHz 控制任务，若电机 2 在任务运行中被初始化，控制任务可能看到半初始化实例；若电机 2 初始化失败，不应影响电机 1。
- 原因：多核/并发访问共享的 `s_motors` 数组。
- 解决过程：实例增加 `is_active` 原子标志，初始化完成最后 `__atomic_store_n(..., true, __ATOMIC_RELEASE)`，控制任务用 `__atomic_load_n(..., __ATOMIC_ACQUIRE)` 决定是否处理；单台初始化失败时仅回收本实例 PWM/编码器/互斥锁。
- 证据：`main/foc/foc_motor.c` 中 `foc_motor_init`、`prv_control_task`。
- 当前状态：代码已完成，未经设备验证。
- 遗留风险：若某台电机失败，`STATS` 中 foc_hwm 仍反映共享任务整体栈余量。

## 2026-12-21 日志与遥测行交错风险（延续单电机记录）

- 现象/风险：ESP_LOG 默认走 USB Serial/JTAG VFS 逐字符发送，控制台任务遥测整行调用 `usb_serial_jtag_write_bytes()`，两路并发时 `TELE` 行可能被日志字符插断，网页解析失败。
- 原因：日志输出路径与命令/遥测输出路径未共用同一把发送锁。
- 解决过程：在 `serial_console_start()` 中安装驱动后创建 `s_tx_mutex`，通过 `esp_log_set_vprintf()` 接管日志输出，使其与 `prv_write_line()` 共用互斥锁并整行写入驱动；任务创建失败时恢复 `vprintf` 并卸载驱动。
- 证据：`main/debug/serial_console.c` 中 `prv_write_line`、`prv_log_vprintf`、`serial_console_start`。
- 当前状态：代码已完成，未经设备验证。
- 遗留风险：日志钩子持锁调用 20 ms 超时写接口；FOC 控制任务仅在状态切换/错误路径打日志，正常闭环周期不输出日志。

## 2026-12-21 位置图目标虚线与速度图共用 `tgt` 语义问题

- 现象/风险：遥测行只有一个 `tgt` 字段，速度模式代表 rad/s、位置模式代表 rad；若两张图都直接使用 `tgt` 作目标线，切换模式后会把速度目标画进位置图。
- 原因：遥测协议字段复用，前端未按 `mode` 拆分。
- 解决过程：页面 `parseTelemetry()` 按 `mode` 生成 `velTgt`/`posTgt`，速度图只画 `velTgt`，位置图只画 `posTgt`，模式切换处断开目标虚线。
- 证据：`tools/foc_debug.html` 中 `parseTelemetry`、`drawChart`、`velConfig`、`posConfig`。
- 当前状态：已完成并通过无头浏览器渲染检查。
- 遗留风险：无。

## 2026-12-21 未对齐状态下 MODE 命令被静默忽略

- 现象/风险：上电对齐完成前收到的 `MODE` 命令在控制任务中仅打印告警并丢弃，页面会收到 `OK` 但电机无动作。
- 原因：命令处理未覆盖 `IDLE + is_aligned == false` 的组合。
- 解决过程：在 `prv_handle_commands()` 中改为自动重新对齐并把该模式/目标暂存到 `deferred`，对齐完成后自动执行；`foc_motor_set_target()` 限定仅运行状态下接受。
- 证据：`main/foc/foc_motor.c` 中 `prv_handle_commands`、`prv_finish_alignment`、`foc_motor_set_target`。
- 当前状态：代码已完成，未经设备验证。
- 遗留风险：若对齐期间连续下发多条 MODE，仅保留最后一条。
