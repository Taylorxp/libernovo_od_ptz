# 坑点记录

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
