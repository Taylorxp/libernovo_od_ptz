# 坑点记录

## 2026-12-25 foc_debug 网页 M3 模式下拉被 50 Hz 遥测覆盖导致发错 MODE（已修复并 COM3 实机复测）

- 现象：在 M3 完整控制卡把模式下拉选为 VELOCITY 并填目标 -2/2，点击「设置模式与目标」后实际发出 `M3 MODE POSITION 2`；ENABLE 后 M3 以 97% 占空比冲向 2 rad 位置目标（实测 350 ms 到 0.83 rad），存在机械超程风险。
- 原因：`tools/foc_debug.html` 的 `handleLine()` 处理 `TELE id=3` 时，只要 M3 未运行就无条件执行 `m3Ui.modeSelect.value = mode === 'v' ? 'VELOCITY' : 'POSITION'`；固件 50 Hz 遥测持续把用户刚选择的 VELOCITY 覆盖回设备当前 POSITION。
- 解决过程：仅在设备遥测模式实际变化时回填下拉框（`isModeChanged`），保持用户选择；同步更新 M3 零参考提示文案、新增 `位置归零 ZERO` 按钮，并更新 `doc/FOC_DEBUG_GUIDE.md`（补充 `M3 ZERO`、修正旧零参考描述）。
- 证据：`tools/foc_debug.html` 的 `handleLine()`、`m3Ui.btnZero` 事件；COM3 实机复测 `M3 MODE VELOCITY -2` 正确发送、duty=12.12%、dir=-1、vel=-0.172 rad/s，`M3 ZERO` 空闲 OK/运行中拒绝。
- 当前状态：已修复并实机复测通过。
- 遗留风险：M3 串口直接模式无软件角度包络保护，网页测试速度/大位置目标时必须限制时长并随时 STOP；修复前那次 `POSITION 2` 实际运动到 0.83 rad 未确认机械限位余量。

## 2026-12-25 有刷电机位置零参考随 MODE/使能自动清零导致绝对目标漂移（已修复并 COM3 实机验证）

- 现象/风险：`brushed_motor` 在每次 `MODE`、使能或直接占空比命令时调用 `prv_reset_position_locked()` 清零编码器累计计数，而 `ptz_motion` 与 `stand_motion` 按上电后的绝对角度下发目标；连续 `PTZ MOVE` 或重新使能时，旧位置被当成 0，目标误差按新零点计算，造成行程累加/漂移，`ptz_motion_tick` 到位判定与 `stand` 零位换算也会偏。
- 原因：增量编码器无绝对零点，但清零时机不应绑定到每次命令；位置/目标语义被设计成“每次执行重新建零”，与上层绝对位置语义冲突。
- 解决过程：移除 `MODE`/使能/占空比路径的自动清零；编码器仅在初始化与新增 `brushed_motor_zero_position()`（串口 `M3 ZERO`，仅空闲态允许）时清零；`position_rad` 与位置目标均为上电后的绝对角度。同步修正 `brushed_motor_set_duty()` 方向 0 误映射为正转的问题。
- 实机新发现并修复：COM3 实测 `M3 FWD` 使原始正交计数减小，若按默认 `inverted=false` 则位置环正反馈无法收敛；将 `brushed_encoder_init()` 默认极性改为 `true`（`enc_inv=1`），`M3 FWD` 对应位置/速度正向，`M3 ENCINV` 仍可切换。
- 证据：`main/brushed/brushed_motor.c` 的 `prv_control_task()`、`brushed_motor_zero_position()`；`main/brushed/brushed_encoder.c` 的 `brushed_encoder_init()`；`main/ptz/ptz_motion.c` 的 `ptz_motion_move_to()`；`main/stand/stand_motion.c` 的 `prv_axis_snapshot()`/`prv_capture_zero()`。COM3 实测：位置 0.05→0.0518 rad、0.02 绝对目标→0.0182 rad（从 0.0518 回退）、PTZ tilt 0.03→0.0294 rad 保持，详见 `State/current.md`。
- 当前状态：代码、编译、烧录与 COM3 实机验证均完成。
- 遗留风险：上电后若手转电机再连接 BLE，stand 捕获的协议零点为当时位置（符合预期）；执行 `M3 ZERO` 会同时改变 stand/PTZ 的绝对位置基准，需在空闲且未进行协调运动时使用；`M3 ENCINV` 会翻转测量极性，误操作会使位置环变为正反馈，需保持与 FWD 方向一致。

## 2026-12-25 日志钩子绕过 VFS 导致 LF 无 CR 换行错乱，NimBLE INFO 级日志刷屏

- 现象：串口日志从第二行起逐行右移缩进（阶梯状），内容本身完整；BLE 连接后约 66 Hz 输出 NimBLE `GATT procedure initiated: notify`。
- 原因（直接证据）：`main/debug/serial_console.c` 的 `prv_log_vprintf()` 为满足非阻塞与整行互斥，直接调用 `usb_serial_jtag_write_bytes()`，绕过 `usb_serial_jtag_vfs.c` 中按 `CONFIG_LIBC_STDOUT_LINE_ENDING_CRLF` 执行的 `\n → \r\n` 转换；IDF 6.0.3 的 `CONFIG_LOG_VERSION_1` 日志行尾仅 `\n`。`sdkconfig` 原为 `CONFIG_BT_NIMBLE_LOG_LEVEL_INFO=y(1)`，`stand_ble.c` 每 3 个 5 ms 节拍发送 0x85 通知，每次触发 NimBLE INFO 日志。
- 修复：`prv_log_vprintf()` 将静态缓冲区扩为 640 字节并原地把 `\n` 展开为 `\r\n`（非阻塞发送与互斥策略不变）；`sdkconfig.defaults` 与本机 `sdkconfig` 将 NimBLE 日志级别改为 WARNING(2)。
- 验证：已用 ESP-IDF v6.0.3 编译并烧录 COM3（哈希校验通过）；复位启动日志 58 个 LF 全部为 CRLF、无单独 LF，正常换行；ELF 中已无 `GATT procedure initiated` INFO 字符串。
- 遗留风险：不可通过 sdkconfig 解决换行——改回默认 `vprintf` 会走 VFS 阻塞路径（无主机时单字符最长 50 ms）并重新与遥测交错；尚未连接 BLE 客户端实测 Notify 阶段日志（该 INFO 日志已编译期裁掉）。

## 2026-12-22 速度/加速度单位切换为 RPM（待实机验证）

- 变化：`M1 MODE VELOCITY`、`M1 TARGET`（速度模式）、`M1 LIMIT` 速度项、`M1 ACCEL`、`M1 GET`、`TELE vel/tgt` 与调试网页的速度/加速度数值由 rad/s、rad/s² 改为 RPM、RPM/s；位置角度与位置目标仍为 rad。
- 兼容风险：旧脚本或旧记录中的 rad/s 数值按 RPM 发送会显著变慢（1 rad/s ≈ 9.55 RPM）；例如原目标 5 rad/s 应改发约 47.75 RPM，原速度限幅 40 rad/s 应改为约 382 RPM。
- 默认值：速度限幅 382 RPM（约 40 rad/s），加速度 60 RPM/s；速度限幅范围 1~3000 RPM，加速度范围 1~30000 RPM/s。
- 待验证：编译与实机确认 RPM 换算、200 RPM 增益切换、超速保护门限及网页显示正常。

## 2026-12-22 移植参考安全版后命令语义与心跳变化（待实机验证）

- 变化：参考安全版要求上电对齐后保持停止、显式使能；`M1 MODE` 只配置模式与目标，不再自动进入运行；`M1 ENABLE` 前需满足对齐、反馈 50 ms 新鲜度和磁状态有效；运行中超过 1500 ms 无 `M1` 命令或 `M1 HEARTBEAT` 会自动停机。
- 兼容风险：旧版调试页或脚本若仍只发送 `M1 MODE VELOCITY 5` 不会转动；当前 `tools/foc_debug.html` 已增加使能按钮和 500 ms 自动心跳，旧脚本需同步增加 `M1 ENABLE` 与周期 `M1 HEARTBEAT`。
- 磁状态：`0x33`（MD=1、ML=1）视为有效，仅读取失败、非法位（`0xFF` 或高两位非零）或 MD=0 持续 20 ms 才触发保护。
- 待验证：上述行为与保护阈值尚未实机验证；首次烧录后请按 `doc/FOC_DEBUG_GUIDE.md` 低速小角度确认。

## 2026-12-22 单电机化清理诊断代码（保留 M1 通道）

- 背景：用户确认硬件只需要一台电机，选择保留 M1 通道（PWM 16/15/7、EN 6、AS5600 SDA5/SCL4、MCPWM group 0、I2C0）并只保留单电机核心功能。
- 改动：`foc_config` 改为 `FOC_MOTOR_COUNT=1` 且配置表只留 M1；删除开环诊断（`OPENLOOP`/`FOC_STATE_OPEN_LOOP` 及相关函数）、AS5600 寄存器诊断与对齐原始采样统计接口、PWM GPIO 回读诊断；串口帮助与错误提示统一为 `M1`；同步调试网页和调试指南。
- 保留：整数计数累计与双精度角度、实际超速保护、编码器采样间隔保护、先拉低 EN 再零矢量输出、对齐与闭环流程。
- 当前状态：代码改动完成，未编译、未烧录、未实机验证。遗留风险：需确认单路电机 1 对齐与闭环正常、`M2`/`OPENLOOP` 命令被拒绝且遥测只输出 `id=1`；此前原 M2 硬件不转的根因仍未定位，相关记录保留在下方。

## 2026-12-22 电机 2 对齐时角度不变，手转时有反馈

- 现象与原因：单独执行 `M2 ALIGN` 时 150 帧角度均为 0，正反扫描终点差低于 0.2244 rad，固件关闭驱动。进入 `fault` 后，`prv_control_tick()` 在读取编码器前返回，不能用此时的固定角度判断传感器是否失效。
- 验证过程：用 `M2 STOP` 回到 `idle` 后，在两路 `en=0` 时只读监听 COM9。用户手转电机 2，`TELE id=2` 在前 5 秒内从 2.0724 rad 降至 -0.1595 rad 后回升，`id=1` 仅波动约一个计数。见临时日志 `od_ptz_COM9_M2_20261222_102134.log`。
- 交叉实验：用户现场观察到原 M1 在 group 1 有对齐反应，原 M2 在 group 0 仍无反应；恢复原配置后 M2 仍无反应。故障没有随 MCPWM group 编号转移，group 1 无法产生任何对齐动作的假设不成立。交叉实验未抓取日志，不能仅凭对齐有反应判定对齐成功。
- 结论与遗留风险：已确认手转电机 2 时对应通道能反馈双向变化。故障跟随原 M2 路径，尚需区分 PWM 引脚、EN、功率驱动及电机本体。当前接线为 PWM 13/12/11、EN 10、编码器 3/8，下方是其他日期的实验记录。
- 2026-12-22 COM11 实测：诊断固件已按授权编译烧录，M2 单独对齐期间三相 GPIO13/12/11 的 30 个回读窗口占空比均从约 28% 变化至约 72%，频率估算接近 20 kHz，GPIO10 始终为高，故障后回读低。146 帧编码器角度均为 0，仍报 `sweep delta=0.0000`。同参数 M1 独立对齐 `sweep_delta=-0.8820`，进入闭环正常转动。日志分别为 `od_ptz_COM11_pwm_20261222_105717.log` 和 `od_ptz_COM11_M1_control_20261222_105756.log`。
- 最新结论：已验证 MCU 端 PWM 和 EN 输出实际数字波形，故障范围缩小到 M2 驱动器输入至电机产生力矩及带电编码器响应的链路。频率/占空比为软件估算，不能替代功率级电压测量。故障未修复，需现场交叉实验或电气测量确认具体器件，两路已安全停止。
- 用户已确认驱动板三相输出正常；后续从软件侧分析 COM11 的 30 组占空比，按 12 V 配置值反算电压矢量幅值 2.952～3.098 V，扫场角度最大偏差约 1.12°。未见 M2 独有的对齐算法异常。启动日志 `status=0x33` 提示磁铁弱，需进一步区分带电期间 AS5600 原始反馈异常与电机未跟随 3 V 扫场；尚未采集 COM11 的带电原始寄存器数据，不将推测作为已确认根因。
- 进一步软件实验（直接证据）：COM11 的 M2 I2C 400/100 kHz 对照，3 V、2 V、1 V 对齐均失败；每次正反扫场实际累计 3000 次成功原始读取、0 次失败、RAW 15～16、STATUS 0x33、AGC 128、磁场幅值约 1386。说明原始角度几乎不变，降速未改善，软件累计角没有消除明显转动。两次速率实验各查询两次堆和任务栈状态均正常。已恢复 400 kHz / 3 V 并编译烧录复测，M1 对齐 `sweep_delta=-0.8790` 正常运行，M2 仍对齐失败，两路均已停止。仍需验证真实转轴与磁铁是否在对齐时运动，根因未解决。
- 独立开环实验：经用户确认新增 `M2 OPENLOOP <rad/s>`，控制任务完全跳过编码器读取与 PID，只按时间生成电角度，单次最多 3 V/3 秒。COM11 编译烧录后执行 ±1、±3 rad/s 四次，共 120 个有效原始观察读数全部为 3982；额外执行 ±0.5 rad/s 各 30 个读数，最大变化一个计数。实际 PWM 反算的电角速度和电压与指令一致，EN 运行时高、退出后低，自动超时和手动 STOP 均验证通过。M1 复测 `sweep_delta=-0.8805` 正常闭环。说明编码器反馈与对齐门槛没有阻止 M2 开环输出，仍未检测到明显转动；具体根因需现场核实轴运动或有载电流。日志 `od_ptz_COM11_openloop_20261222_120000.log`、`od_ptz_COM11_openloop_slow_control_20261222_120114.log`。
- 6 V 独立开环对照：用户确认允许短时测试，COM11 实测 1 rad/s、1500 ms、73 帧 ud=6 V，15 个 PWM 回读窗口反算电压矢量 5.97～6.07 V（基于配置供电），实际电角速度约 7.003 rad/s、EN 运行期间高，结束拉低。15 次原始角度均为 3982，未检测到转动，0 次读取错误。测试后已恢复 3 V / 3 秒、两文件哈希一致并重新编译烧录，双路已停止。日志 `od_ptz_COM11_openloop_6V_20261222_121959.log`。提高开环电压未改善故障，仍缺少有载绕组电流与机械轴运动的独立证据。
- 最新完整引脚交叉实验（用户现场反馈）：原 M1 全部硬件引脚换至 SDA GPIO3 的软件 M2 通道后正常转动，原 M2 换至 SDA GPIO5 的软件 M1 通道后不能正常转动。故障从软件 M2 转到软件 M1，而跟随原 M2 实物及随同交换的部件；此前对 GPIO3、I2C1、MCPWM group 1 或软件 M2 实例的特定异常怀疑进一步排除。尚待分别验证原 M2 驱动板、供电和电机负载，具体根因未确认，本次未采集串口日志。
- 正式固件 COM11 复测（2026-12-22 14:26）：单独 `M1 ALIGN`（SDA GPIO5，接原异常 M2 硬件）3 秒后 `sweep delta=0.0000` 进入 `fault/en=0`，对齐期间累计角仅 -0.0015~0.0000 rad；对照 `M2 ALIGN`（SDA GPIO3，接原正常 M1 硬件）成功，`sweep_delta=-0.8820` 并自动以 5 rad/s 运行，速度均值 5.0266 rad/s。结束后两路均已 `STOP` 并确认 `idle/en=0`。日志 `od_ptz_COM11_m1_verify_20261222_142634.log`、`od_ptz_COM11_m2_control_20261222_142649.log`。原 M2 硬件链路不转问题仍未定位到具体器件。
- 用户随后授权在交换状态下采集 COM11 实测：原 M2 接入软件 M1 的 150 帧对齐角度恒为 0.1411 rad，随后 fault；原 M1 接入软件 M2，在累计角清零后对齐 `sweep_delta=-0.8805` 成功，闭环 +5/-5 rad/s 均值 5.3241/-5.1994 rad/s。直接确认异常跟随原 M2 的物理硬件路径，两路 MCU 控制通道均可驱动正常电机。日志 `od_ptz_COM11_cross_hardware_20261222_124522.log`、`od_ptz_COM11_cross_M2_reset_verify_20261222_124628.log`。

## 2026-12-22 M1（SDA GPIO5）三相 PWM 回读确认正常，未定位硬件器件

- 现象：用户反馈观察到三相波形一样，怀疑导致电机不转。COM11 增加 M1/M2 通用 GPIO 回读后实测 `M1 ALIGN`：GPIO16/15/7 占空比在约 29%~73% 间按扫场在相间交替变化，频率约 20 kHz，EN GPIO6 对齐期间为 1、故障后为 0；并非三相同占空比。
- 直接证据：日志 `od_ptz_COM11_m1_pwm_20261222_150152.log`。同期 M1 累计角始终 0.0000，仍报 `sweep delta=0.0000`。
- 结论：M1 通道 MCU 输出与 EN 正常，“三相波形相同”不是 MCU 侧问题；若驱动板输出端确实三相相同，应检查驱动板功率级或测量接线。电机不转的硬件根因仍未定位。

## 2026-12-22 长时间累计角精度丢失和实际超速保护（已修复并验证）

- 现象：交叉接线后的软件 M2 在 COM11 接入时目标 +5 rad/s、速度均值 -113.26 rad/s、uq=3 V 饱和，累计角绝对值约 39246 rad。已立即停止驱动。再次对齐时 raw 数据跨越零点且变化约 0.8544 rad，累计角恒为 39260.5742 rad，报 delta=0。
- 原因（角度丢失已确认）：`main/foc/foc_motor.c` 的 `foc_runtime_t.mech_angle` 为 float，`prv_update_measurement()` 持续累加相邻原始角度差；39260.5742 rad 附近 float32 的最小间隔为 0.00390625 rad，其半间隔 0.001953125 rad 大于单计数增量约 0.001534 rad，加减均被舍入消除。实测 raw 变化但遥测角不变，与数值复算一致，造成对齐终点差误判。
- 临时验证：利用既有开环诊断入口清零累计角，并在固定角度吸附期间 STOP，从近零角度重新对齐即成功；正反向 5 rad/s 闭环正常。未改变固件。证据见交叉测试及清零复测串口日志。
- 修复过程：用户确认使用 int64 原始计数累计与整数电角度取模，对齐终点及零点使用整数计数；位置指令、反馈与遥测使用双精度。实测速度由每路编码器有效读取时间差计算，新增独立速度保护，默认普通超速 44 rad/s 持续 50 ms、严重超速 88 rad/s 持续 5 ms；有效采样间隔超过 10 ms 且驱动使能时进入反馈故障。故障先关闭 EN，重新对齐后才能进入闭环。
- 验证证据：穷举 16,777,216 个编码器计数对与大计数电角度取模均通过；临时注入 25593915 计数后 M2 对齐 `sweep_delta=-0.8805` 正常，临时低门限分别在普通超速 50009 us、严重超速 5977 us 触发故障关断，详见 `od_ptz_COM11_precision_overspeed_test_20261222_131224.log`。
- 当前状态：去除测试注入及门限覆盖后，正式固件已编译烧录 COM11。M2 +5 rad/s 连续运行 60 秒、-5 rad/s 连续运行 10 秒，均值 5.0058/-5.0085 rad/s，无饱和或误触发；位置目标 254.1714、252.6006 rad 稳态跟踪通过。日志 `od_ptz_COM11_precision_overspeed_final_20261222_131424.log`。两台电机均已停止。
- 遗留风险：历史反向超速开始过程未捕获，不能认定累计误差导致该次失控；保护已验证，未实际运行到高危险速度或开展数小时老化测试。原 M2 硬件不转仍为独立问题。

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
