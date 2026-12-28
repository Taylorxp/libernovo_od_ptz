# 坑点记录

## 2026-12-28 FOC 低速抖动与“加长速度估计窗口”反例（已修复并 COM3/BLE 验证）

- 现象：两台 FOC 默认参数下运动期间抖动明显；BLE `0xB1 axis2 20 RPM` 定量改前 `vel_mean≈19.7、std≈3.0 RPM`（范围约 11~27 RPM），慢速位置段有大摆幅波动。
- 根因：AS5600 低速计数量化 + 自适应速度估计短窗口（`FOC_SPEED_HISTORY_SIZE=32`、`FOC_SPEED_MIN_COUNTS=8`、`FOC_SPEED_MAX_WINDOW_US=20000`）使速度反馈噪声大，旧默认速度环 `P=0.1/I=5/D=0`、LPF 0.01 s 抑制不足。
- 反例（重要）：不要靠加长估计窗口解决——试过 64 样本/32 counts/50 ms 后 20 RPM 实测 `mean=12.9、std=20.6`，电机 burst 式走走停停，窗口延迟降低相位裕度诱发振荡；已还原为 32/8/20000。正确方向是调速度环：`P=0.2/I=5/D=0.001` + LPF 0.02 s。
- 注意 D 项取舍：`D=0.002` 低速 std 可到约 1.5，但慢速位置跟踪变慢，10800°/慢速 360° 出现 `A8 超时未到位`，弃用；`P=0.3`/`I=10` 振荡明显。
- 处理：`foc_config.h` 默认 `FOC_DEFAULT_VEL_LOOP_KP 0.2`、`FOC_DEFAULT_VEL_LOOP_KD 0.001`、`FOC_DEFAULT_VELOCITY_LPF_TC_S 0.02`；`tools/foc_debug.html` 默认值与 `doc/FOC_DEBUG_GUIDE.md` 示例同步。`od_ptz.bin` 0x8f890 烧录 COM3。
- 证据：改后 BLE 20 RPM `mean=19.74、std=1.70`；382 RPM 满速 A7 无超速；axis0 10800° 11.39/11.45 s A7、A0 三轴 11.51 s 全 A7、慢速 360° A7，无 fault。
- 当前状态：已编译烧录 COM3 并验证，三轴 idle/en=0；改动尚未提交。
- 遗留风险：`0xA8 驱动故障` 在已测路径不再复现；现场若再报需具体操作参数 + 串口 `TELE id=1/2` 的 `stop=` 才能定位（疑似上电对齐 `encoder_measurement_gap`、真实阻挡/电压饱和或未复现指令组合）。

## 2026-12-28 FOC 位置环缺速度前馈导致长行程/高速触发外部扰动误报驱动故障（已修复并实机验证）

- 现象：BLE 控制无刷 axis2（M2）执行 10800° 报 `0xA8 执行失败 seq=... axis2 驱动故障（触发 axis2）`（phase=1、reason=6）；机械无阻挡时也出现。
- 原因：`main/foc/foc_motor.c` `prv_run_tick()` 位置模式中 `angle_pid` P 控制（Kp=8，Ki=0）输出速度目标没有轨迹速度前馈；跟踪速度 v 时稳态位置误差约 v/Kp，默认 382 RPM/60 RPM/s 下 10800° 轨迹峰值 34.4 rad/s，滞后 4.3 rad > 200° `s_disturbance_limit_rad`，触发 `fault: external disturbance`；`stand_motion` 将 FOC FAULT 映射为 `STAND_ERROR_DRIVE`（reason=6）。
- 处理：位置模式速度目标改为 `velocity_reference * position_time_scale + angle_pid(error)` 并限幅到 `±velocity_limit_rpm`；M3 位置模式速度上限改用运行时 `velocity_limit_rpm`；A0 最短时间估算改用 Hermite 采样弧长，M3/PTZ 估算同步运行时限速。
- 证据：修复后 axis0 与 axis2 10800°（30 圈）1000 ms 计划均 A1→A7 约 11.1~11.5 s，无 fault，实测误差 ≤18 cdeg；回 0 成功；完整 BLE v2 回归 14/14；M3 limit=5 RPM 位置 60° 用时 2.36 s（limit=16 为 1.53 s），A1 估算同步 2900/1900 ms。
- 当前状态：已编译烧录 COM3 并验证，设备三轴 STOP 后 idle/en=0；改动尚未提交。
- 遗留风险：真实阻挡或力矩/电压不足仍会触发外部扰动/超速/反馈保护；FOC 与 M3 限幅仍有软件/硬件上限（3000/21 RPM）；M3 位置占空比按 16 RPM/97% 基准折算。


## 2026-12-28 BLE 到位超时未考虑 FOC/M3 物理最短运动时间导致误报 A8 超时（已修复并 COM3/BLE 验证）

- 现象：页面执行 0xA0/0xB0 出现 `0xA8 执行失败 seq ... axis0 超时未到位（触发 axis0）`（phase=1、reason=8），但 axis0 实际在缓慢向目标移动。
- 原因：`stand_motion.c` 的 `prv_check_group()` 仅用 `计划最长段 durationMs + 3000 ms` 判定超时；v2 移除包络并支持 0xB2 限幅后，page 可按短 durationMs 下发或调低 FOC 速度限幅，FOC 受 60 RPM/s 加速度与当前 `velocity_limit_rpm` 限制（M3 位置模式约 16 RPM），实际到位时间可超过窗口。`0xB2 axis0=1 RPM` + `0xB0 3600 cdeg duration=1000 ms` 在约 4.07 s 到期时实测 2162 cdeg，精确复现该 A8。
- 处理：`stand_segment_t` 增加 `min_duration_ms`，`prv_block_min_duration_ms()` 按轴物理限幅估算最短时间（FOC 用 `foc_motion_estimate_duration()`，M3 按有载 16 RPM）；`0xA1 durMs` 取 `max(计划, 物理最短)+900 ms`，`prv_check_group()` 超时取 `max(计划, 物理最短)+3000 ms`；两页在收到 A1 后按 `durMs` 延长客户端超时；桌面卡片对过短计划时长给出警告。
- 证据：修复后同一复现用例 A1 `durMs=6902`、约 6.83 s 后 A7（实测 3595 cdeg）；A0 低限幅用例 A1 `durMs=2901`、A7 到位；完整 BLE v2 回归 14/14、两页自检 49/49 与 48/48 通过。
- 当前状态：已修改、编译烧录 COM3 并实机验证，设备回零；改动尚未提交。
- 遗留风险：物理估算按关键帧分段直线距离累加，超大切线弧长轨迹近似偏差较大；阻挡/机械限位仍会在估算时间+3 s 后才报超时。


## 2026-12-28 BLE 多圈协议 v2 破坏性变更与 0x85 MTU/速度限幅联动（已实现并真实 BLE 验证）

- 现象/背景：旧 BLE 协议角度字段为 int16 cdeg（±327.67°），三轴还有 ±90°/−45…+90°/−100…+90° 软件安全包络，`0x85` 在 ±327.67° 饱和；M3 速度限幅固定 16 RPM 且无法由 BLE 调整，定时时长仅 u16。无法用 BLE 做多圈（>360°）角度控制与反馈。
- 处理：按用户确认采用破坏性 v2：角度 i32 cdeg、时长 u32 ms；移除全部软件包络；0xA0 关键帧 16 B、0xA1 9 B、0xA6 11 B（i32 偏移无包络）、0xB0 11 B、0xB1 8 B、0x85 35 B；新增 0xB2/0xB3 速度限幅配置（FOC 1~3000 默认 382，M3 1~21 默认 16，仅空闲可配、运行期不持久化）；A0 切线限幅按轴当前速度限幅换算；M3 运行时限幅变量化并同步收敛旧目标。
- 关键注意：0x85 帧从 25 B 增至 39 B（payload 35 B），ATT MTU 必须 ≥43（sdkconfig 首选 256，实测 Windows MTU=256 正常）；旧主机/旧网页需同步升级至 v2（调试页 2.0.0）；协议解析按固定长度严格判定，旧帧会被 A8 FORMAT 或因长度不符被拒绝；多轴 0xA0 关键帧 payload 受 255 B 上限约束需拆帧。
- 证据：`tools/stand_frame_test` 全通过；两页离线自检桌面 49/49、iOS 48/48；COM3 编译烧录后真实 BLE 14/14 通过（含 0xB2/B3、0xB1 越限 RANGE、0xB0 绝对 72000 cdeg 与相对 +36000、0xB1 持续+停止帧 A8 STOPPED、0xA0 144000 cdeg、A6 i32 offset、回零）；串口复核 `M1/M2 vel_lim=382`、`M3 idle pos=0`。详见 `State/current.md`。
- 当前状态：已在 `feat/ble-multiturn` 分支实现并编译烧录 COM3，BLE 多圈/速度限幅/反馈验证通过；设备 M3 idle、pos=0。
- 遗留风险：破坏性协议变更需主机同步；软件角度包络移除后机械限位由主机保证；`0xB2` 对 M3 仅作用于速度模式（位置模式参考仍约 16 RPM），FOC 限幅影响位置轨迹与切线；未做 M1/M2 多圈实机大角度运动与长时老化。


## 2026-12-27 M3 PCNT 开启 accum_count 但缺少高低限 watch point 导致持续旋转角度折返（已修复并 COM3 多圈验证）

- 现象：M3 有刷电机短程往复定位/速度闭环测试正常，但持续同向旋转时减速末端输出轴角度错误；输出轴每转约 82°（1024 counts）出现计数跳回/循环，且 50 ms 速度窗口在折返拍出现反向尖峰。
- 原因：`main/brushed/brushed_encoder.c` 只设置 `high_limit=1023`、`low_limit=-1024` 与 `accum_count=1`，没有调用 `pcnt_unit_add_watch_point()`。ESP-IDF v6.0.3 `esp_driver_pcnt/src/pulse_cnt.c` 中 `pcnt_new_unit()` 在 `:266` 调用 `pcnt_ll_disable_all_events()` 关闭所有事件使能位，`:297` 虽使能 unit 中断，但 `thr_h_lim_en_un`/`thr_l_lim_en_un` 仍为 0；只有 `pcnt_unit_add_watch_point()` 在 `:595/:605` 打开高低限事件。硬件到限仍自动清零（`docs/en/api-reference/peripherals/pcnt.rst:321-329` 明确要求 accum_count 必须再注册高低限 watch point），由于 ISR 不执行，`unit->accum_value` 始终为 0，`pcnt_unit_get_count()`（`:497-517`）的补偿分支也读不到屏蔽中断状态，返回的只是 ±1024 内原始计数。
- 处理：在 `brushed_encoder_init()` 的 `pcnt_unit_enable()` 之前为 `BRUSHED_ENC_PCNT_HIGH_LIMIT` 和 `BRUSHED_ENC_PCNT_LOW_LIMIT` 各注册一次 watch point，失败时记录 `pcnt watch point config failed` 并走原有 `init_fail` 回收；同步修正相关注释。保持 ±1024 限值（满速约 1571 counts/s，中断约 0.65 s/次）。
- 证据：修复前代码无任何 `pcnt_unit_add_watch_point` 调用；修复后 COM3 实机 `M3 ZERO` 后 `M3 MODE VELOCITY ±6` 连续 ±1.5 圈，cnt 连续到 ±692x、pos 到约 ±9.69 rad（±555°）无 1024 折返；`M3 MODE POSITION` 依次 720°/450°/-450°/0° 均到位（720° 时 cnt=8976=2×4488，450° 时 cnt=5608，理论 5610 在 0.005 rad 死区内），最大电流 0.575 A、无故障；日志见 `State/current.md` 与临时目录 `od_ptz_m3_verify.log`。
- 当前状态：已编译烧录 COM3（`build/od_ptz.bin` 0x8efa0 = 585,632 B），多圈正反向连续旋转与多圈绝对定位实测通过；测试结束 M3 idle/en=0。
- 遗留风险：BLE `0x85` measuredAxis1 为 int16 cdeg，`stand_motion.c` 在 ±32767 cdeg（±327.67°）截断，BLE axis1 包络仍为 -45°…+90°，BLE 层不支持上报/下发超过 ±327.67° 的角度；串口与内部 position_rad/位置环已支持无界多圈。watch point 补偿依赖限值事件中断及时响应，若 Cache 长期关闭超过多次折返时间才会丢数；未做长时老化与编码器失效注入。

## 2026-12-26 BLE 0xB0/0xB1 直接控制实现取舍与断连时延（已实现并真实 BLE 验证）

- 实现方式：0xB0 直接角度不新建轨迹执行器，而是把“绝对/相对目标”换算成 2 个关键帧（起点=受理时实测角限幅到包络，终点=目标，切线 0），复用 A0 的轨迹插值、±20 cdeg/200 ms 验收、M3 末段精定位、A1/A7/A8 与替换/停止语义；这样三轴（M1/M2 FOC、M3 有刷）行为一致，避免重复状态机。
- 0xB1 直接速度：stand 5 ms 节拍负责准备（先停止旧位置/速度再切速度模式）、等待电机确认进入速度模式后才计时、运行中每拍刷新心跳与监控故障/反馈；M3 走 BRUSHED_MODE_VELOCITY 闭环 PI（前馈×0.82、Kp=1.2/Ki=50.0），M1/M2 走 FOC VELOCITY。事件预算必须把直接速度终态算入，否则拒绝回执会抢占终态。
- 冲突规则：B0 与 A0 共用每轴 active/pending 段，目标轴忙回 BUSY，不同轴可并行；A0 与活动 B0 重叠时按现有替换回 A8 REPLACED。B1 要求三轴 ready、无任何活动/候补轨迹/直接角度、跟踪会话关闭、全局无其它直接速度；直接速度期间 0x86 ready=0、0x81 开启会话被忽略、A6 偏移被忽略。
- 断连时延：Windows/Bleak `disconnect()` 返回约 0.12 s，但设备 GAP 断开事件约 3.2 s 后才到（主机栈延迟/链路维持）；事件到达后 `prv_stop_all` 立即停止直接速度并清理，重连后 `ready=1` 且位置稳定。因此主机应先发 0xA0 停止帧或 0x81 关闭再断开；固件侧已正确响应真实 GAP 断开。
- 现象/证据：真实 BLE `ble_direct_test` 27/27 通过（三轴 B0 绝对/相对、包络拒绝、flags/axis 拒绝、B1 定时/持续、RPM 越界、BUSY、停止帧、0x81 关闭、ready 恢复）；B0 停止帧 A8 STOPPED `[0x60,2,1,9,0]`；A0 替换 B0 A8 REPLACED `[0x63,2,1,10,2]`；`ble_accept_final5.log` 速度闭环精度通过；两页协议自检 40/40 与无头 Chrome mock 帧字节一致。
- 当前状态：已编译烧录 COM3（od_ptz.bin 0x8ed00 = 584,960 B），真实 BLE 与串口回归通过；最终设备 idle/en=0。
- 遗留风险：0xB1 持续速度不强制软件包络，长时间运行会越过 ±包络/可能触发堵转；应使用定时短时或及时停止。Windows BLE 断开事件延迟见上；未做 iOS/nRF 真实连接复测与长时老化。

## 2026-12-26 M3 速度闭环 PI 反向阶跃积分饱和与 50 ms 窗口/前馈过高（已修复并 COM3 实机验证）## 2026-12-26 M3 速度闭环 PI 反向阶跃积分饱和与 50 ms 窗口/前馈过高（已修复并 COM3 实机验证）

- 现象：M3 速度闭环初版（Kp=2/Ki=8，反算抗饱和）在 0→5 RPM 阶跃时过冲到 7.2 RPM 且 0.6 s 仍有约 +0.4 RPM 稳态误差；-16→+16 RPM 正反转后速度只到约 11.8 RPM（目标 16）。Kp=4/Ki=20 时 5→10 阶跃过冲到 13.2 RPM、0.4 s 仍有 +0.63 RPM 误差，10→-10 过冲到 -17 RPM。
- 原因：1) 反算抗饱和公式 `integral = clamped - ff - Kp*e` 在 P 项本身使输出饱和时会把积分拉成很大的负值（反向阶跃误差 30 RPM 时约 -61%），需要 P 项先抵消负积分，恢复极慢；2) 正反转时误差达 20~30 RPM，若在非饱和区仍按 `Ki*e*dt` 积分，会积累大量正/负积分，造成过冲和稳态收敛慢；3) 前馈按有载 16 RPM/97% 标定，台架空载时 97% 实际约 19~21 RPM，前馈天然偏高；4) 50 ms 速度窗口带来约 25 ms 平均延迟，高 Kp 会放大过冲。
- 处理：改为条件积分抗饱和（输出饱和且误差仍推向饱和方向时冻结积分）+ 4 RPM 积分分离（误差 >4 RPM 时只由前馈+P 响应）；速度窗口取实际 `esp_timer` 时间差 + 50 ms 环形窗口（约 0.267 RPM/count）；零占空比按滑行（EN=0）避免误触 EN=1 双 PWM=0 刹车。第二轮减小过冲：600%/s 占空比变化率限制收益不足且拖慢 16 RPM 稳态，已撤销；前馈标定系数 0.85 将过冲降至 ≤1.6 RPM。第三轮加快响应：100 Hz 遥测对比多种增益后最终默认 Kp=1.2 %/RPM、Ki=50.0 %/(RPM·s)、前馈系数 0.82（`|rpm|/16×97%×0.82`）。
- 证据：COM3 最终固件验收（默认 1.2/50，前馈×0.82，TELEM 100）阶跃首次进入 ±10% 带 0.063~0.091 s、≤0.17 s 完全保持，稳态误差 ≤0.06 RPM（std≤0.09），瞬态过冲 0.70~1.56 RPM；t50 0.045~0.070 s、t90 0.063~0.091 s，无持续振荡。日志见 `m3_accept_final5.log`（本机临时目录）与 `State/current.md`。
- 当前状态：已编译、烧录 COM3 并实机验收通过；测试结束 M3 idle/en=0。
- 遗留风险：默认参数（1.2/50）与前馈 0.82 标定系数基于当前台架轻载标定，带载（接近 16 RPM/97% 工况）/不同供电与温度需复测；低速 <1 RPM 受 50 ms 窗口约 0.267 RPM/count 量化限制；未实测编码器失效注入与长时老化。

## 2026-12-25 FOC 速度反馈 LPF 权重写反导致位置保持约 35 Hz 抖动（已修复并 COM3 实机验证）

- 现象：BLE 三轴定位测试中 M1 yaw 单轴回到 0 cdeg 后间歇出现位置抖动/振荡，`0x85` 实测在 ±0.2° 外来回变化；小振幅时约 ±0.02 rad（±1°）、速度 ±20~46 RPM，恶化时可放大到 ±0.29 rad、±500 RPM 且 `uq` 在 ±5 V 饱和，导致新验收逻辑 A8 超时（reason=8, cause=1）。pitch/roll 和联动动作未见该问题。
- 原因：`main/foc/foc_motor.c` 的 `prv_update_measurement()` 计算一阶低通权重使用 `alpha = tc/(tc+dt)`，但正确的一阶 LPF 权重应为 `dt/(tc+dt)`；默认 `tc=0.01 s`、1 kHz 下原式 α=0.909，实际时间常数只有约 1.1 ms，速度反馈几乎未滤波，位置环在低误差保持时被噪声/滞后激励出极限环。运行时把 `M1 LPF 0.0001`（等效正确 α≈0.09）复测 yaw 20/20 通过，随后改代码为 `alpha = tc>0 ? dt/(tc+dt) : 1` 并重新编译烧录。
- 证据：修复前全量测试 yaw 单轴 17/20 通过（3 次 A8 超时，另 2 次驻留漂移达 354/105 cdeg），修复后全量 81/81 通过、最大误差 ≤20 cdeg；串口 50 Hz 遥测显示振荡期间 `trj=tgt=0`、`ang` 抖动且 `uq` 饱和。详见 `State/current.md`。
- 当前状态：已修复、编译、烧录并 COM3 实机验收通过；三轴测试结束均已 STOP（`en=0, idle`）。
- 遗留风险：FOC 速度环历史调参基于旧的欠滤波反馈；修复后等效滤波变为 10 ms，若后续提高速度环带宽或改 LPF 参数，需重新确认速度环与位置环的相位裕量；M3 仍有无带电保持的稳态残差/滑行下垂。

## 2026-12-25 BLE 轨迹到点即报完成、M3 末段误差及过期双轴测试帧

- 现象与证据：旧 `prv_tick_trajectory()` 到末帧时间直接发 A7，未验收实测角，还忽略更新目标的错误。旧网页静止判据允许 500 cdeg。以往实机记录中 M3 目标 1°、显示 0.80°，只能说明存在残差，不能据此断定超过本次 ±0.20° 限制。普通位置死区 0.005 rad 约 0.286°，允许大于本次阈值的误差。
- 原因：计划时长、命令槽写入、控制任务消费、机械到位发生在不同时间。逐轴边解边装填又可能导致整帧部分执行。PCNT 失败曾回传零值，断连时仅刷新 M3 目标，仍可能再次驱动。旧 RX 批次只分发前 8 帧，队列满会覆盖旧回执。
- 处理：整帧验证后排队，受理回执提交后才启动。`prv_observe_endpoint()` 比较原始测量及后端目标，`prv_check_group()` 检查共同稳定时间，`prv_abort_group()` 处理失败及依赖续传。M3 末段点动滑行，失去有效计数时不执行位置闭环。接收按 consumed 继续解码，回执有预留，断连时清除旧连接状态。
- 测试风险：旧 nRF T10 声称 axis2 会忽略，其合法帧两个关键帧均为 8710 cdeg，实际可驱动 M2 前往 +87.10°。指南改用 +1°，旧向量仅保留在离线编解码测试。原混合轴 68 B 测试帧的 64 B 局部数组改为 72 B。模拟网页验证还发现断连未即时清除反馈，修正后两端复测通过。
- 当前状态：固件改动仅做代码与静态语法检查。页面协议自检、模拟通知及示例 CRC 通过。待带载实测 M3 点动和回差，核对三轴同一窗口、异常终态、恢复后下一条合法指令及任务栈。断连、严重拥塞时不可假定收到所有回执，主机应按结果未知处理。编码器角度不代表经过外部量具标定的机身角度。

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
