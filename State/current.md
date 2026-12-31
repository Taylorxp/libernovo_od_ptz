# 当前状态

## 2026-12-31 新增 BLE v3 C7 RECOVER 恢复命令（已修改，待编译和实机验证）

- 问题：上电或运行后轴处于 FAULT、未对齐或零点未建立时，BLE v3 没有恢复路径；原有恢复入口只在 USB 串口（`M1/M2 ALIGN`、`M1/M2 STOP`、`M3 STOP`），BLE STOP 明确保留硬件故障。
- 协议：新增 `C7 RECOVER`（0xC7），`mask=01~07`、正文为空、整帧 11 B，需首个有效心跳。整批原子校验：轴被运动组占用/停止中/隔离/对齐中返回 `REJECTED / BUSY`，M3 无可清除故障（`FEEDBACK` 或未故障）返回 `REJECTED / NOT_READY`，均不触发其他轴。FOC 未就绪轴调用 `foc_motor_request_align` 并立即作废旧零点；M3 可清除故障调用 `brushed_motor_stop`；健康轴跳过。成功只回 D0 DONE（表示动作已下发，不代表就绪），最终状态看 D2 AXIS / C6 AXIS 的 ready、zero、state、fault。
- 固件：`main/stand/stand_frame.h/.c` 增加命令字和帧校验；`main/stand/stand_motion.c` 新增 `prv_recover`，`stand_motion_handle_frame` 放行 C7 并加入首心跳门槛；`main/ble/stand_ble.c` 写入入口的上限同步放行到 `STAND_RECOVER`，否则 C7 会被 BLE 回调静默丢弃。不改运动组、STOP 语义和现有零点捕获。
- 文档与工具：`docs/PTZ_STAND_BLE_3AXIS.md` 新增 §10 C7（原 §10~§13 顺延为 §11~§14，并同步代码注释和文内引用），示例增至 46 TX / 54 RX；两份 `tools/ble_debug.html` 支持 C7 编解码、原始帧发送和每轴“恢复”按钮；`tools/ble_v3_test.js` 增加 C7 向量和控制器用例；`tools/stand_motion_test.c` 增加 `prv_check_recover` 及恢复 API 桩。
- 验证：`node tools/ble_v3_test.js` 离线通过（两份页面 46 TX/54 RX 向量、控制器 C7 用例、105 停止组合与既有回归）；两份页面内联脚本 `node --check` 通过；`git diff --check` 通过。未编译或运行 C 主机用例，未烧录或操作设备。待验证真实 BLE 下 C7 触发 FOC 对齐、M3 故障清除、拒绝路径和 D2/D1 状态变化。

## 2026-12-31 BLE v3 重复请求回执一致性（已修改，待主机及实机验证）

- `main/stand/stand_motion.c` 的 `prv_register` 在原结果已入队或暂时无法回放时直接结束处理。仅查无记录的旧号返回 STALE_ID。合法轨迹续片仍先放行，新号 C6 RESULT 查询仍独立处理。`stand_motion_init` 仅初始化时打印回放容量的调试日志。未改线格式、指令集、事件池、任务栈和电机控制。
- `tools/stand_motion_test.c` 新增 `prv_check_duplicate_requests` 和 `prv_check_replay_history`，扩展 `prv_check_capacity`。覆盖待受理和运行中重复 MOVE、待确认和已完成的重复 STOP、旧请求与新运动隔离、C6 查询、续片、历史淘汰和拥塞恢复。
- 两个 C 文件已通过 Tree-sitter 语法检查，已静态核对分支顺序、测试入口并执行 `git diff --check`。本次未编译或运行主机用例，未烧录、操作设备或合并。待验证重复请求仅返回原结果、后端动作不重复，以及断连抢停、M3 正方向和 FOC 到位保持。

## 2026-12-31 BLE v3 合入与 App 接入审查（修复前基线）

- GitLab 复核时，`origin/main` 为 `33ad667`，`feat/ble-v3-motion-groups` 本地与远程均为 `466a8f4`。前者是后者的祖先，分支领先 9 笔，可快进。以上提交不含本次工作区修复。
- [v3 接入文档](../docs/PTZ_STAND_BLE_3AXIS.md) 可用于 App 开发联调。44 条 TX、52 条 RX 示例已离线核对方向、长度与 CRC。固件仅接收 C0～C6，通知为 D0～D2，main 的 14 个旧命令已退出当前接口，迁移见 §13.2。历史记录中的 A6 对应 v3 的 C2 模式 04 和 C3，视觉跟踪仅支持 yaw、pitch。C6 AXIS 返回的 D2 已含当前限速，仅读取时可省略 C5。BLE STOP 不清硬件故障。

## 2026-12-31 M3 全接口正方向统一为抬头（代码与文档已改，待测试和实机验证）

- 用户确认将 USB 串口 M3、`foc_debug.html`、PTZ tilt 与 BLE pitch 全部统一为正值抬头。本记录取代上一笔“仅 BLE 取反、USB 原始坐标不变”的方向方案；M3 控制层现在直接定义逻辑正方向为抬头，各入口不再分别取反。
- `brushed_motor.c` 的 `prv_apply_output_locked` 将逻辑 +1 映射到驱动 REV/PWM2 抬头、逻辑 -1 映射到 FORWARD/PWM1 低头；`brushed_encoder.c` 上电默认改为 `inv=0`，因为当前机构 PWM2 抬头时原始计数增加。两处配套修改保持位置环负反馈和速度环符号一致，底层驱动真值表、引脚及保护阈值不变，并新增英文方向初始化日志。
- `stand_motion.c` 的 axis1 `sign` 恢复 `+1`，保留独立 `track_sign=+1`；BLE 定位、速度、反馈和 A6 offY>0 均直接使用 M3 抬头正向。`tools/stand_motion_test.c` 的 ±30° 预期同步改为 M3 内部 ±0.5235987756 rad 直接映射。`foc_debug.html`、串口命令和 PTZ 代码不增加符号转换，避免双重反向。
- 同步更新 `AGENTS.md`、M3 调试指南、设备引脚说明、BLE 协议与测试指南。按项目约定本轮未编译或运行测试，未烧录、监视或操作设备。实机须先确认 `enc_inv=0`，小占空比验证 FWD 抬头且计数/位置/速度增大，再分别用小角度检查网页、PTZ、BLE 与 A6，确认无持续反向运行后测试 ±30°。

## 2026-12-31 BLE pitch 实机方向修正（代码与文档已改，待主机测试和实机验证）

- 用户接入机构后实测 BLE pitch `+30°` 低头、`-30°` 抬头，与协议“正角度抬头”的定义相反。`stand_motion_init` 现将 axis1 的电机坐标系数改为 `-1`，位置/速度目标、实测位置和实测速度继续共用该系数；M3 PWM 真值表、编码器默认 `inv=1` 和位置闭环均未修改，USB PTZ/M3 原始坐标也不变。
- `stand_axis_t` 新增独立的 `track_sign`，避免电机坐标取反连带改变 A6 视觉方向。yaw/pitch/roll 的跟踪系数分别为 `-1/+1/+1`，保持 offY>0 时 pitch 协议角增大并抬头。每轴新增 1 字节声明，三轴合计 3 字节，结构体对齐后的实际静态区变化以初始化日志和 map 为准；未新增任务、队列、锁或动态内存。
- `tools/stand_motion_test.c` 新增 `prv_check_pitch_direction`，覆盖 BLE pitch ±30° 到 M3 内部 ∓0.5235987756 rad 的转换及反向反馈换算；现有 `prv_check_tracking` 继续约束 offY>0 时 pitch 跟踪目标增大。按项目约定本轮未编译或运行测试，未烧录、监视或操作设备。
- 同步更新 `AGENTS.md`、`docs/PTZ_STAND_BLE_3AXIS.md` 和 `docs/PTZ_STAND_BLE_NRF_CONNECT_TEST.md` 的 pitch 映射说明。待主机运动测试、固件构建和实机小角度验证：先用 ±1° 或 ±5° 确认正角度抬头且反馈增大、负角度低头且反馈减小，同时复测 A6 offY>0 抬头，再验证 ±30°。

## 2026-12-30 BLE v3 控制一致性复查（15 项已按确认方案修改，固件待编译和实测）

- 保持 [BLE v3 线协议](../docs/PTZ_STAND_BLE_3AXIS.md) 和 USB 文本接口不变。以下记录取代上一轮对停止确认、事件容量、样本回显及内存的估计。
- 固件 `stand_ble.c` 与 `stand_motion.c/.h` 共用 `stand_motion_owns_transaction` 判断事务归属。错误 sid 不推进高水位。失效先撤销控制，旧组仅允许收尾，旧 CLOSE 不能释放新会话。仍有待确认停止时 OPEN 返回 BUSY。同次订阅保留编号，新订阅丢弃所有旧通知和票据。
- `prv_stop_group`、`prv_confirm_stop`、`prv_complete_stops` 将后端停止与各 C4 的原号结果分开。已受理组保留终态名额，32 个槽位前端排通知、尾端存待确认请求。空闲 STOP 直接完成，多个停止可等同一次关断。无法确认时按实际未确认位隔离并继续关断。主动详情可以合并或延后，回放入队失败不再返回成功。极端拥塞仍可能丢通知，按协议使用 C6 查询。
- `foc_motor.c/.h` 的 `foc_motor_end_motion`、`prv_finish_ble_motion` 在本拍测量后复用原 `foc_motion_reset` 重建保持。健康位置中止保持实测，正常到位保持终点，速度退出及异常保护关断。`brushed_motor.c/.h` 的 `brushed_motor_end_motion` 等控制器关闭且桥驱动 EN 命令为低再确认。所有确认使用内部执行序号。跟踪按样本时间分段积分，D2.lastSampleNo 仅在全组后端消费同批目标后前进。
- 两个独立 HTML 的 `pump`、`cancel`、`blocked`、`result`、`detail` 统一维护 STOP 优先队列、逐事务锁定、限速待确认、D2 快照时间和断连只读历史。单次 C1 写失败等下一周期新编号，单组 C3 写失败仅停止该组。桌面编排按当前组取消，被明确停止的后续轴不会自动启动。
- 已执行 `node tools/ble_v3_test.js`，两页各通过 44 TX、52 RX、321 B 轨迹 14 片、15 种占用（含空闲）× 7 种 STOP 掩码、模拟写异常和阻塞、回执乱序、部分失败、重新开会话、限速与快照测试，桌面编排隔离用例通过。另用 jsdom 加载两页并触发自检。已用 pycparser 在替代平台类型并去除宏后检查修改的 C 文件和两份 C 测试的语法，已执行 `git diff --check`。这些检查不验证目标工具链、硬件或真实调度。
- 按 32 位指针、常用枚举宽度 4 B、双精度 8 B 对齐估算，事件池变动为 32 × (16 − 12) − 4 × 12 = +80 B，包含在 s_stand 1840 → 2008 B 内。两路 FOC 命令槽及运行状态合计预计 +48 B，M3 两个序号及遥测预计 +16 B，主要静态对象共约 +232 B。以链接 map 为准。stand 仍为 3072 B 内部任务栈、5 ms 调度、普通 RX 256 B。检查过分发 → 停止 → 电机命令、推进 → 确认 → 回执、取样 → 读取遥测和 FOC 控制 → 结束 → 保护路径。单份遥测估计最大 128 B，FOC 命令槽栈副本约 48 B。未新增任务、锁、堆分配或启动资源。实际最深栈占用待测。
- 本轮按要求未编译任何 C 文件，未烧录、监视或操作设备。后续主机运动测试可在 Git Bash 使用 `gcc -std=gnu99 -Wall -Wextra -Itools/stand_mock -Imain/stand -Imain/foc -Imain/brushed -Imain tools/stand_motion_test.c main/stand/stand_frame.c main/foc/foc_motion.c -lm -o /tmp/stand_motion_test && /tmp/stand_motion_test`。测试直接包含真实状态机，模拟时间和电机，不能验证实际驱动。另需运行下方帧测试、固件构建和真机断连、抢停、位置保持、M3 滑行、独立授权与拥塞检查。至少核对两个 60 s 周期的任务栈高水位、当前堆及最低剩余堆。

## 2026-12-29 BLE v3 三轴控制（固件与两份调试页已改，待编译及实机验证）

- 按已确认的 [v3 主协议](../docs/PTZ_STAND_BLE_3AXIS.md) 实施。固件与两份单文件网页同步切换，旧命令不再接入，旧设备需配套 [v2.1 存档](../docs/PTZ_STAND_BLE_3AXIS_V2.md)。未修改独立 App、引脚、分区、控制周期或电机保护阈值。
- `stand_frame.c/.h` 按整次写入校验小端公共头、长度和 CRC，只有 C2 轨迹允许显式分片。最多 8 个共享时间点、321 B 逻辑数据。断片 500 ms 结束，错误片和旧号不能重新启动。
- `stand_ble.c/.h` 的 `prv_on_nus_write`、`prv_dispatch_rx`、`prv_stand_task` 保留单个 stand 任务。订阅、MTU ≥ 43、短控制帧预留区、接收时间、STOP 抢占与连接代次隔离。GATT 回调不调用电机。通知成功提交才消费事件，D0 优先于 D2 和可丢弃的 D1。
- `stand_motion.c/.h` 的 `stand_motion_handle_frame`、`stand_motion_tick`、`prv_accept`、`prv_prepare`、`prv_advance` 以请求号管理最多三个互不重叠的运动组，支持定位、轨迹、定时或持续调速、yaw/pitch 跟踪。运动收到受理后才准备，组内共用起点。会话、持续授权、跟踪输入分别计时。C4 和局部故障只结束命中的组，全局失效撤销全部 BLE 控制。C5 读写单轴限速，C6 回放活动状态和本会话最近 8 条终态。
- `prv_stop_group`、`prv_confirm_stop` 等待停止后的新遥测。健康位置 FOC 保持，调速 FOC 关闭，M3 滑行。FOC 与有刷命令槽关断时撤销未消费目标，旧使能不得清故障。M3 遥测区分位置采样时刻、速度有效性、控制器运行和桥驱动 EN 写入状态。引脚电平仍需实测。
- [桌面页](../tools/ble_debug.html) 与 [iPhone 页](../tools/ble_debug_ios.html) 采用相同的协议核心。按整包串行写入，STOP 优先，心跳只续有效持续调速号。按 sid 和请求号展示结果，回执缺失显示 UNKNOWN，允许查询，禁止自动重发。桌面 baby-charge 编排每段等原号 DONE。手动 HEX 可离线解析，直接发送仅开放受管的 C4/C5/C6，运动由控制区统一分配编号与授权。
- 已离线执行 `node tools/ble_v3_test.js`。两份页面分别通过文档 44 条 TX、52 条 RX、错误 CRC、321 B 最大轨迹 14 片及边界检查。临时 jsdom 模拟 GATT 测试覆盖握手、联动与独立调速、更新、单轴停组、持续授权、上传中全停、跟踪流、编排 DONE 门槛、重开会话、查询缺失、心跳回显丢失。以上模拟只验证网页，未执行固件。使用 pycparser 去除平台宏后检查协议、运控、BLE 通道及 C 测试的语法和项目接口入参数量，已核对本地 NimBLE 头文件。已通过 `git diff --check`。
- 内存估算按 32 位指针、双精度 8 B 对齐，按声明布局比较 BLE 和运控主要静态对象。原 s_stand、s_ble、解码、分发、通知临时区等约 3624 B。新 s_stand 1840 B，s_ble 916 B（含 2 × 448 B 接收页），写入暂存 253 B、通知 39 B，合计约 3048 B，预计减少 576 B。每页普通写入额度 256 B，另留 67 B 给 STOP 和心跳。事件深度仍为 32。此值不含链接对齐、协议栈和其他模块，须以后续 map 文件为准。
- 栈检查覆盖 stand → 取样 → 读取后端、分发 → 中止 → 保持或关断、通知 → 受理 → 物理时长估算 → Hermite。遥测局部对象各约 120 B，参数约 56 B，轨迹表直接使用静态区，移除估算时的 144 B 栈副本。沿用 3072 B 任务栈，无新建运控互斥锁或动态队列。重复启动复用任务，服务注册或任务创建失败走 NimBLE 反初始化。断订阅不销毁任务，保留停机确认和健康保持。
- 按用户要求未执行任何编译、烧录、监视或设备操作。待用户运行 `idf.py build` 和主机 C 向量测试，核对真实通知拥塞、断连、分片抢停、组内故障、限速、零点、运动方向、M3 滑行、末点验收和 STOP_UNCONFIRMED 隔离恢复。至少连续观察两次间隔 60 s 的 `stand_hwm / brushed_hwm / heap / heap_min`。主机 C 检查可在 Git Bash 执行 `gcc -std=c99 -Wall -Wextra -I main/stand tools/stand_frame_test.c main/stand/stand_frame.c -o /tmp/stand_frame_test && /tmp/stand_frame_test`。

## 2026-12-29 BLE v2 三轴协议与控制行为审查（历史基线，v3 已取代原入口）

- 对照工作区 v2.1 主协议、nRF Connect 指南、两份调试网页及固件的解帧、运动、回执和电机停机路径。此次仅记录审查结果，未修改协议、网页或固件。
- 离线复核 v2.1 协议 19 处完整 HEX 示例，长度和 CRC 均正确。§6.5.4 三轴起点与终点相同，且按 `stand_motion.c` 的 `prv_complete_group`，实际应收到同一序号的三条 A7（01、02、04），07 是主机合并结果。nRF 指南 §4 的 37 个完整帧中有 22 个不符合 v2 布局，仅供历史查阅。T3 已按 v2 更正为 payload[28]。
- 控制范围按固件核对。任一轴 A0/B0 活动时全局丢弃 A6。B1 与跟踪会话互斥，持续模式由固件刷新电机心跳，主机静默且连接保留时没有 1 秒会话超时保护。B1 的 A1 入队后即可请求使能，定时 A7 仅表示计时结束并已请求停机。B1 停止时对应 FOC 轴关闭输出。
- 离线按 `stand_decoder_receive` 推演，110 B A0 只收到前 20 B 时再接 8 B STOP_ALL，解码器仍等待原帧补齐。未编译、烧录或连接设备，分片中断、通知拥塞及主机静默场景未实机复测。

## 2026-12-28 BLE 协议文档改名三轴 + 面向 App 端接入整理（纯文档）

- 改名：`docs/PTZ_STAND_BLE_2AXIS.md` → `docs/PTZ_STAND_BLE_3AXIS.md`（git mv，保留历史），代码实现与文档均为三轴（axis0/M1、axis1/M3 有刷、axis2/M2），同步全部引用：`docs/OD_PTZ_DEVICE_CONTROL_PINOUT.md`、`docs/PTZ_STAND_BLE_NRF_CONNECT_TEST.md`、`main/stand/stand_frame.h`、`main/stand/stand_motion.h`、`State/current.md`。
- 面向手机 App 端接入整理（该文档将交付 App 开发）：
  - 修正事实性错误：§7 参数表 A1 时长饱和值 65535（v1 残留）→ UINT32_MAX（与 `stand_motion.c` 一致）；§4.6 标题反馈率 ~57–68 Hz → 66 Hz；§4.5 A1/A7 的「9/5 字节」明确为 payload 长度（整帧 13/9 字节）；§4.1 心跳请求补全已验证 CRC（`A5 86 00 46`）。
  - 新增 §0 快速接入流程（扫描 0xFEF5/OD-PTZ → 协商 MTU → 订阅 Notify → 0x86 心跳 → 0x9A 使能 → 运动命令回执链 → 先停后断）。
  - 附录 A：CRC-8/MAXIM Swift/Kotlin 参考实现，附校验向量（与文档既有样例帧互验通过）；附录 B：固件实现入口（原 §6）；附录 C：M3 串口标定（原 §7.1，标注不属于 BLE 协议）。
  - §4.5 新增完整 A0 三轴字节级样例（110 B，含 A1/A7 预期回执，hex 经脚本解码 + CRC 校验）。
  - seq 复用规则复核（2026-12-29）需区分请求类型。多轴定位成功要收齐原掩码的 A7，B2 配置成功以 B3 为准，拒绝或失败按对应请求的 A8 判断。
- 验证：CRC 算法经文档 10 条历史「已校验」样例帧反推全部通过；新增 A0 样例帧结构与 CRC 脚本校验通过；全文无「两轴/双轴」残留。
- 未编译/未烧录（纯 Markdown/头文件注释改动）。

## 2026-12-28 ble_debug.html 新增 baby-charge 动作编排（仅网页，未烧录）

- 改动（仅 `tools/ble_debug.html`，PAGE_VERSION 2.0.0→2.1.0，无固件改动）：
  - 轴控台新增「动作编排（baby-charge 系列）」面板：动作1 `baby-charge`（俯仰抬升+偏航左转 → 停留 → 横滚逆时针）、动作2 `baby-charge-full`（横滚顺时针 → 停留 → 偏航右转+俯仰下降，动作1 的逆过程，接在动作1 后执行即完整回零）。
  - 每段基于当前 0x85 实测角做相对运动，复用 0xA0 三轴同帧 `positionFrame` + 现有 motionItems 回执追踪；每段等待 A7 到位后才发下一段；参数（每段时长、停留时长、三轴步进、左转/逆时针对应的 axis0/axis2 符号）可编辑并持久化到 localStorage。
  - token 机制防止动作并发；「全部停止」「中止动作」、断连均中止剩余步骤；方向符号默认左转=axis0 正（依据 A6 跟踪 offX>0 驱动 yaw 负向推算）、逆时针=axis2 正，如与机械实际相反可在面板切换。
- 验证：两段脚本 `new Function` 语法校验通过；离线协议自检 49/49 通过。**未做实机验证**，首次执行请低速（加大每段时长）观察方向，确认后再用默认参数。
- 遗留风险：方向符号依赖机械安装，若默认选反仅需切换下拉；动作执行期间（含停留段）轴卡、联动、轨迹等运动按钮全部锁定，防止手动指令插入打乱相对基准。

## 2026-12-28 FOC 速度环默认参数重调抑制低速抖动（COM3 编译烧录 + BLE/串口验证）

- 现象：两台 FOC（axis0/axis2）默认参数下低速运动抖动明显；以 BLE `0xB1 axis2 20 RPM` 定量，改前 `vel_mean≈19.7 RPM、std≈3.0 RPM`（范围约 11~27 RPM），慢速位置段也出现大摆幅低速波动。10800°（30 圈）长行程在位置前馈修复后不再复现 `0xA8 驱动故障`。
- 根因：低速时 AS5600 计数量化叠加自适应速度估计短窗口（32 样本/8 counts/最大 20 ms），速度反馈噪声大；原默认速度环 `P=0.1/I=5/D=0`、LPF 0.01 s 对噪声抑制不足。
- 失败尝试（已还原）：把速度估计窗口加长（`FOC_SPEED_HISTORY_SIZE=64`、`FOC_SPEED_MIN_COUNTS=32`、`FOC_SPEED_MAX_WINDOW_US=50000`）后 20 RPM 实测 `mean=12.9、std=20.6`，出现burst式走走停停，相位滞后诱发振荡；已恢复 32/8/20000 原值。
- 最终改动：
  - `main/foc_config.h`：默认速度环 `FOC_DEFAULT_VEL_LOOP_KP 0.1→0.2`、`FOC_DEFAULT_VEL_LOOP_KD 0→0.001`、`FOC_DEFAULT_VELOCITY_LPF_TC_S 0.01→0.02 s`（`KI` 保持 5）。
  - `tools/foc_debug.html`：M1/M2 速度环 PID 输入默认值同步为 `0.2 / 5 / 0.001`（步进 0.001）、LPF 默认 `0.02`。
  - `doc/FOC_DEBUG_GUIDE.md`：示例命令同步为新默认值。
- 调参筛选：候选 `P=0.2/I=5/D=0.002` 虽把 20 RPM std 降到约 1.5，但慢速位置/10800° 出现 `A8 超时未到位`（慢速跟踪变慢），弃用；`P=0.3` 或 `I=10` 振荡明显；最终选 `P=0.2/I=5/D=0.001`。
- 编译/烧录：ESP-IDF v6.0.3 `idf.py build` 成功，`build/od_ptz.bin` 0x8f890 = 587,920 B；`idf.py -p COM3 flash` 写入并 `Hash of data verified`。烧录后按既有流程串口持续读取下 `M1/M2 STOP + ALIGN` 恢复对齐。
- 实机验证（真实 BLE + COM3 串口日志）：
  - `M1 GET`/`M2 GET` 确认 `lpf=0.0200 vp=0.2000 vi=5.0000 vd=0.0010`。
  - `0xB1 axis2 20 RPM`：`mean=19.74、std=1.70、min=15.90、max=22.73`（改前 std≈3.0），A7 结束，无 fault 日志。
  - `0xB1 axis2 382 RPM`（满速）：A7，无超速/fault 日志。
  - axis0 `0xB0` 绝对 1080000 cdeg（10800°）duration=1000 ms：A1→A7 约 11.39 s；回 0 约 11.45 s A7。axis2 同增益此前从零纯 10800° 实测 11.46/11.37 s A7。
  - 慢速 360°/12 s 位置段：A7（dt≈12.36 s），回程 A7。
  - `0xA0` 三轴联动（axis0/axis2 各 10800°、axis1=0）：三轴全部 A7，总耗时约 11.51 s，无 fault 日志。
  - 结束状态：三轴 `STOP` 后 idle/en=0/fault=0。
- 遗留风险：`0xA8 驱动故障` 在所有已测 10800°/A0/高速路径不再复现；若现场仍报，需提供具体操作（角度/时长/均速/0xB2 限幅/复位状态）并抓串口 `TELE id=1/2` 的 `stop=` 定位，疑似场景为上电对齐 `encoder_measurement_gap`、真实阻挡/电压饱和或尚未复现的指令组合。

## 2026-12-28 FOC 位置环速度前馈、M3 位置限速与任意行程/速度支持（COM3 编译烧录 + BLE 验证）

- 问题：无刷电机 axis2（M2）执行 10800° 报 `0xA8 执行失败 ... axis2 驱动故障（触发 axis2）`（phase=1、reason=6、cause=axis2）。
- 根因：FOC 位置环仅有位置 P 控制（默认 `angle_kp=8`、`angle_ki=0`），速度指令只来自位置误差，稳态跟踪速度为 v 的轨迹需误差 `v/Kp`。默认速度限幅 382 RPM（40 rad/s）下滞后可达 5 rad（286°），10800°（188.5 rad）三角形轨迹峰值 34.4 rad/s 时滞后约 4.3 rad（246°）> 外部扰动阈值 `3.4907 rad`（200°），在约 4.4 s 触发 `fault: external disturbance`，BLE 层将 FOC 任意 FAULT 映射为 `STAND_ERROR_DRIVE`（reason=6）。该故障与机械限位无关，长行程/高速度下必然误触发。
- 改动：
  - `main/foc/foc_motor.c`：位置模式速度目标改为 `velocity_reference * position_time_scale` 前馈 + `angle_pid` 修正，并限幅到 `±velocity_limit_rpm` 对应 rad/s，再送入速度环 PID；保留 200° 外部扰动等保护。
  - `main/brushed/brushed_motor.c`：M3 `BRUSHED_MODE_POSITION` 加速度上限由固定 `BRUSHED_LOADED_FULL_SPEED_RAD_S` 改为运行时 `velocity_limit_rpm` 换算 rad/s（默认 16、最大 21 RPM），占空比仍按 16 RPM/97% 基准折算并硬限 97%。
  - `main/stand/stand_motion.c`：`prv_block_min_duration_ms()` 对关键帧 Hermite 曲线按 16 点/段采样弧长（先按轴切线限幅饱和），FOC 估算时间同步覆盖超调/往返；M3 估算改用运行时速度限幅与 16 RPM 取小值；`ptz_motion.c` tilt 时间估算同步使用该限速。
  - `docs/PTZ_STAND_BLE_3AXIS.md`、`docs/OD_PTZ_DEVICE_CONTROL_PINOUT.md`：同步 M3 位置限速、A1 估算与 FOC 位置前馈说明。
- 编译/烧录：ESP-IDF v6.0.3 `idf.py build` 成功，`build/od_ptz.bin` 0x8f870 = 587,888 B；`idf.py -p COM3 flash` 写入并 `Hash of data verified`。注：烧录后硬复位时未及时打开串口读取，触发已有启动对齐日志阻塞问题导致 M1/M2 `encoder_measurement_gap`，通过串口持续读取下执行 `M1/M2 STOP + ALIGN` 恢复正常。
- 实机验证（真实 BLE，COM3 串口日志同步监控）：
  - axis2 `0xB0` 绝对 1080000 cdeg（10800°）、duration=1000 ms：A1 `durMs=11855`，约 11.49 s 后 A7 到位，实测 1079991 cdeg（误差在 20 cdeg 死区内），无 fault；`TELE id=2` 显示 trajectory 与角度差约 0.0015 rad；回 0 cdeg 同样 A7（11.43 s），无 fault。
  - axis0 `0xB0` 绝对 1080000 cdeg（10800°）、duration=1000 ms：A1 `durMs=11855`，约 11.14 s 后 A7，实测 1079982 cdeg；回 0 约 11.56 s A7，无 fault。
  - axis0 360°（3600 cdeg）回归 A7；完整 BLE v2 回归 14/14 通过。
  - M3 `0xB2 axis1 limit=5 RPM` 后 `0xB0` 位置移动 6000 cdeg（60°）：A1 `durMs=2900`，2.36 s 到位；恢复 limit=16 后同动作 A1 `durMs=1900`，1.53 s 到位，证明位置模式使用运行时限速。
  - `tools/stand_frame_test` 全部通过；结束三轴 `STOP` 均 idle/en=0，`STATS foc_hwm=2544 console_hwm=2220 brushed_hwm=3016 heap=8613435 heap_min=8577068`。
- 遗留风险：外部扰动保护仍会在实际无法跟随轨迹（真实阻挡/力矩或电压不足）时触发；FOC 速度限幅可配 1~3000 RPM、M3 1~21 RPM 为软件/硬件上限；M3 位置模式按运行时限幅但占空比映射以 16 RPM/97% 为基准（超 16 RPM 靠 97% 上限）；启动对齐需串口主机及时读取（既有问题未在本轮改动）。


## 2026-12-28 BLE 到位超时按物理最短时间放宽（COM3 编译烧录 + BLE 复现/回归验证）

- 现象：页面执行 0xA0/0xB0 时出现 `0xA8 执行失败 seq=0x3C axis0 超时未到位（触发 axis0）`（phase=1、reason=8、cause=axis0）。
- 定位：BLE 到位验收超时原为 `计划最长段 durationMs + 3000 ms`，未考虑 FOC 加速度（默认 60 RPM/s≈360°/s²）与当前速度限幅（0xB2/串口 LIMIT 可调）、M3 位置模式约 16 RPM 的物理最短运动时间；实机用 `0xB2 axis0 limit=1 RPM` + `0xB0 axis0 3600 cdeg duration=1000 ms` 复现同一 A8（约 4.07 s 到期时实测仅 2162 cdeg）。
- 改动：
  - `main/stand/stand_motion.c`：`stand_segment_t` 增加 `min_duration_ms`；新增 `prv_block_min_duration_ms()`（FOC 按当前 `velocity_limit_rpm`/`acceleration_rpm_s` 调用 `foc_motion_estimate_duration()`，M3 按 `BRUSHED_LOADED_FULL_SPEED_RAD_S` 估算）；`0xA1 durMs` 改为 `max(计划最长段, 物理最短估算)+900 ms`；`prv_check_group()` 超时判定改为 `max(计划最长段, 活动轴物理最短估算)+3000 ms`。
  - `tools/ble_debug.html`/`tools/ble_debug_ios.html`：收到 `0xA1` 时按 `ack.durMs` 延长客户端回执定时器；桌面端轴卡“按计划时长”低于物理最短估算时显示警告。
  - `docs/PTZ_STAND_BLE_3AXIS.md`：同步 A1 预计时长与超时判定说明。
- 编译/烧录：`idf.py build` 成功（`build/od_ptz.bin` 0x8f6b0 = 587,440 B）；设备重新插拔后 `idf.py -p COM3 flash` 写入并 `Hash of data verified`。
- 实机验证（真实 BLE，Windows + bleak）：
  - 复现场景：`0xB2 axis0 limit=1` → `0xB0 axis0 3600 cdeg duration=1000 ms`：A1 `durMs=6902`（原 1900），约 6.83 s 后 A7 到位（实测 3595 cdeg），不再 A8 超时；恢复 382 RPM 并回零成功。
  - A0 低限幅场景：`0xB2 limit=1` + `0xA0 axis0 0→1200 cdeg 1000 ms`：A1 `durMs=2901`，A7 到位（实测 1195 cdeg）；恢复 382 RPM 回零。
  - 回归：默认 382 RPM 下 `0xB0 axis0 36000 cdeg duration=1000 ms` A7 到位；`0xB0 axis1 72000 cdeg` A7；完整 BLE v2 回归 14/14 通过；两页脚本语法与协议自检 49/49、48/48 通过。
- 结束状态：串口 `M1 GET vel_lim=382.000`、`M2 GET vel_lim=382.000`、`M3 GET state=0 pos=0.0000 fault=0`，`STATS foc_hwm=2528 console_hwm=2124 brushed_hwm=3000`。
- 遗留风险：原点到位的物理最短时间按分段直线距离累加近似，切线弧长较大的自定义轨迹仍可能接近窗口上限（窗口外仍有 3000 ms 余量）；真正阻挡/机械限位仍会在估算时间+3 s 后报 A8 超时。


## 2026-12-28 BLE 多圈协议 v2：移除角度包络、i32 角度/u32 时长与速度限幅配置（COM3 编译烧录 + 真实 BLE 14/14 验证）

- 需求/用户确认：BLE 控制三轴需支持多圈角度与速度，确认方案为三轴全部移除软件包络、直接修改现有线格式、新增 BLE 速度限幅配置命令、并覆盖 0xA0/0xB0/0xB1/0xA6/0x85 全部指令。
- 协议破坏性变更（不兼容 v1 主机/旧固件）：
  - 角度统一 `i32 cdeg`（±2147483648，约 ±2147 万°），时长统一 `u32 ms`（1~4294967295）；`0xA0` 关键帧 16 B（`dtMs:u32,posCdeg:i32,tanIn:i32,tanOut:i32`），`0xA1` 9 B，`0xA6` 11 B（i32 offsetX/Y），`0xB0` 11 B，`0xB1` 8 B，`0x85` 35 B（三轴实测/目标 i32 + queueRemainingMs u32 + status + clock + reserved）。
  - 新增 `0xB2` 设置速度限幅（4 B：seq/axisId/limitRpm:u16）与 `0xB3` 回执（4 B）；成功回 B3、失败回 A8；仅使能且全局无活动/候补轨迹/直接速度时允许，运行期生效不持久化。范围：FOC axis0/2 1~3000 RPM（默认 382），M3 axis1 1~21 RPM（默认 16）。
  - 三轴软件安全包络（原 axis0 ±90°、axis1 −45…+90°、axis2 −100…+90°）移除，角度仅受 i32 cdeg 范围约束；机械限位由主机保证。
  - `0xA0` 切线限幅由固定 ±6000 cdps 改为按该轴当前速度限幅换算（RPM×600 cdps），Hermite 插值改双精度以支持 u32 长时长与多圈。
- 代码改动：
  - `main/stand/stand_frame.h/.c`：v2 常量、i32/u32 编解码、0xA0/A1/A6/B0/B1/0x85 新布局、新增 `0xB2`/`0xB3` 解析与回执组包。
  - `main/stand/stand_motion.c/.h`：移除 `min_cdeg/max_cdeg` 与包络限幅；i32 角度/u32 时长；切线按轴速度限幅饱和；`prv_handle_speed_limit()`；`0xB1` 按当前轴限幅校验；反馈 i32 饱和与 u32 剩余时间；A6 偏移 i32 多圈无包络；`prv_sequence_busy` 纳入 B3 回执。
  - `main/brushed/brushed_motor.h/.c`：新增运行时限幅 `velocity_limit_rpm`（默认 16、范围 1~21）与 `brushed_motor_set/get_velocity_limit_rpm()`；`prv_clamp_velocity_target()` 改用运行时限幅，调低限幅时同步收敛当前/排队速度目标；前馈仍按 16 RPM/97% 标定基准。
  - `tools/ble_debug.html` 与 `tools/ble_debug_ios.html` 升至 2.0.0：协议核心 v2、解除旧包络/i16/u16 输入限制、多圈角度与 u32 时长输入、新增 0xB2 设置限幅 UI 与 0xB3 回执显示；桌面自检 49/49、iOS 自检 48/48 通过且脚本语法检查通过。
  - `tools/stand_frame_test.c`：更新为新格式 CRC 向量与解析/边界测试（多圈 720°、i32 极值拒绝、u32 长时长、B2/B3、三轴 110 B 帧等），`stand_frame_test: all checks passed`。
  - 文档同步：`docs/PTZ_STAND_BLE_3AXIS.md`（v2 布局、0xB2/0xB3、MTU≥43、兼容说明）、`docs/OD_PTZ_DEVICE_CONTROL_PINOUT.md`、`docs/PTZ_STAND_BLE_NRF_CONNECT_TEST.md`（标注旧 v1 向量仅历史）、`AGENTS.md`、`State/pitfalls.md`、`State/current.md`。
- 编译/烧录：ESP-IDF v6.0.3 `idf.py build` 成功，`build/od_ptz.bin` 0x8f390 = 586,640 B；`idf.py -p COM3 flash` 写入 586,640 B，`Hash of data verified`；启动后 `M3 GET` `enc_ok=1 enc_inv=1`。
- 真实 BLE 验证（Windows + bleak 2.1.1，OD-PTZ，MTU=256，临时脚本 `od_ptz_ble_v2_test.py`，14/14 通过）：
  - `0xB2` axis1 limit=10 回 `0xB3`（limit=10），随后 `0xB1` 11 RPM 回 A8 RANGE；`0xB2` limit=22 回 A8 RANGE；恢复 16；`0xB2` axis0 limit=300/382 均回 B3；`0xB1` rpm=0 回 A8 RANGE。
  - `0xB1` axis1 6 RPM 定时 1500 ms：A1 dur=1500、A7，实测 0→约 5479 cdeg。
  - `0xB0` axis1 绝对 72000 cdeg（720°）4000 ms：A1 dur=4900、A7，`0x85` measuredAxis1=72000、targetAxis1=72000（越过旧 ±32767 截断）。
  - `0xB0` axis1 相对 +36000 cdeg：A7，measured=108016、target=108000，误差 ≤20 cdeg。
  - `0xB1` axis1 5 RPM 持续 + 0xA0 停止帧：A1 dur=0，运行约 1.2 s 位移约 3674 cdeg，停止帧回 A8 STOPPED（phase=1, reason=9）。
  - `0xA0` axis1 多圈两关键帧到 144000 cdeg（1440°）4500 ms：A1 dur=5400、A7，实测 143992 cdeg。
  - `0xA6` 11 B i32 offsetY=+800 会话伺服：measuredAxis1 143992→145283；0x81 关闭后停止。
  - `0xB0` axis1 绝对 0 cdeg 15000 ms 回零：A7，实测回到 0。
- 结束状态：串口 `M1 GET`/`M2 GET` 均 `vel_lim=382.000`，`M3 GET state=0 pos=0.0000 fault=0 stop=disabled by command`，`STATS foc_hwm=2528 console_hwm=2140 brushed_hwm=2776 heap=8613411 heap_min=8577016`。
- 遗留风险：协议 v2 与旧 iOS App/v1 主机不兼容；`0x85` 39 B 帧需 ATT MTU ≥43（固件首选 256，已验证 MTU=256）；三轴无软件包络，机械/线缆保护由主机保证；`0xB2` 对 M3 仅作用于速度模式（A0/B0 位置环速度参考仍固定约 16 RPM），FOC 限幅会影响其位置轨迹速度限幅与切线/0xB1 校验；限幅不持久化，重启恢复默认；未做 M1/M2 多圈大角度实机运动（仅配置回执与协议/自检验证）。


## 2026-12-27 修复 M3 编码器 PCNT 持续旋转丢计数（COM3 编译烧录并多圈实测）

- 需求/用户确认：有刷电机 M3 减速末端输出轴需正确计量整圈 360° 及任意角度，包括超过 360° 的多圈正反向旋转与定位。
- 根因：`main/brushed/brushed_encoder.c` 的 PCNT 仅开启 `accum_count=1`，未调用 `pcnt_unit_add_watch_point()` 注册高低限（1023/-1024）。ESP-IDF v6.0.3 `pcnt_new_unit()` 会调用 `pcnt_ll_disable_all_events()` 关闭限值事件使能位，只有 `pcnt_unit_add_watch_point()` 才打开 `thr_h_lim_en_un`/`thr_l_lim_en_un`；硬件到限仍自动清零但 ISR 不执行、`accum_value` 不累加，`pcnt_unit_get_count()` 只返回 ±1024 内原始硬件计数，持续同向旋转约每 1024 counts（输出轴约 82.1°）折返丢计数。详见 `State/pitfalls.md`。
- 改动：`main/brushed/brushed_encoder.c` 在 `brushed_encoder_init()` 中、`pcnt_unit_enable()` 前对 `BRUSHED_ENC_PCNT_HIGH_LIMIT` 与 `BRUSHED_ENC_PCNT_LOW_LIMIT` 各调用一次 `pcnt_unit_add_watch_point()`，失败时记录 `pcnt watch point config failed` 并走现有 `init_fail` 回收；同步修正文件头与限值枚举注释。未改换算比例（3PPR×374×4=4488 counts/输出轴转）、控制环、协议或引脚。
- 编译/烧录：ESP-IDF v6.0.3 `idf.py build` 成功，`build/od_ptz.bin` 0x8efa0 = 585,632 B（上一版 584,960 B）；`idf.py -p COM3 flash` 写入 585,632 B，`Hash of data verified`；启动后 `M3 GET` 显示 `enc_ok=1 enc_inv=1`，`STATS` 资源 `foc_hwm=2576 console_hwm=2092 brushed_hwm=3016 heap=8613755 heap_min=8577388`（与上一版持平）。
- 实机多圈验证（COM3 串口，`M3 ZERO` 后默认速度环 Kp=1.2/Ki=50.0，50 ms 轮询 `M3 GET` 兼作心跳，安全监测电流/堵转/故障）：
  - `M3 MODE VELOCITY 6` + `ENABLE` 正转约 1.5 圈：cnt 0→6921（停止滑行后 pos=9.6894 rad ≈ 555°），连续越过 1024/2048/3072/4096/6144 无清零折返，90°~540° 里程碑计数线性；`M3 STOP` 后 idle/en=0，最大电流 0.502 A，无故障。
  - `M3 MODE VELOCITY -6` + `ENABLE` 反转约 1.5 圈：cnt 0→-6926（pos=-9.6964 rad ≈ -555°），与正向对称、无折返；最大电流 0.457 A，无故障。
  - `M3 MODE POSITION` 多圈绝对定位（保持运行用 `M3 TARGET` 依次切换）：720°（4π=12.5664 rad）到位 pos=12.5664、cnt=8976（=2×4488，整两圈计数与 4488 counts/转一致）；450° 到位 pos=7.8512、cnt=5608（理论 5610，差 2 counts 对应死区 0.005 rad，实测误差 0.0028 rad）；-450° 到位 pos=-7.8526、cnt=-5609（误差 0.0014 rad）；回到 0° 到位 pos=0.0042、cnt=3。全程无故障，最大电流 0.575 A，结束 `M3 STOP` 后 idle/en=0。
- 遗留风险：BLE `0x85` 的 measuredAxis1 为 int16 cdeg，`main/stand/stand_motion.c` 在 ±32767 cdeg（±327.67°）处饱和截断，且 BLE axis1 软件包络仍为 -45°…+90°，因此 BLE/网页层尚不能直接上报或下发超过 ±327.67° 的角度；串口 `M3 ENC`/`TELE id=3` 与内部 `position_rad`（double）及位置环已支持无界多圈（int32 累计约 ±47.8 万圈后溢出，实际可忽略）。watch point 补偿依赖 ISR 在多次折返前响应；当前满速约 1571 counts/s，单次限值间隔约 0.65 s，裕量充足。未做长时老化与编码器失效注入。

## 2026-12-26 M3 有刷电机（axis1/tilt）BLE 角度包络放宽为 −45°~+90°（COM3 编译烧录）

- 需求：有刷电机 M3（axis1/pitch/tilt）作为升降，理论角度 0~90°，现放宽软件安全包络为 −45°…+90°。
- `main/stand/stand_motion.c`：axis1 `min_cdeg` −1200→−4500、`max_cdeg` 600→9000（−45°…+90°），注释同步；A0 关键帧、0xB0 直接角度校验与 0xA6 伺服限幅共用该包络；M3 后端位置/速度限幅（±16 RPM、8 A/堵转保护）未改。
- `tools/ble_debug.html`（1.6.1）与 `tools/ble_debug_ios.html`（1.2.1）：`ENVELOPE.axis1` 改为 −4500…9000，三轴绝对定位俯仰输入 min/max 改为 −45…90，包络提示文案同步，自检越界样例 601→9001。
- 文档同步：`AGENTS.md`、`docs/PTZ_STAND_BLE_3AXIS.md`、`docs/OD_PTZ_DEVICE_CONTROL_PINOUT.md`、`docs/PTZ_STAND_BLE_NRF_CONNECT_TEST.md`（T6 与故障排查表）。
- 验证：两页内联脚本 `node --check` 通过，协议自检桌面 41/41、iPhone 40/40（allPassed）；`tools/stand_frame_test.c` 运行 `all checks passed`；ESP-IDF v6.0.3 `idf.py build` 成功，`build/od_ptz.bin` 0x8ed00 = 584,960 B（与上一版一致）；`idf.py -p COM3 flash` 写入 584,960 B，`Hash of data verified`。未做实机新范围运动验证。
- 遗留风险：−45°…+90° 尚未实机标定机械余量，首次测试建议从小角度逐步增大并留意堵转/过流保护；0xB1 持续速度仍不受角度包络限制。

## 2026-12-26 BLE 直接角度/速度命令 0xB0/0xB1 与两页调试面板（COM3 编译烧录 + 真实 BLE 实测）

- 需求/用户确认（Q6–Q9）：新增 BLE 直接命令 `0xB0`（直接角度）与 `0xB1`（直接速度），三轴通用（axis0=M1 pan、axis1=M3 有刷 tilt、axis2=M2 roll）；`0xB0` 支持绝对目标与相对当前角度增量（flags bit0）；`0xB1` 支持定时（durationMs>0 到点停止回 A7）与持续（durationMs=0 直到停止帧/0x81 关闭/断连/故障）；同时更新桌面 `tools/ble_debug.html`（1.5.0）与 iPhone `tools/ble_debug_ios.html`（1.2.0）；本轮完成编译烧录与主机/mock 以及本机 Windows BLE 真实连接实测。
- `main/stand/stand_frame.h/.c`：新增 `STAND_CMD_DIRECT_ANGLE=0xB0`（payload 7 B：`[seq][axisId][flags][value:i16 cdeg][durationMs:u16]`）与 `STAND_CMD_DIRECT_SPEED=0xB1`（payload 6 B：`[seq][axisId][rpm:i16][durationMs:u16]`），新增 `stand_frame_parse_direct_angle`/`stand_frame_parse_direct_speed` 校验长度、axisId 0..2、flags 保留位为 0；既有命令格式/语义未改。
- `main/stand/stand_motion.h/.c`：
  - `prv_handle_direct_angle`：绝对目标或 `round(实测协议角 + 增量)`，目标校验轴包络（axis0 ±9000、axis1 −1200…+600、axis2 −10000…+9000 cdeg），合成 2 关键帧（起点限幅到包络、终点目标、切线 0）复用 A0 轨迹执行/验收/回执（A1 受理、A7 到位 `axisOrMask=1<<axis`、A8 拒绝/失败；超时 duration+3000 ms；M3 末段 ±0.20°/200 ms 并滑行）。目标轴活动/候补时 BUSY；不同轴可独立运动；A0 同轴重叠按替换回 A8 REPLACED；跟踪会话开启时允许但该轴不响应 A6。
  - `prv_handle_direct_speed` + `prv_tick_direct_speed`：校验 0x9A 使能、全局无活动/候补轨迹或直接速度、跟踪会话关闭、三轴 ready、序号不占用、事件预算 ≥2、rpm 非 0 且 axis1 ≤16 / axis0/2 ≤ FOC 当前 `velocity_limit_rpm`；准备阶段先停止目标轴旧运动再切换速度模式（M3 `BRUSHED_MODE_VELOCITY` 闭环 PI；FOC `FOC_MODE_VELOCITY`），确认运行后开始定时；每个 stand 5 ms 节拍刷新 `brushed_motor_heartbeat`/`foc_motor_heartbeat` 并监控故障/反馈/模式；定时到点停止并回 A7；持续无 A7，停止帧/0x81 关闭/RX 溢出/断连/故障停止并回 A8 STOPPED/原因；直接速度期间 `0x86 ready=0`、`0x85` measured 照常、target 取当前实测、状态 MOVING、queueRemainingMs=定时剩余/0。
  - `prv_event_budget()` 计入直接速度终态预留；`prv_sequence_busy()` 包含直接速度序号；`prv_stop_all()` 停止直接速度并清理；`prv_handle_session` 在直接速度期间忽略 0x81 开启；`prv_handle_track_offset` 忽略直接速度期间偏移；`stand_motion_is_ready()` 直接速度期间返回 false。
- `tools/stand_frame_test.c`：新增 B0/B1 帧解析/编码向量（绝对/相对角度、M3 持续速度、M1 定时速度）、保留位/非法轴/非法长度用例；`gcc -std=c99 -Wall -Wextra -I main/stand tools/stand_frame_test.c main/stand/stand_frame.c ...` 运行 `all checks passed`。
- `tools/ble_debug.html`（1.5.0）与 `tools/ble_debug_ios.html`（1.2.0）：新增“直接轴控 0xB0/0xB1”面板（轴选择、绝对/相对角度°与时长、RPM 与时长 0=持续/定时、发送/停止按钮），协议核心新增 `DIRECT_ANGLE/DIRECT_SPEED`、`directAngleFrame`/`directSpeedFrame`、`parseDirectAnglePayload`/`parseDirectSpeedPayload`、摘要日志与 6 项新自检；两页 `node --check` 通过，协议自测均为 40/40；无头 Chrome mock Web Bluetooth 验证两页发送帧逐字节一致（B0 seq0x30 axis1 abs +150 cdeg→`A5B0073001009600E80397`，B0 rel axis0 −50→`A5B007310001CEFFF4015B`，B1 axis1 5RPM 500ms→`A5B10632010500F40156`，B1 axis1 3RPM 持续→`A5B10633010300000094`，停止帧→`A5A00400340000B2`），rpm=20 本地拦截、回执显示与断连禁用通过，无 JS 异常。
- 编译/烧录：ESP-IDF v6.0.3 `idf.py build` 成功，`build/od_ptz.bin` 0x8ed00 = 584,960 B（上一版 582,048 B，+2,912 B；初版 580,192 B，+4,768 B）；`idf.py -p COM3 flash` 写入 584,960 B，`Hash of data verified`；启动日志 `stand ble started, device name OD-PTZ`、`nus service uuid configured as 6e400001-…`、M3 `brushed motor ready`/`velocity closed-loop enabled kp=1.20 ki=50.00` 正常。
- 真实 BLE 端到端实测（本机 Intel Bluetooth，Windows + `bleak`，COM3 同机；`ble_direct_test.log`/`ble_stop_test`/`ble_replace_test`/`ble_disc_timing`/`ble_disconnect_test2`）：27/27 通过：
  - B0 axis1 绝对 +100 cdeg 800 ms：A1 dur=1700，A7 axis1，实测 96 cdeg（±20 内）；回 0 实测 8；相对 −100→实测 −80、相对 +100→0；axis0 +100→97 回 0；axis2 +100→97 回 0。
  - B0 越界 axis1 +700 → A8 `[seq,2,0,2,2]`（RANGE）；flags=2 → A8 reason=1；axis=3 → A8 reason=1；均未启动。
  - B1 axis1 rpm=17 / rpm=0 → A8 RANGE；axis1 2 RPM 定时 300 ms：A1 dur=300、约 300 ms 后 A7，实测 0→393 cdeg；B0 回零到 8；axis1 2 RPM 持续：A1 dur=0，300 ms 实测 8→329 cdeg；期间 B0/B1 均回 A8 reason=5 BUSY；停止帧使原请求回 A8 `[0x54,2,1,9,2]`（STOPPED），`0x86` 恢复 ready=1。
  - B1 axis0 3 RPM 300 ms：0→−369 cdeg 后 B0 回零；axis2 3 RPM 300 ms：0→387 cdeg 后 B0 回零；axis0 持续 2 RPM 时发送 `0x81` 关闭 → A8 `[0x5D,1,1,9,1]` 停止，随后 B0 回零通过。
  - B0 长时运动中发停止帧：原请求 A8 `[0x60,2,1,9,0]`（STOPPED），实测保持；B0 运动中被同轴 A0 替换：B0 收 A8 `[0x63,2,1,10,2]`（REPLACED），A0 正常 A1/A7。
  - 断连：Windows `BleakClient.disconnect()` 返回约 0.12 s，但设备 GAP 断开事件约 3.2 s 后到达；事件到达时 `stand_motion_set_link` 立即停止直接速度（M3 `state=idle stop=stopped by command`）；等待 5 s 后重连/使能/心跳 `ready=1`，0.5 s 内实测位置稳定（m1=m2=5663，差 0）。主机应先发停止帧或 `0x81` 关闭再断开。
- 资源：直接速度每轴新增约 40 B 静态字段（三轴约 +120 B，加对齐约 +140 B），无新增任务/堆分配/任务栈扩容；最终固件两次 `STATS` 均为 `OK STATS foc_hwm=2528 console_hwm=2300 brushed_hwm=3016 heap=8613695 heap_min=8577300`（较上一版 heap 少约 140 B，对应静态 BSS 增加）。M3 任务栈余量 3016 B，FOC 2528 B，console 2300 B。
- 最终设备状态：M3 `idle`、`en=0`，三轴实测接近零点（BLE 最后一次反馈 `[9,0,18]` cdeg，串口 `M3 GET state=0`）。
- 遗留风险：直接速度（尤其持续模式）不强制轴软件包络，仅依赖过流/堵转/心跳/BLE 停止；请使用定时短时或及时停止帧。桌面 Windows BLE 栈断开事件可能延迟数秒；真实 iOS/nRF Connect 端到端仍按文档 T14 由用户复测。直接速度与直接角度未做长时老化。

## 2026-12-26 M3 有刷电机 VELOCITY 编码器速度闭环 PI 与调参（COM3 编译烧录并实机验证）## 2026-12-26 M3 有刷电机 VELOCITY 编码器速度闭环 PI 与调参（COM3 编译烧录并实机验证）

- 需求/用户确认：`BRUSHED_MODE_VELOCITY` 由开环占空比折算改为编码器实测输出轴 RPM 闭环 PI；稳态误差 ≤ ±5% 或 ±0.5 RPM（取大者），0→5/5→10/正反转阶跃 0.5 s 内进入 ±10% 稳态带且无持续振荡，目标范围保持 ±16 RPM；仅作用于 VELOCITY（POSITION/DUTY 不变）；串口与 `foc_debug` 暴露 PI 参数；本轮授权编译、烧录 COM3 与实机验证。
- `main/brushed/brushed_motor.h/.c`：
  - 速度测量由固定 10 ms 差分 + α=0.3 低通改为实际 `esp_timer` 时间差 + 约 50 ms 滑动窗口（8 点环形历史，约 0.267 RPM/count）；初始化/`M3 ZERO`/读计数失败时清空历史并撤销 `velocity_valid`，不把失败零值当作有效速度；`VELOCITY`/`POSITION` 运行中编码器不可用进入 `encoder unavailable` 故障滑行，`DUTY` 保持无编码器开环。
  - VELOCITY 输出改为 `前馈(|target|/16×97%×0.82 标定) + Kp×误差 + 积分`，默认 `Kp=1.2 %/RPM`、`Ki=50.0 %/(RPM·s)`（范围 0~100 / 0~1000，`brushed_motor_set_velocity_pi()` 可调）；积分按实际 dt 累加，带条件抗饱和（饱和且误差同向时冻结）与 4 RPM 积分分离；目标 0/方向反转/模式切换/停止/关闭/故障时滑行并复位积分；零占空比按滑行（EN=0）而非 EN=1 双 PWM=0 刹车。POSITION/DUTY 算法与保护阈值不变。
  - 第二轮按用户要求减小阶跃瞬态过冲：前馈标定系数改为 0.85，未启用占空比变化率限制；瞬态过冲由约 1~3 RPM 降至 ≤1.6 RPM。第三轮按用户要求“进一步加快响应”：在 100 Hz 遥测下对比多组增益（1.0/30、1.2/50、1.5/35、1.5/50、1.2/60 等）后，默认增益调整为 `Kp=1.2`、`Ki=50.0`、前馈系数调整为 0.82；上升时间 t50 约 0.045~0.070 s、t90 约 0.063~0.091 s，瞬态过冲 0.70~1.56 RPM（仍 ≤1.6 RPM），全部阶跃 ≤0.17 s 完全保持在 ±10% 带内。
- `main/debug/serial_console.c`：新增 `M3 PID VEL <kp> <ki>`（成功 `OK M3 PID VEL p=... i=...`，非法返回 ERR 且不改增益）；`OK M3 PARAMS` 追加 `vp/vi`；HELP 更新；`OK STATS` 追加 `brushed_hwm`（复用既有栈高水位接口）；M3 遥测局部变量零初始化，修复启动时电机尚未初始化导致首行 `OK M3 PARAMS` 打印未初始化垃圾值。
- `tools/foc_debug.html`：M3 控制卡新增速度环 P/I 输入与「下发速度环 PI」按钮，连接后从 `M3 GET` 的 `vp/vi` 回填；输入按 0~100 / 0~1000 校验，发送 `M3 PID VEL <p> <i>`，断连/待确认禁用；`PAGE_VERSION` 升至 1.3.0，M3 模式文案改为“速度闭环 PI（RPM）”。
- 文档同步：`doc/FOC_DEBUG_GUIDE.md`、`docs/OD_PTZ_DEVICE_CONTROL_PINOUT.md`、`docs/PTZ_STAND_BLE_3AXIS.md`、`docs/PTZ_STAND_BLE_NRF_CONNECT_TEST.md`。
- 编译/烧录：ESP-IDF v6.0.3 `idf.py build` 成功，`build/od_ptz.bin` 0x8e1a0 = 582,048 B（此前 580,192 B，+1,856 B）；`idf.py -p COM3 flash` 写入 582,048 B，`Hash of data verified`。复位启动日志确认 `[brushed_enc] encoder ready, enc_a=IO1 enc_b=IO2, 4488 counts/rev`、`[brushed_motor] brushed motor ready, pwm=8000Hz encoder=1(4488 counts/rev) ovc=8.0A/500ms stall=30%/1000ms`、`velocity closed-loop enabled, window=50ms kp=1.20 ki=50.00`；启动后 `M3 GET` 显示 `state=0 mode=0 dir=0 duty=0.00 pos=0.0000 vel=0.0000 enc_ok=1 enc_inv=1 stop=ok vp=1.2000 vi=50.0000`。
- 参数命令验证：`M3 PID VEL 2 40` → `OK M3 PID VEL p=2.0000 i=40.0000`，`M3 GET` 回读 `vp=2.0000 vi=40.0000`；`M3 PID VEL 101 0`、`0 1001`、`-1 0` 返回 `ERR velocity pi rejected, code=258`，`abc 1` 返回 `ERR invalid velocity pi value`，`M3 PID ANG 1 2` 返回使用错误；随后恢复默认 `1.2 50` 并回读确认 `vp=1.2000 vi=50.0000`。
- 实机速度测试（COM3，`TELEM 100`，默认 Kp=1.2/Ki=50.0，前馈×0.82，持续 `M3 HEARTBEAT`，安全监测 |pos|≤0.60 rad；最终固件日志 `m3_accept_final5.log`）：
  - 0→+5 RPM：首次进入 ±10% 带 0.080 s，0.139 s 后完全保持；稳态 5.00 RPM（std 0.09，误差 0.00）；瞬态过冲 0.70 RPM（峰值 5.70 RPM）；t90=0.080 s。
  - +5→-5 RPM 反转：首次进入 ±10% 带 0.091 s，0.114 s 后完全保持；稳态 -5.00 RPM（std 0.07，误差 0.00）；瞬态过冲 0.70 RPM（峰值 5.70 RPM）。
  - 0→+5 RPM（0.34 s 短测试）：首次进入 0.090 s，0.163 s 后完全保持；后期均值 5.06 RPM（误差 +0.06）；瞬态过冲 0.94 RPM。
  - +5→+10 RPM：首次进入 ±10% 带 0.063 s，0.130 s 后完全保持；稳态 10.03 RPM（std 0.07，误差 +0.03）；瞬态过冲 1.23 RPM（峰值 11.23 RPM）；t90=0.063 s。
  - +10→-10 RPM 反转：首次进入 ±10% 带 0.087 s，0.100 s 后完全保持；稳态 -9.98 RPM（std 0.08，误差 +0.02）；瞬态过冲 1.17 RPM（峰值 11.17 RPM）。
  - 0→+16 RPM：首次进入 ±10% 带 0.068 s，0.055 s 后完全保持；稳态 15.99 RPM（std 0.09，误差 -0.01，允许 ±0.8 RPM）；瞬态过冲 1.21 RPM（峰值 17.21 RPM）；t90=0.068 s。
  - +16→-16 RPM 反转：首次进入 ±10% 带 0.079 s，0.070 s 后完全保持；稳态 -16.02 RPM（std 0.08，误差 -0.02，允许 ±0.8 RPM）；瞬态过冲 1.56 RPM（峰值 17.56 RPM）。
  - 以上阶跃均在 0.063~0.091 s 首次进入 ±10% 带、≤0.17 s 完全保持，瞬态过冲 0.70~1.56 RPM，无持续振荡；t50 约 0.045~0.070 s，t90 约 0.063~0.091 s；测试期间位置范围约 -0.44~+0.49 rad，全部安全监测未触发。
  - `M3 TARGET 0`：-4.86/-10.17/-15.97 RPM 滑行至 <0.35 RPM 分别约 0.12/0.19/0.25 s，`duty=0`、`dir=0`；`M3 STOP` 后 `state=idle`、`en=0`。
- 回归：`M3 FWD 20` 约 0.25 s 使位置变化约 +0.084 rad（占空比开环正常）；`M3 MODE POSITION` 保持当前角度（0.0840 rad）约 0.35 s 稳定在 0.0840 rad，`STOP` 后 `idle/en=0`。
- 网页验证：`tools/foc_debug.html` 内联脚本 `node --check` 通过；无头 Chrome mock Web Serial 验证页面版本 1.3.0、未连接时 M3 PI 输入禁用、连接后由 `OK M3 PARAMS` 回填、输入 2.5/40 点击下发产生 `M3 PID VEL 2.5 40`、输入 500 未发送并提示、断开后禁用、无 JS 异常；页面默认输入更新为 1.2/50。
- 资源：`brushed_motor` 静态上下文约 +176 B（历史环 128 B + 状态/参数约 48 B，遥测 +8 B），无新增任务、堆分配或任务栈扩容；最终固件间隔 1 s 两次 `STATS` 均为 `OK STATS foc_hwm=2528 console_hwm=2076 brushed_hwm=3016 heap=8613835 heap_min=8577468`；最终验收测试结束 `STATS` 为 `foc_hwm=2528 console_hwm=2108 brushed_hwm=3000 heap=8613835 heap_min=8577468`。M3 任务栈 4096 B，`brushed_hwm=3000~3016 B` 余量充足。
- 调参记录：初版反算抗饱和在正反转阶跃时把积分拉到大负值（16 RPM 反转只到约 11.8 RPM）；改为条件积分抗饱和 + 4 RPM 积分分离后，默认 1.0/30.0 满足精度/时间指标但瞬态过冲约 1~3 RPM。第二轮按用户要求减小过冲：试验占空比变化率限制 600%/s 效果不足且拖慢 16 RPM 稳态，已撤销；前馈系数改为 0.85 后过冲降至 ≤1.6 RPM。第三轮按用户要求进一步加快响应：100 Hz 遥测对比多组增益后选定默认 `Kp=1.2`、`Ki=50.0`、前馈系数 0.82；t50 约 0.045~0.070 s、t90 约 0.063~0.091 s，过冲 0.70~1.56 RPM，稳态误差 ≤0.06 RPM，全部阶跃 ≤0.17 s 完全保持在 ±10% 带内。测试结束及最近一次复位后设备均为 `M3 idle/en=0`。
- 遗留风险：台架为轻载/空载，前馈按 0.82 标定系数折减；带载（尤其接近有载 16 RPM/97% 工况）与不同供电/温度下需复测收敛时间与稳态误差；低速（<1 RPM）受 50 ms 窗口约 0.267 RPM/count 量化限制；未做长时老化与编码器失效注入实测；M3 机械限位余量仍未标定（测试位置控制在约 ±0.50 rad 内）。

## 2026-12-26 有刷电机 M3 对外运动速度统一使用 RPM（COM3 编译烧录并实测）

- 需求：有刷电机 M3 的运动速度统一用 RPM 表示，与 M1/M2 保持一致。
- 改动：`main/debug/serial_console.c` 新增 `prv_brushed_velocity_rpm()`，将 `M3 GET`/`M3 PARAMS`、`M3 ENC` 与 `TELE id=3` 的 `vel` 由内部 rad/s 换算为 RPM（`velocity_rad_s * FOC_RAD_S_TO_RPM`）；有刷控制/遥测内部仍保持 rad/s，位置与角度保持 rad，`M3 MODE VELOCITY`/`TARGET` 目标本就为 RPM。`tools/foc_debug.html` 的 M3 速度磁贴单位由 `rad/s` 改为 `RPM`，`PAGE_VERSION` 升至 1.2.0；同步 `doc/FOC_DEBUG_GUIDE.md`、`docs/OD_PTZ_DEVICE_CONTROL_PINOUT.md`、`docs/PTZ_STAND_BLE_3AXIS.md`。
- 验证：ESP-IDF v6.0.3 编译成功（`build/od_ptz.bin` 0x8da60 = 580,192 B），COM3 烧录哈希校验通过；复位后三轴 `idle/ready`、M3 静止 `vel=0.0000`；`M3 FWD 25` 约 0.3 s 点动期间 `TELE id=3` 的 `vel` 为 4.2~4.6 RPM（25% 占空比对应 25/97×16≈4.12 RPM，与实测位置 0.1428 rad 约 0.45 rad/s 换算一致），停止后位置模式回零并 `M3 ZERO`，随后再次复位使设备处于干净 `idle / en=0`。`foc_debug.html` 内联脚本 `node --check` 通过。

## 2026-12-25 BLE 三轴按实测角度验收（已实现，COM3 实机验收通过；修复 FOC 速度 LPF）

- 用户确认以本次上电零点和编码器反馈为准。M1/M3/M2 分别对应 yaw/pitch/roll，三轴绝对定位复用 `0xA0`，mask=7。所有选中轴的实测角与请求角之差同时在 ±0.20° 内连续保持 200 ms，才逐轴发送 `0xA7`。回执仅证明到位时的状态。M3 不带电保持，后续可能下垂。
- `stand_frame` 增加完整帧结构检查、分批解码游标和 `0xA8`。`stand_motion` 先按组校验与预留回执，A1 全部提交后启动。最长计划时间加 3000 ms 仍未达标则整组失败。中止、超时、反馈错误、替换等带原 seq 和掩码报告。`0x85` 新增等待稳定及无效状态。A6 只处理跟踪偏移，只有 0x81 刷新会话保活。
- `brushed_encoder_read_count()` 区分零和读失败。`prv_position_needs_drive()` 仅对 BLE 末段使用 ±0.20° 容差及近端一拍点动、三拍滑行。保留普通目标的 0.005 rad 死区。M3 在使能、切换模式和重连时沿用本次上电计数，本次按用户确认的基准实施，未修改 AGENTS.md。运行中不要混用 USB 运动控制或改变编码器基准。
- `stand_ble` 断连或退订清残帧与旧回执，RX 溢出终止在途请求、上报 A8 并撤销使能。短事件数组从 8×260 B 改为 32×15 B，轴段关键帧从 6×24×8 B 改为 6×9×8 B，解码帧从 8×257 B 改为 1×257 B。三项缓冲合计减少 4119 B，尚未扣除新增状态、锁和对齐开销。无新增任务、堆申请或任务栈扩容，沿用内部 RAM 的 stand 3072 B、M3 4096 B 和 RX 环 256 B。stand → 分发 → A0 校验或替换 → 轴快照路径，局部轴块 74 B、事件 15 B，去掉原 259 B 局部整帧。实际最深栈及静态占用需看构建和设备统计。
- 桌面网页 1.4.0、iPhone 网页 1.1.0 已支持三轴同帧、误差、受理/到位/失败、停止和断连清理。同步 `docs/PTZ_STAND_BLE_3AXIS.md` §4.5、`docs/PTZ_STAND_BLE_NRF_CONNECT_TEST.md` T13 和硬件说明。原 nRF T10 的大角度测试已换为 +1°。
- 离线验证：两页内联脚本语法及协议自检各 35/35，模拟 BLE 覆盖 62 B 分片、错序号/重复 A7、收齐三轴、A8、超限、旧反馈、停止和断连。两份文档 86 处正常完整帧 CRC 通过，T11 故意损坏帧除外。独立时间交集模型 118800 组含回绕通过。使用 pycparser 在移除预处理指令并补类型占位后检查改动的 C/H 语法，未做编译或链接。
- 实机验证（2026-12-25，ESP-IDF v6.0.3 编译、COM3 烧录哈希校验通过，BLE 客户端 `OD-PTZ`）：首次测试 M1 yaw 在回到 0 cdeg 后间歇出现约 35 Hz 位置抖动/振荡，yaw 单轴 5 轮测试 3/20 次 A8 超时（reason=8, cause=1），pitch/roll 与三轴联动通过。根因为 `main/foc/foc_motor.c` 的 `prv_update_measurement()` 速度 LPF 权重写成 `tc/(tc+dt)`（tc=0.01 s 实际仅约 1.1 ms，应为 `dt/(tc+dt)`）；运行时 `M1 LPF 0.0001` 等效验证 yaw 20/20 通过后，将代码修正为 `dt/(tc+dt)` 并重新编译烧录。修复后完整测试 81 个动作（起始回零、三轴各 5 轮 ±10°/±5°/±10° 往返与回零、三轴联动 5 轮往返与回零）81/81 成功、0 次 A8；到位及 1.5 s 驻留最大绝对误差均 ≤20 cdeg（yaw 最大 20、pitch 19、roll 11；1 s 最大 yaw 11、pitch 19、roll 9；最终最大 yaw 11、pitch 19、roll 7）。5 s 驻留复测（联动 1 轮 + 回零）最大误差 ≤20 cdeg，最终 yaw 7、pitch 13、roll 2 cdeg。M3 存在持续约 -8 至 -19 cdeg 的稳态残差但均在 ±0.20° 内。测试结束已串口停止三轴：`M1/M2/M3 idle en=0`，`STATS foc_hwm=2528 console_hwm=2220 heap=8613951 heap_min=8577556`。带载/不同速度及长时老化仍未验证。

## 2026-12-25 新增 iPhone 可用的 BLE 网页调试台（Bluefy / WebBLE）

- 新增 `tools/ble_debug_ios.html`（PAGE_VERSION 1.0.0）：复用桌面版三轴协议核心与全部调试面板（连接、0x86/0x9A、0x85 三轴反馈、三电机快捷调试、0x81/0xA6/0xA0、原始帧与 31 项协议自检），增加 iPhone 移动端布局（单列、safe-area、44px 触控按钮、16px 输入框防聚焦放大、表格横向滚动）与「iPhone 使用说明」面板。
- iPhone/iPad 自带 Safari（及 iOS Chrome/Edge）不支持 Web Bluetooth；页面在 iOS 无 `navigator.bluetooth` 时给出 Bluefy / WebBLE 安装与 HTTPS 访问引导，并保留离线协议自检。连接需在 Bluefy / WebBLE 中通过 HTTPS 地址打开本页。
- 验证情况：内联脚本 `node --check` 通过；协议自检 31/31；DOM id 无重复且静态引用完整；无头 Chrome 模拟 iPhone UA + 390×844 视口：无蓝牙时显示 Bluefy/WebBLE 引导且连接按钮禁用、页面无横向溢出、连接按钮高度 ≥44px；mock Web Bluetooth（Bluefy 等价路径）下连接、使能、0x86/0x85、三电机快捷卡片可用且 +1° 步进帧字节对拍通过。尚未在真实 iPhone 的 Bluefy/WebBLE 中连接实机验证。

## 2026-12-25 网页调试台实机联调（foc_debug Web Serial COM3 + ble_debug Web Bluetooth）

- 环境：Chrome 159 独立配置 + 本地静态服务器，真实 Web Serial/Web Bluetooth 连接 OD-PTZ（COM3 / BLE），固件为本次已烧录版本（commit c7d77f2 + 本地有刷提交，含 M3 有载 16 RPM 基准、绝对零参考与 `enc_inv=1` 默认极性）。
- `tools/foc_debug.html` 实机验证（Web Serial 选择 COM3）：页面 1.1.0 自动同步 `TELEM 50`/`VER`/`STATS`/`PTZ GET`/`M1/M2/M3 GET` 正常；M3 快捷位置 +0.1 rad 到位 0.1036 rad 并保持心跳；同模式快捷位置 0 仅发 `M3 TARGET 0` 回到 -0.0014 rad；FWD/REV 30% 分别测得 dir +1/-1、duty 30%、位置 ±0.045 rad 后停止；PTZ `0 0.03` 到位 holding（tilt 0.0280 rad）后 STOP 回 idle；断开串口后页面回未连接。
- 发现并修复页面问题：`handleLine()` 每帧 `TELE id=3` 在未运行时都回填 M3 模式下拉框，50 Hz 遥测会覆盖用户选择的 VELOCITY，导致完整控制卡实际发出 `M3 MODE POSITION 2`；已改为仅在设备模式实际变化时回填（`isModeChanged`），实机复测选择 VELOCITY 输入 -2 正确发送 `M3 MODE VELOCITY -2`，ENABLE 后 duty=12.12%（2/16×97）、dir=-1、vel=-0.172 rad/s。
- 同步页面/文档：M3 控制卡新增「位置归零 ZERO」按钮（空闲 OK、运行中 `ERR zero rejected (idle required)` 已实机验证）；更新 M3 零参考提示文案与 `doc/FOC_DEBUG_GUIDE.md`（M3 命令补充 `M3 ZERO`，移除“每次 MODE/使能重建零参考”旧描述）。
- `tools/ble_debug.html` 实机验证（Web Bluetooth 名称过滤连接 OD-PTZ）：NUS 订阅成功，0x9A 使能后 0x85 反馈约 67~72 Hz、`0x11` 静止就绪；三电机快捷卡 axis1(M3) +1° 目标 100 cdeg 实测 80 cdeg、回零目标 0 实测 16 cdeg、-1° 目标 -84 cdeg 实测 -72 cdeg（均在 0.005 rad 死区内），全部停止后目标钉在当前实测；轴2静止判据与三轴反馈解析正常。
- 风险记录：修复前验证时 `M3 MODE POSITION 2` + ENABLE 曾使 M3 在 97% 占空比下运行约 350 ms 至 0.83 rad（约 47°）后被 STOP 停止；修复模式选择覆盖后不再出现，后续网页操作均限制在小角度/短脉冲。
- 状态：页面与文档改动已复测通过，已提交为 fix(debug-web) 提交。

## 2026-12-25 两份网页调试适配三电机并新增三电机快捷调试（Comet change: web-debug-three-motor-quick）

- `tools/foc_debug.html`（PAGE_VERSION 1.1.0）：角色修正为 M1 水平 pan、M2 横滚 roll、M3 俯仰 tilt；PTZ tilt 改用 M3 遥测与 `取当前角度`；新增 M3 数值遥测（`TELE id=3` 与 `OK M3 PARAMS`）与完整控制卡（MODE/TARGET/FWD/REV/ENABLE/DISABLE/STOP/BRAKE/HEARTBEAT/CAL/ENC/ENCINV/GET）；新增独立「三电机快捷调试」区域（M1/M2 速度±10/0 与位置 0°/90°/180°、M3 位置 0/±0.1 rad、速度±10/0、正转/反转 30%、停止；未使能先 MODE、就绪后补 ENABLE，运行中同模式仅 TARGET）；连接后自动发 `M3 GET`；自动心跳与 `STOP ALL` 覆盖 M3；保留 M1/M2 原有控制与双轴曲线，M3 不加入曲线。
- `tools/ble_debug.html`（PAGE_VERSION 1.3.0）：三轴映射与文案修正为 axis0=M1 yaw、axis1=M3 pitch、axis2=M2 roll；包络补充 axis2（−10,000…+9,000 cdeg）；`0x85` 反馈/静止判据/协议自检覆盖三轴（不再要求 axis2=0）；`0xA0` 轨迹轴新增 axis2；`0xA6` roll 说明修正；新增独立「三电机快捷调试」区域（M1/M3/M2 三卡，步进 1°/5° 默认 1°，±步进/回零/全部停止，基于 `0xA0` 两关键帧 500 ms 短轨迹、共享 seq、按包络限幅，门控要求连接+协议就绪+已发 `0x9A` 使能+`0x86` ready=1+`0x85` 反馈）；协议自检由 29 项增至 31 项（新增三轴非零反馈解析与三轴静止判据/axis2 包络用例）。
- `doc/FOC_DEBUG_GUIDE.md`：同步三电机角色、M3 命令/遥测、快捷调试、PTZ tilt=M3 与保护说明，已清除“M2 俯仰 tilt”旧描述。
- 未修改 `main/` 固件、串口/BLE 协议与文档协议定义。
- 验证情况：`node --check` 两个 HTML 内联脚本全部通过；`ble_debug.html` 协议核心 Node `runSelfTest()` 31/31 通过；无头 Chrome（CDP + mock Web Serial / Web Bluetooth）端到端验证通过：foc 页连接自动发含 M3 GET、M3 遥测/PTZ tilt 刷新、M3 完整控制命令、M1/M3 快捷 MODE→ENABLE 与运行中 TARGET、占空比 FWD、STOP、STOP ALL 三电机、M3 自动心跳与断开禁用；BLE 页连接/使能/ready/反馈门控、axis0 步进 seq 48→49 帧字节对拍、axis2 回零 seq 49→50、axis1 包络限幅到 600 cdeg、同目标不发送、全部停止帧 seq 51→52、断开禁用与页面自检 31/31；DOM id 无重复且静态引用 id 均存在；`git diff --check` 通过。未执行烧录与实机联调，待用户连接真实设备验证三电机动作方向、M3 位置/速度预设与 BLE 快捷卡片。

## 2026-12-25 AGENTS.md 硬件约束适配当前 OD-PTZ 硬件

- 将 `AGENTS.md` 的「硬件约束」整段由旧 OD2 新板（JCB35N/M0603B223/GN1650/TOF 等）替换为当前 OD-PTZ 三电机设备约束：ESP32-S3 配置、USB Serial/JTAG（GPIO19/20）、BLE NUS、M1/M2 FOC 与 AS5600 双独立 I2C、M3 YF-80 有刷驱动真值表/编码器/保护、PTZ 与 BLE 轴映射及包络、双 OTA 分区、任务栈与 BLE 缓冲要求，并指向 `docs/OD_PTZ_DEVICE_CONTROL_PINOUT.md`。
- 仅文档变更，未改代码。

## 2026-12-25 整理当前设备控制与引脚分配文档

- 新增 `docs/OD_PTZ_DEVICE_CONTROL_PINOUT.md`：按当前 `main` 固件源码汇总 OD-PTZ 设备 GPIO 总表（M1/M2 FOC 三相 PWM、EN、AS5600 I2C；M3 有刷双 PWM、EN、CURR ADC、180B 编码器；USB Serial/JTAG）、电机与编码器硬件参数、USB 文本控制台命令、BLE NUS 协议入口、轴映射与安全包络、任务节拍及保护/默认状态。
- 依据：`main/foc_config.c/.h`、`main/brushed/*`、`main/drivers/*`、`main/debug/serial_console.c`、`main/ble/stand_ble.c`、`main/stand/stand_motion.c`、`sdkconfig`。
- 说明：仓库 `AGENTS.md` 中 OD2 新板（JCB35N/M0603B223/GN1650/TOF）约束在当前 `main` 固件无对应实现，未纳入该文档引脚表。仅文档变更，未改代码。

## 2026-12-25 有刷电机 M3 按有载 16 RPM 标定速度基准并修复绝对位置零参考（COM3 编译烧录并实机验证）

- 需求背景：有刷电机尚未实机联调；已知空载最大 21 RPM、有载最大 16 RPM，按有载 16 RPM 对应 97% 满占空比标定，使 VELOCITY/POSITION 与 PTZ/BLE tilt 在负载下能可靠起转。
- `main/brushed/brushed_motor.h`：新增 `BRUSHED_MAX_SPEED_RPM=16`、`BRUSHED_LOADED_FULL_SPEED_RAD_S=1.6755`、`BRUSHED_NO_LOAD_MAX_SPEED_RAD_S=2.1991`、`BRUSHED_DUTY_LIMIT_PCT=97`；移除空载基准 `BRUSHED_FULL_SPEED_RAD_S`；新增 `brushed_motor_zero_position()` 声明。
- `main/brushed/brushed_motor.c`：VELOCITY 目标入口钳制 ±16 RPM，占空比按 `|rpm|/16×97%` 折算；POSITION 误差按 `Kp=8 /s` 换算目标速度（限幅 16 RPM）再折算占空比，死区外最小启动占空比 25%；新增 `prv_clamp_velocity_target()` 与 `brushed_motor_zero_position()`（仅空闲态允许）；`MODE`/使能/占空比命令不再清零编码器，保留上电后的绝对位置；修复 `brushed_motor_set_duty()` 方向 0 误映射为正转；新增初始化基准与模式配置日志。
- `main/brushed/brushed_encoder.c/.h`：COM3 实测当前接线 `M3 FWD` 使原始正交计数减小，编码器初始化默认 `inverted=true`（`enc_inv=1`），使 FWD 对应位置/速度正向并保证位置环负反馈稳定；`M3 ENCINV` 仍可运行时切换（不持久化）。
- `main/debug/serial_console.c`：新增 `M3 ZERO`（空闲态显式清零编码器零参考），HELP 与文件头注释同步。
- `main/ptz/ptz_motion.c`：tilt 轴时长估算与注释改用有载 16 RPM 基准。
- `main/stand/stand_motion.c/.h`：仅同步有刷轴为编码器位置闭环的描述注释。
- `docs/PTZ_STAND_BLE_3AXIS.md`：同步 16/21 RPM 基准、位置环参数、编码器默认极性/零位语义、`M3 ZERO` 与标定步骤。
- 资源影响：无新增任务、队列或动态内存分配，RAM 基本不变。
- 验证情况：ESP-IDF v6.0.3 编译成功（`build/od_ptz.bin` 0x8c870 = 575,600 字节，应用分区剩余 85%），`idf.py -p COM3 flash` 写入并哈希校验通过。COM3 实机验证：
  - 启动日志：`brushed motor ready, pwm=8000Hz encoder=1(4488 counts/rev)`、`speed baseline=16.0RPM at 97% duty (no_load=21.0RPM), pos_kp=8.0/s min_duty=25%`、axis1 零位 0.0000 rad；`M3 CAL` 日志校准 `curr offset=0.170~0.181V`，`M3 GET` 显示 `enc_ok=1 enc_inv=1`。
  - 方向与极性：`M3 FWD 30` 0.2 s 遥测 9 帧 duty=30.00%、dir=1、cnt 0→+81、pos→+0.1134 rad、vel 约 +0.565 rad/s；`M3 REV 30` cnt→-79、pos→-0.1106 rad、vel 约 -0.581 rad/s。`M3 ZERO` 仅空闲态成功清零，运行中返回 `ERR zero rejected (idle required), code=259`。
  - 速度模式：`M3 MODE VELOCITY 8` + ENABLE + 100 ms 心跳 0.5 s，duty=48.50%（8/16×97）、实测 vel 0.651~1.003 rad/s（约 9.1 RPM 末值，当前负载/开环折算范围合理）；`M3 MODE VELOCITY 25/-25` 日志告警并 `tgt=16.0000/-16.0000` 钳制生效（未使能）。
  - 位置模式：`M3 MODE POSITION 0.05` + ENABLE，duty 0~25%、pos 收敛 0.0518 rad（死区 0.005 rad 内，过程最大 0.0560）；运行中切 `M3 MODE POSITION 0.02` 后 pos 从 0.0518 回到 0.0182 rad（绝对目标，验证不再随 MODE 清零零参考），`M3 STOP` 后 pos 保持、再 `M3 ZERO` 清零。
  - PTZ 协调：`PTZ MOVE 0 0.03`（pan 当前为 0）返回 `dur=0.018`，tilt 到位 `pos=0.0294`、`PTZ state=holding`，`PTZ GET` 误差 `etilt=-0.0006`，`PTZ STOP` 后两轴 idle。
  - 保护与资源：位置运动后不再心跳等待 2 s，`M3 GET` 显示 `state=0 stop=heartbeat timeout`；两次 `STATS` 为 `foc_hwm=2528 console_hwm=1932~2140 heap=8610139 heap_min=8573772`。
  - 遗留观察：`M3 CAL` 应答在控制任务消费请求前读取遥测，立即返回 `offset=0.000V`，后续日志与 `M3 GET` 显示真实值（0.170~0.181V），为既有异步应答竞争，未改动；BLE 实机联调本轮未执行。

## 2026-12-25 修复串口日志换行错乱与 NimBLE Notify INFO 刷屏（已编译烧录并串口验证）

- 现象：`ESP_LOG` 日志（含 NimBLE 日志）在串口终端逐行递增缩进，像没有回车换行；BLE 连接后约 66 Hz 持续输出 `I (...) NimBLE: GATT procedure initiated: notify; att_handle=18`。
- 根因：`main/debug/serial_console.c` 的 `prv_log_vprintf()` 直接调用 `usb_serial_jtag_write_bytes()` 绕过 USB Serial/JTAG VFS 的 `CONFIG_LIBC_STDOUT_LINE_ENDING_CRLF` 转换，而 `ESP_LOG_VERSION_1` 行尾只有 `\n`；`sdkconfig` 中 `CONFIG_BT_NIMBLE_LOG_LEVEL_INFO=y` 使 `stand_ble` 66 Hz 反馈通知触发 NimBLE 例行 INFO 日志。
- 修改：`prv_log_vprintf()` 将静态 `s_log_buffer` 扩为 640 字节，格式化后从后向前把 `\n` 原地展开为 `\r\n` 再非阻塞发送（不增任务栈/堆）；`sdkconfig.defaults` 与本机 `sdkconfig` 将 `CONFIG_BT_NIMBLE_LOG_LEVEL` 由 INFO(1) 改为 WARNING(2)，保留 NimBLE WARN/ERROR 与应用日志。
- 资源影响：常驻 RAM 静态缓冲区增加 320 字节，无新增任务、队列或动态内存分配。
- 验证情况：ESP-IDF v6.0.3 `idf.py build` 成功（`build/od_ptz.bin` 0x84ff0 = 544,752 字节，应用分区剩余 86%），`idf.py -p COM3 flash` 写入并哈希校验通过；COM3 复位抓取启动日志 4,947 字节，58 个 LF 全部为 CRLF（单独 LF 0 个），各日志行从行首正常对齐；`sdkconfig`/`build/config/sdkconfig.h` 确认 NimBLE 日志级别 WARNING(2)，ELF 中已无 `GATT procedure initiated` 字符串，应用日志保留。`git diff --check` 通过。尚未连接 BLE 客户端实测 Notify 阶段日志，但例行 Notify INFO 日志已在编译期裁掉。

## 2026-12-25 BLE 网页实机联调：修复旧固件 NUS UUID 93F3 变体与已连接占用

- 现象：Windows 蓝牙存在 OD-PTZ 绑定记录（地址 AC:A7:04:26:69:92），设备被残留连接占用后不再广播，表现为「已连过不能再连」；Chrome 设备选择器看不到 OD-PTZ。通过切换 Windows 蓝牙无线电开关断开占用后，设备恢复广播并可被扫描/连接；断开网页连接后设备会重新广播，「重连上次设备」可成功重连。
- 根因：`main/ble/stand_ble.c` 中 `BLE_UUID128_INIT` 按小端字节序传入，B5A3-F393 应写 `0x93,0xf3`，原实现误写 `0xf3,0x93`，设备实际暴露的 NUS UUID 为 `6e400001/2/3-b5a3-93f3-e0a9-e50e24dcca9e`；网页按标准 F393 查找服务失败并进入仅 GATT 降级连接，协议功能不可用、收不到设备应答。
- 修改：固件 NUS Service/Write/Notify 三个 UUID 字节序改为 `0x93,0xf3`（标准 B5A3-F393），补充中文注释与启动日志；网页新增 `UUID_LEGACY`（93F3）兼容变体，`optionalServices`、NUS 服务过滤与连接特征解析同时支持标准/旧固件 UUID，检测到旧变体时记录 SYS 日志；`PAGE_VERSION` 升至 `1.2.0`。
- 验证（旧固件）：ESP-IDF 6.0.3 `idf.py build` 成功（`build/od_ptz.bin` 549,264 字节，二进制内为标准 F393 字节序）；真实 Chrome 159 通过 Web Bluetooth 设备选择器连接 OD-PTZ（网页 1.2.0 走 93F3 兼容分支），0x86 应答 `A5 86 02 01 00 BA`（ready=1）、0x9A 后 0x85 反馈约 73 Hz、0x81 AC 目标收到 0x9B 回显 `A5 9B 0B 41 43 00 00 00 00 FE CB 06 D0 00 4E`；协议自检 29/29。
- 验证（修复后固件烧录 COM3）：`idf.py -p COM3 flash` 成功，写入 `od_ptz.bin` 549,264 字节并完成哈希校验，COM3 串口启动日志确认运行 od_ptz 固件；BLE 广播扫描到 OD-PTZ 的扫描响应携带标准 NUS UUID `6e400001-b5a3-f393-e0a9-e50e24dcca9e`。真实 Chrome 159 重新连接 OD-PTZ，页面不再出现 93F3 兼容日志（走标准 F393 路径），0x86 应答 ready=1（约 180~210 ms）、0x9A 后 0x85 反馈约 70 Hz、0x81 会话/AC 目标收到 0x9B 回显、断开后重连成功并再次收到 0x86 应答；协议自检 29/29。
- 电机操作验证（网页 T10 往返轨迹 axis0 seq=0x30，0→+500→0 cdeg / 2 s，修复后固件）：使能后网页发送 0xA0，收到 0xA1 确认（seq=0x30 durMs=2900）与 0xA7 完成（seq=0x30 axisOrMask=0x01）；0x85 反馈显示 axis0 实测峰值 474 cdeg（约 5°）、目标随轨迹跟随、queueRemainingMs 由 1765 ms 递减至 0、status=0x01 运动中，结束后回到实测 0 cdeg / target 0 cdeg / status=0x11 静止就绪，axis1 保持约 8 cdeg 未动。
- 多模式电机控制验证（网页 BLE，修复后固件，全部结束后双轴回到 0 cdeg / 0x11 静止就绪）：
  - 速度控制（0xA6 外环速度指令，需 0x81 会话保持）：offsetX=+800（速度指令 -2,000 cdps，即 20°/s）运行约 0.85 s，axis0 实测约 -17°/s；offsetX=+1600（-3,800 cdps 速度帽，38°/s）运行约 0.9 s，axis0 实测约 -30~-34°/s，两种速度斜率明显不同；回零后位置轨迹确认复位。
  - 位置控制（0xA0 Hermite 轨迹，同一 seq=0x31 三关键帧 0→+1500→0 cdeg）：0→+1500 cdeg（15°）用时 3,000 ms（平均 5°/s，实测峰值 1,485 cdeg），回程 +1500→0 用时 600 ms（平均 25°/s），收到 0xA1 durMs=4500 与 0xA7 完成，结束实测 8 cdeg。
  - 双电机联动（0xA0 单帧双轴块 seq=0x32，0→+1000→0 cdeg 与 axis1 0→+400→0 cdeg 同时 2 s）：收到两条 0xA1（首条 durMs=2900、次条 durMs=0）与两条 0xA7（axis0/axis1 时间差约 1 ms）；axis0 实测峰值 931 cdeg、axis1 实测峰值 386 cdeg，同步运动并回到 0。另测 0xA6 双轴租约（0x000A，offsetX/Y=+800 约 0.2 s）：axis0 实测 -474 cdeg、axis1 +474 cdeg 同时运动，随后以双轴 0xA0 轨迹回零。
- 大范围动作验证（网页 BLE，修复后固件，全部结束后双轴 0 cdeg / 0x11 静止就绪）：
  - axis0 正向大行程 seq=0x30（0→+8500→0 cdeg，3 s + 3 s）：实测峰值 8,402 cdeg（约 84°）、目标峰值 8,486 cdeg，0xA1 durMs=6900、0xA7 完成，结束回到 0。
  - axis1 全行程 seq=0x31（0→+600→-1200→0 cdeg，2 s/2 s/2 s）：实测 +580 / -1,177 cdeg，目标触及 +596 / -1,197 cdeg（贴近 ±包络），0xA1 durMs=6900、0xA7 完成，结束回到 0。
  - axis0 反向大行程 seq=0x32（0→-8000→0 cdeg，3 s + 3 s）：实测 -7,962 cdeg（约 -80°）、目标 -7,926 cdeg，0xA1 durMs=6900、0xA7 完成，结束回到 0。
  - 双轴大范围联动 seq=0x32 单帧双轴块：axis0 0→+8000→0（6 s，实测峰值 7,901 cdeg）与 axis1 0→-1200→+600→0（4 关键帧/6 s，实测 -1,186…+580 cdeg）同时执行；收到两条 0xA1（6900 / 0）与两条 0xA7（axis0/axis1 完成时间差约 5 ms），结束双轴回到 0。
  - 期间偶发：Chrome 断开后 Windows 绑定连接残留导致设备不广播，切换蓝牙无线电后恢复广播；另一次连接时选择器列表刷新曾误选其它设备，已断开并改为选择后校验设备名再配对。
- 遗留：Windows 绑定键 `HKLM\SYSTEM\CurrentControlSet\Services\BTHPORT\Parameters\Devices\aca704266992` 需管理员权限才能删除，残留连接占用时通过切换蓝牙无线电断开；网页断开后立刻点击「重连上次设备」曾偶发进入仅 GATT 连接（约 4 s 后自动断开），等待数秒或再次重连即恢复标准 NUS 连接。

## 2026-12-25 BLE 网页默认显示全部设备并支持非 NUS 设备降级连接（Comet change: ble-web-scan-all-devices）

- `tools/ble_debug.html`：扫描过滤默认选中「显示全部设备」（`acceptAllDevices: true`），OD-PTZ 名称 / 0xFEF5 服务 / NUS UUID 三个过滤选项保留且行为不变；`optionalServices` 在 NUS + 0xFEF5 基础上补充 `battery_service`、`device_information`、`generic_access` 常见标准服务。
- 连接未提供 NUS Service 的设备时不再报「未找到 NUS Service」并断开：新增「仅 GATT 连接」降级状态（`state.gattOnly` + `enterGattOnlyMode()`），保持 GATT 连接、连接面板显示设备名与「未订阅（无 NUS）」、列出浏览器可访问的服务清单（含 optionalServices 限制说明），协议按钮（心跳/使能/会话/A6/A0/原始帧）经 `protocolReady()` 全部禁用，「断开」「重连上次设备」可用且重连仍进入降级状态；连接 OD-PTZ（含 NUS）时行为与现状一致。
- 连接面板提示文案更新；`PAGE_VERSION` 提升为 `1.1.0`（页面自身版本，独立于固件 VERSION）。
- 补充需求（2026-12-25，用户确认）：「扫描后显示设备列表可自主选择」按「沿用浏览器自带设备选择器」方案处理——Web Bluetooth 标准 API 下选择器即设备列表（页面内枚举设备只有实验性 `requestLEScan`，连接也必须经选择器确认），不做实验性扫描列表与本地 BLE 网关；连接面板提示文案已明确「设备选择器即设备列表，可在其中自由选择任意设备连接」。
- 验证情况：Node 打桩测试（DOM + mock Web Bluetooth）26 项全部通过，覆盖默认 all 过滤、acceptAllDevices + optionalServices 参数、非 NUS 设备降级连接与断开/重连、OD-PTZ 正常连接与 0x86 心跳写入、协议自检 29/29、无蓝牙环境提示；两个内联脚本 `node --check` 通过；`git diff --check` 通过。尚未连接真实 OD-PTZ 与其它 BLE 设备做实机扫描/连接联调。

## 2026-12-24 修复无串口主机时上电自动对齐误触发 encoder_measurement_gap

- 现象：物理按键复位或网页断开（USB 串口关闭触发设备重启）后设备冷启动，自动对齐未完成，双轴处于 `fault stop=encoder_measurement_gap`（`dir=1`、`fault_stops=0`，表明故障发生在对齐阶段），重新打开网页显示 FAULT。COM11 复现：`esptool --after hard_reset` 复位且串口无主机读取，8 s 后两路均为该故障；有主机持续读取时对齐正常。
- 根因：控制台日志钩子 `prv_log_vprintf()` 以 `portMAX_DELAY` 等待与遥测共用的 `s_tx_mutex`，并通过 USB Serial/JTAG 以 20 ms 超时写日志；无主机读取时 TX 环形缓冲填满，控制台启动 HELP/PARAMS 与启动日志持锁阻塞，FOC 控制任务在打印对齐开始日志时被阻塞超过 10 ms，下一拍编码器采样间隔超过 `FOC_MAX_ENCODER_SAMPLE_GAP_US` 保护阈值，对齐期间（已使能）触发 `encoder_measurement_gap`。
- 修复：`main/debug/serial_console.c` 的 `prv_log_vprintf()` 改为非阻塞日志输出（`xSemaphoreTake(s_tx_mutex, 0)`，`usb_serial_jtag_write_bytes(..., 0)`），互斥或 USB 缓冲忙时丢弃该行日志；命令回复与遥测仍走 `prv_write_line()` 原阻塞发送路径，控制任务不再被日志/USB 输出阻塞。
- 验证情况：ESP-IDF v6.0.3 `idf.py build` 与 `idf.py -p COM11 flash` 成功；串口关闭状态下冷启动三次（烧录后首次 + 两次 `esptool --after hard_reset`），等待 8 s 后两路均 `idle/ready`、`aligned`、`dir=-1`（无故障）；网页断开/重连流程（断开触发重启、对齐期间打开串口发 `TELEM 50` 等命令）对齐完成后双轴 `idle/ready`；对齐日志、串口使能+心跳运动回归与 `STATS` 高水位正常；主机 `stand_frame_test` 与 stand 心跳仿真继续通过。

## 2026-12-24 修复 BLE 支架运控未续期 FOC 心跳导致上电对齐后运动指令 1.5 s 停机

- 根因：`main/stand/stand_motion.c` 使能轴闭环后只下发位置目标，未刷新 `foc_motor` 心跳；FOC 层 1.5 s 心跳超时保护会在 BLE 运动约 1.5 s 后将电机停回 `idle`，而 `stand_motion` 仍保留 `output_enabled=true`，导致后续 `0xA6`/`0xA0` 运动命令不再重新使能，表现为上电对齐、使能并下发运动指令后电机运行异常。
- 修复：`stand_motion_tick()` 在轴 `output_enabled` 且 FOC 处于 `RUNNING` 时每 5 ms 调用 `foc_motor_heartbeat(motor_id)` 续期（断连/会话超时保持姿态期间同样保持）；FOC 回 `IDLE` 且超过 50 ms 使能过渡宽限时清除 `output_enabled`，使后续运动命令可重新使能。`stand_axis_t` 新增 `enable_request_us` 记录使能请求时刻。
- 文档：`docs/PTZ_STAND_BLE_3AXIS.md` 补充 FOC 心跳续期与外部停机后重新使能说明。
- 验证情况：主机侧 `tools/stand_frame_test.c` 全部通过；新增主机仿真（stub `foc_motor` 模拟 1.5 s 心跳超时）验证修复前 4 s 内停机、修复后 T8/T10/A6 持续运行且无心跳超时；实机 COM11 通过临时串口注入帧验证 T2/T3/T8/T10/A6（0x86 ready=1、轨迹 1 s/2 s 执行完成、外部 `M1 STOP` 后重新使能、A6 伺服越过 1.5 s 并在会话超时后保持姿态）；临时注入代码已移除，最终固件重新编译烧录 COM11 并完成上电对齐与串口使能/运动回归。

## 2026-12-24 新增 BLE 网页调试台（Comet change: ble-debug-web-tool）

- 新增 `tools/ble_debug.html`：单文件独立中文网页（内联 CSS/JS、无外部依赖，`PAGE_VERSION = '1.0.0'` 与 `VERSION` 同步），在桌面版 Chrome / Edge 中通过 Web Bluetooth（`navigator.bluetooth`，需 HTTPS 或 localhost）调试 OD-PTZ 两轴支架 BLE NUS 二进制协议；不修改 `tools/foc_debug.html`、固件与协议文档。
- 页面结构：连接设备（默认 `namePrefix: OD-PTZ` 过滤，可选 `0xFEF5` 服务 / NUS UUID / 全部设备；获取 NUS Service `6E400001-…`、Write `…0002`、Notify `…0003` 并订阅；断开/重连与周期发送清理）、心跳与使能（`0x86` 手动/1 Hz 自动查询与 ready/延迟显示、`0x9A` 使能）、`0x85` 实时反馈（三轴实测/目标 cdeg 与 °、queueRemainingMs、statusFlags、mcuClock、上报频率、帧计数、静止就绪判据连续 20 帧）、`0x81` 会话开关与 700 ms keepalive / AC 目标（`0x9B` 回显解析）、`0xA6` 偏移流（租约位、offsetX/Y、observation 自动递增、单次与 15 Hz/2 Hz/自定义周期发送）、`0xA0` 关键帧轨迹（axis0/axis1、seq 自动递增、continuation、关键帧编辑、T8/T9/T10 预设、超过 9 帧自动分块续传、4 B 停止帧、`0xA1`/`0xA7` 应答展示）、原始 HEX 帧收发与 TX/RX 日志（时间戳/方向/HEX/解码摘要，自动滚动与清空）、离线协议自检。
- 协议核心位于 `<script id="protocol-core">`（纯函数，不依赖 DOM）：`[0xA5][cmd][len][payload][crc8]` 组包、CRC-8/MAXIM（反射 0x8C/初值 0）、增量解帧（任意分片、噪声丢弃、坏 CRC/长度滑窗重同步、pending 不超过单帧长度）、各命令组包与 `0x85/0x86/0x9B/0xA1/0xA7/0xA0` 解析、`FeedbackReadiness` 静止判据、`runSelfTest()`（29 个用例，覆盖 §4 速查表全部帧向量与解帧异常用例）。Write 发送采用串行队列，优先 Write Without Response、失败回退 Write With Response 并做最多 5 次退避重试。
- 验证情况：`node --check` 两个内联脚本通过；Node 提取 `protocol-core` 运行 `runSelfTest()` 29/29 通过；headless Chrome 加载页面点击“协议自检”显示 29/29 全部通过，mock Web Bluetooth 验证连接/心跳/使能/0x85 20 帧静止就绪/会话与 keepalive/0xA6 单次与周期发送/0xA0 T8 发送与停止帧/原始帧非法与超长提示/0x9B·0xA1·0xA7 解析/断开清理与重连均通过，缺少 `navigator.bluetooth` 时显示不支持提示并禁用连接。尚未连接真实 OD-PTZ 设备进行 BLE 实机联调；需在桌面 Chrome/Edge 通过 `python -m http.server 8000` 访问 `http://localhost:8000/tools/ble_debug.html` 验证真实扫描、MTU 与运动控制。

## 2026-12-24 两轴支架 BLE 线协议与运控实现（Comet change: two-axis-stand-firmware）

- 新增 `docs/PTZ_STAND_BLE_3AXIS.md`：从参考包整理两电机硬件（M1=pan/axis0 符号取反、M2=tilt/axis1、无 roll 忽略并上报 0）的 BLE NUS 线协议与运控实现规范，覆盖 GATT UUID、帧格式与 CRC-8/MAXIM、`0x86/0x9A/0x81/0xA6/0xA0/0xA1/0xA7/0x85` 全部命令、伺服与轨迹参数、断连/超时保持策略及非目标。
- 新增 `main/stand/stand_frame.h/.c`：零依赖纯协议编解码（组包/增量解帧/各命令解析与组包，接口按 ≤3 入参规范使用结构体）。
- 新增 `main/stand/stand_motion.h/.c`：轴映射（axis0=-pan、axis1=+tilt、axis2 忽略）、A6 100 Hz 位置积分外环（死区 700 cdeg、增益 2.5 cdps/cdeg、速度帽 3800 cdps；速度指令 `v = axis_sign × 2.5 × off`，即 offX>0 驱动 axis0 负向、offY>0 增大 axis1 正向/抬头）、A0 Hermite 关键帧轨迹（切线饱和 ±6000 cdps、续传排队、0xA1/0xA7）、1 s 会话看门狗（清会话与陈目标并保持姿态）、断连保持位置闭环并钉住当前实测目标、0x85 反馈组装（roll=0、mcuClock 341 ticks/ms）。
- 新增 `docs/PTZ_STAND_BLE_NRF_CONNECT_TEST.md`：iPhone 13 Pro + nRF Connect 连接与测试指南（扫描/连接/订阅 Notify/HEX 写入/日志导出、T1–T12 测试用例与全部测试帧及预期应答、记录表、本轮构建烧录记录、排查表）。
- 新增 `main/ble/stand_ble.h/.c`：NimBLE NUS 服务（Write/Notify）、扩展广播实例 0（legacy PDU，flags+0xFEF5+名称 `OD-PTZ`，扫描响应携带 NUS UUID）、`nvs_flash_init()`、连接后请求 15~30 ms 连接参数、RX 环形缓冲、独立 `stand` 任务（5 ms 节拍、66 Hz 反馈、事件通知失败延迟重发）、栈高水位周期日志。
- `main/app_main.c` 与 `main/CMakeLists.txt`：初始化并启动 stand 运控与 BLE 通道，注册新源文件、include 目录与依赖 `bt`、`nvs_flash`。
- `main/foc/foc_motor.c`：`prv_apply_live_target()` 在线目标刷新日志由 INFO 降为 DEBUG，避免 100 Hz 刷新造成日志洪泛；控制逻辑不变。
- 新增 `tools/stand_frame_test.c`：参考包全部抓包向量对拍（CRC、心跳、会话开关、A6 五种租约、AC/9B、A0 单轴/两轴/停止/确认/完成、0x85 布局、任意分片/损坏/敌对噪声解码）。
- 验证情况：主机侧 `stand_frame_test` 全部通过；`idf.py build` 通过（`od_ptz.bin` 0x86060 字节），`idf.py -p COM11 flash` 哈希校验通过；COM11 上电日志显示 `stand ble started, device name OD-PTZ`、`ble synced, notify handle=18`、`NimBLE: GAP procedure initiated: extended advertise; instance=0`，无 NVS/广播报错；`STATS` 两个周期均为 `foc_hwm=2592 console_hwm=2124 heap=8610571 heap_min=8574204`，`stand task stack hwm=1428 bytes`。修复记录：GATT 服务注册（ble_svc_gap_init/ble_svc_gatt_init/count_cfg/add_svcs/device_name）已从 sync 回调移到 `nimble_port_freertos_init()` 之前，解决 nRF Connect 只能看到 Generic Access/Generic Attribute 的问题；sync 回调只做广播并打印 notify 句柄。遗留：COM11 当前两路电机均为 `fault stop=encoder_measurement_gap`（既有设备状态），`0x86 ready=0`，A6/A0 实际动作与 iPhone nRF Connect 联调按 `docs/PTZ_STAND_BLE_NRF_CONNECT_TEST.md` 在电机就绪后执行。

## 2026-12-24 新增统一版本号管理与固件版本输出获取

- 新增根目录 `VERSION`（`1.0.0`）作为固件版本号唯一来源；`CMakeLists.txt` 配置阶段读取并校验语义化版本 `MAJOR.MINOR.PATCH`，设为 `PROJECT_VER` 并监听文件变化，同时用 `git rev-parse --short HEAD` 获取短提交号（不可用时 `unknown`）；`main/CMakeLists.txt` 注册 `firmware_version.c` 并注入版本编译宏。
- 新增 `main/firmware_version.h/.c`：`firmware_version_get()` 返回固件标识 `od_ptz-dual-foc-<VERSION>`、语义化版本、ISO 编译日期（由 `__DATE__` 转换）、编译时间（`__TIME__`）与短提交号。
- `main/foc_config.h` 移除硬编码 `FOC_FIRMWARE_VERSION`；`main/app_main.c` 上电启动日志输出固件版本、构建日期时间与短提交号；`main/debug/serial_console.c` 的 `VER` 返回 `OK VER fw=... prot=... build=... commit=...`，保留原 `fw=`/`prot=` 字段与顺序。
- `tools/foc_debug.html` 新增 `PAGE_VERSION = '1.0.0'` 与工具栏 `网页版本` 显示；`handleVerLine()` 继续显示固件版本并在其后展示构建时间与短提交号。
- `doc/FOC_DEBUG_GUIDE.md` 同步版本号管理、启动日志版本行、`VER` 扩展字段与网页版本显示说明。
- 验证情况：静态检查、`node --check`、DOM id 唯一性与 `git diff --check` 通过；尚未执行固件编译、烧录与实机验证。

## 2026-12-24 修复调试网页日志自动滚动强制回落

- `tools/foc_debug.html`：`state` 新增 `logFollow` 标志（默认 true）与 `LOG_FOLLOW_TOLERANCE_PX = 24`；新增 `updateLogFollow()` 在 `logBox` 的 `scroll` 事件中按 `scrollHeight - scrollTop - clientHeight <= 24` 更新是否跟随底部；`logLine()` 仅在 `state.logFollow` 为 true 时设置 `scrollTop = scrollHeight`，用户上滑查看历史后新日志继续追加但不再强制回落；用户滚回底部附近、点击「清空日志」或重新连接时恢复自动跟随。
- `doc/FOC_DEBUG_GUIDE.md`：补充日志自动跟随/上滑暂停/回底恢复说明。
- 验证情况：`git diff --check`、内联脚本 `node --check`、DOM 检查与 headless Chrome 加载通过；尚未在真实浏览器中手动验证拖动滚动行为。

## 2026-12-24 调试网页串口日志按等级着色

- `tools/foc_debug.html`：新增 `classifyLogLine()` 解析 `E/W/I/D/V (...)` 固件文本日志前缀并映射为 `level-error`/`level-warn`/`level-info`/`level-debug`/`level-verbose`；`OK ...` 使用 `ok` 成功色，`ERR ...` 使用 `err` 红色，`> ...` 发送命令使用 `tx` 蓝色，普通/TELE 行保持次级色；浅色/深色主题分别定义 `--log-error`/`--log-warn`/`--log-info`/`--log-debug`/`--log-verbose`/`--log-ok` 颜色变量；`logLine()` 仅根据文本设置展示 class，日志原文、导出内容、自动滚动与清空/显示 TELE 行为均不变。
- `doc/FOC_DEBUG_GUIDE.md`：在排查说明中补充日志等级颜色对照。
- 验证情况：`git diff --check`、内联脚本 `node --check`、DOM id 唯一性检查与 headless Chrome 加载通过；尚未在浏览器实机观察颜色效果。

## 2026-12-24 调试网页日志栏移至右侧固定窗口

- `tools/foc_debug.html`：页面改为左右两栏布局（`.layout` 主调试区 + 右侧 360px 日志栏）；右侧 `#logDock` 使用 `position: sticky; top: 16px; height: calc(100vh - 32px)` 在滚动主内容时保持可见，`#logBox` 填充日志栏剩余高度并内部滚动；遥测频率、清空日志、显示 TELE、导出日志工具条随日志栏移到右侧；窗口宽度 < 1100px 时回退单列，日志栏排在主内容下方且日志框高度恢复 200px；未改动命令协议、遥测解析、PTZ 面板、双轴控制与曲线逻辑，原有 DOM id 保持不变。
- `doc/FOC_DEBUG_GUIDE.md`：在准备工作说明中补充宽屏右侧固定日志栏与窄屏单列回退。
- 验证情况：`git diff --check`、内联脚本 `node --check`、DOM id 唯一性与脚本引用检查通过；尚未在浏览器实机联调。需确认宽屏右侧日志栏固定与独立滚动、窄屏回退单列显示正常。

## 2026-12-24 网页端改造为 PTZ 双轴同屏调试

- `tools/foc_debug.html`：移除“当前电机”选择器；M1（水平 pan）与 M2（俯仰 tilt）的遥测磁贴、运动控制（模式/目标/圆盘/角度滑块/预设/使能/停止/对齐/GET）与参数调试（速度环 PID、位置环 PID、限幅、加速度、斜坡、LPF、电机参数）左右并排同时展示，`TELE id=1/id=2` 独立更新；新增顶部 PTZ 协调面板（pan/tilt 目标与角度换算、可选速度/加速度、`PTZ MOVE/VEL/STOP/HEARTBEAT/GET`、取当前角度、状态/时长/k_pan/k_tilt/两轴角度与误差显示）；速度/位置曲线改为双轴同图（M1 蓝、M2 橙，实测实线、目标虚线、轨迹点线，双轴 tooltip/数据表/统计）；连接自动发送 `TELEM 50`、`STATS`、`VER`、`PTZ GET`、`M1 GET`、`M2 GET`；心跳覆盖 PTZ 与双轴独立运行，每 0.8 s 轮询 `PTZ GET`；保留断连清理、超时重试、防抖、日志与主题。
- `doc/FOC_DEBUG_GUIDE.md`：更新准备工作、双轴同屏布局、PTZ 面板、独立轴使能流程与心跳说明。
- 验证情况：内联脚本 `node --check` 通过、`git diff --check` 通过、DOM id 无重复且脚本引用 id 均存在；尚未连接设备实机验证。需确认 M1/M2 遥测同时刷新、PTZ 面板各命令与状态显示、双轴同图曲线以及 `PTZ MOVE` 后双轴同时运动。

## 2026-12-24 PTZ 运动固件编译修复

- `main/ptz/ptz_motion.c`：`ptz_motion_move_axis()` 将 `axis >= PTZ_AXIS_COUNT`（`ptz_axis_t` 与匿名枚举比较）改为分别校验 `PTZ_AXIS_PAN`/`PTZ_AXIS_TILT`，消除 `-Werror=enum-compare`，参数校验语义不变。
- 验证情况：使用 ESP-IDF v6.0.3 在项目根目录执行 `idf.py build` 成功（应用镜像 `build/od_ptz.bin` 大小 `0x3ca60` 字节，分区剩余 94%）；`git diff --check` 通过；未烧录、未实机验证。

## 2026-12-24 PTZ 双无刷电机运动固件实现

- `main/foc/foc_motion.h/.c`：`foc_motion_command_t` 新增 `time_scale`（0.01~1.0，默认 1.0），位置模式按 `dt * time_scale` 推进轨迹、速度模式保持实际 `dt`；新增纯函数 `foc_motion_estimate_duration()` 按梯形/三角形曲线估算单轴最短运动时间。
- `main/foc/foc_motor.h/.c`：新增 `foc_motor_set_position_time_scale()` 及运行时 `position_time_scale` 字段；通过命令槽在模式配置后、使能前生效；停止、故障、对齐、模式配置、在线目标更新时复位为 1.0，使能时保留。
- 新增 `main/ptz/ptz_motion.h/.c`：轴映射 M1=pan、M2=tilt；状态 IDLE/MOVING/HOLDING/FAULT；实现 `ptz_motion_init/move_to/set_velocity/move_axis/get_state/get_status/is_coordinating/tick/stop`。协调运动按 `T_i`、`T_common=max(T_pan,T_tilt)`、`k_i=T_i/T_common` 下发两轴位置模式、时间缩放与使能；启动失败回滚停止两路；tick 检测任一路异常即停止另一路并置 FAULT，两轴轨迹到位后置 HOLDING；不新增任务/队列/动态内存。
- `main/CMakeLists.txt` 注册 `ptz/ptz_motion.c` 与 `ptz` include 目录；`main/app_main.c` 在两路电机初始化后调用 `ptz_motion_init()`。
- `main/debug/serial_console.c`：新增全局 `PTZ MOVE/VEL/GET/HEARTBEAT/STOP` 命令解析与应答，HELP 补充 PTZ 命令；所有 PTZ 命令刷新两路心跳；主循环调用 `ptz_motion_tick()`；PTZ 非 IDLE 时 `M1/M2` 仅允许 `GET`/`HEARTBEAT`/`STOP`（`STOP` 同时停两路并清除 PTZ 状态），其余命令返回 `ERR PTZ motion active, use PTZ STOP first`。
- `doc/FOC_DEBUG_GUIDE.md`：新增第 8 节 PTZ 双轴协调运动命令、前置条件、故障联动与验证建议，补充心跳说明。
- 验证情况：静态检查、Python 轨迹模型验证与 ESP-IDF v6.0.3 `idf.py build` 编译均通过；尚未烧录和实机验证。需确认上电后 PTZ 初始化日志、`PTZ GET` 状态、两轴不同距离下 `PTZ MOVE` 同时启动/到达、单轴故障联动停止、`M1/M2 STOP` 与 `PTZ STOP` 行为，并观察 `STATS` 连续两个周期的栈高水位与堆统计。

## 2026-12-24 PTZ 双无刷电机运动控制方案设计（仅设计文档）

- 新增 `doc/PTZ_DUAL_MOTOR_MOTION_DESIGN.md`：基于当前双路 FOC（M1=pan、M2=tilt）现状，借鉴 SimpleFOC 的分层/对齐/传感器/PID/轨迹/限幅思想，给出 PTZ 双电机运动控制实现方案。
- 方案覆盖：独立速度闭环、独立位置闭环、双轴协调位置运动；建议新增 `main/ptz/ptz_motion.h/.c` 运动编排层，对 `foc_motion`/`foc_motor` 仅做位置轨迹时间缩放的最小扩展；给出每轴最短时间、公共总时长、时间缩放系数的同步算法及同步/限幅/故障判据。
- 方案还包含：串口 `PTZ MOVE/VEL/GET/HEARTBEAT/STOP` 命令扩展建议、调试网页扩展建议、分阶段实施步骤、主机仿真/台架/实机验证项、风险与待标定项、非目标。
- 验证情况：本次为纯文档设计，未修改 `main/`、`tools/` 等实现文件，未编译/烧录/实机验证；后续实现阶段需先确认 M2 可正常对齐闭环，再按方案第 8 节验证。

## 2026-12-24 新增第二路 FOC 无刷电机（M2）

- `main/foc_config.h`：`FOC_MOTOR_COUNT` 由 1 改为 2，文件注释改为双路描述；`FOC_FIRMWARE_VERSION` 更新为 `od_ptz-dual-foc-1.0`。
- `main/foc_config.c`：`g_foc_motor_hw_configs` 新增电机 2 配置（下标 1）：`in1/phase_u=GPIO13`、`in2/phase_v=GPIO12`、`in3/phase_w=GPIO11`、`en=GPIO10`、`SDA=GPIO3`、`SCL=GPIO8`、`mcpwm_group_id=1`、`i2c_port=1`、`encoder_address=0x36`；电机 1 配置保持不变。
- `main/app_main.c`：启动日志与注释更新为双电机表述；初始化循环沿用 `FOC_MOTOR_COUNT` 逐路初始化，单路初始化/探测失败只记录日志，不影响另一路。
- `main/debug/serial_console.c`：`HELP` 改为 `OK HELP (M1/M2)` 格式，非法前缀提示改为 `ERR motor prefix M1/M2 required, type HELP`，相关注释同步；`M1`/`M2` 解析与 `TELE id=1/id=2` 遥测循环沿用 `FOC_MOTOR_COUNT` 通用逻辑。
- `main/foc/foc_motor.c/.h`：仅更新多路描述注释，控制算法、保护与接口不变；两路各自独立实例、编码器、PWM、PID 与遥测，共用 1 kHz 控制任务。
- `tools/foc_debug.html`：电机选择器增加“电机 2”；`samplesByMotor` 初始化 `1` 与 `2` 两路缓存；`deriveOkMatch()` 对任意 `M<n>` 前缀通用；`GET` 参数应答按 `M<n>` 正则匹配并只回填当前选中电机；新增 `requestStopAll()`，点击 `STOP ALL` 同时向 `M1` 与 `M2` 发送 `STOP`。
- `doc/FOC_DEBUG_GUIDE.md`：补充双电机接线、电机选择器、`M1/M2` 命令说明、双路遥测与 `STOP ALL` 行为。
- 验证情况：`git diff --check` 与调试网页内联脚本 JavaScript 语法检查通过；尚未编译、烧录和实机验证。需确认上电后两路分别打印初始化/对齐日志、`TELE` 输出 `id=1` 与 `id=2`、`M2 GET`/`M2 ALIGN`/`M2 MODE ...` 可独立控制电机 2、网页切换电机与 `STOP ALL` 正常，并核对 `STATS` 两个周期的栈高水位与堆统计。

## 2026-12-23 位置闭环停机目标同步与角度滑块

- 修复位置闭环停机目标不同步：网页新增 `scheduleStoppedTargetSync()`，停机且就绪时目标输入框、滑块、圆形位置盘、目标 ± 按钮修改后约 120 ms 防抖发送 `M1 MODE POSITION <rad>` / `M1 MODE VELOCITY <rpm>`；目标回显增加“存在待确认 MODE”保护，避免遥测覆盖编辑值。
- `tools/foc_debug.html` 位置模式新增“位置角度”滑块（-360°~+360°，0.1° 步进，0°为中点）与 `0°`、`360°` 快捷按钮：`applyAbsolutePositionDeg()` 按绝对目标换算（0°=0 rad，±360°=±2π rad 完整一圈），不再使用最近等效折叠；运行中立即/节流下发 `TARGET`，停机时防抖下发 `MODE`；圆盘继续按当前轴角最近等效换算。滑块下方新增刻度与可点击的居中 `0°` 标记（`btnPosZeroMark`），点击可快捷回位到 0° 目标。
- `doc/FOC_DEBUG_GUIDE.md` 同步位置角度滑块与停机目标自动同步说明。
- 验证情况：`git diff --check` 与网页 JS 语法检查通过；尚未连接设备验证。需确认停机拖动圆盘/角度滑块/输入框后设备 `tgt` 同步变化、无 0.8 s 回弹、使能后按新目标运行。

## 2026-12-23 调试网页速度限幅与设备端对齐

- `main/debug/serial_console.c`：`SERIAL_CONSOLE_FORMAT_BUFFER_BYTES` 256→320；`TELE` 追加 `vlim`（当前速度限幅 RPM）；旧字段顺序不变。
- `tools/foc_debug.html`：
  - 新增设备状态缓存（速度限幅、供电电压）与 `deviceVelocityLimit()`、`applyDeviceLimitsToUi()`、`clampTargetToDeviceLimit()`；
  - 连接 `GET` 回填与 `TELE vlim` 持续同步速度限幅，`LIMIT` 成功应答后立即更新；
  - 速度模式下目标输入/滑块范围改为 `±当前速度限幅`，输入、预设、实时下发与圆盘/按钮路径发送前自动夹紧并提示；
  - 电压限幅输入上限与校验范围跟随供电电压，修改 `MOTOR` 成功后同步；
  - 停机且 800 ms 内未编辑目标时，按遥测 `tgt` 回显设备生效目标；记录目标编辑时间避免覆盖输入；
  - 修复此前仅以 `TELE sp=1` 判断就绪导致旧固件下运动控制栏全部禁用的兼容问题（缺少 `sp` 时以 `fb=1 && foc=1` 推断，已在上一条网页改动中修改）。

## 2026-12-23 调试网页对齐参考上位机交互与安全闭环

- 按参考 `02_Host/index.html` 对比结果补齐 P0~P2：
  - 固件 `main/foc_config.h` 新增 `FOC_FIRMWARE_VERSION`；`main/debug/serial_console.c` 新增全局 `VER` 命令返回 `OK VER fw=... prot=0|1`，`TELE` 追加 `sp`（传感器就绪）、`cnt`（有效采样计数）、`dir`（解析方向）字段。
  - `tools/foc_debug.html` 增加遥测 550 ms 超时作废、读循环结束/异常/USB disconnect 断连清理、待确认命令表与 350 ms 超时自动重试（最多 2 次）、串口写入串行化、连接后自动 `TELEM 50/STATS/VER/M1 GET`。
  - 心跳改为仅“运行中 + FOC/反馈/传感器/磁状态就绪 + 遥测新鲜”时每 250 ms 发送。
  - 使能/停机增加 pending 显示与 1.8 s 超时恢复；未就绪、模式未生效或已运行时禁用使能；运行中模式下拉框禁用并显示模式状态；反馈无效时禁用运动/PID/限幅输入并提示，停止按钮保留可点。
  - 新增 0–360° 圆形位置目标盘（指针/触摸拖动、方向键 ±1°、Shift ±10°、Home/End、拖动 60 ms 节流、松手补发最终值），按当前实测轴角最近等效换算为绝对多圈 rad 目标。
  - PID、LPF、斜坡约 100 ms 防抖自动下发；限幅/加速度约 55 ms 防抖自动下发；增加输入范围校验与运行中滑条实时目标节流。
  - 页面显示固件版本、保护状态、传感器/采样计数/读失败/保护停机/采样年龄/跟踪误差/解析方向及控制角角度 ° 卡片。
- 静态检查：`git diff --check` 与网页 JS 语法检查通过；尚未编译与实机验证。需验证连接自动同步、断连/遥测超时、心跳门控、命令重试、圆盘拖动与最近等效目标、防抖调参及全部诊断字段。

## 2026-12-22 速度与加速度统一为 RPM 单位并放开到 3000 RPM

- 用户确认：对外协议、参数与网页中的速度统一使用 RPM，加速度统一使用 RPM/s；位置角度保持 rad；内部 FOC/PID/轨迹保持 rad/s、rad/s²，仅在边界换算（`FOC_RPM_TO_RAD_S`、`FOC_RAD_S_TO_RPM`）。
- `main/foc_config.h`：默认速度限幅改为 `FOC_DEFAULT_VELOCITY_LIMIT_RPM=382`（约等于 40 rad/s），默认加速度改为 `FOC_DEFAULT_ACCELERATION_RPM_S=60`，新增 RPM 换算宏。
- `main/foc/foc_motor.h/.c`：`foc_params_t` 字段改为 `velocity_limit_rpm`、`acceleration_rpm_s`；遥测速度改为 `velocity_rpm`；`foc_motor_set_limits()` 速度范围 1~3000 RPM，`foc_motor_set_acceleration()` 范围 1~30000 RPM/s；速度目标、限幅、加速度在轨迹规划入口换算为内部单位；位置环输出限幅与超速门限由 RPM 换算后计算；200 RPM 高增益切换改按 RPM 判断；遥测 `vel` 输出 RPM。
- `main/debug/serial_console.c`：`MODE VELOCITY`、`TARGET`（速度模式）、`LIMIT` 速度项、`ACCEL`、`GET` 与 `TELE vel/tgt` 统一使用 RPM/RPM/s，位置模式目标与角度保持 rad。
- `tools/foc_debug.html`：速度限幅默认 382、上限 3000 RPM；加速度默认 60 RPM/s；速度目标/滑块/预设/曲线/数据表/统计全部改为 RPM；位置曲线保持 rad。
- `doc/FOC_DEBUG_GUIDE.md`：同步命令单位、默认值与超速说明。
- 验证情况：`git diff --check` 与网页 JS 语法检查通过；尚未编译与实机验证。需确认 `M1 MODE VELOCITY 10`、`M1 LIMIT 5 382`、`M1 ACCEL 60`、`M1 GET`、`TELE vel` 及网页速度显示均为 RPM。

## 2026-12-22 移植参考双云台安全版功能（文本协议扩展）

- 用户确认：保留文本协议并扩展、完全对齐参考安全版、电压限幅放开到供电电压且默认 5 V、不移植 WiFi SoftAP 与 BOOTLOADER。
- 新增 `main/foc/foc_motion.h/.c`：移植 `AxisMotion/stepMotion` 位置速度/加速度限幅轨迹与速度加速度斜坡，已注册到 `main/CMakeLists.txt`。
- `main/foc/foc_pid.h/.c`：新增输出斜坡 `output_ramp`、`foc_pid_set_output_ramp()`，`foc_pid_update()` 限制每周期输出变化，`foc_pid_reset()` 同步清零输出历史。
- `main/foc_config.h`：默认电压限幅 5.0 V，新增 `FOC_DEFAULT_ACCELERATION_RAD_S2`（60 RPM/s）、`FOC_DEFAULT_VELOCITY_RAMP_V_S`（1000 V/s）与 `FOC_MOTION_PROTECTIONS` 开关；移除对齐后自动运行宏。
- `main/foc/foc_motor.h/.c`：
  - 参数增加加速度与电压斜坡；遥测增加 `foc_ok/feedback_valid/aligned/sensor_present/magnet_status/sensor_direction/sample_count/read_failures/last_sample_age_ms/fault_stops/tracking_error_rad/trajectory_rad/stop_reason`。
  - 对齐完成后保持 `IDLE`，必须 `foc_motor_set_enabled(true)` 经 preflight（对齐、50 ms 反馈、磁状态）后使能；`MODE` 在运行中只允许同模式更新目标，切模式需先停止。
  - 自适应速度估计改为 32 样本历史、2 ms/8 计数/20 ms 窗口；保留 int64 机械计数、双精度控制角、LPF 与独立保护滤波。
  - 新增保护：心跳 1500 ms、反馈 50 ms、磁状态 20/100 ms 轮询与 MD/非法位、角度跳变 12000 RPM、位置扰动 200°、超速保留、非有限/编码器异常分类；心跳/磁状态/扰动/超速保留对齐，采样间隔/I2C/角度跳变/对齐失败清除对齐。
  - 电压限幅上限由供电一半改为供电电压；速度超过 200 RPM 时速度环 P/I 按 2/3、8/15 缩放；在线改 PID/限幅/斜坡时复位速度环积分与斜坡历史。
- `main/debug/serial_console.c`：新增 `M1 ENABLE/DISABLE/HEARTBEAT/ACCEL/RAMP`，`M1 GET` 增加 `accel/ramp`，`TELE` 末尾追加 `fb/foc/mag/err/fault/age/trj/terr/prot/stop` 字段；所有 `M1` 命令刷新心跳。
- `tools/foc_debug.html`：新增使能/关闭输出、500 ms 自动心跳、加速度/电压斜坡控件、电压上限 12 V 默认 5 V、保护状态条、磁状态/反馈/停止原因卡片，位置图增加轨迹点线；`GET` 回填 accel/ramp。
- `doc/FOC_DEBUG_GUIDE.md`：更新使能/心跳流程、命令、默认值和保护说明。
- 资源估算：静态 RAM 增量约 0.8 KB（速度历史 512 B + 轨迹/保护/遥测字段），不新增任务、队列或堆分配；I2C 增加每 20 ms 一次磁状态读取。
- 验证情况：`git diff --check`、网页脚本 JS 语法检查通过；尚未编译、烧录和实机验证。需验证对齐后保持停止、`ENABLE`/心跳超时、速度/位置轨迹、磁状态与保护分类、`TELE` 新字段及 `STATS` 连续两个周期的栈高水位/堆统计。

## 2026-12-22 单电机化改造（保留 M1 通道，清理诊断功能）

- 用户确认现在只需要一台电机，保留原 M1 硬件通道并只保留单电机核心功能。`main/foc_config.h/.c` 将 `FOC_MOTOR_COUNT` 改为 1，配置表仅保留 PWM GPIO16/15/7、EN GPIO6、AS5600 SDA GPIO5 / SCL GPIO4、MCPWM group 0、I2C0 一项，删除 `FOC_M2_ENCODER_I2C_SPEED_HZ`；`main/app_main.c` 更新启动日志为 `single motor`。
- 删除 M2 专用开环诊断：`FOC_STATE_OPEN_LOOP`、`prv_start_open_loop()`、`prv_open_loop_tick()`、`foc_motor_request_open_loop()` 及相关命令槽、运行态字段和分支；删除 AS5600 低频寄存器诊断与原始角度观察接口：`as5600_read_diagnostics()`、`foc_encoder_align_stats_t`、`foc_motor_read_encoder_diagnostics()`、`foc_motor_read_encoder_raw()` 及其统计同步逻辑；`prv_init_hardware()` 统一使用 `FOC_ENCODER_I2C_SPEED_HZ`。
- 删除 PWM GPIO 回读诊断：`main/drivers/foc_pwm_driver.c/.h` 移除 `prv_enable_readback()`、`foc_pwm_driver_sample_outputs()`、`foc_pwm_gpio_sample_t` 与采样常量；`main/debug/serial_console.c` 移除 `OPENLOOP` 命令、`state=openloop`、`prv_log_m2_encoder_diagnostics()`、`prv_log_m2_open_loop_feedback()`、`prv_log_pwm_readback()` 及主循环调用，帮助与错误提示改为仅 `M1` 前缀。
- 保留近期已验证的核心修复：int64 原始计数累计与双精度角度、实际超速保护与编码器采样间隔保护、先关闭 EN 再输出零矢量、对齐状态机与自动闭环。
- 同步更新 `tools/foc_debug.html`（删除电机 2 选项、全部停止只发 `M1 STOP`）与 `doc/FOC_DEBUG_GUIDE.md`（单电机前缀与接线说明）。
- 预期影响：仅初始化并控制一路电机，`M2 ...` 与 `OPENLOOP` 命令返回错误，不再输出 GPIO 回读、`M2 ENC`、`M2 OPEN` 诊断日志；常驻 RAM 与栈占用下降，未新增任务、队列或堆分配。
- 验证情况：源代码静态检查与 `git diff --check` 通过；尚未编译、烧录和实机验证，需用户编译后确认电机 1 对齐、速度/位置闭环、超速保护及 `M1 GET`、`STATS`、`HELP` 正常且遥测只输出 `id=1`。

## 2026-12-22 COM9 / COM11 电机 2 现场排查

- 接入时电机 2 为 `fault / en=0`。未捕获进入故障时的日志，故障起因待查。`M2 GET` 返回 7 对极、配置电源 12 V、对齐和限幅均为 3 V，无法据此判断实际供电。
- 电机 1 最初有转速，随后在相隔约 20 秒的采样中均为 `run / tgt=5 / vel=0 / uq=3`，角度固定在 440.4070 rad。为避免持续满输出，已发 `M1 STOP` 并确认关断。
- `prv_control_tick()` 在故障状态跳过编码器读取。已发 `M2 STOP` 恢复空闲采样，两路均为 `idle / en=0`。10:16:35 开始的 30 秒内，电机 2 的 1500 帧角度均为 0.0000 rad，未出现连续 I2C 读取失败故障。静止采样无法判断编码器能否跟随轴转动。
- 用户确认电机 2 现场接线为 PWM 13/12/11、EN 10、编码器 SDA 3/SCL 8，与 `main/foc_config.c` 和本机 `build/od_ptz.elf` 一致。下方其他引脚组合仅为历史记录。未复位、编译或烧录，未独立核对板上固件版本。
- 10:18:46 单独执行一次 `M2 ALIGN`。电机 2 的 150 帧对齐遥测均为 `en=1 / ud=3.0000 / ang=0.0000`。电机 1 始终关闭，角度波动仅 0.0015 rad。约 3 秒后 `prv_finish_alignment()` 报 `sweep delta=0.0000 expected_abs>=0.2244`，随后 `prv_enter_fault()` 关闭驱动，未进入速度闭环。已发 `M2 STOP`，两路回到 `idle / en=0`。日志为本机临时目录下的 `od_ptz_COM9_M2_20261222_101846.log`，关键行 54–57、357–366。
- 停机后首次只读监听 65 秒，电机 2 的 3250 帧角度在 -0.0015 至 0.0000 rad 之间，约一个编码器计数。该窗口未确认有人转轴。
- 10:21:34 用户手转电机 2，COM9 只读采样。电机 2 多圈角度先达到 40.7208 rad，再降至 -13.0374 rad，随后回到约 16.465 rad。电机 1 仅在 440.3856 和 440.3871 rad 之间波动。见临时日志 `od_ptz_COM9_M2_20261222_102134.log` 第 4184、4776 行。
- 用户确认 M2 硬件连接无异常。关闭驱动时手转电机 2 能获得对应通道的双向角度反馈。两路共用对齐算法，分别使用 MCPWM 组 0 和组 1。此次失败发生在进入速度闭环之前。
- 静态复核：`prv_enable_zero_vector()` 设置软件使能标志，`prv_align_tick()` 未检查占空比写入返回值即记录对齐电压。此次日志未见底层写入报错，`en` 和 `ud` 不能验证引脚输出。对齐时未检测到运动的根因待查，尚不能归因于硬件或固件。
- 用户补充 PWM 交叉实验结果：原 M1 电机在 MCPWM group 1 仍有对齐反应，原 M2 电机在 group 0 仍无对齐反应。恢复原分组后 M2 仍无反应。故障现象跟随原 M2 的控制与驱动路径，两个 MCPWM group 均曾使原 M1 电机产生对齐动作。此结果来自用户现场观察，未抓取交叉实验的串口日志；尚需区分原 M2 的 PWM 引脚输出、EN、驱动输出及电机本体。当前源码保持 M1 group 0、M2 group 1。

### M2 GPIO 波形回读诊断（已编译烧录并实测）

- `main/drivers/foc_pwm_driver.c/.h`：`prv_enable_m2_readback()` 在 M2 初始化结束前开启 PWM 13/12/11 和 EN 10 的 GPIO 输入通路，保留原 MCPWM 输出矩阵配置；`foc_pwm_driver_sample_m2_outputs()` 同时读取 GPIO 输入寄存器，在约 2 ms 内统计实际数字电平、占空比与上升沿频率。丢弃大于 5 us 的采样间隔，有效时长不足 1000 us 时标记为无效，仍可查看窗口末尾 EN 电平。
- `main/debug/serial_console.c`：`prv_log_m2_pwm_readback()` 在对齐开始、每 100 ms 和退出时输出回读日志，附采样质量数据及 EN 末值；`prv_console_task()` 调用诊断。在低优先级控制台任务采样，不在 FOC 控制任务忙等；不改分组、引脚、对齐电压、控制算法或遥测协议。
- 资源核查：不新增任务、队列和堆分配，额外采样结构 40 字节，两个遥测快照约 72 字节，驱动采样数组 60 字节，其他局部变量及格式化参数约百字节。GPIO 输入使能不申请动态资源，部分初始化失败走现有驱动释放路径，停止和故障仍关闭 EN。
- 验证：按用户当前授权执行 ESP-IDF 6.0.3 编译及 COM11 烧录，均成功，固件 0x38aa0 字节，烧录哈希校验通过。两次相隔 5 秒以上的 `STATS` 均为 `foc_hwm=2752 console_hwm=2428 heap=8751739 heap_min=8715376`。静态检查及 `git diff --check` 通过。
- COM11 上电对齐与单独 `M2 ALIGN` 均失败。单独对齐的 30 个有效 GPIO 回读窗口中，GPIO13 占空比为 27.8%～71.7%、GPIO12 为 27.6%～72.0%、GPIO11 为 27.7%～71.8%；三路频率估算中位数分别为 19.22、19.57、19.21 kHz，采样间隙造成估算误差。正反扫场期间高低占空比在三相之间交替变化。GPIO10 在全部对齐窗口均为高，故障后回读为低且三相回到约 50%。146 帧 M2 对齐遥测角度和速度均为 0，`sweep delta=0.0000`。日志 `od_ptz_COM11_pwm_20261222_105717.log`。
- COM11 进一步用同样 3 V 参数独立执行 `M1 ALIGN`，实测 `sweep_delta=-0.8820` 并进入 5 rad/s 速度闭环，运行 58 帧转速 4.4752～6.1243 rad/s，同期 M2 始终关闭且无角度变化。日志 `od_ptz_COM11_M1_control_20261222_105756.log`。已停止两台电机并确认 `idle/en=0`。
- 结论：已经直接验证 COM11 上 M2 的 MCU PWM 扫场输出及使能电平，M1 对照通过；M2 未检测到对齐运动的问题仍未修复。当前需要现场测量 M2 驱动器输入端、实际供电及电机三相功率输出，或交叉连接电机与编码器总成区分驱动通道和电机本体。GPIO 数字回读不能替代功率输出测量；不应绕过对齐失败保护。
- 用户后续确认 M2 驱动板三相输出已实测正常，暂按该现场结论继续软件排查。用 COM11 单独对齐的 30 组实际 PWM 占空比，按固件配置的 12 V 供电反算去除共模后的 α/β 电压矢量，幅值为 2.952～3.098 V，正反扫场与配置时间曲线一致，采样点最大电角度偏差约 1.12°。该幅值由占空比和配置供电计算，不是功率端电压实测。当前对齐状态机、SVPWM 计算及命令时序均与预期相符。
- 软件复核：`prv_update_measurement()` 读取 AS5600 0x0C/0x0D 原始 12 位角度，累加相邻采样的机械角度差，未完成对齐时遥测直接使用该累计角。50 Hz 遥测为累计角，不能直接证明每一笔原始 I2C 读数。COM11 启动时 M2 `status=0x33 md=1 ml=1 mh=0`，因此安排以下原始反馈与 I2C 速率对照实验。

### AS5600 原始反馈及 I2C 速率对照（COM11）

- 用户确认两台电机型号和极对数一致，授权增加诊断并自行编译烧录。
- `main/drivers/as5600.c/.h` 新增 `as5600_read_diagnostics()`，读取 STATUS、AGC、MAGNITUDE 并分别保留读事务结果；`as5600_init()` 日志输出实际 I2C 配置速率。诊断使用 3 ms 短超时，传感器配置寄存器保持原状。
- `main/foc/foc_motor.c/.h` 的 `prv_start_alignment()`、`prv_update_measurement()`、`prv_publish_telemetry()` 负责重置、累计并同步对齐期间所有原始采样的最近值、最小值、最大值、成功及失败次数。新增 `foc_motor_read_encoder_diagnostics()`，检查实例已激活，通过 ESP-IDF 总线信号量串行化低频诊断事务；`prv_init_hardware()` 使用 `main/foc_config.h` 的 M2 独立 I2C 速率。
- `main/debug/serial_console.c` 新增 `prv_log_m2_encoder_diagnostics()`，沿用每 100 ms 的对齐诊断节拍打印编码器统计及寄存器快照。1 kHz 控制任务不新增诊断 I2C 读取或周期日志，统计使用已有遥测锁。
- 400 kHz 和 100 kHz 两版均编译成功、COM11 应用分区烧录哈希校验通过。两版分别采集上电与单独 M2 对齐；每次均成功读取 3000 次原始角度，失败 0 次，RAW 范围 15～16，磁铁状态始终 0x33、AGC=128，MAGNITUDE 分别为 1385～1388 与 1384～1387，各组额外诊断读取错误均为 0，`sweep delta=0.0000`。日志为 `od_ptz_COM11_enc400_20261222_111559.log` 和 `od_ptz_COM11_enc100_20261222_111646.log`。
- 使用 100 kHz 固件在线降低电压限幅至 2 V、1 V（对齐电压同步降至 2 V、1 V）再分别对齐，结果均为 3000 次成功、0 次失败、RAW 15～16、对齐失败。见 `od_ptz_COM11_align_voltage_20261222_111734.log`。降速及降压均未产生改善，源码恢复 M2 400 kHz，保留寄存器日志。
- 内存：新增对齐统计每份 16 字节，每台两份，共增加 64 字节常驻 RAM，无新增任务和堆分配。400 kHz 两次 `STATS` 均为 `foc_hwm=2752 console_hwm=2428 heap=8751675 heap_min=8715312`；100 kHz 两次 `STATS` 均为 `foc_hwm=2752 console_hwm=2412 heap=8751675 heap_min=8715312`。剩余栈均超过配置的 25%，额外诊断可用且对齐时长仍约 2999 ms。
- 直接证据表明 I2C 降速无效，且对齐期间每个成功读取的原始反馈均仅变化一个计数，软件累计角没有隐藏明显的转动。状态 0x33 与 M1 启动状态相同，尚不能单独归因于弱磁。M2 仍未对齐成功；待确认 COM11 当前实物转轴在对齐期间是否真正运动，以区分反馈感知不到转动与转子未产生运动。
- 恢复 400 kHz / 3 V 后已再次编译烧录并复测，M2 仍原始角度 15～16、3000 次成功、0 次失败。两次 `STATS` 均为 `foc_hwm=2688 console_hwm=2428 heap=8751675 heap_min=8715312`，见 `od_ptz_COM11_enc400_restore_20261222_111812.log`。M1 单独对齐成功，`sweep_delta=-0.8790`，以 5 rad/s 目标运行，见 `od_ptz_COM11_M1_enc_control_20261222_111916.log`。最终两路均已发送 STOP 并确认 `idle/en=0`。诊断代码已实机验证，M2 根因仍待现场确认。

### M2 独立限时开环测试（COM11，已实机验证）

- 用户要求暂不交换硬件，授权增加完全绕开编码器反馈的开环测试并自行编译烧录。新增 `M2 OPENLOOP <rad/s>`（绝对速度 0.5～3 rad/s），最多 3 V、先固定电角度 300 ms 再旋转，总时长 3000 ms，超时或 `M2 STOP` 关闭驱动。
- `main/foc/foc_motor.c/.h`：新增 `FOC_STATE_OPEN_LOOP`、`foc_motor_request_open_loop()`、`prv_start_open_loop()`、`prv_open_loop_tick()`，在 `prv_control_tick()` 中于编码器读取之前独立执行开环分支。开环只由单调时间、机械速度指令、极对数及电压限幅生成 SVPWM；PWM 写入失败进入故障关断。开环期间拒绝重复开环与闭环模式命令，退出后对齐零点无效，须重新对齐才能正常闭环。
- `main/debug/serial_console.c`：增加命令分发、帮助、`state=openloop` 遥测及 `prv_log_m2_open_loop_feedback()`。低优先级控制台使用 `foc_motor_read_encoder_raw()` 每 100 ms 单独读取原始角度，只观察，不影响开环输出和终止。沿用现有 PWM 与 EN 实际回读日志。
- 内存核查：命令槽及运行状态合计增加 48 字节常驻 RAM，控制任务额外命令局部副本约 8 字节，开环计算的局部数组和最深调用链与原有 SVPWM 类似。无新增任务、队列和堆分配。设备两次相隔 5 秒以上的 `STATS` 均为 `foc_hwm=2640 console_hwm=2428 heap=8751627 heap_min=8715264`，余量满足要求。
- ESP-IDF 6.0.3 编译成功，应用大小 0x39450 字节，COM11 应用分区烧录哈希校验通过。由 M2 原有 fault 状态直接执行开环 1 rad/s 成功受理，随后测试 -1、3、-3 rad/s，四次均运行 3000 ms 后自动关闭 EN。共 120 个独立有效原始读数全部为 3982，读取失败 0。软件由实测三相占空比反算电角速度分别约为 6.998、-7.000、21.006、-21.003 rad/s，与目标一致，使用 12 V 配置值计算的电压矢量幅值为 2.851～3.087 V。各次开环结束后实际 GPIO10 回读为低。
- 额外测试 0.5、-0.5 rad/s，各 30 个有效原始角度读数，分别固定为 3982 和仅在 3981～3982 间波动；未检测到连续转动。拒绝 M1 开环命令、非法速度、重复开环及运行中闭环模式切换，另一次 1 rad/s 开环在约 654 ms 后收到 STOP 并提前关闭。M1 复测正常，`sweep_delta=-0.8805`，进入 5 rad/s 速度闭环。两路最终已停止，均为 `idle/en=0`。
- 原始日志 `od_ptz_COM11_openloop_20261222_120000.log`、`od_ptz_COM11_openloop_slow_control_20261222_120114.log`。结论：编码器反馈、对齐判定、PID 均已在开环测试中脱离输出链路，M2 仍未观察到明显转动。可继续使用保留的短时开环命令现场观察转轴或测有载电流，当前未独立观测物理轴动作和绕组电流，不能认定具体故障器件。

### M2 6 V 短时开环对照（COM11，已验证并恢复）

- 用户确认电机及驱动允许短时 6 V。临时将 `main/foc/foc_motor.c` 中开环电压上限提高至 6 V、运行时长缩短至 1500 ms，并同步 `main/debug/serial_console.c` 的帮助文本。编译及 COM11 烧录通过，M1 和闭环默认参数保持原样。
- 在线执行 `M2 LIMIT 6 40`，经 `M2 GET` 确认 vlim=6、align=3、supply=12 后执行一次 `M2 OPENLOOP 1`。共 73 帧开环遥测，ud 均为 6 V；15 个有效 PWM 回读窗口中三相占空比范围分别为 6.2%～93.4%、6.4%～93.5%、5.9%～93.5%，按配置的 12 V 反算电压矢量幅值 5.9705～6.0700 V，电角速度约 7.003 rad/s；GPIO10 在全部开环窗口为高。
- 15 次独立原始角度读取全部返回 3982，无 I2C 读取失败，未检测到明显转动。1500 ms 到时自动停止，GPIO10 实际回读为低。两次间隔 5 秒以上的 `STATS` 均为 `foc_hwm=2752 console_hwm=2380 heap=8751627 heap_min=8715264`。见 `od_ptz_COM11_openloop_6V_20261222_121959.log`。
- 测试后执行 `M2 LIMIT 3 40`，恢复临时改动（两个源文件 SHA-256 与实验前完全一致），重新编译烧录 COM11，确认 `M2 GET` 返回 vlim=3、align=3，帮助命令恢复 3 秒自动关断。两路均已停止且 `idle/en=0`。见 `od_ptz_COM11_openloop_3V_restore_20261222_122104.log`。
- 结论：6 V 独立开环没有改善 M2 的角度反馈，未支持 3 V 开环电压不足这一推测；仍需现场实测开环时的机械运动及有载电流，不能由 PWM 回读和编码器静止直接判定绕组电流或具体故障器件。

### 两路硬件完整引脚交叉（用户现场验证）

- 用户将原 M1 和原 M2 的全部硬件引脚交叉接入对方位置，反馈交换后原 M1 连接至 SDA GPIO3 所在通道（软件 M2、MCPWM group 1）、能正常转动；原 M2 连接至 SDA GPIO5 所在通道（软件 M1、MCPWM group 0）、仍不能正常转动。源码配置表中两组引脚保持原定义。
- 对照实验显示故障跟随原 M2 实物及其随同交换的部件，SDA GPIO3/5、I2C0/1、MCPWM group 0/1 与对应软件实例均已有正常转动的现场观察。结合此前独立开环及实测 PWM、EN，可将两组 MCU 引脚和软件通道的固定故障排除为本次主要原因。
- 用户确认此前驱动板三相输出正常，但尚未明确是否为接入电机负载时的相间输出及电流。仍需区分随原 M2 交换的驱动板、供电、相线、电机绕组/机械负载与编码器磁铁。当前交叉结果为用户现场反馈，未重新采集串口日志；没有修改配置表或发送运动指令。

### 硬件保持交叉后的 COM11 独立对齐与闭环复测

- 用户授权监听并分别测试两路，实际硬件连接保持交叉，软件配置及固件未改变。接入时软件 M1 已处于 fault；软件 M2（原 M1 硬件）处于 run，目标 +5 rad/s，28 帧测得速度均值 -113.26 rad/s、uq 持续 3 V、累计角约 -39246 rad。发现异常后立即 STOP 两路。
- 软件 M1（原 M2、GPIO5/SDA、MCPWM group 0）独立对齐 3 秒，150 帧角度恒为 0.1411 rad，报 `sweep delta=0.0000` 后关断。同期软件 M2 关闭且静止。软件 M2 首次重试对齐也报 delta=0，但其实际 raw 反馈从 225 经跨零变化至 3764 后回到 222，30 组原始值解包后的角度变化范围为 0.8544 rad；累计角却固定在 39260.5742 rad。见 `od_ptz_COM11_cross_hardware_20261222_124522.log`。
- 软件侧新发现：`prv_update_measurement()` 在 float 类型的 mech_angle 上持续累加机械角度差。在 39260.5742 rad 处 float32 最小间隔为 0.00390625 rad，半间隔大于 AS5600 单计数 0.001534 rad，数值复算确认加减一个计数均不改变累计角。这会吞掉慢速逐计数转动，使 `prv_finish_alignment()` 使用累计角的终点差误判对齐失败。另见初始负向超速且输出饱和，`prv_clamp_target()` 仅限制指令，`prv_run_tick()` 未对实际超速设置保护；长时间累计误差可能影响电角度，但本次未抓到失控开始时刻，尚不能认定其具体起因。
- 通过既有 `M2 OPENLOOP 0.5` 进入后约 44 ms 即发送 STOP（300 ms 起步吸附期内），利用开环入口重建角度累计基准，M2 停机角度回到 -0.0031 rad。未改动源码或烧录。随后单独 `M2 ALIGN` 成功，`sweep_delta=-0.8805`、direction=-1，原始读取 3000 成功、0 失败。+5 rad/s 测得均值 5.3241、标准差 0.7115（96 帧），-5 rad/s 测得均值 -5.1994、标准差 0.6937（95 帧），同期软件 M1 关闭。见 `od_ptz_COM11_cross_M2_reset_verify_20261222_124628.log`。
- 最终实机结论：原能转动的 M1 硬件换至软件 M2（SDA3）后在角度基准清零时通过对齐与正反向速度闭环；原异常 M2 硬件换至软件 M1（SDA5）仍在对齐阶段无运动反馈。确认故障跟随原 M2 硬件路径转移。当前硬件保持交换后连接，两路均已停止；已另行记录长时间累计角精度及超速保护问题，待后续用户确认修改。

### 长期累计角精度与实际超速保护修复（COM11，已验证并烧录正式固件）

- 用户确认方案及编译烧录权限，硬件保持交叉接线（软件 M2 为原正常 M1 硬件）。两路共用本次修复。
- `main/drivers/as5600.c/.h` 统一每圈 4096 计数，新增 `as5600_angle_delta_counts()` 计算跨零的有符号整数计数差。`main/foc/foc_motor.c/.h` 中 `prv_update_measurement()`、`prv_align_tick()`、`prv_finish_alignment()`、`prv_run_tick()` 改为 64 位整数计数累计、整数对齐终点差和零点，电角度在整数域取模后换算，避免大累计角乘极对数产生精度误差。`prv_update_control_angle()` 用双精度换算反馈；`foc_motor_set_mode()`、`foc_motor_set_target()`、位置误差和遥测使用双精度，PID 本身与调参保持原样。`main/debug/serial_console.c` 增加 `prv_parse_double()` 并用于 MODE/TARGET 命令，文本协议不变。
- `prv_update_measurement()` 以本路编码器两次有效采样的单调时间差计算实际速度。新增 `prv_check_overspeed()`，对齐/闭环使能时使用独立 10 ms 时间常数滤波的速度绝对值；普通门限为限速 + max(10% 限速, 2 rad/s)，持续 50 ms；严重门限为普通门限的两倍，持续 5 ms。默认限速 40 rad/s 对应 44/88 rad/s。触发后 `prv_enter_fault()` 调用 `prv_output_safe_state()` 先拉低 EN 再输出零矢量，记录实测速度、门限和持续时间；故障恢复须重新对齐。有效编码器采样间隔超过 10 ms 且驱动使能时按反馈故障关断，防止跨半圈混叠；STOP/ALIGN/故障重新清除保护计时。限时独立开环诊断仍不依赖反馈。
- 主机数学验证：提取实际 `as5600_angle_delta_counts()` 和电角度取模表达式，穷举 4096×4096（16,777,216）组原始计数对全部通过；在初始 25593915 计数上正反一整圈累计无丢失，大正/负计数的电角度取模一致，39260 rad 附近单计数变化为 0.001533980787 rad。
- 临时测试固件：注入 M2 初始计数 25593915，实际对齐累计角 39259.7977～39260.7089 rad、跨度 0.9112 rad，`sweep_delta=-0.8805` 成功。通过临时降低阈值而非提升实际速度，+5 rad/s 时普通超速门限 3 rad/s，实测保护速度 5.082 rad/s、持续 50009 us 后驱动关闭；-5 rad/s 时严重门限 3 rad/s，实测保护速度 3.528 rad/s、持续 5977 us 后驱动关闭。两次均进入 fault 且 `en=0`，见 `od_ptz_COM11_precision_overspeed_test_20261222_131224.log`。临时注入及门限覆盖已移除，正式源码哈希与注入前一致。
- 正式固件编译成功（238288 字节），COM11 烧录校验通过。软件 M1（原异常 M2 硬件）仍对齐失败；软件 M2 独立对齐 `sweep_delta=-0.8759` 成功。+5 rad/s 连续 60 秒，2985 帧速度均值 5.0058、标准差 0.6561、净角度变化 298.4022 rad；-5 rad/s 连续 10 秒，486 帧均值 -5.0085、标准差 0.6831、净角度变化 -48.4999 rad。两段均无电压饱和、无误触发保护。位置目标 254.1714、252.6006 rad，各自最后 45 帧均值等于目标的四位小数显示值；停止后角度可能随去除保持力轻微变化。日志 `od_ptz_COM11_precision_overspeed_final_20261222_131424.log`。
- 资源：不新建任务、队列或动态内存分配；最终 ELF 中 `s_motors` 为 976 字节。正式固件多次相隔 10 秒以上的 `STATS` 均为 `foc_hwm=2688 console_hwm=2364 heap=8751419 heap_min=8715056`，相比上一版堆减少 208 字节，剩余栈超过 25%。最终两路均已停止、`idle/en=0`。
- 结论：已修复大累计角舍入丢失并验证实际超速保护逻辑、交叉硬件上的正常闭环。尚未进行数小时连续运行或让真实电机超过 44/88 rad/s 的危险试验；降低门限的实机测试验证了相同的保护路径。历史反向失控开始时的具体原因仍无法确定，原 M2 硬件不转问题独立遗留。

### M1 三相 PWM 回读诊断与 COM11 实测（2026-12-22 15:01）

- `main/drivers/foc_pwm_driver.c/.h`：`prv_enable_readback()` 改为对两路电机都开启 PWM/EN 的 GPIO 输入通路，保留 MCPWM 输出矩阵；`foc_pwm_driver_sample_m2_outputs()` 改为 `foc_pwm_driver_sample_outputs(motor_id, sample)`，按 `motor_id` 读取对应电机三相 PWM 与 EN 实际数字电平。
- `main/debug/serial_console.c`：新增 `pwm_readback_context_t`，将原 M2 专用回读函数改为 `prv_log_pwm_readback(context, now_ms)`，在 M1/M2 各自对齐开始、每 100 ms 和退出时输出 `M<n> PWM ...`；M2 原有编码器/开环诊断保持不变。
- 编译烧录：ESP-IDF 6.0.3 编译成功，应用大小 `0x3a310` 字节；COM11 烧录哈希校验通过。
- COM11 单独执行 `M1 ALIGN`（SDA GPIO5 通道，接原异常 M2 硬件）：对齐期间 30 组有效回读显示 GPIO16、GPIO15、GPIO7 占空比随时间在三相间交替变化，范围约 29.1%~72.8%，频率估算中位数约 20 kHz；例如保持阶段约 `GPIO16=69.4% / GPIO15=32.6% / GPIO7=32.6%`，扫场中段约 `GPIO16=30.4% / GPIO15=40.6% / GPIO7=71.8%`，并非三相相同。EN GPIO6 对齐期间恒为 1，故障后回读为 0 且三相回到约 50%。
- 同期 M1 遥测 `en=1、ud=3.0000`，但累计角始终 0.0000，约 3 秒后仍报 `sweep delta=0.0000 expected_abs>=0.2244` 进入 `fault/en=0`；已发 `M1 STOP`，最终两路均 `idle/en=0`。日志 `od_ptz_COM11_m1_pwm_20261222_150152.log`。
- `STATS`：`foc_hwm=2768 console_hwm=2364 heap=8751419 heap_min=8715056`。
- 结论：M1 通道 MCU 端三相 PWM 与 EN 输出正常且形成旋转电压矢量，“三相波形都一样”在 MCU GPIO 侧不成立；若现场在驱动板输出端测得三相相同，则问题在驱动板功率级或测量方式，软件侧无需也无法再修复旋转输出。

### 正式固件 COM11 复测（2026-12-22 14:26，直接证据）

- 接入时两路均为 `fault/en=0`，参数均为 `pole_pairs=7 supply=12 vlim=3 align=3`。先发 `M1 STOP`、`M2 STOP` 使两路回到 `idle`。
- 单独执行 `M1 ALIGN`（SDA GPIO5 / MCPWM group 0，当前接原异常 M2 硬件）：日志打印 `align_voltage=3.00V`，约 3 秒后 `motor=0 alignment failed: sweep delta=0.0000 expected_abs>=0.2244`，进入 `fault` 且 `en=0`；对齐期间 304 帧 `TELE id=1` 累计角在 -0.0015~0.0000 rad 之间，未见明显转动。随后发 `M1 STOP` 回到 `idle`。日志 `od_ptz_COM11_m1_verify_20261222_142634.log`。
- 对照执行 `M2 ALIGN`（SDA GPIO3 / MCPWM group 1，当前接原正常 M1 硬件）：`motor=1 alignment done, direction=-1 zero_angle=-0.0506 sweep_delta=-0.8820`，对齐后自动以 5 rad/s 运行，112 帧运行遥测速度均值 5.0266 rad/s（范围 3.2013~6.1243）、`en=1`。随后发 `M2 STOP`，两路最终均为 `idle/en=0`。日志 `od_ptz_COM11_m2_control_20261222_142649.log`。
- 结论：正式固件下复现“故障跟随原 M2 硬件路径”，SDA GPIO5 通道软件流程（对齐状态机、编码器读取、PWM 输出）可执行，但所接电机无角度反馈；SDA GPIO3 通道同固件参数对齐与闭环正常。仍未定位原 M2 硬件链路中的具体器件，需带载测量或交叉部件确认。

## 历史记录（2026-12-21 电机 1 速度/位置闭环实机验证）

### 本次改动文件与函数

- `main/foc_config.c`（`g_foc_motor_hw_configs`）：按 COM9 实测校正两台电机的编码器 I2C 配对，PWM/EN 引脚不变：
  - 电机 1（下标 0）：PWM GPIO16/15/7、EN GPIO6，编码器改为 `SDA=GPIO46、SCL=GPIO9、i2c_port=1`。
  - 电机 2（下标 1）：PWM GPIO3/8/18、EN GPIO17，编码器改为 `SDA=GPIO5、SCL=GPIO4、i2c_port=0`。
- `main/foc_config.h`：位置环默认参数由 `P=20/I=0/D=0.5` 调整为 `P=8/I=0/D=0.1`（`FOC_DEFAULT_ANGLE_LOOP_KP/KI/KD`），解决默认参数在位置模式下的抖振饱和。
- `tools/foc_debug.html`：位置环 PID 输入框默认值同步为 `8 / 0 / 0.1`。
- `doc/FOC_DEBUG_GUIDE.md`：更新位置环默认参数说明与故障排查建议。

### COM9 实机验证（直接证据，已重新编译烧录）

- 上电：`motor=0 alignment done direction=-1 sweep_delta≈-0.885`，自动进入 `run`，电机 1 不再报故障；`motor=1`（电机 2）仍 `alignment motion not detected` 进入 fault，按用户要求暂不处理。
- 速度闭环（当时默认 `P=0.1/I=5/D=0`、LPF 0.01 s；2026-12-28 已改为 `P=0.2/I=5/D=0.001`、LPF 0.02 s）稳态统计：
  - 目标 5 rad/s：`vel_mean=5.17、vel_std=0.68、uq 饱和 0`；改目标 5 后 `vel_mean=5.08、vel_std=0.70`。
  - 目标 10 rad/s：`vel_mean=9.97、vel_std=0.80、uq 饱和 0`。
  - 目标 -5 rad/s：`vel_mean=-4.99、vel_std=0.74、uq 饱和 0`。
  - 目标 0 rad/s：`vel_mean=0.00、vel_std=0.00、uq 饱和 0`。
- 位置闭环（新默认 `P=8/I=0/D=0.1`）稳态统计：
  - 目标 48.3615 rad：`ang_mean=48.3613、ang_std=0.0004、uq 饱和 0`。
  - 目标 46.7907 rad（回原位）：`ang_mean=46.7906、ang_std=0.0000、uq 饱和 0`。
  - 目标 43.6491 rad：`ang_mean=43.6484、ang_std=0.0008、uq 饱和 0`。
- 结论：电机 1 速度闭环、位置闭环均稳定无饱和，上电不报故障；固件已烧录至 COM9。

## 历史记录（2026-12-21 早前）

在前一版单电机 Simple FOC 闭环例程基础上改造为**双电机独立实例**，并配套双电机 Web Serial 调试页面。

### 本次改动文件

- `main/foc_config.h`：移除单电机引脚枚举，新增 `foc_motor_hw_config_t` 与 `FOC_MOTOR_COUNT=2`，声明硬件配置表。
- `main/foc_config.c`（新增）：定义两台电机配置表 `g_foc_motor_hw_configs`：
  - 电机 1：in1=GPIO16、in2=GPIO15、in3=GPIO7、en=GPIO6、SDA=GPIO5、SCL=GPIO4、MCPWM group 0、I2C port 0。
  - 电机 2：in1=GPIO13、in2=GPIO12、in3=GPIO11、en=GPIO10、SDA=GPIO3、SCL=GPIO8、MCPWM group 1、I2C port 1。
- `main/CMakeLists.txt`：加入 `foc_config.c`。
- `main/drivers/foc_pwm_driver.h/.c`：改为调用方持有 `foc_pwm_driver_t` 实例，`foc_pwm_driver_init(config, driver)`、`set_duty(driver, duty)`、`set_enable(driver, enabled)`、`deinit(driver)`。
- `main/drivers/as5600.h/.c`：改为 `as5600_t` 实例，`as5600_init(config, encoder)`、`read_raw_angle(encoder, raw)`、`deinit(encoder)`。
- `main/foc/foc_motor.h/.c`：所有共享状态收拢为 `foc_motor_instance_t s_motors[2]`，单个 1 kHz 控制任务依次处理两台已初始化电机；所有公开 API 增加 `motor_id` 参数；各电机独立对齐、PID、限幅、故障与遥测。
- `main/debug/serial_console.c`：命令改为 `M1/M2` 前缀（如 `M1 MODE VELOCITY 5`、`M2 PID VEL 0.2 20 0`），`TELEM/STATS/HELP` 保持全局；遥测行新增 `id=1|2`；`GET` 应答含 `OK M<n> PARAMS ...`。
- `main/app_main.c`：依次初始化电机 1、电机 2。
- `tools/foc_debug.html`：新增“当前电机”选择器；命令自动加 `M<selected>` 前缀；遥测按 `id` 分发到各自滚动样本；选中电机切换时清空卡片并自动 `GET` 该电机参数。

## 当前状态

- 双电机实例化代码与调试页面已完成并做过静态检查（行宽/制表符/入参数/JS 语法）与页面渲染检查。
- 2026-12-21 新增上电自动运行：`foc_config.h` 增加 `FOC_AUTO_RUN_AFTER_ALIGN = 1` 与 `FOC_DEFAULT_AUTO_RUN_VELOCITY_RAD_S = 5.0f`，`foc_motor.c` 的 `prv_finish_alignment()` 在对齐完成（且无暂存命令）后自动以 5 rad/s 速度闭环运行；可通过 `M1 STOP` 停止或把开关置 0 恢复对齐后空闲。
- 2026-12-21 速度环调稳：默认速度环 PID 由参考例程的 P=0.2/I=20/D=0 调整为 **P=0.1/I=5/D=0**（`foc_config.h` 中 `FOC_DEFAULT_VEL_LOOP_KP/KI/KD`，`tools/foc_debug.html` 输入框默认值同步）；实机复位实测目标 5 rad/s 时两台电机速度均值约 5.0~5.3 rad/s、标准差约 0.68~0.69 rad/s，`uq` 饱和次数 0（调参前标准差约 8 rad/s 且频繁饱和）。已编译并烧录到 COM9 验证。
- 2026-12-21 对齐判定方案 A：`foc_align_runtime_t` 增加 `peak_delta`，`prv_align_tick()` 在 ROTATE 阶段记录相对 `start_angle` 的最大有符号位移；`prv_finish_alignment()` 改用 `peak_delta` 判断方向与阈值（阈值调整为 0.25×极距），零点仍取 SETTLE 结束角度。同时 `FOC_DEFAULT_ALIGN_VOLTAGE_V` 2→3 V、`FOC_ALIGN_ROTATE_MS` 800→1500 ms、`FOC_DEFAULT_VOLTAGE_LIMIT_V` 2→3 V。已编译烧录 COM9。
- 方案 A 烧录后实测：电机 1 对齐成功（`delta=0.5384`），自动进入 `run`，但 `ang` 恒为 0.3651、`vel=0`、`uq=3.0000` 饱和，电机不转；电机 2 对齐仍失败（`delta=0.0000`），其编码器 `ang` 恒为 0.0000。需排查硬件接线/负载与电机 2 编码器状态后再继续验证速度/位置闭环。
- 2026-12-21 按方式一移植官方 SimpleFOC `initFOC/alignSensor` 流程：`foc_motor.c` 的对齐阶段改为 HOLD 300 ms → 正向扫描 1000 ms → 反向扫描 1000 ms → ZERO_HOLD 700 ms，`prv_finish_alignment()` 用 `mid_angle - end_angle` 判定方向与 0.25×极距阈值；`as5600.c/.h` 新增 `as5600_read_status()` 并在初始化时打印磁铁状态 `as5600 status=0x33 md=1 ml=1 mh=0`；`foc_config.h` 默认对齐电压与电压限幅恢复为 3.0 V。已编译烧录 COM9。
- 官方流程烧录后复测（直接证据）：电机 1 已通过官方双向扫描对齐（`direction=-1 sweep_delta≈-0.885`，理论极距 2π/7≈0.898），自动速度环 5 rad/s 实测 `mean=4.98 std=0.69 uq 饱和=0`；位置闭环实测：`MODE POSITION 1.5708` 稳定后 20 帧均值 1.5705，`MODE POSITION 3.14159` 稳定后 20 帧均值 3.1414，`MODE POSITION 0` 稳定后 20 帧均值 0.0241（目标 10 rad/s 速度环暂有振荡 `std=6.01`，默认 5 rad/s 稳定）。电机 2 仍 `alignment failed: sweep delta=0.0000`，角度恒 0.0000；用户实测复位后 GPIO10 先拉高（对齐 3 秒窗口内使能）后拉低（对齐失败进入 fault 后 `prv_enter_fault()` 主动关闭驱动，属预期行为），三相输出正常，需继续排查电机 2 电机侧/驱动供电/编码器读数。
- 2026-12-21 方式一移植的官方 SimpleFOC 对齐流程实现：`foc_motor.c` 对齐阶段改为 HOLD 300 ms → 正向扫描 1000 ms → 反向扫描 1000 ms → ZERO_HOLD 700 ms，`prv_finish_alignment()` 用 `mid_angle - end_angle` 判定方向与 0.25×极距阈值；`as5600.c/.h` 新增 `as5600_read_status()` 并在初始化时打印磁铁状态 `as5600 status=0x33 md=1 ml=1 mh=0`；`foc_config.h` 默认对齐电压与电压限幅恢复为 3.0 V。已编译烧录 COM9。
- 已使用 ESP-IDF v6.0.3 完成编译（`idf.py build` 通过）并下载到 COM9（`idf.py -p COM9 flash` 通过，hash 校验成功）。
- 2026-12-21 COM9 复核电机 2 不转：临时回读诊断（已移除）实测对齐 3 秒窗口内电机 2 的 GPIO13/12/11 三相输出占空比按旋转电场变化（3 V 时约 `0.682/0.302/0.302 → 0.682/0.305/0.306 → 0.304/0.679/0.678`，频率与电机 1 一致），GPIO10 使能回读为 1；6 V 对齐时占空比同样随电角度旋转。I2C1 上 AS5600 状态 `0x33`、AGC=128、MAG=5，raw 角度在 3 V/6 V 对齐 3 秒全程恒为 3072（仅 ±1 LSB 抖动），而电机 1 的 raw 随对齐平滑变化。
- 2026-12-21 COM9 单通道对齐实验（交叉接线状态）：只发 `M1 ALIGN`（通道 0 PWM：GPIO16/15/7、EN=GPIO6）时，`TELE id=2`（I2C1/GPIO3/8 编码器）角度平滑转过约 0.83 rad 后返回，`TELE id=1`（I2C0/GPIO5/4 编码器）不变；只发 `M2 ALIGN`（通道 1 PWM：GPIO13/12/11、EN=GPIO10）时两个编码器都不变。说明该状态下通道 0 PWM 驱动的是挂在 I2C1 编码器上的电机，通道 1 PWM 未驱动到任一编码器对应电机。
- 2026-12-21 恢复接线后 COM9 复测：电机 1 配对恢复（`M1 ALIGN` 单独对齐时 `TELE id=1` 平滑转过 ±0.88 rad，`TELE id=2` 不动），上电自动对齐成功（delta=-0.8897）并以 5 rad/s 稳定运行（vel≈4.6~6.0、uq≈0.1~0.3 V）。电机 2 单独 `M2 ALIGN` 时 `TELE id=2` 仍只在 0.0000/0.0015 rad（±1 LSB）间抖动，3 秒后 `alignment failed: sweep delta=0.0015`，进入 fault；期间通道 1 的 GPIO13/12/11 已用回读验证有正确旋转占空比、GPIO10 为高。当前已缩小到通道 1 的功率驱动路径（驱动板供电/EN 实际电平/驱动板好坏/相线连接）问题，固件侧无进一步可修正项；临时诊断代码已还原并保持干净固件运行在 COM9。
- 2026-12-21 按用户最新硬件拓扑更新电机 2 引脚：`main/foc_config.c` 中电机 2 改为 `phase_u(in1)=GPIO3`、`phase_v(in2)=GPIO8`、`phase_w(in3)=GPIO18`、`enable=GPIO17`、`SDA=GPIO46`、`SCL=GPIO9`（GPIO3/GPIO46 为 strapping 脚，已实机确认可正常启动）。已编译烧录 COM9：启动正常，`as5600 initialized port=1 sda=46 scl=9` 且 `status=0x33`、raw 在 731/732 间变化（编码器在线）；临时回读验证 GPIO3/8/18 输出正确旋转占空比（约 20 kHz）、GPIO17 使能输出高；也临时验证过 GPIO17 反相（低电平使能）仍不动；临时把电机 2 对齐电压抬高到 6 V 仍无任何编码器角度变化（raw 恒定），说明不是 3 V 力矩不足。新引脚配对检查：单独 `M1 ALIGN` 时仅 `TELE id=1` 转动 ±0.88 rad，`TELE id=2` 不动，说明通道配对正确。电机 2 仍无法对齐（`sweep delta=0.0000`，raw 不变化）。临时诊断/反相/6 V 测试已全部还原，干净固件已烧录到 COM9。

## 建议验证命令

```text
idf.py set-target esp32s3
idf.py build
idf.py -p <COMx> flash monitor
```

预期：两台电机各自打印 `power alignment started/done`、`auto run after alignment`，串口每周期输出两行 `TELE id=1 ...` / `TELE id=2 ...`；网页连接后选择电机 1 或 2 即可分别下发 `M1 MODE VELOCITY 5` 等命令并查看曲线。

## 调试方法（速度环与双电机）

### 一、上电流程与串口日志

1. 上电后先自动对齐（约 1.2 s）：`state=align`，`ud=2.0 V`，电机缓慢转过一圈电角度。
2. 对齐完成打印 `motor=n alignment done, direction=±1 zero_angle=... delta=...`，随后打印 `auto run after alignment, target=5.000rad/s` 进入 `state=run`。
3. 遥测行为 50 Hz，每周期两台各一行：`TELE id=1 t=... mode=v state=run ang=... vel=... tgt=... uq=... ud=... en=1`。`ang` 为控制坐标系多圈角度（rad），`vel` 为滤波后速度（rad/s），`uq` 为速度环输出（V）。

### 二、网页调试（`tools/foc_debug.html`）

1. Chrome/Edge 打开页面 → 连接串口选 COM9 → 自动发送 `TELEM 50` 与 `STATS`。
2. 顶部「当前电机」选择 1 或 2；切换后会清空曲线并自动 `GET` 该电机参数。
3. 「运动控制」：选速度闭环/位置闭环、填目标（速度 rad/s，位置 rad），点「设置模式与目标」发送 `M<id> MODE ...`；运行中改目标发 `M<id> TARGET`；`STOP` 停转、`ALL STOP` 同时停两台、`ALIGN` 重新对齐。目标支持滑块（松开自动下发）、`目标 +/-` 步进与快捷预设（速度 5/10/-5/0，位置 1.57/3.14/0）；位置模式会显示「rad = 度数」换算。
4. 「速度环 PID」「位置环 PID」「限幅与滤波」「电机与遥测配置」各按钮直接下发对应命令并看 `OK/ERR` 应答；曲线为实测实线 + 目标虚线，悬停可读数，下方有数据表；图表下方显示最近样本统计（均值、标准差、均值偏差、`uq` 饱和次数）。
5. 页面顶部「最近应答」直接显示最后一条 `OK`/`ERR`，不用翻日志；日志区支持「导出日志」下载 `foc_debug_log.txt`。
6. 面向新手的完整逐步验证步骤见 `doc/FOC_DEBUG_GUIDE.md`。

### 三、串口终端调试命令（115200-8-N-1，每条命令回车结尾）

- 速度模式：`M1 MODE VELOCITY 5`（第二台用 `M2`，负数反向）
- 位置模式：`M1 MODE POSITION 3.14`
- 运行中改目标：`M1 TARGET 2`
- 停止/重新对齐：`M1 STOP` / `M1 ALIGN`
- 速度环参数：`M1 PID VEL 0.2 5 0.001`
- 位置环参数：`M1 PID ANG 20 0 0.5`
- 限幅：`M1 LIMIT 2 40`（电压限幅 V，速度限幅 rad/s；电压上限为供电一半）
- 速度 LPF：`M1 LPF 0.02`
- 电机参数：`M1 MOTOR 7 12`（极对数、供电 V；改极对数会自动重新对齐）
- 遥测频率：`TELEM 50`（1~100）
- 读参数/资源统计/帮助：`M1 GET`、`STATS`、`HELP`

### 四、速度环调参步骤与判据

1. 先看稳态数据：连续抓取 `TELE` 中 `state=run` 的 `vel` 与 `uq`，统计均值是否跟目标、标准差、`uq` 是否长期贴 ±电压限幅。
2. 判据：均值≈目标、标准差小于目标值的 15%（5 rad/s 时 <0.75 rad/s）、`uq` 不长时间饱和为稳定。
3. 调参顺序：先减小 I（积分是振荡主因），再小步调 P（P 增大会放大噪声/振荡），必要时增大 `LPF`（如 0.02~0.05 s）平滑速度反馈。
4. 实机已验证参数（2026-12-28 起为新默认）：`P=0.2, I=5, D=0.001, LPF=0.02`，BLE 20 RPM 实测 std≈1.7 RPM、无饱和（旧默认 `P=0.1, I=5, D=0, LPF=0.01` 在 5 rad/s 实测 std≈0.68 rad/s）；`P=0.3` 或 `I=10/20` 会明显振荡；加大速度估计窗口（64 样本/32 counts/50 ms）会引入相位滞后诱发低速振荡，已还原。
5. 改完满意后把最终值写回 `foc_config.h` 的默认宏，重新编译烧录即可固化。

### 五、常见异常排查

- `state=fault` 且日志 `alignment failed: delta=...`：对齐时电机没动（供电/使能/线序），排除后发 `M1 ALIGN` 重新对齐。
- `state=fault` 且日志 `i2c read failed too many times` / `as5600 init failed`：检查 AS5600 接线（电机 2 的 SDA 为 GPIO3 strap 脚）与供电。
- `ERR mode rejected`：当前处于 fault，需先 `ALIGN`。
- `ERR motor prefix M1/M2 required`：命令缺少 `M1`/`M2` 前缀。
- `STATS` 看 `foc_hwm`、`console_hwm` 栈高水位与 `heap`/`heap_min`；建议连续观察两个统计周期。

## 遗留事项

- 实机确认两台电机的 PWM 相序/方向、对齐电压与时间。
- GPIO3 为 ESP32-S3 strapping 脚，作为电机 2 的 I2C SDA 启用内部上拉，需确认上电/烧录/运行正常。
- 位置环（P=20/I=0/D=0.5）尚未实机标定，切换位置模式后需按同样方法观察并调参。
- 设备上至少验证两个统计周期的任务栈高水位与堆统计（`STATS` 或 DEBUG 日志）。
- 两台电机共用同一 1 kHz 控制任务，若后续增加电机或通信耗时需复核任务周期与栈高水位。
