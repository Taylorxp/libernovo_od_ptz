# 静态状态归属与并发边界

## 1. 规则目标

对齐 `libernovo_desk` 状态所有权约束：每个 `.c` 文件最多允许 **5 个** 文件作用域可变 `static` 变量，禁止在文件顶层散落无主状态；共享跨任务访问须显式说明同步原语与唯一写入者。

## 2. 收敛结果

- 重构前违例文件：`serial_console.c`（7 个：含可变 `TAG` 与 6 个分散状态变量）。
- 重构后状态：全仓 44 个自有 C/H 文件中 **0 个超限**；`serial_console.c` 全部 6 个状态变量归组为 `static serial_console_state_t console_`；所有 `TAG` 统一为 `static const char *const TAG`。
- 新增只读注册表：`components/application/tasks/app_task_registry.c` 使用原子指针数组 `hwm_readers_`（1 个可变静态），彻底解除 `ble_nus` 对 `brushed_motor.h` 的耦合。

## 3. 全仓可变静态状态清单

| 文件 | 可变静态符号 | 数量 | 并发与所有权说明 |
| --- | --- | --- | --- |
| `components/application/access/usb_console/serial_console.c` | `console_` | 1 | `serial_console` 任务独占行缓冲与遥测；`console_.tx_mutex` 串行化日志与回复 |
| `components/application/domain/ptz_motion.c` | `ptz_` | 1 | 当前由 `serial_console` 任务调用（P3 可选接入 `axis_arbiter`） |
| `components/application/domain/stand_motion.c` | `stand_` | 1 | 仅由 `stand` 任务（prio 3）串行调用（P3 可选接入 `axis_arbiter`） |
| `components/application/tasks/app_task_registry.c` | `hwm_readers_` | 1 | 启动期注册，运行期经 `__atomic_load_n(..., __ATOMIC_ACQUIRE)` 只读 |
| `components/common/contracts/firmware_version.c` | `is_initialized_`、`build_date_`、`info_` | 3 | `app_startup_start()` 首次调用初始化后只读 |
| `components/drivers/quad_encoder/brushed_encoder.c` | `encoder_` | 1 | `brushed_motor` 内部互斥/临界区访问 |
| `components/hardware/actuator/brushed_motor.c` | `brushed_` | 1 | `brushed_motor` 任务（prio 9）主导闭环，接口经锁访问 |
| `components/hardware/actuator/foc_motor.c` | `motors_`、`control_task_` | 2 | `foc_control` 任务（prio 10）主导闭环；`is_active` 原子发布，槽位经互斥锁保护 |
| `components/services/ble_nus/stand_ble.c` | `rx_lock_`、`ble_` | 2 | `portMUX_TYPE` 自旋锁保护 RX 双页/订阅代次；GATT 回调仅入队 |

> 注：其余文件（含 `axis_arbiter.c`、`board_cfg.c`、`storage_nvs.c`、`foc_core/*`、`stand_frame.c` 等）无文件作用域可变静态状态。

## 4. 后续可选并发收敛（P3）

- 已提供零 SDK 原子租约契约 `components/common/contracts/axis_arbiter.{h,c}` 并通过 `tools/axis_arbiter_test.c` 主机测试。
- 后续实机验证期间，可将 `ptz_motion` 与 `stand_motion` 的运动写入统一接入 `axis_arbiter`（`AXIS_SOURCE_USB_PTZ` / `AXIS_SOURCE_BLE_STAND`），保持 STOP 抢占无条件释放租约。
