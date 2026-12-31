# 模块与符号命名规范

所有自有组件目录、头文件与导出函数前缀须保持一对一映射（禁止跨模块复用私有前缀）。

## 组件与公共前缀映射（15 个注册组件 + `main` 组合根）

| 层级 | 组件路径 | 公共前缀 | 职责 |
| --- | --- | --- | --- |
| 组合根 | `main/` | `app_startup_` | 启动编排、四任务初始化与水位回调注册 |
| common | `components/common/contracts/` | `foc_config_` / `firmware_version_` / `axis_arbiter_` | 零 SDK 值类型、默认参数、版本快照与单写者仲裁契约 |
| bsp | `components/bsp/` | `board_cfg_` | ESP32-S3 板级引脚与外设资源表 |
| middleware | `components/middleware/logging/` | `APP_LOG*` | 统一日志门面（ESP-IDF 与主机 `NONE` 双后端） |
| middleware | `components/middleware/storage/` | `storage_nvs_` | 全局 NVS Flash 初始化端口 |
| middleware | `components/middleware/stand_ble_protocol/` | `stand_frame_` / `stand_upload_` | 纯 C BLE v3 显式小端编解码、CRC-8 与分片重组 |
| middleware | `components/middleware/foc_core/` | `foc_math_` / `foc_pid_` / `foc_motion_` | 纯 C FOC 数学、PID 与轨迹规划核心（零 SDK） |
| drivers | `components/drivers/as5600/` | `as5600_` | AS5600 I2C 磁编码器驱动 |
| drivers | `components/drivers/foc_3pwm/` | `foc_pwm_` | 三相 3PWM MCPWM 驱动 |
| drivers | `components/drivers/yf80_brushed/` | `brushed_driver_` | YF-80 有刷 H 桥与 CURR ADC 驱动 |
| drivers | `components/drivers/quad_encoder/` | `brushed_encoder_` | 180B PCNT 正交四倍频编码器驱动 |
| hardware | `components/hardware/actuator/` | `foc_motor_` / `brushed_motor_` | 双路 FOC 与 M3 有刷实时闭环执行器任务 |
| application | `components/application/tasks/` | `app_task_registry_` | 应用任务栈高水位只读注册表 |
| application | `components/application/domain/` | `ptz_motion_` / `stand_motion_` | USB 双轴编排与 BLE v3 支架运动组状态机 |
| application | `components/application/access/usb_console/` | `serial_console_` | USB Serial/JTAG 文本调试控制台与遥测输出 |
| services | `components/services/ble_nus/` | `stand_ble_` | NimBLE NUS 服务、广播、双页 RX 与 `stand` 任务 |

## 静态与内部符号约定

- **文件作用域可变静态**：`snake_case_` 尾下划线，且每文件 ≤ 5 个（超出归组为单一状态结构体）。
- **文件作用域不可变常量**：`UPPER_SNAKE_CASE` 或模块前缀常量；日志标签统一 `static const char *const TAG = "[module]";`。
- **内部函数**：`static` 作用域使用 `prv_` 前缀（保持与本仓既有风格一致）。
- **头文件**：统一顶部 Doxygen `@file` / `@brief` + 单行 `#pragma once`，禁止重名头文件与私有头跨组件泄漏。
