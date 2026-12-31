# 文档导航与来源裁决

本页作为 OD-PTZ 仓库文档总入口，借鉴 `libernovo_desk` 的治理结构，按“真源优先、分层可追溯”原则组织。

## 来源冲突裁决优先级

1. **产品与硬件真源**：本仓源码（`components/bsp/src/board_cfg.c`、`components/hardware/actuator/brushed_motor.c`、`components/drivers/*`、`partitions.csv`、`VERSION`）与最新提交记录。
2. **对外协议真源**：[`PTZ_STAND_BLE_3AXIS.md`](PTZ_STAND_BLE_3AXIS.md)（BLE v3 主协议）与 `components/application/access/usb_console/serial_console.c`（USB 调试命令行）。
3. **规则与治理真源**：`docs/CODING_STANDARD.md`、`docs/development/coding_style.md`、`tools/py/check_style_contracts.py`、`tools/py/architecture_check.py`。
4. **过程与历史记录**：`docs/PTZ_STAND_BLE_3AXIS_V2.md` 等早期方案仅作背景参考，与源码冲突时以源码为准。

## 核心文档索引

| 文档 | 用途 |
| --- | --- |
| [ARCHITECTURE_REFACTOR_PLAN.md](ARCHITECTURE_REFACTOR_PLAN.md) | 现状审计、15 组件分层 DAG 落地清单、单写者仲裁与后续可选演进（P3/P4） |
| [CODING_STANDARD.md](CODING_STANDARD.md) | OD-PTZ 编码规范入口（链接通用 C/H 细则与自动门禁） |
| [development/coding_style.md](development/coding_style.md) | 从 `libernovo_desk` 引入的完整 C/H 编码风格细则 |
| [development/module_naming.md](development/module_naming.md) | 组件路径、目录前缀与公共符号命名映射 |
| [development/static_state_ownership.md](development/static_state_ownership.md) | 全仓可变静态状态归属、任务上下文与并发边界 |
| [development/BUILD.md](development/BUILD.md) | ESP-IDF 构建、静态门禁（风格/架构/结构）与主机单测命令 |
| [RESOURCES.md](RESOURCES.md) | Flash 分区、GPIO/外设归属与四任务栈预算基线 |
| [VERIFICATION.md](VERIFICATION.md) | 自动化验收记录与实机台架待验收清单 |
| [PTZ_STAND_BLE_3AXIS.md](PTZ_STAND_BLE_3AXIS.md) | BLE v3 三轴运动组协议规范 |
| [PTZ_STAND_BLE_NRF_CONNECT_TEST.md](PTZ_STAND_BLE_NRF_CONNECT_TEST.md) | nRF Connect BLE 实机验证步骤 |
