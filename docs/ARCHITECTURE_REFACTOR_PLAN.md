# OD-PTZ 对齐 `libernovo_desk` 架构与编码规范重构方案

## 1. 基线与原则

- 参考仓：`libernovo_desk`（`25b56a8`）
- 目标仓：`libernovo_od_ptz`（基线 `feat/ble-v3-motion-groups` / `4a5dca1`），现为 **44 个自有 C/H 文件**（`main/` 组合根 + 15 个注册组件）。
- **硬边界**：不改动 `partitions.csv`（`app0`/`app1` `0x3C0000`、`nvs` `0x70000`）、GPIO 引脚映射、保护阈值、BLE v3 协议线格式（`C0..C7`/`D0..D2`）、USB 文本控制台命令及四任务栈预算（15,360 B）。
- **反过度工程**：不引入 OD2 办公桌专属业务概念（JCB35N、M0603、GN1650、TOF、压力、Mesh 等）。

## 2. 现状审计与本次单补丁达成对比

| 维度 | 基线 `4a5dca1` | 本补丁重构后 |
| --- | --- | --- |
| 风格契约违例（`check_style_contracts.py`） | 187 项（34 文件） | **0 项**（44 文件） |
| 超过 5 个可变静态的文件 | 1 个（`serial_console.c`，7 个） | **0 个**（归组为 `console_`） |
| 组件目录结构 | 扁平 `main/` 单组件 | **15 组件分层 DAG + `main/` 组合根** |
| 架构门禁（`architecture_check.py`） | 无 | **15 组件 / 29 条内部边 / 0 违例** |
| `stand_ble.c` 耦合 | 直接调用 `nvs_flash_init()` 与 `brushed_motor.h` | 解耦至 `storage_nvs` 与 `app_task_registry` |
| 日志主机后端 | 依赖 `tools/stand_mock/app_log.h` 替代 | 原生支持 `CONFIG_APP_LOG_BACKEND_NONE` |
| 单写者控制权仲裁契约 | 无 | 新增零 SDK `axis_arbiter.{c,h}` 及主机单测 |

## 3. 已落地的 `components/` 分层 DAG

```text
main/                                   # 组合根：app_main() + app_startup()（顺序初始化与水位注册）
cmake/app_component_paths.cmake         # 显式注册 15 个自有组件路径
components/
├── common/contracts/                   # 零 SDK：foc_config.h、firmware_version、axis_arbiter
├── bsp/                                # ESP32-S3 板级引脚与控制器资源表（board_cfg）
├── middleware/
│   ├── logging/                        # app_log.h（ESP-IDF 与主机 NONE 双后端）
│   ├── storage/                        # storage_nvs（唯一允许调用 nvs_flash_init 的组件）
│   ├── stand_ble_protocol/             # 零 SDK 纯 C：BLE v3 编解码、CRC-8、分片重组
│   └── foc_core/                       # 零 SDK 纯 C：foc_math、foc_pid、foc_motion（打破执行器与域环依赖）
├── drivers/
│   ├── as5600/                         # AS5600 I2C 磁编码器
│   ├── foc_3pwm/                       # 三相 3PWM MCPWM
│   ├── yf80_brushed/                   # YF-80 H 桥 + CURR ADC
│   └── quad_encoder/                   # 180B PCNT 正交编码器
├── hardware/actuator/                  # 三轴实时执行器所有者：foc_motor、brushed_motor
├── application/
│   ├── tasks/                          # app_task_registry（零 SDK 只读高水位注册表）
│   ├── domain/                         # ptz_motion、stand_motion（依赖 foc_core / actuator / contracts）
│   └── access/usb_console/             # serial_console（USB Serial/JTAG 文本调试控制台）
└── services/ble_nus/                   # stand_ble（NimBLE NUS，禁止依赖电机/驱动/BSP/storage）
```

> 关键解环设计：将纯算法 `foc_math`/`foc_pid`/`foc_motion` 从 `domain` 下沉到零 SDK 叶子组件 `middleware/foc_core`，使 `actuator -> foc_core` 与 `domain -> actuator / foc_core` 构成严格无环 DAG。

## 4. 阶段完成状态与后续可选演进

| 阶段 | 状态 | 内容 |
| --- | --- | --- |
| **P0 风格契约与文档治理** | **本补丁已完成** | `.clang-format`、`.gitattributes`、`check_style_contracts.py`、`check_code_structure.py`、8 份治理文档、全仓 0 风格违例 |
| **P1 契约拆分与依赖解耦** | **本补丁已完成** | `board_cfg` 拆离 `foc_config.h`、`app_log` 双后端、`storage_nvs` 迁出 `nvs_flash_init()`、`app_task_registry` 解耦 `ble_nus` |
| **P2 分层 DAG 与自动化门禁** | **本补丁已完成** | 15 组件注册、`foc_core` 无环下沉、`main/app_startup` 组合根、`architecture_check.py` 零违例、四路任务水位全注册 |
| **P3 单写者仲裁接入** | 契约已就绪（待实机阶段接入） | 本补丁已交付零 SDK `axis_arbiter.{c,h}` 及主机测试；未改写 `stand_motion`/`ptz_motion` 运行行为，避免影响空闲态 USB 联调 |
| **P4 长文件/长函数拆分** | 待后续按需执行 | 当前跟踪 5 个 >600L 文件（`foc_motor.c` 1916L、`stand_motion.c` 1808L 等）与 21 个 >60L 函数 |

## 5. 验证与构建说明

完整门禁命令、主机单元测试命令与 ESP-IDF 本机构建命令见 [`development/BUILD.md`](development/BUILD.md)；本次实测结果见 [`VERIFICATION.md`](VERIFICATION.md)。
