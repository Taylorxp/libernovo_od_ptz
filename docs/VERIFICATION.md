# 自动化与台架验收记录

## 1. 全量单补丁重构验收记录（基线 `4a5dca1` → 15 组件分层 DAG）

| 检查项 | 命令 | 结果 | 关键指标 / 备注 |
| --- | --- | --- | --- |
| 风格契约自测 | `python3 tools/py/check_style_contracts.py --self-test` | **通过** | 校验器回归用例全绿 |
| 风格契约全仓扫描 | `python3 tools/py/check_style_contracts.py` | **通过**（44 文件，0 问题） | 由基线 187 项降至 0；覆盖 `main/` 与 `components/` |
| 架构与依赖 DAG 门禁 | `python3 tools/py/architecture_check.py` | **通过**（15 组件，29 条内部依赖边，0 违例） | 注册一致、头文件唯一、无环、零越层依赖、`nvs_flash_init` 唯一归属 |
| 结构热点扫描 | `python3 tools/py/check_code_structure.py` | **已记录** | 5 个 >600L 文件、0 个 >5 可变静态文件、21 个 >60L 函数（留待 P4） |
| BLE v3 帧测试 | `gcc -std=c99 ... tools/stand_frame_test.c` | **通过** | `BLE v3 frame tests passed` |
| BLE v3 运动状态机 | `gcc -std=gnu99 -DCONFIG_APP_LOG_BACKEND_NONE ... tools/stand_motion_test.c` | **通过**（exit 0） | 真实实现 + `app_log` 主机 NONE 后端 |
| 三轴租约仲裁单测 | `gcc -std=c11 ... tools/axis_arbiter_test.c` | **通过** | `axis_arbiter_test passed`（含 NULL/冲突/误释放/抢占） |
| JS 协议与页面隔离 | `node tools/ble_v3_test.js` | **通过** | 46 TX / 54 RX / 14 分片 / 105 停止组合 / Desktop 隔离 |
| 可移植模块语法检查 | `gcc -std=c99/c11 -Wall -Wextra -fsyntax-only` | **通过**（7/7） | `stand_frame`、`foc_math`、`foc_motion`、`foc_pid`、`firmware_version`、`axis_arbiter`、`app_task_registry` |
| 空白 / 编码 / 行尾 | `git diff --check` + Python 校验 | **通过** | 纯 UTF-8、无 BOM、纯 LF |
| ESP-IDF 编译 | `idf.py build` | **待本地执行** | 当前容器未安装 ESP-IDF v6.0.3 |
| 实机台架验收 | 烧录 + `STATS` + BLE/USB 联动 | **待本地执行** | 须核对栈高水位、堵转/过流保护、STOP 确认、断连保持 |

## 2. 实机台架待验收清单

1. `idf.py set-target esp32s3 && idf.py build` 零错误、检查固件体积与 `app0`/`app1` 余量。
2. 启动日志按顺序打印：`firmware_version` → `storage_nvs` → `serial_console` → `foc_motor` / `brushed_motor` → `ptz_motion` / `stand_motion` → `stand_ble`。
3. 采集连续两个 60 s 周期的 `foc_hwm`、`brushed_hwm`、`console_hwm`、`stand_hwm`、`heap`、`heap_min`。
4. BLE v3 连接 / 断连 / 超时、STOP 抢占、USB 控制台指令回归。
5. M1/M2 FOC 保持力矩与 M3 YF-80 堵转/过流保护阈值验证。
