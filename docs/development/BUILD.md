# 构建、门禁与主机单测指南

本项目目标平台为 **ESP32-S3（ESP-IDF v6.0.3）**，保留本仓 `sdkconfig.defaults`、`partitions.csv` 与根目录 `VERSION`。不要提交 `build/`、`__pycache__/` 或临时编译产物。

## 1. 静态门禁（无需 ESP-IDF，仅需 Python 3）

```bash
export PYTHONDONTWRITEBYTECODE=1
python3 tools/py/check_style_contracts.py --self-test
python3 tools/py/check_style_contracts.py
python3 tools/py/architecture_check.py
python3 tools/py/check_code_structure.py
```

- `check_style_contracts.py` 为强制门禁（须 0 问题，覆盖 `main/` 与 `components/` 全部 44 个自有 C/H）。
- `architecture_check.py` 为强制门禁（须 0 违例：组件注册一致性、无环 DAG、显式依赖、头文件边界、层间禁连与 `nvs_flash_init` 所有权）。
- `check_code_structure.py` 用于持续跟踪长文件（>600L）、长函数（>60L）与可变静态状态热点（P4 拆分输入）。

## 2. 主机单元测试（无需 ESP-IDF，仅需 GCC 与 Node.js）

```bash
# BLE v3 帧编解码与分片重组
gcc -std=c99 -Wall -Wextra -I components/middleware/stand_ble_protocol/include \
  tools/stand_frame_test.c components/middleware/stand_ble_protocol/stand_frame.c \
  -o /tmp/stand_frame_test && /tmp/stand_frame_test

# BLE v3 运动状态机（需要 gnu99 以提供 M_PI）
gcc -std=gnu99 -Wall -Wextra -DCONFIG_APP_LOG_BACKEND_NONE \
  -I components/middleware/logging/include \
  -I tools/stand_mock -I tools/stand_mock/drivers \
  -I components/common/contracts/include \
  -I components/middleware/stand_ble_protocol/include \
  -I components/middleware/foc_core/include \
  -I components/drivers/yf80_brushed/include \
  -I components/hardware/actuator/include \
  -I components/application/domain/include \
  tools/stand_motion_test.c \
  components/middleware/stand_ble_protocol/stand_frame.c \
  components/middleware/foc_core/foc_motion.c \
  -lm -o /tmp/stand_motion_test && /tmp/stand_motion_test

# 三轴单写者租约仲裁契约
gcc -std=c11 -Wall -Wextra -I components/common/contracts/include \
  tools/axis_arbiter_test.c components/common/contracts/axis_arbiter.c \
  -o /tmp/axis_arbiter_test && /tmp/axis_arbiter_test

# 调试页面协议与状态机隔离回归
node tools/ble_v3_test.js
```

## 3. 可移植模块语法检查

```bash
gcc -std=c99 -Wall -Wextra -fsyntax-only -I components/middleware/stand_ble_protocol/include components/middleware/stand_ble_protocol/stand_frame.c
gcc -std=c99 -Wall -Wextra -fsyntax-only -I components/middleware/foc_core/include components/middleware/foc_core/foc_math.c
gcc -std=c99 -Wall -Wextra -fsyntax-only -I components/middleware/foc_core/include components/middleware/foc_core/foc_motion.c
gcc -std=c99 -Wall -Wextra -fsyntax-only -I components/middleware/foc_core/include components/middleware/foc_core/foc_pid.c
gcc -std=c99 -Wall -Wextra -fsyntax-only \
  -DOD_PTZ_VERSION_STRING=\"1.0.0\" -DOD_PTZ_GIT_COMMIT_STRING=\"dev\" \
  -I components/common/contracts/include components/common/contracts/firmware_version.c
gcc -std=c11 -Wall -Wextra -fsyntax-only -I components/common/contracts/include components/common/contracts/axis_arbiter.c
gcc -std=c11 -Wall -Wextra -fsyntax-only -I components/application/tasks/include components/application/tasks/app_task_registry.c
```

## 4. ESP-IDF 固件构建（本机安装 ESP-IDF v6.0.3 后执行）

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/<port> flash monitor
```

> 提示：若在本地修改代码后需统一排版，可在安装 `clang-format` 后按根目录 `.clang-format` 对改动文件执行格式化；提交前务必运行 `git diff --check`。
