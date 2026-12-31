# OD-PTZ 编码规范入口

本项目 C/H 编码规则对齐 `libernovo_desk`，完整细则见 [`development/coding_style.md`](development/coding_style.md)。

## 自动化门禁（随仓执行）

- **风格契约**：`python3 tools/py/check_style_contracts.py`（检查 `#pragma once`、顶部 Doxygen、具名 typedef、静态符号命名、不可变 `TAG`、可变静态状态 ≤ 5）。
- **架构边界**：`python3 tools/py/architecture_check.py`（检查组件注册一致性、头文件唯一性、无环 DAG、显式依赖、敏感 API 所有权与层间禁连）。
- **结构热点**：`python3 tools/py/check_code_structure.py`（跟踪 >600 行文件、>60 行函数与 >5 可变静态文件）。
- **格式化配置**：根目录 `.clang-format` 与 `.gitattributes`（强制 UTF-8 / LF）。

详见 [`development/module_naming.md`](development/module_naming.md)、[`development/static_state_ownership.md`](development/static_state_ownership.md) 与 [`development/BUILD.md`](development/BUILD.md)。
