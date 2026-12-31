#!/usr/bin/env python3
"""校验 OD-PTZ 自有 C/H 是否符合 libernovo_desk 风格契约。

检查项：
1. 顶部 Doxygen 文件头包含匹配的 @file 与 @brief；
2. 自有头文件在文件头后使用且仅使用一次 #pragma once，不重复 #ifndef；
3. 禁止匿名 typedef struct/union/enum；
4. 禁止旧的 s_* 静态名称前缀；
5. .c 文件内可变文件作用域 static 变量不超过 5 个，且均以 _ 结尾；
6. 日志标签 TAG 指针必须真正只读（static const char *const TAG）；
7. 尾随成员注释统一使用 /**<，不再使用 /*!<。
"""
from __future__ import annotations

import argparse
from pathlib import Path
import re
import sys

from check_code_structure import mask_non_code, source_structure
from project_sources import source_paths

ROOT = Path(__file__).resolve().parents[2]


def findings(path: Path, source: str) -> list[str]:
    """返回单个文件的风格契约违例列表。"""
    errors: list[str] = []
    header = re.match(r"\s*/\*\*([\s\S]*?)\*/", source)
    if (
        not header
        or not re.search(r"@file\s+" + re.escape(path.name) + r"(?:\s|$)", header[1])
        or not re.search(r"@brief\s+\S", header[1])
    ):
        errors.append("missing or incorrect Doxygen @file/@brief at file top")
    if path.suffix == ".h":
        pragmas = re.findall(r"(?m)^[ \t]*#pragma[ \t]+once[ \t]*$", source)
        after_header = source[header.end():] if header else source
        if len(pragmas) != 1 or not re.match(r"\s*#pragma[ \t]+once\b", after_header):
            errors.append("owned headers must start with exactly one #pragma once after the file header")
        if re.match(r"\s*#pragma[ \t]+once\s*\n\s*#ifndef[ \t]+(\w+)\s*\n\s*#define[ \t]+\1\b", after_header):
            errors.append("duplicate header protection")
    if "/*!<" in source:
        errors.append("legacy Doxygen trailing comment '/*!<'; use '/**<'")
    code = mask_non_code(source)
    for match in re.finditer(r"\btypedef\s+(?:struct|union|enum)\s*\{", code):
        line = code.count("\n", 0, match.start()) + 1
        errors.append(f"line {line}: anonymous typedef")
    for name in sorted(set(re.findall(r"\bs_[a-z][A-Za-z0-9_]*\b", code))):
        errors.append(f"legacy static-name prefix: {name}")
    if path.suffix == ".c":
        _, variables = source_structure(source)
        if len(variables) > 5:
            errors.append(f"file-scope mutable static count {len(variables)} > 5; consolidate by responsibility")
        if "TAG" in variables:
            errors.append("log TAG pointer must be immutable (static const char *const TAG)")
        for name in sorted(set(variables)):
            if not name.endswith("_") and name != "TAG":
                errors.append(f"file-scope mutable static must end with _: {name}")
    return errors


def self_test() -> None:
    """使用正反例验证规则边界。"""
    header = "/** @file sample.h @brief Header. */\n"
    assert not findings(
        Path("sample.h"),
        header + "#pragma once\ntypedef struct sample { int value; /**< v */ } sample_t;\n",
    )
    assert findings(Path("sample.h"), header + "#ifndef SAMPLE_H\n#define SAMPLE_H\n#endif\n")
    assert findings(Path("sample.h"), header + "#pragma once\ntypedef enum { SAMPLE } sample_t;\n")
    assert findings(Path("sample.h"), header + "#pragma once\nint x; /*!< bad */\n")
    impl = "/** @file sample.c @brief Implementation. */\n"
    assert findings(Path("sample.c"), impl + "static int count;\n")
    assert findings(Path("sample.c"), impl + "static int s_count;\n")
    assert findings(Path("sample.c"), impl + 'static const char *TAG = "tag";\n')
    assert not findings(Path("sample.c"), impl + 'static int count_;\nstatic const char *const TAG = "tag";\n')
    five = "".join(f"static int v{i}_;\n" for i in range(5))
    assert not findings(Path("sample.c"), impl + five)
    assert any("count 6 > 5" in err for err in findings(Path("sample.c"), impl + five + "static int v5_;\n"))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true", help="运行内置规则边界自检")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        print("check_style_contracts self-test passed")
        return 0
    paths = source_paths(ROOT)
    failed = 0
    for path in paths:
        rel = path.relative_to(ROOT).as_posix()
        for err in findings(path, path.read_text(encoding="utf-8")):
            print(f"{rel}: {err}")
            failed += 1
    if failed:
        print(f"Style contract check failed: {failed} issue(s) across {len(paths)} files")
        return 1
    print(f"Style contract check passed: {len(paths)} files, 0 issues")
    return 0


if __name__ == "__main__":
    sys.exit(main())
