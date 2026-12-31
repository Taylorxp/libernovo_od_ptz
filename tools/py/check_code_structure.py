#!/usr/bin/env python3
"""扫描 OD-PTZ 自有 C/H 的结构候选（长函数、长文件、可变静态状态）。

阈值沿用 libernovo_desk：
- 函数正文超过 60 行：建议按职责拆解；
- 源文件超过 600 行：建议复核职责边界；
- 文件作用域可变 static 超过 5 个：建议按所有权归组为结构体。
"""
from __future__ import annotations

import argparse
from pathlib import Path
import re
import sys

from project_sources import source_paths

REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
NON_CODE = re.compile(r'//[^\n]*|/\*[\s\S]*?\*/|"(?:\\.|[^"\\])*"|\x27(?:\\.|[^\x27\\])*\x27')
DIRECTIVE = re.compile(r"^\s*#(?:[^\n]*\\\n)*[^\n]*", re.MULTILINE)
FUNCTION = re.compile(r"\b(\w+)\s*\([^;{}]*\)\s*$")
VARIABLE = re.compile(r"\b(\w+)\s*(?:\[[^\]]*\]\s*)*$")
DECL_ATTRIBUTE = re.compile(r"\b(?:__attribute__|__declspec)\b")


def mask_non_code(source: str) -> str:
    """保留原行号，屏蔽注释、字符串字面量与预处理指令。"""
    mask = lambda match: re.sub(r"[^\n]", " ", match.group())
    return DIRECTIVE.sub(mask, NON_CODE.sub(mask, source))


def strip_decl_attributes(prefix: str) -> str:
    """移除 __attribute__/__declspec 及其参数组，避免干扰函数名识别。"""
    result = []
    index = 0
    while index < len(prefix):
        match = DECL_ATTRIBUTE.match(prefix, index)
        if match is None:
            result.append(prefix[index])
            index += 1
            continue
        cursor = match.end()
        while cursor < len(prefix) and prefix[cursor].isspace():
            cursor += 1
        if cursor >= len(prefix) or prefix[cursor] != "(":
            result.append(prefix[index:match.end()])
            index = match.end()
            continue
        open_index = cursor
        depth = 0
        while cursor < len(prefix):
            if prefix[cursor] == "(":
                depth += 1
            elif prefix[cursor] == ")":
                depth -= 1
                if depth == 0:
                    cursor += 1
                    break
            cursor += 1
        if depth != 0:
            result.append(prefix[index:open_index])
            index = open_index
            continue
        result.append(" ")
        index = cursor
    return "".join(result)


def variable_names(statement: str) -> list[str]:
    """识别文件作用域可变 static 变量，跳过函数原型与真正只读声明。"""
    if not re.match(r"\s*static\b", statement):
        return []
    segments = []
    start = depth = 0
    for index, character in enumerate(statement):
        if character in "([{":
            depth += 1
        elif character in ")]}":
            depth -= 1
        elif character == "," and depth == 0:
            segments.append(statement[start:index])
            start = index + 1
    segments.append(statement[start:])
    result = []
    base_type = segments[0].split("=", 1)[0].split("*", 1)[0]
    base_const = re.search(r"\bconst\b", base_type) is not None
    for segment in segments:
        declaration = segment.split("=", 1)[0].strip()
        opening = declaration.find("(")
        function_pointer = opening >= 0 and declaration[opening + 1:].lstrip().startswith("*")
        if declaration.endswith(")") and not function_pointer:
            continue
        pointer = re.search(r"\(\s*\*\s*((?:(?:const|volatile|restrict)\s+)*)(\w+)\s*\)", declaration)
        if pointer:
            object_const = re.search(r"\bconst\b", pointer.group(1)) is not None
        elif "*" in declaration:
            object_const = re.search(r"\bconst\b", declaration.rsplit("*", 1)[1]) is not None
        else:
            object_const = base_const
        if object_const:
            continue
        match = VARIABLE.search(declaration)
        if pointer:
            result.append(pointer.group(2))
        elif match:
            result.append(match.group(1))
    return result


def source_structure(source: str) -> tuple[list[dict], list[str]]:
    """提取顶层函数正文行数与文件作用域可变 static 名称列表。"""
    code = mask_non_code(source)
    functions: list[dict] = []
    variables: list[str] = []
    depth = 0
    start = 0
    function_info = None
    in_statement = False
    for index, character in enumerate(code):
        if character == "{":
            if depth == 0:
                prefix = strip_decl_attributes(code[start:index]).strip()
                match = FUNCTION.search(prefix)
                if match and not re.search(r"(?:^|\b)(?:typedef|struct|union|enum)\b|=", prefix[:match.start()]):
                    line = code.count("\n", 0, index) + 1
                    function_info = {"name": match.group(1), "line": line, "body_start": line}
            depth += 1
        elif character == "}":
            depth -= 1
            if depth == 0:
                if function_info is not None:
                    end_line = code.count("\n", 0, index) + 1
                    function_info["body_lines"] = end_line - function_info["body_start"] + 1
                    functions.append(function_info)
                    function_info = None
                    start = index + 1
                    in_statement = False
                else:
                    in_statement = True
        elif character == ";" and depth == 0:
            variables.extend(variable_names(code[start:index]))
            start = index + 1
            in_statement = False
    if in_statement and depth == 0:
        variables.extend(variable_names(code[start:]))
    return functions, variables


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    paths = source_paths(REPOSITORY_ROOT)
    long_files = []
    long_funcs = []
    heavy_state = []
    for path in paths:
        rel = path.relative_to(REPOSITORY_ROOT).as_posix()
        src = path.read_text(encoding="utf-8")
        lines = src.count("\n") + (1 if src and not src.endswith("\n") else 0)
        if lines > 600:
            long_files.append((rel, lines))
        if path.suffix == ".c":
            funcs, vars_ = source_structure(src)
            if len(vars_) > 5:
                heavy_state.append((rel, vars_))
            for fn in funcs:
                if fn["body_lines"] > 60:
                    long_funcs.append((rel, fn["name"], fn["line"], fn["body_lines"]))
    print(f"Scanned {len(paths)} owned C/H files under main/ and components/")
    print(f"Files > 600 lines: {len(long_files)}")
    for rel, lines in long_files:
        print(f"  FILE  {rel}: {lines} lines")
    print(f"Files with > 5 mutable file-scope static vars: {len(heavy_state)}")
    for rel, vars_ in heavy_state:
        print(f"  STATE {rel}: {len(vars_)} -> {vars_}")
    print(f"Functions > 60 lines: {len(long_funcs)}")
    for rel, name, line, body in sorted(long_funcs, key=lambda x: -x[3]):
        print(f"  FUNC  {rel}:{line} {name}() = {body} lines")
    return 0


if __name__ == "__main__":
    sys.exit(main())
