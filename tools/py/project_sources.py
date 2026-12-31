#!/usr/bin/env python3
"""枚举 OD-PTZ 仓库内受风格、结构与架构门禁约束的自有 C/H 源文件。"""

from __future__ import annotations

from pathlib import Path

SOURCE_ROOTS = ("main", "components")
SOURCE_SUFFIXES = {".c", ".h"}
EXCLUDED_PARTS = {".git", "build", "managed_components", "third_party"}


def source_paths(root: Path) -> list[Path]:
    """返回 main/ 与 components/ 目录下按路径排序的所有自有 C/H 文件。"""
    result: list[Path] = []
    for rel_root in SOURCE_ROOTS:
        base_dir = root / rel_root
        if not base_dir.is_dir():
            continue
        for path in sorted(base_dir.rglob("*")):
            if not path.is_file() or path.suffix not in SOURCE_SUFFIXES:
                continue
            if any(part in EXCLUDED_PARTS for part in path.parts):
                continue
            result.append(path)
    return sorted(result)
