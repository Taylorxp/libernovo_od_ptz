#!/usr/bin/env python3
"""检查 OD-PTZ 组件注册、依赖方向、无环 DAG、头文件边界与关键约束。"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]
COMPONENT_PATHS_FILE = ROOT / "cmake" / "app_component_paths.cmake"
COMPONENTS_DIR = ROOT / "components"
MAIN_DIR = ROOT / "main"
EXCLUDED_PARTS = {".git", "build", "managed_components", "third_party"}

INCLUDE_RE = re.compile(r'^\s*#\s*include\s+"([^"]+)"', re.MULTILINE)
SET_BLOCK_RE = re.compile(r"set\(\s*APP_COMPONENT_PATHS\b(.*?)\)", re.DOTALL)
REG_BLOCK_RE = re.compile(r"idf_component_register\((.*?)\)", re.DOTALL)
TOKEN_RE = re.compile(r'"([^"]+)"|([^\s()]+)')
COMMENT_RE = re.compile(r"#.*")

ZERO_SDK_COMPONENTS = {"contracts", "foc_core", "stand_ble_protocol", "tasks"}
SDK_DEP_ALLOWLIST_BSP = {"contracts"}
BLE_NUS_FORBIDDEN_DEPS = {
    "actuator",
    "as5600",
    "bsp",
    "foc_3pwm",
    "quad_encoder",
    "storage",
    "yf80_brushed",
}
BLE_NUS_FORBIDDEN_HEADERS = {
    "board_cfg.h",
    "brushed_motor.h",
    "foc_motor.h",
    "storage_nvs.h",
}
NVS_INIT_OWNER = "storage"
NVS_INIT_CALL_RE = re.compile(r"\bnvs_flash_init\s*\(")
C_COMMENT_RE = re.compile(r"//.*?$|/\*.*?\*/", re.MULTILINE | re.DOTALL)


@dataclass(frozen=True)
class ComponentInfo:
    name: str
    path: Path
    rel_path: str
    include_dirs: tuple[Path, ...]
    requires: tuple[str, ...]
    priv_requires: tuple[str, ...]
    sources: tuple[Path, ...]


def strip_cmake_comments(text: str) -> str:
    return "\n".join(COMMENT_RE.sub("", line) for line in text.splitlines())


def strip_c_comments(text: str) -> str:
    return C_COMMENT_RE.sub("", text)


def parse_tokens(text: str) -> list[str]:
    tokens: list[str] = []
    for match in TOKEN_RE.finditer(text):
        tokens.append(match.group(1) if match.group(1) is not None else match.group(2))
    return tokens


def parse_registered_paths(cmake_file: Path) -> list[str]:
    cleaned = strip_cmake_comments(cmake_file.read_text(encoding="utf-8"))
    match = SET_BLOCK_RE.search(cleaned)
    if not match:
        raise ValueError(f"APP_COMPONENT_PATHS not found in {cmake_file}")
    return parse_tokens(match.group(1))


def parse_idf_component(comp_dir: Path) -> ComponentInfo:
    cmake_text = strip_cmake_comments((comp_dir / "CMakeLists.txt").read_text(encoding="utf-8"))
    match = REG_BLOCK_RE.search(cmake_text)
    if not match:
        raise ValueError(f"idf_component_register() not found in {comp_dir / 'CMakeLists.txt'}")
    tokens = parse_tokens(match.group(1))
    keywords = {"SRCS", "INCLUDE_DIRS", "PRIV_INCLUDE_DIRS", "REQUIRES", "PRIV_REQUIRES", "EMBED_FILES"}
    sections: dict[str, list[str]] = {}
    current: str | None = None
    for tok in tokens:
        if tok in keywords:
            current = tok
            sections.setdefault(current, [])
        elif current is not None:
            sections[current].append(tok)

    include_dirs = tuple((comp_dir / d).resolve() for d in sections.get("INCLUDE_DIRS", []))
    requires = tuple(sections.get("REQUIRES", []))
    priv_requires = tuple(sections.get("PRIV_REQUIRES", []))
    sources = tuple(
        sorted(
            p
            for p in comp_dir.rglob("*")
            if p.is_file() and p.suffix in {".c", ".h"} and not any(part in EXCLUDED_PARTS for part in p.parts)
        )
    )
    return ComponentInfo(
        name=comp_dir.name,
        path=comp_dir,
        rel_path=comp_dir.relative_to(ROOT).as_posix(),
        include_dirs=include_dirs,
        requires=requires,
        priv_requires=priv_requires,
        sources=sources,
    )


def find_cycles(graph: dict[str, list[str]]) -> list[list[str]]:
    state: dict[str, int] = {}
    stack: list[str] = []
    cycles: list[list[str]] = []

    def dfs(node: str) -> None:
        state[node] = 1
        stack.append(node)
        for dep in graph.get(node, []):
            st = state.get(dep, 0)
            if st == 0:
                dfs(dep)
            elif st == 1:
                idx = stack.index(dep)
                cycles.append(stack[idx:] + [dep])
        stack.pop()
        state[node] = 2

    for node in sorted(graph):
        if state.get(node, 0) == 0:
            dfs(node)
    return cycles


def check_architecture(root: Path = ROOT) -> tuple[list[str], int, int]:
    errors: list[str] = []
    reg_paths = parse_registered_paths(root / "cmake" / "app_component_paths.cmake")
    disk_dirs = sorted(
        p.parent
        for p in (root / "components").rglob("CMakeLists.txt")
        if not any(part in EXCLUDED_PARTS for part in p.parts)
    )
    disk_paths = [p.relative_to(root).as_posix() for p in disk_dirs]

    if sorted(reg_paths) != sorted(disk_paths):
        missing = sorted(set(disk_paths) - set(reg_paths))
        extra = sorted(set(reg_paths) - set(disk_paths))
        if missing:
            errors.append(f"unregistered components on disk: {missing}")
        if extra:
            errors.append(f"registered components missing on disk: {extra}")

    if len(reg_paths) != len(set(reg_paths)):
        errors.append("duplicate entries in cmake/app_component_paths.cmake")

    components: dict[str, ComponentInfo] = {}
    for comp_dir in disk_dirs:
        info = parse_idf_component(comp_dir)
        if info.name in components:
            errors.append(
                f"duplicate component basename '{info.name}': {components[info.name].rel_path} and {info.rel_path}"
            )
            continue
        components[info.name] = info

    main_info = parse_idf_component(root / "main")
    all_units = dict(components)
    all_units["main"] = main_info

    # Unique owned header names & ownership map
    header_owners: dict[str, tuple[str, Path]] = {}
    for unit_name, info in sorted(all_units.items()):
        for src in info.sources:
            if src.suffix != ".h":
                continue
            if src.name in header_owners:
                other_unit, other_path = header_owners[src.name]
                errors.append(
                    f"duplicate header name '{src.name}': {other_path.relative_to(root)} ({other_unit}) "
                    f"and {src.relative_to(root)} ({unit_name})"
                )
            else:
                header_owners[src.name] = (unit_name, src)

    # Directed dependency graph among owned components
    graph: dict[str, list[str]] = {}
    for comp_name, info in sorted(components.items()):
        deps = sorted(set(info.requires) | set(info.priv_requires))
        graph[comp_name] = [d for d in deps if d in components]

    for cycle in find_cycles(graph):
        errors.append(f"cyclic component dependency: {' -> '.join(cycle)}")

    # Layering and isolation rules
    for comp_name, info in sorted(components.items()):
        all_deps = set(info.requires) | set(info.priv_requires)
        if comp_name in ZERO_SDK_COMPONENTS and all_deps:
            errors.append(f"zero-SDK component '{comp_name}' must have no REQUIRES/PRIV_REQUIRES, found {sorted(all_deps)}")
        if comp_name == "bsp" and not all_deps.issubset(SDK_DEP_ALLOWLIST_BSP):
            errors.append(f"component 'bsp' may only depend on {sorted(SDK_DEP_ALLOWLIST_BSP)}, found {sorted(all_deps)}")
        if info.rel_path.startswith("components/drivers/"):
            forbidden_layers = [
                d for d in all_deps
                if d in components and (
                    components[d].rel_path.startswith("components/hardware/")
                    or components[d].rel_path.startswith("components/services/")
                    or components[d].rel_path.startswith("components/application/")
                    or d == "bsp"
                )
            ]
            if forbidden_layers:
                errors.append(f"driver '{comp_name}' has upward dependency: {sorted(forbidden_layers)}")
        if comp_name == "ble_nus":
            bad = sorted(all_deps & BLE_NUS_FORBIDDEN_DEPS)
            if bad:
                errors.append(f"service 'ble_nus' has forbidden dependencies: {bad}")

    # Header visibility, declared direct deps, and sensitive API ownership
    for unit_name, info in sorted(all_units.items()):
        declared = set(info.requires) | set(info.priv_requires)
        public_declared = set(info.requires)
        for src in info.sources:
            raw_text = strip_c_comments(src.read_text(encoding="utf-8"))
            if NVS_INIT_CALL_RE.search(raw_text) and unit_name != NVS_INIT_OWNER:
                errors.append(
                    f"nvs_flash_init() forbidden outside '{NVS_INIT_OWNER}': {src.relative_to(root)}"
                )
            is_public_hdr = (
                src.suffix == ".h"
                and unit_name != "main"
                and any(src.resolve().is_relative_to(inc) for inc in info.include_dirs)
            )
            for inc in INCLUDE_RE.findall(raw_text):
                if unit_name == "ble_nus" and Path(inc).name in BLE_NUS_FORBIDDEN_HEADERS:
                    errors.append(
                        f"ble_nus must not include '{inc}': {src.relative_to(root)}"
                    )
                inc_name = Path(inc).name
                if inc_name not in header_owners:
                    continue
                owner, owner_path = header_owners[inc_name]
                if owner == unit_name:
                    continue
                owner_info = all_units[owner]
                is_exported = any(owner_path.resolve().is_relative_to(d) for d in owner_info.include_dirs)
                if not is_exported:
                    errors.append(
                        f"private header leak: {src.relative_to(root)} includes non-exported "
                        f"{owner_path.relative_to(root)}"
                    )
                if owner not in declared:
                    errors.append(
                        f"missing direct dependency: {src.relative_to(root)} ({unit_name}) "
                        f"includes '{inc}' from '{owner}' without REQUIRES/PRIV_REQUIRES"
                    )
                elif is_public_hdr and owner not in public_declared:
                    errors.append(
                        f"public header dependency must use REQUIRES (not PRIV_REQUIRES): "
                        f"{src.relative_to(root)} includes '{inc}' from '{owner}'"
                    )

    edge_count = sum(len(deps) for deps in graph.values())
    return errors, len(components), edge_count


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    args = parser.parse_args()

    errors, comp_count, edge_count = check_architecture(args.root.resolve())
    if errors:
        print(f"Architecture check FAILED ({len(errors)} violations):", file=sys.stderr)
        for err in errors:
            print(f"  - {err}", file=sys.stderr)
        return 1
    print(f"Architecture check passed: {comp_count} components, {edge_count} internal DAG edges, 0 violations")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
