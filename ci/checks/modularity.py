#!/usr/bin/env python3
"""Enforces DauerNav anti-god-file budgets and MODULE_MAP.md completeness.

Rules enforced (see ADR-0004 and docs/MODULE_MAP.md):
1. File-size guardrails by architectural role:
   - Entrypoint (`main.cpp`): <= 60 lines
   - Critical single-responsibility header (`.hpp`/`.h`): <= 100 lines
   - Critical single-responsibility source (`.cpp`/`.cc`): <= 150 lines
   - Orchestrator header (`*_node.hpp`, `*_controller.hpp`, `*_bridge.hpp`): <= 120 lines
   - Orchestrator source (`*_node.cpp`, `*_controller.cpp`, `*_bridge.cpp`): <= 220 lines
   - Unit/integration test file (`test/**`): <= 250 lines
2. Every C++ source/header file under `src/` must be registered in `docs/MODULE_MAP.md`.
"""

from __future__ import annotations

import pathlib
import sys

ORCHESTRATOR_SUFFIXES = (
    "_node.hpp",
    "_node.cpp",
    "_controller.hpp",
    "_controller.cpp",
    "_bridge.hpp",
    "_bridge.cpp",
)

LIMITS = {
    "entrypoint": 60,
    "critical_header": 100,
    "critical_source": 150,
    "orchestrator_header": 120,
    "orchestrator_source": 220,
    "test": 250,
}


def classify_file(rel_path: pathlib.Path) -> tuple[str, int]:
    name = rel_path.name
    parts = rel_path.parts

    if "test" in parts:
        return ("test", LIMITS["test"])
    if name == "main.cpp":
        return ("entrypoint", LIMITS["entrypoint"])
    if name.endswith(ORCHESTRATOR_SUFFIXES):
        role = "orchestrator_header" if rel_path.suffix in {".hpp", ".h"} else "orchestrator_source"
        return (role, LIMITS[role])
    if rel_path.suffix in {".hpp", ".h"}:
        return ("critical_header", LIMITS["critical_header"])
    return ("critical_source", LIMITS["critical_source"])


def iter_cpp_files(root: pathlib.Path) -> list[pathlib.Path]:
    return sorted(
        path
        for path in root.rglob("*")
        if path.is_file() and path.suffix in {".hpp", ".h", ".cpp", ".cc"}
    )


def main() -> int:
    repo_root = pathlib.Path(__file__).resolve().parents[2]
    src_root = repo_root / "src"
    module_map_path = repo_root / "docs" / "MODULE_MAP.md"

    if not src_root.is_dir():
        print(f"Directory not found: {src_root}", file=sys.stderr)
        return 1
    if not module_map_path.is_file():
        print(f"Required module map not found: {module_map_path}", file=sys.stderr)
        return 1

    module_map_text = module_map_path.read_text(encoding="utf-8")
    violations: list[str] = []

    for cpp_file in iter_cpp_files(src_root):
        rel = cpp_file.relative_to(repo_root)
        rel_posix = rel.as_posix()
        role, max_lines = classify_file(rel)
        line_count = len(cpp_file.read_text(encoding="utf-8").splitlines())

        if line_count > max_lines:
            violations.append(
                f"{rel_posix}: {line_count} lines exceeds '{role}' budget of {max_lines} lines "
                f"(split responsibilities to avoid god files)"
            )

        if f"`{rel_posix}`" not in module_map_text:
            violations.append(
                f"{rel_posix}: missing from docs/MODULE_MAP.md (register file role and dependencies)"
            )

    if violations:
        print("Modularity guardrail violations detected:", file=sys.stderr)
        for item in violations:
            print(f"  - {item}", file=sys.stderr)
        return 1

    print("Modularity guardrails and MODULE_MAP coverage: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
