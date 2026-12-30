#!/usr/bin/env python3
"""Enforces DauerNav anti-god-file budgets, coupling fan-out, and MODULE_MAP.md sync.

Rules enforced (see AGENTS.md, ADR-0004, and docs/MODULE_MAP.md):
1. File-size guardrails by architectural role:
   - Entrypoint (`main.cpp`): <= 60 lines
   - Critical single-responsibility header (`.hpp`/`.h`): <= 100 lines
   - Critical single-responsibility source (`.cpp`/`.cc`): <= 150 lines
   - Orchestrator header (`*_node.hpp`, `*_controller.hpp`, `*_bridge.hpp`): <= 120 lines
   - Orchestrator source (`*_node.cpp`, `*_controller.cpp`, `*_bridge.cpp`): <= 220 lines
   - Unit/integration test file (`test/**`): <= 250 lines
2. Internal `dauernav_*` header include fan-out budgets:
   - Entrypoint: <= 2, Critical: <= 4, Orchestrator: <= 8
3. Bidirectional `docs/MODULE_MAP.md` sync:
   - Every repository file under tracked project trees must be registered in `docs/MODULE_MAP.md`.
   - Every table path entry in `docs/MODULE_MAP.md` must exist on disk (no stale paths).
"""

from __future__ import annotations

import pathlib
import re
import sys

INCLUDE_RE = re.compile(r'^\s*#\s*include\s*[<"](dauernav_[^>"]+)[>"]')
MAP_TABLE_PATH_RE = re.compile(r"^\|\s*`([^`]+)`\s*\|")

ORCHESTRATOR_SUFFIXES = (
    "_node.hpp",
    "_node.cpp",
    "_controller.hpp",
    "_controller.cpp",
    "_bridge.hpp",
    "_bridge.cpp",
)

LINE_LIMITS = {
    "entrypoint": 60,
    "critical_header": 100,
    "critical_source": 150,
    "orchestrator_header": 120,
    "orchestrator_source": 220,
    "test": 250,
}

FANOUT_LIMITS = {
    "entrypoint": 2,
    "critical_header": 4,
    "critical_source": 4,
    "orchestrator_header": 8,
    "orchestrator_source": 8,
}

GOVERNED_TREES = ("src", "ci", "docker", "tools", "docs", ".github")
GOVERNED_ROOT_FILES = (
    "AGENTS.md",
    "CLAUDE.md",
    "CONTRIBUTING.md",
    "README.md",
    ".clang-format",
    ".clang-tidy",
    ".editorconfig",
    ".gitignore",
)
IGNORED_PARTS = {"__pycache__", ".git", "build", "install", "log"}


def classify_cpp_file(rel_path: pathlib.Path) -> tuple[str, int, int | None]:
    name = rel_path.name
    parts = rel_path.parts

    if "test" in parts:
        return ("test", LINE_LIMITS["test"], None)
    if name == "main.cpp":
        return ("entrypoint", LINE_LIMITS["entrypoint"], FANOUT_LIMITS["entrypoint"])
    if name.endswith(ORCHESTRATOR_SUFFIXES):
        role = "orchestrator_header" if rel_path.suffix in {".hpp", ".h"} else "orchestrator_source"
        return (role, LINE_LIMITS[role], FANOUT_LIMITS[role])
    if rel_path.suffix in {".hpp", ".h"}:
        return ("critical_header", LINE_LIMITS["critical_header"], FANOUT_LIMITS["critical_header"])
    return ("critical_source", LINE_LIMITS["critical_source"], FANOUT_LIMITS["critical_source"])


def iter_governed_files(repo_root: pathlib.Path) -> list[pathlib.Path]:
    files: list[pathlib.Path] = []
    for name in GOVERNED_ROOT_FILES:
        candidate = repo_root / name
        if candidate.is_file():
            files.append(candidate)

    for tree in GOVERNED_TREES:
        root = repo_root / tree
        if not root.is_dir():
            continue
        for path in sorted(root.rglob("*")):
            if not path.is_file():
                continue
            if any(part in IGNORED_PARTS for part in path.parts) or path.suffix == ".pyc":
                continue
            files.append(path)
    return sorted(files)


def extract_mapped_paths(module_map_text: str) -> set[str]:
    mapped: set[str] = set()
    for line in module_map_text.splitlines():
        match = MAP_TABLE_PATH_RE.match(line)
        if match:
            entry = match.group(1)
            if "/" in entry or entry in GOVERNED_ROOT_FILES:
                mapped.add(entry)
    return mapped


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
    mapped_paths = extract_mapped_paths(module_map_text)
    violations: list[str] = []

    for file_path in iter_governed_files(repo_root):
        rel = file_path.relative_to(repo_root)
        rel_posix = rel.as_posix()

        if rel_posix not in mapped_paths:
            violations.append(
                f"{rel_posix}: missing from docs/MODULE_MAP.md (register file role and dependencies)"
            )

        if rel.parts[0] != "src" or file_path.suffix not in {".hpp", ".h", ".cpp", ".cc"}:
            continue

        role, max_lines, max_fanout = classify_cpp_file(rel)
        lines = file_path.read_text(encoding="utf-8").splitlines()

        if len(lines) > max_lines:
            violations.append(
                f"{rel_posix}: {len(lines)} lines exceeds '{role}' budget of {max_lines} lines "
                f"(split responsibilities to avoid god files)"
            )

        if max_fanout is not None:
            internal_includes = {
                match.group(1) for line in lines if (match := INCLUDE_RE.match(line))
            }
            if len(internal_includes) > max_fanout:
                violations.append(
                    f"{rel_posix}: {len(internal_includes)} internal dauernav_* includes exceeds "
                    f"'{role}' fan-out budget of {max_fanout}"
                )

    for mapped in sorted(mapped_paths):
        if not (repo_root / mapped).is_file():
            violations.append(
                f"docs/MODULE_MAP.md: stale entry `{mapped}` does not exist on disk"
            )

    if violations:
        print("Modularity guardrail violations detected:", file=sys.stderr)
        for item in violations:
            print(f"  - {item}", file=sys.stderr)
        return 1

    print("Modularity guardrails, fan-out budgets, and bidirectional MODULE_MAP sync: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
