#!/usr/bin/env python3
"""Enforces DauerNav architectural layer boundaries and acyclic module dependencies.

Rules enforced:
1. `src/dauernav_core/` is a pure C++20 domain core: it must never include
   ROS 2, Gazebo, Nav2, TF2, or Linux socket/CAN headers.
2. No DauerNav package may include internal headers from `dauercollect/`.
3. Internal `dauernav_*` header dependencies must form a Directed Acyclic Graph (DAG).
"""

from __future__ import annotations

import pathlib
import re
import sys

INCLUDE_RE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]')

FORBIDDEN_IN_CORE = (
    "rclcpp",
    "rclcpp_lifecycle",
    "rclcpp_action",
    "nav2_",
    "tf2",
    "geometry_msgs",
    "nav_msgs",
    "sensor_msgs",
    "std_msgs",
    "lifecycle_msgs",
    "gz/",
    "ignition/",
    "linux/can",
    "sys/socket",
)

FORBIDDEN_EVERYWHERE = ("dauercollect/",)


def iter_cpp_files(root: pathlib.Path) -> list[pathlib.Path]:
    return sorted(
        path
        for path in root.rglob("*")
        if path.is_file() and path.suffix in {".hpp", ".h", ".cpp", ".cc"}
    )


def header_key(src_root: pathlib.Path, cpp_file: pathlib.Path) -> str | None:
    rel_parts = cpp_file.relative_to(src_root).parts
    if len(rel_parts) >= 4 and rel_parts[1] == "include":
        return "/".join(rel_parts[2:])
    return None


def find_cycles(graph: dict[str, set[str]]) -> list[list[str]]:
    state: dict[str, int] = {}
    stack: list[str] = []
    cycles: list[list[str]] = []

    def dfs(node: str) -> None:
        state[node] = 1
        stack.append(node)
        for neighbor in sorted(graph.get(node, ())):
            neighbor_state = state.get(neighbor, 0)
            if neighbor_state == 1:
                cycle_start = stack.index(neighbor)
                cycles.append(stack[cycle_start:] + [neighbor])
            elif neighbor_state == 0 and neighbor in graph:
                dfs(neighbor)
        stack.pop()
        state[node] = 2

    for node in sorted(graph):
        if state.get(node, 0) == 0:
            dfs(node)
    return cycles


def main() -> int:
    repo_root = pathlib.Path(__file__).resolve().parents[2]
    src_root = repo_root / "src"
    if not src_root.is_dir():
        print(f"Directory not found: {src_root}", file=sys.stderr)
        return 1

    violations: list[str] = []
    core_root = src_root / "dauernav_core"
    header_graph: dict[str, set[str]] = {}

    for cpp_file in iter_cpp_files(src_root):
        rel = cpp_file.relative_to(repo_root)
        in_core = core_root in cpp_file.parents
        hkey = header_key(src_root, cpp_file)
        if hkey is not None:
            header_graph.setdefault(hkey, set())

        for line_no, line in enumerate(cpp_file.read_text(encoding="utf-8").splitlines(), start=1):
            match = INCLUDE_RE.match(line)
            if not match:
                continue
            header = match.group(1)

            for prefix in FORBIDDEN_EVERYWHERE:
                if header.startswith(prefix):
                    violations.append(
                        f"{rel}:{line_no}: boundary violation (forbidden include '{header}')"
                    )

            if in_core:
                for prefix in FORBIDDEN_IN_CORE:
                    if header.startswith(prefix):
                        violations.append(
                            f"{rel}:{line_no}: dauernav_core must not include '{header}'"
                        )

            if hkey is not None and header.startswith("dauernav_"):
                header_graph[hkey].add(header)

    for cycle in find_cycles(header_graph):
        violations.append(f"circular header dependency detected: {' -> '.join(cycle)}")

    if violations:
        print("Layer boundary / DAG violations detected:", file=sys.stderr)
        for item in violations:
            print(f"  - {item}", file=sys.stderr)
        return 1

    print("Layer boundaries and dependency DAG: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
