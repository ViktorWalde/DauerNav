#!/usr/bin/env python3
"""Enforces DauerNav architectural layer boundaries.

Rules enforced:
1. `src/dauernav_core/` is a pure C++20 domain core: it must never include
   ROS 2, Gazebo, Nav2, TF2, or Linux socket/CAN headers.
2. No DauerNav package may include internal headers from `dauercollect/`.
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


def main() -> int:
    repo_root = pathlib.Path(__file__).resolve().parents[2]
    src_root = repo_root / "src"
    if not src_root.is_dir():
        print(f"Directory not found: {src_root}", file=sys.stderr)
        return 1

    violations: list[str] = []
    core_root = src_root / "dauernav_core"

    for cpp_file in iter_cpp_files(src_root):
        rel = cpp_file.relative_to(repo_root)
        in_core = core_root in cpp_file.parents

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

    if violations:
        print("Layer boundary violations detected:", file=sys.stderr)
        for item in violations:
            print(f"  - {item}", file=sys.stderr)
        return 1

    print("Layer boundaries: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
