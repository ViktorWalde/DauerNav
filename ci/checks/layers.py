#!/usr/bin/env python3
"""Verifica as regras arquiteturais de camadas do DauerNav.

Regras verificadas:
1. `src/dauernav_core/` e nucleo C++20 puro: nao pode incluir headers de ROS 2,
   Gazebo, Nav2, TF2 ou sockets/CAN do Linux.
2. Nenhum pacote do DauerNav pode incluir headers internos do `dauercollect`.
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
        print(f"Diretorio nao encontrado: {src_root}", file=sys.stderr)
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
                        f"{rel}:{line_no}: fronteira violada (include proibido '{header}')"
                    )

            if in_core:
                for prefix in FORBIDDEN_IN_CORE:
                    if header.startswith(prefix):
                        violations.append(
                            f"{rel}:{line_no}: dauernav_core nao pode incluir '{header}'"
                        )

    if violations:
        print("Violacoes da regra de camadas:", file=sys.stderr)
        for item in violations:
            print(f"  - {item}", file=sys.stderr)
        return 1

    print("Regra de camadas: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
