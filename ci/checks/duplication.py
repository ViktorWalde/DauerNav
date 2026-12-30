#!/usr/bin/env python3
"""Enforces the DRY (anti-duplication) rule across production C++ files in `src/`.

Detects duplicated normalized code blocks of at least WINDOW_LINES consecutive
non-trivial lines (ignoring comments, blank lines, includes, namespace markers,
and brace-only lines) across `src/*/include/` and `src/*/src/`.
"""

from __future__ import annotations

import pathlib
import re
import sys

WINDOW_LINES = 8
WS_RE = re.compile(r"\s+")
BLOCK_COMMENT_RE = re.compile(r"/\*.*?\*/", re.DOTALL)
TRIVIAL_PREFIXES = ("#include", "#pragma", "namespace ", "} // namespace")


def normalize_cpp(source: str) -> list[tuple[int, str]]:
    """Returns (original_line_no, normalized_line) for non-trivial code lines."""
    # Preserve line count when stripping block comments.
    cleaned = BLOCK_COMMENT_RE.sub(lambda m: "\n" * m.group(0).count("\n"), source)
    result: list[tuple[int, str]] = []

    for line_no, raw in enumerate(cleaned.splitlines(), start=1):
        code = raw.split("//", 1)[0].strip()
        if not code:
            continue
        if code.startswith(TRIVIAL_PREFIXES):
            continue
        if code in {"{", "}", "};", "public:", "private:", "protected:"}:
            continue
        normalized = WS_RE.sub(" ", code)
        result.append((line_no, normalized))
    return result


def iter_production_cpp_files(src_root: pathlib.Path) -> list[pathlib.Path]:
    files: list[pathlib.Path] = []
    for path in sorted(src_root.rglob("*")):
        if not path.is_file() or path.suffix not in {".hpp", ".h", ".cpp", ".cc"}:
            continue
        if "test" in path.relative_to(src_root).parts:
            continue
        files.append(path)
    return files


def main() -> int:
    repo_root = pathlib.Path(__file__).resolve().parents[2]
    src_root = repo_root / "src"
    if not src_root.is_dir():
        print(f"Directory not found: {src_root}", file=sys.stderr)
        return 1

    seen: dict[tuple[str, ...], tuple[str, int]] = {}
    violations: list[str] = []

    for cpp_file in iter_production_cpp_files(src_root):
        rel = cpp_file.relative_to(repo_root).as_posix()
        norm_lines = normalize_cpp(cpp_file.read_text(encoding="utf-8"))
        if len(norm_lines) < WINDOW_LINES:
            continue

        reported_file_pair: set[tuple[str, str]] = set()
        for idx in range(len(norm_lines) - WINDOW_LINES + 1):
            window = tuple(line for _, line in norm_lines[idx : idx + WINDOW_LINES])
            start_line = norm_lines[idx][0]
            if window in seen:
                orig_file, orig_line = seen[window]
                pair = (orig_file, rel)
                if pair not in reported_file_pair:
                    reported_file_pair.add(pair)
                    violations.append(
                        f"{rel}:{start_line} duplicates {WINDOW_LINES}+ non-trivial lines from "
                        f"{orig_file}:{orig_line} (extract shared helper per DRY policy)"
                    )
            else:
                seen[window] = (rel, start_line)

    if violations:
        print("DRY / code duplication violations detected:", file=sys.stderr)
        for item in violations:
            print(f"  - {item}", file=sys.stderr)
        return 1

    print("DRY duplication check: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
