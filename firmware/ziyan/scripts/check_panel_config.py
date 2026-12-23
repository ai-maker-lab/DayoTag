#!/usr/bin/env python3
"""Check panel timing constants in the SiFli SDK JDI driver."""

from __future__ import annotations

import argparse
import os
import pathlib
import re
import sys


EXPECTED = {
    "jdi": (32, 95),
    "sharp": (0, 121),
}


def default_driver() -> pathlib.Path:
    sdk = os.environ.get("SIFLI_SDK_PATH") or os.environ.get("SIFLI_SDK")
    if not sdk:
        return pathlib.Path("customer/peripherals/jdi387a/jdi387a.c")
    return pathlib.Path(sdk) / "customer/peripherals/jdi387a/jdi387a.c"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--panel", choices=sorted(EXPECTED), default="jdi")
    parser.add_argument("--file", type=pathlib.Path, default=default_driver())
    return parser.parse_args()


def read_single_value(text: str, field: str) -> int:
    matches = re.findall(rf"\.{field}\s*=\s*(\d+)\s*,", text)
    if len(matches) != 1:
        raise ValueError(f"expected exactly one .{field}, found {len(matches)}")
    return int(matches[0])


def main() -> int:
    args = parse_args()
    if not args.file.is_file():
        print(f"BLOCK: panel driver not found: {args.file}", file=sys.stderr)
        return 2

    text = args.file.read_text(encoding="utf-8")
    try:
        actual = (
            read_single_value(text, "enb_start_col"),
            read_single_value(text, "enb_end_col"),
        )
    except ValueError as exc:
        print(f"BLOCK: {exc}", file=sys.stderr)
        return 2

    expected = EXPECTED[args.panel]
    if actual != expected:
        print(
            f"BLOCK: {args.panel.upper()} requires start/end={expected[0]}/{expected[1]}, "
            f"but {args.file} contains {actual[0]}/{actual[1]}. Do not build or flash.",
            file=sys.stderr,
        )
        return 2

    print(
        f"PASS: {args.panel.upper()} panel start/end="
        f"{actual[0]}/{actual[1]} file={args.file}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
