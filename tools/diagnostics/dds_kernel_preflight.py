#!/usr/bin/env python3
"""Non-blocking diagnostic check for Linux UDP/IPv4 DDS sysctl buffers."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Iterable

_SYSCTL_PATHS = {
    "net.core.rmem_max": "net/core/rmem_max",
    "net.core.wmem_max": "net/core/wmem_max",
    "net.ipv4.ipfrag_high_thresh": "net/ipv4/ipfrag_high_thresh",
    "net.ipv4.ipfrag_time": "net/ipv4/ipfrag_time",
}


def read_kernel_dds_sysctls(proc_root: Path = Path("/proc/sys")) -> dict[str, int]:
    """Read kernel UDP socket and IPv4 fragment sysctl integers from /proc/sys."""
    values: dict[str, int] = {}
    for key, rel in _SYSCTL_PATHS.items():
        path = proc_root / rel
        try:
            values[key] = int(path.read_text(encoding="utf-8").strip())
        except (OSError, ValueError):
            continue
    return values


def evaluate_kernel_dds_sysctls(values: dict[str, int]) -> list[str]:
    """Return warning descriptions for missing/under-sized kernel DDS sysctl values."""
    issues: list[str] = []
    rmem = values.get("net.core.rmem_max")
    if rmem is not None and rmem < 16777216:
        issues.append(f"net.core.rmem_max={rmem} (<16777216)")
    wmem = values.get("net.core.wmem_max")
    if wmem is not None and wmem < 16777216:
        issues.append(f"net.core.wmem_max={wmem} (<16777216)")
    frag_thresh = values.get("net.ipv4.ipfrag_high_thresh")
    if frag_thresh is not None and frag_thresh < 33554432:
        issues.append(f"net.ipv4.ipfrag_high_thresh={frag_thresh} (<33554432)")
    frag_time = values.get("net.ipv4.ipfrag_time")
    if frag_time is not None and frag_time > 10:
        issues.append(f"net.ipv4.ipfrag_time={frag_time} (>10)")
    return issues


def main(argv: Iterable[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Check kernel DDS UDP/IPv4 sysctls.")
    parser.add_argument("--json", action="store_true", help="Emit JSON summary to stdout.")
    parser.add_argument(
        "--quiet-ok",
        action="store_true",
        help="Suppress output when all sysctl thresholds pass.",
    )
    args = parser.parse_args(list(argv) if argv is not None else None)

    values = read_kernel_dds_sysctls()
    issues = evaluate_kernel_dds_sysctls(values)
    if args.json:
        print(json.dumps({"values": values, "issues": issues}, sort_keys=True))
    elif issues:
        summary = ", ".join(issues)
        print(
            "[HC][WARN] Linux UDP/IP fragment buffers are unoptimized for multi-camera DDS "
            f"({summary}) — run: sudo bash tools/deploy/ros2_dds_tuning/install_sysctl.sh",
            file=sys.stderr,
        )
    elif not args.quiet_ok:
        print("Kernel DDS sysctl buffers OK.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
