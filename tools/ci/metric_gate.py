#!/usr/bin/env python3
"""Test-coverage and simulation-metric regression gate for HC-teleop-robotic.

Guards CI against two silent failure modes common in concurrent AI development:
1. Coverage erosion: tests silently deleted, renamed out of collection, or skipped.
2. Control/safety regression: headless `hc-smoke v1` timing, tracking, e-stop, or
   stale-command invariants worsening beyond committed thresholds.

Baseline lives in `tests/fixtures/ci-baseline.json` (pure counts and thresholds;
no recordings or private data). Standard library only.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Sequence
from xml.etree import ElementTree

DEFAULT_BASELINE = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "ci-baseline.json"


def parse_junit_counts(xml_path: Path) -> dict[str, int]:
    """Extract (passed, failed, errors, skipped) counts from pytest JUnit XML."""
    tree = ElementTree.parse(xml_path)
    root = tree.getroot()
    suites = [root] if root.tag == "testsuite" else list(root.findall("testsuite"))
    total = failures = errors = skipped = 0
    for suite in suites:
        total += int(suite.attrib.get("tests", 0))
        failures += int(suite.attrib.get("failures", 0))
        errors += int(suite.attrib.get("errors", 0))
        skipped += int(suite.attrib.get("skipped", 0))
    passed = max(0, total - failures - errors - skipped)
    return {
        "total": total,
        "passed": passed,
        "failed": failures + errors,
        "skipped": skipped,
    }


def check_suite(
    baseline: dict[str, Any],
    suite_name: str,
    *,
    passed: int,
    failed: int,
    skipped: int,
) -> list[str]:
    """Return regression messages for a test suite run against baseline."""
    problems: list[str] = []
    suites = baseline.get("suites") or {}
    if suite_name not in suites:
        return [f"suite `{suite_name}` is missing from baseline"]
    want = suites[suite_name]
    if failed > 0:
        problems.append(f"suite `{suite_name}` had {failed} failed/error test(s)")
    min_passed = int(want.get("min_passed", 0))
    if passed < min_passed:
        problems.append(f"suite `{suite_name}` passed {passed} < baseline min_passed {min_passed}")
    max_skipped = int(want.get("max_skipped", 0))
    if skipped > max_skipped:
        problems.append(f"suite `{suite_name}` skipped {skipped} > baseline max_skipped {max_skipped}")
    return problems


def check_smoke(baseline: dict[str, Any], smoke: dict[str, Any]) -> list[str]:
    """Return regression messages for a `hc-smoke v1` JSON report against baseline."""
    problems: list[str] = []
    profile = str(smoke.get("profile") or "")
    smoke_baselines = baseline.get("smoke") or {}
    want = smoke_baselines.get(profile) or smoke_baselines.get("default")
    if not want:
        return [f"smoke baseline for profile `{profile or '<missing>'}` is not defined"]

    if int(smoke.get("exit", 1)) != 0:
        problems.append(f"smoke exited non-zero: {smoke.get('exit')}")

    crashes = int(smoke.get("crashes", 0))
    if crashes > int(want.get("max_crashes", 0)):
        problems.append(f"smoke crashes {crashes} > max {want.get('max_crashes', 0)}")

    stale = int(smoke.get("stale_leak_count", 0))
    if stale > int(want.get("max_stale_leak_count", 0)):
        problems.append(f"smoke stale_leak_count {stale} > max {want.get('max_stale_leak_count', 0)}")

    blocks = int(smoke.get("collision_blocks", 0))
    if blocks < int(want.get("min_collision_blocks", 1)):
        problems.append(f"smoke collision_blocks {blocks} < min {want.get('min_collision_blocks', 1)}")

    hz = float(smoke.get("control_hz", 0.0))
    if hz < float(want.get("min_control_hz", 0.0)):
        problems.append(f"smoke control_hz {hz:.2f} < min {float(want['min_control_hz']):.2f}")

    jitter = float(smoke.get("jitter_p99_ms", 1e9))
    if jitter > float(want.get("max_jitter_p99_ms", 1e9)):
        problems.append(f"smoke jitter_p99_ms {jitter:.2f} > max {float(want['max_jitter_p99_ms']):.2f}")

    mae = float(smoke.get("tracking_mae_rad", 1e9))
    if mae > float(want.get("max_tracking_mae_rad", 1e9)):
        problems.append(f"smoke tracking_mae_rad {mae:.4f} > max {float(want['max_tracking_mae_rad']):.4f}")

    estop = float(smoke.get("estop_stop_ms", 1e9))
    if estop > float(want.get("max_estop_stop_ms", 100.0)):
        problems.append(f"smoke estop_stop_ms {estop:.2f} > max {float(want['max_estop_stop_ms']):.2f}")

    return problems


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--baseline", type=Path, default=DEFAULT_BASELINE)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_suite = sub.add_parser("suite", help="Check explicit or JUnit suite counts against baseline")
    p_suite.add_argument("--name", required=True, help="Suite key in ci-baseline.json")
    p_suite.add_argument("--junit", type=Path, help="Read counts from pytest JUnit XML")
    p_suite.add_argument("--passed", type=int)
    p_suite.add_argument("--failed", type=int, default=0)
    p_suite.add_argument("--skipped", type=int, default=0)

    p_smoke = sub.add_parser("smoke", help="Check hc_smoke.py JSON output against baseline")
    p_smoke.add_argument("--json", type=Path, required=True, help="Path to hc-smoke JSON file")

    args = parser.parse_args(argv)
    if not args.baseline.is_file():
        print(f"metric gate error: baseline file not found: {args.baseline}", file=sys.stderr)
        return 2
    baseline = json.loads(args.baseline.read_text(encoding="utf-8"))

    if args.cmd == "suite":
        if args.junit:
            counts = parse_junit_counts(args.junit)
            passed, failed, skipped = counts["passed"], counts["failed"], counts["skipped"]
        else:
            if args.passed is None:
                parser.error("suite requires either --junit or --passed")
            passed, failed, skipped = args.passed, args.failed, args.skipped
        problems = check_suite(baseline, args.name, passed=passed, failed=failed, skipped=skipped)
        summary = f"suite `{args.name}` ({passed} passed, {failed} failed, {skipped} skipped)"
    else:
        smoke_data = json.loads(args.json.read_text(encoding="utf-8"))
        problems = check_smoke(baseline, smoke_data)
        summary = f"smoke `{smoke_data.get('profile', '?')}` ({smoke_data.get('scenario', '?')})"

    if problems:
        print(f"metric gate FAILED for {summary}:")
        for item in problems:
            print(f" - {item}")
        return 1

    print(f"metric gate PASSED for {summary}.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
