"""Unit tests for tools/ci/metric_gate.py."""
from __future__ import annotations

import pathlib
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import metric_gate  # noqa: E402


SAMPLE_BASELINE = {
    "schema_version": 1,
    "suites": {
        "fast_python_core": {"min_passed": 800, "max_skipped": 2},
        "ros2_isolated": {"min_passed": 50, "max_skipped": 5},
    },
    "smoke": {
        "openarmx": {
            "min_control_hz": 50.0,
            "max_jitter_p99_ms": 40.0,
            "max_tracking_mae_rad": 0.25,
            "max_estop_stop_ms": 100.0,
            "max_stale_leak_count": 0,
            "min_collision_blocks": 1,
            "max_crashes": 0,
        }
    },
}


class MetricGateTests(unittest.TestCase):
    def test_suite_passes_and_catches_erosion(self) -> None:
        self.assertEqual(
            metric_gate.check_suite(SAMPLE_BASELINE, "fast_python_core", passed=811, failed=0, skipped=1),
            [],
        )
        bad = metric_gate.check_suite(SAMPLE_BASELINE, "fast_python_core", passed=750, failed=1, skipped=5)
        self.assertEqual(len(bad), 3)

    def test_junit_parser(self) -> None:
        xml_text = (
            '<?xml version="1.0" encoding="utf-8"?>'
            '<testsuites><testsuite name="pytest" tests="10" errors="1" failures="2" skipped="1"/></testsuites>'
        )
        with tempfile.TemporaryDirectory() as td:
            p = pathlib.Path(td) / "junit.xml"
            p.write_text(xml_text, encoding="utf-8")
            counts = metric_gate.parse_junit_counts(p)
        self.assertEqual(counts, {"total": 10, "passed": 6, "failed": 3, "skipped": 1})

    def test_smoke_gate_passes_and_catches_regressions(self) -> None:
        good = {
            "profile": "openarmx",
            "exit": 0,
            "crashes": 0,
            "stale_leak_count": 0,
            "collision_blocks": 1,
            "control_hz": 92.0,
            "jitter_p99_ms": 12.5,
            "tracking_mae_rad": 0.04,
            "estop_stop_ms": 22.0,
        }
        self.assertEqual(metric_gate.check_smoke(SAMPLE_BASELINE, good), [])

        bad = dict(good, control_hz=30.0, stale_leak_count=2, estop_stop_ms=145.0, collision_blocks=0)
        errs = metric_gate.check_smoke(SAMPLE_BASELINE, bad)
        self.assertEqual(len(errs), 4)


if __name__ == "__main__":
    unittest.main()
