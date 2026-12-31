"""Unit tests for tools/ci/hc_smoke.py (zero-ROS pure-logic checks)."""
from __future__ import annotations

import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import hc_smoke  # noqa: E402


class HcSmokeTests(unittest.TestCase):
    def test_compute_jitter_p99_ms(self) -> None:
        # Uniform 10 ms stream has 0 jitter
        uniform = [i * 0.01 for i in range(100)]
        self.assertEqual(hc_smoke.compute_jitter_p99_ms(uniform), 0.0)
        # One 25 ms spike (+15 ms deviation from 10 ms median)
        spiky = list(uniform)
        spiky[-1] += 0.015
        self.assertAlmostEqual(hc_smoke.compute_jitter_p99_ms(spiky), 15.0, places=2)

    def test_compute_tracking_mae(self) -> None:
        samples = [
            ({"j1": 0.1, "j2": -0.2}, {"j1": 0.12, "j2": -0.18, "unused": 9.9}),
            ({"j1": 0.2, "j2": 0.0}, {"j1": 0.16, "j2": 0.04}),
        ]
        # errors: 0.02, 0.02, 0.04, 0.04 -> mean 0.03
        self.assertAlmostEqual(hc_smoke.compute_tracking_mae(samples), 0.03, places=5)

    def test_format_smoke_block_preserves_all_metrics(self) -> None:
        result = {
            "commit": "abcdef1234567890abcdef1234567890abcdef12",
            "dirty": False,
            "profile": "x1",
            "scenario": hc_smoke.SCENARIO_NAME,
            "seconds": 8,
            "exit": 0,
            "control_hz": 98.4,
            "jitter_p99_ms": 4.2,
            "tracking_mae_rad": 0.018,
            "estop_stop_ms": 14.5,
            "stale_leak_count": 0,
            "collision_blocks": 1,
            "crashes": 0,
        }
        block_text = hc_smoke.format_smoke_block(result)
        lines = block_text.splitlines()
        self.assertEqual(lines[:2], ["```", "hc-smoke v1"])
        self.assertEqual(lines[-1], "```")
        metrics = dict(row.split(": ", 1) for row in lines[2:-1])
        self.assertEqual(len(lines[2:-1]), len(result) - 1)
        self.assertEqual(set(metrics), set(result) - {"dirty"})
        for key, value in result.items():
            if key != "dirty":
                self.assertEqual(type(value)(metrics[key]), value, key)

        dirty_text = hc_smoke.format_smoke_block(dict(result, dirty=True))
        self.assertIn("(uncommitted changes)", dirty_text)

    def test_load_profile_spec_builtin_profiles(self) -> None:
        root = pathlib.Path(__file__).resolve().parents[2]
        for profile in ("x1", "openarmx"):
            spec = hc_smoke.load_profile_spec(root / "adapters" / "robots" / profile)
            self.assertTrue(spec["urdf_path"].is_file(), profile)
            self.assertEqual(len(spec["arm_joints"]), 14, profile)
            self.assertIn("right", spec["arm_roots"])
            self.assertIn("left", spec["arm_roots"])

    def test_refuses_real_robot_domain(self) -> None:
        with self.assertRaises(ValueError):
            hc_smoke.run_live_smoke(
                profile="x1",
                seconds=1,
                domain_id=14,
                rate_hz=50.0,
                startup_timeout=5.0,
            )


if __name__ == "__main__":
    unittest.main()
