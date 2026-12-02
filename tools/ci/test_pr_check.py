"""Unit tests for tools/ci/pr_check.py."""
from __future__ import annotations

import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import pr_check  # noqa: E402


VALID_BODY = """\
Fix permit expiry handling on source switch. Fixes #42.

**What is in it**
- middleware/core/control/control_ownership.py: revoke stale servo queue on epoch change

**Safety & Blast Radius**
- Touches command_mux permit expiry. Worst case: rejects valid commands until explicit re-enable. Rollback: revert single commit.

**Tested**
- Ubuntu 22.04, /usr/bin/python3 3.10.12, no ROS
- `./tools/ci/run_fast_tests.sh`: 120 passed, 0 failed, 3 skipped (no ROS 2)

**Not tested**
- Real X1 robot hardware, Jetson NVENC, Windows client

**AI use**
- Antigravity / Gemini 4 Neon: drafted implementation and unit tests; human reviewed every line
"""

HEAD_SHA = "abcdef1234567890abcdef1234567890abcdef12"
MAIN_SHA = "1111111234567890abcdef1234567890abcdef12"


def make_file(path: str, status: str = "modified", binary: bool = False, size: int = 100, add: int = 10, delete: int = 2):
    return (path, status, binary, lambda: size, add, delete)


def make_smoke(commit: str, **overrides: str) -> str:
    data = {
        "commit": commit,
        "profile": "openarmx",
        "scenario": "standard-teleop-safety-v1",
        "seconds": "15",
        "exit": "0",
        "control_hz": "99.5",
        "jitter_p99_ms": "3.5",
        "tracking_mae_rad": "0.012",
        "estop_stop_ms": "18.0",
        "stale_leak_count": "0",
        "collision_blocks": "1",
        "crashes": "0",
    }
    data.update(overrides)
    lines = ["hc-smoke v1"] + [f"{k}: {v}" for k, v in data.items()]
    return "\n".join(lines)


class PrCheckTests(unittest.TestCase):
    def test_valid_pr_passes(self) -> None:
        problems, warnings = pr_check.check(
            VALID_BODY,
            HEAD_SHA,
            [make_file("middleware/core/control/control_ownership.py", add=40, delete=10)],
            lambda sha: sha.startswith("1111111"),
        )
        self.assertEqual(problems, [])
        self.assertEqual(warnings, [])

    def test_template_placeholders_are_rejected(self) -> None:
        template_path = pathlib.Path(__file__).resolve().parents[2] / ".github" / "pull_request_template.md"
        template_body = template_path.read_text(encoding="utf-8")
        problems, _ = pr_check.check(
            template_body,
            HEAD_SHA,
            [make_file("middleware/core/config.py")],
            lambda _: False,
        )
        self.assertEqual(len(problems), len(pr_check.REQUIRED_SECTIONS))

    def test_optional_banned_models_switch(self) -> None:
        body = VALID_BODY.replace("Gemini 4 Neon", "Qwen2.5-Coder-7B")
        # Default policy: no banned models configured -> passes
        problems_default, _ = pr_check.check(body, HEAD_SHA, [make_file("middleware/core/config.py")], lambda _: False)
        self.assertEqual(problems_default, [])
        # When maintainer enables BANNED_MODELS -> blocked
        problems_strict, _ = pr_check.check(
            body,
            HEAD_SHA,
            [make_file("middleware/core/config.py")],
            lambda _: False,
            banned_models=(r"\b\w*qwen\w*",),
        )
        self.assertTrue(any("disallowed model" in p for p in problems_strict))

    def test_prohibited_artifacts_and_allowlists(self) -> None:
        bad_files = [
            make_file("runtime/session.mcap", status="added", binary=True, size=2048),
            make_file("adapters/core/_arm_teleop_math_cpp.so", status="added", binary=True, size=4096),
            make_file("secrets.yaml", status="added", binary=False, size=120),
            make_file("middleware/core/static/big.bin", status="added", binary=True, size=2 << 20),
        ]
        problems, _ = pr_check.check(VALID_BODY, HEAD_SHA, bad_files, lambda _: False)
        self.assertEqual(len(problems), 4)

        good_files = [
            make_file("adapters/robots/openarmx/meshes/link0.stl", status="added", binary=True, size=2 << 20),
            make_file("tests/fixtures/sample.png", status="added", binary=True, size=128 << 10),
            make_file("old_recording.mcap", status="removed", binary=True, size=50 << 20),
        ]
        problems_ok, _ = pr_check.check(VALID_BODY, HEAD_SHA, good_files, lambda _: False)
        self.assertEqual(problems_ok, [])

    def test_handoff_isolation_rule(self) -> None:
        # Feature PR editing HANDOFF.md is blocked
        problems, _ = pr_check.check(
            VALID_BODY,
            HEAD_SHA,
            [make_file("HANDOFF.md"), make_file("middleware/core/config.py")],
            lambda _: False,
        )
        self.assertTrue(any("HANDOFF.md" in p for p in problems))

        # Docs-only PR editing HANDOFF.md is allowed
        problems_docs, _ = pr_check.check(
            VALID_BODY,
            HEAD_SHA,
            [make_file("HANDOFF.md"), make_file("docs/ROBOT_PUBLIC_API.md")],
            lambda _: False,
        )
        self.assertEqual(problems_docs, [])

    def test_submodule_bump_requires_acknowledgement(self) -> None:
        problems, _ = pr_check.check(
            VALID_BODY,
            HEAD_SHA,
            [make_file("src/humanoid_motion_server", add=1, delete=1)],
            lambda _: False,
        )
        self.assertTrue(any("humanoid_motion_server" in p for p in problems))

        ack_body = VALID_BODY.replace("control_ownership.py", "src/humanoid_motion_server (verify_checkout passed)")
        problems_ok, _ = pr_check.check(
            ack_body,
            HEAD_SHA,
            [make_file("src/humanoid_motion_server", add=1, delete=1)],
            lambda _: False,
        )
        self.assertEqual(problems_ok, [])

    def test_size_warning_and_hard_limit(self) -> None:
        problems_warn, warnings = pr_check.check(
            VALID_BODY,
            HEAD_SHA,
            [make_file("middleware/core/config.py", add=450, delete=20)],
            lambda _: False,
        )
        self.assertEqual(problems_warn, [])
        self.assertEqual(len(warnings), 1)

        problems_hard, _ = pr_check.check(
            VALID_BODY,
            HEAD_SHA,
            [make_file("middleware/core/config.py", add=850, delete=10)],
            lambda _: False,
        )
        self.assertTrue(any("Why not split" in p for p in problems_hard))

        body_with_reason = VALID_BODY + "\n**Why not split**\n- Single atomic protocol migration across parser and wire encoder\n"
        problems_explained, _ = pr_check.check(
            body_with_reason,
            HEAD_SHA,
            [make_file("middleware/core/config.py", add=850, delete=10)],
            lambda _: False,
        )
        self.assertEqual(problems_explained, [])

    def test_phase2_smoke_gate_passes_and_catches_regressions(self) -> None:
        smoke_section = (
            "\n**Regression run**\n```\n"
            + make_smoke(MAIN_SHA[:12])
            + "\n```\n```\n"
            + make_smoke(HEAD_SHA[:12])
            + "\n```\n"
        )
        body_ok = VALID_BODY + smoke_section
        gated_files = [make_file("middleware/core/control/safety_controller.py")]

        problems, _ = pr_check.check(
            body_ok,
            HEAD_SHA,
            gated_files,
            lambda sha: MAIN_SHA.startswith(sha),
            require_smoke=True,
        )
        self.assertEqual(problems, [])

        # Regressed e-stop latency and stale leak are caught
        bad_smoke = (
            "\n**Regression run**\n```\n"
            + make_smoke(MAIN_SHA[:12])
            + "\n```\n```\n"
            + make_smoke(HEAD_SHA[:12], estop_stop_ms="120.0", stale_leak_count="2")
            + "\n```\n"
        )
        problems_bad, _ = pr_check.check(
            VALID_BODY + bad_smoke,
            HEAD_SHA,
            gated_files,
            lambda sha: MAIN_SHA.startswith(sha),
            require_smoke=True,
        )
        self.assertTrue(any("stale command leaks" in p for p in problems_bad))
        self.assertTrue(any("e-stop latency" in p for p in problems_bad))

        # Dirty PR commit is rejected
        dirty_smoke = (
            "\n**Regression run**\n```\n"
            + make_smoke(MAIN_SHA[:12])
            + "\n```\n```\n"
            + make_smoke(f"{HEAD_SHA[:12]} (uncommitted changes)")
            + "\n```\n"
        )
        problems_dirty, _ = pr_check.check(
            VALID_BODY + dirty_smoke,
            HEAD_SHA,
            gated_files,
            lambda sha: MAIN_SHA.startswith(sha),
            require_smoke=True,
        )
        self.assertTrue(any("no uncommitted changes" in p for p in problems_dirty))

        # test_only approval waives smoke requirement
        problems_waived, _ = pr_check.check(
            VALID_BODY,
            HEAD_SHA,
            gated_files,
            lambda sha: MAIN_SHA.startswith(sha),
            require_smoke=True,
            test_only=True,
        )
        self.assertEqual(problems_waived, [])


if __name__ == "__main__":
    unittest.main()
