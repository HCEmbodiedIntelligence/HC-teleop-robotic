from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

from mcap.writer import Writer as McapWriter
import pytest

from middleware.core.recording import lerobot_export
from middleware.core.recording.replay_alignment import PublicServoReplay
from middleware.core.recording.topic_recorder import RECORDING_METADATA_NAME

ROOT = Path(__file__).resolve().parent.parent


def test_writer_python_env_precedence(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("LEROBOT_PYTHON", raising=False)
    monkeypatch.delenv("HC_LEROBOT_VENV", raising=False)
    assert lerobot_export.writer_python() == lerobot_export.ROOT / ".venv-lerobot/bin/python"

    monkeypatch.setenv("HC_LEROBOT_VENV", "/opt/hc-lerobot")
    assert lerobot_export.writer_python() == Path("/opt/hc-lerobot/bin/python")

    monkeypatch.setenv("LEROBOT_PYTHON", "/custom/lerobot/python")
    assert lerobot_export.writer_python() == Path("/custom/lerobot/python")


def test_classify_capture_mode_all_variants() -> None:
    base = dict(
        motion=None,
        snapshot=None,
        correction=None,
        session=None,
        metadata={},
        event_training=False,
        historical=None,
        live_recording=None,
    )
    assert lerobot_export._classify_capture_mode(**base) == "legacy_ordinary"
    assert lerobot_export._classify_capture_mode(**{**base, "live_recording": {"fps": 30}}) == "live_robot_api"
    assert lerobot_export._classify_capture_mode(**{**base, "historical": object()}) == "historical_shared"
    assert lerobot_export._classify_capture_mode(**{**base, "event_training": True}) == "public_servo_events"
    assert (
        lerobot_export._classify_capture_mode(**{**base, "metadata": {"capture_mode": "full_session"}})
        == "full_session"
    )
    assert lerobot_export._classify_capture_mode(**{**base, "session": {"mode": "s"}}) == "full_session"
    assert lerobot_export._classify_capture_mode(**{**base, "correction": {"items": []}}) == "correction"
    assert lerobot_export._classify_capture_mode(**{**base, "snapshot": {"s": 1}}) == "task_snapshot"
    assert lerobot_export._classify_capture_mode(**{**base, "motion": {"m": 1}}) == "motion_snapshot"


def test_resolve_capture_plan_from_minimal_mcap(tmp_path: Path) -> None:
    mcap_path = tmp_path / "sample.mcap"
    with mcap_path.open("wb") as handle:
        writer = McapWriter(handle)
        writer.start()
        writer.add_metadata(RECORDING_METADATA_NAME, {"capture_mode": "full_session"})
        writer.finish()

    plan = lerobot_export._resolve_capture_plan(mcap_path, "x1", None, None, "auto")
    assert plan.capture_mode == "full_session"
    assert plan.metadata.get("capture_mode") == "full_session"
    assert plan.ordinary is False
    assert plan.profile == "x1"


def test_public_servo_replay_consolidated_into_replay_alignment() -> None:
    assert not (ROOT / "middleware/core/recording/public_servo_replay.py").exists()
    assert PublicServoReplay.__module__ == "middleware.core.recording.replay_alignment"


def test_common_env_defaults_and_overrides(tmp_path: Path) -> None:
    common_env = ROOT / "tools/runtime/common_env.sh"
    assert common_env.is_file()

    launchers = [
        "tools/runtime/common_env.sh",
        "run.sh",
        "run_generic_controller.sh",
        "adapters/start.sh",
        "middleware/start.sh",
        "install.sh",
        "tools/setup_lerobot.sh",
    ]
    syntax = subprocess.run(["bash", "-n", *launchers], cwd=ROOT, capture_output=True, text=True)
    assert syntax.returncode == 0, syntax.stderr

    for script in ("run.sh", "run_generic_controller.sh", "adapters/start.sh", "middleware/start.sh"):
        assert "common_env.sh" in (ROOT / script).read_text(encoding="utf-8")

    clean_env = {k: v for k, v in os.environ.items() if k not in {
        "HC_TELEOP_DEPS_DIR",
        "HC_TELEOP_RUNTIME_DIR",
        "HC_LEROBOT_VENV",
        "PYTHONPATH",
    }}
    default_res = subprocess.run(
        [
            "bash",
            "-c",
            'source tools/runtime/common_env.sh && hc_setup_pythonpath "$PWD" && '
            'printf "%s\\n%s\\n%s\\n%s\\n" "$HC_TELEOP_DEPS_DIR" "$HC_TELEOP_RUNTIME_DIR" "$HC_LEROBOT_VENV" "$PYTHONPATH"',
        ],
        cwd=ROOT,
        env=clean_env,
        capture_output=True,
        text=True,
        check=True,
    )
    deps_dir, runtime_dir, venv_dir, py_path = default_res.stdout.strip().splitlines()
    assert deps_dir == str(ROOT / ".deps")
    assert runtime_dir == str(ROOT / "runtime")
    assert venv_dir == str(ROOT / ".venv-lerobot")
    assert py_path == f"{ROOT}:{ROOT / 'upload_client'}:{ROOT / '.deps'}"

    override_env = {
        **clean_env,
        "HC_TELEOP_DEPS_DIR": str(tmp_path / "deps"),
        "HC_TELEOP_RUNTIME_DIR": str(tmp_path / "runtime"),
        "HC_LEROBOT_VENV": str(tmp_path / "venv"),
    }
    override_res = subprocess.run(
        [
            "bash",
            "-c",
            'source tools/runtime/common_env.sh && hc_setup_pythonpath "$PWD" && '
            'printf "%s\\n%s\\n%s\\n%s\\n" "$HC_TELEOP_DEPS_DIR" "$HC_TELEOP_RUNTIME_DIR" "$HC_LEROBOT_VENV" "$PYTHONPATH"',
        ],
        cwd=ROOT,
        env=override_env,
        capture_output=True,
        text=True,
        check=True,
    )
    o_deps, o_run, o_venv, o_py = override_res.stdout.strip().splitlines()
    assert o_deps == str(tmp_path / "deps")
    assert o_run == str(tmp_path / "runtime")
    assert o_venv == str(tmp_path / "venv")
    assert o_py == f"{ROOT}:{ROOT / 'upload_client'}:{tmp_path / 'deps'}"


def test_consolidated_examples_and_removed_redundant_scripts() -> None:
    removed = [
        "tools/examples/dagger_body_base_boundaries.py",
        "tools/examples/dagger_command_boundaries.py",
        "tools/examples/dagger_fault_boundaries.py",
        "tools/examples/dagger_aggressive.py",
        "tools/examples/dagger_startup_boundaries.py",
        "tools/examples/dagger_concurrency_boundaries.py",
        "tools/examples/dagger_wire_boundaries.py",
        "tools/examples/dagger_full_session_boundaries.py",
        "tools/examples/dagger_timing_boundaries.py",
        "tools/diagnostics/test_camera_publisher.py",
        "tools/diagnostics/udp_receiver.py",
    ]
    for rel in removed:
        assert not (ROOT / rel).exists(), f"Redundant script still present: {rel}"

    runner = ROOT / "tools/examples/dagger_run_boundaries.py"
    assert runner.is_file()
    assert (ROOT / "tools/examples/dagger_sim_common.py").is_file()

    listed = subprocess.run(
        [sys.executable, str(runner), "--list"],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    expected_suites = [
        "body_base",
        "command",
        "fault",
        "aggressive",
        "startup",
        "concurrency",
        "wire",
        "full_session",
        "timing",
    ]
    for suite in expected_suites:
        assert f"{suite}:" in listed.stdout


def test_gitattributes_mesh_lfs_rules() -> None:
    content = (ROOT / ".gitattributes").read_text(encoding="utf-8")
    for ext in ("stl", "STL", "dae", "DAE", "obj", "OBJ"):
        expected = f"adapters/robots/**/meshes/*.{ext} filter=lfs diff=lfs merge=lfs -text"
        assert expected in content


def test_common_env_rmw_isolation_and_overrides() -> None:
    clean_env = {
        k: v
        for k, v in os.environ.items()
        if k not in {
            "RMW_IMPLEMENTATION",
            "CYCLONEDDS_URI",
            "ROS_DOMAIN_ID",
            "HC_RMW_IMPLEMENTATION",
            "HC_ROS_DOMAIN_ID",
        }
    }

    cyclone_res = subprocess.run(
        [
            "bash",
            "-c",
            'source tools/runtime/common_env.sh && hc_configure_rmw && '
            'printf "%s\\n%s\\n%s\\n" "$RMW_IMPLEMENTATION" "${CYCLONEDDS_URI:-unset}" "${ROS_DOMAIN_ID:-unset}"',
        ],
        cwd=ROOT,
        env={
            **clean_env,
            "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
            "CYCLONEDDS_URI": "file:///tmp/cyclone.xml",
            "ROS_DOMAIN_ID": "21",
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert cyclone_res.stdout.strip().splitlines() == ["rmw_fastrtps_cpp", "unset", "unset"]
    assert "Ignoring inherited RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" in cyclone_res.stderr
    assert "Ignoring inherited CycloneDDS ROS_DOMAIN_ID=21" in cyclone_res.stderr

    normal_res = subprocess.run(
        [
            "bash",
            "-c",
            'source tools/runtime/common_env.sh && hc_configure_rmw && '
            'printf "%s\\n%s\\n" "$RMW_IMPLEMENTATION" "${ROS_DOMAIN_ID:-unset}"',
        ],
        cwd=ROOT,
        env={**clean_env, "ROS_DOMAIN_ID": "14"},
        capture_output=True,
        text=True,
        check=True,
    )
    assert normal_res.stdout.strip().splitlines() == ["rmw_fastrtps_cpp", "14"]
    assert normal_res.stderr == ""

    override_res = subprocess.run(
        [
            "bash",
            "-c",
            'source tools/runtime/common_env.sh && hc_configure_rmw && '
            'printf "%s\\n%s\\n%s\\n" "$RMW_IMPLEMENTATION" "${CYCLONEDDS_URI:-unset}" "${ROS_DOMAIN_ID:-unset}"',
        ],
        cwd=ROOT,
        env={
            **clean_env,
            "HC_RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
            "CYCLONEDDS_URI": "file:///tmp/c.xml",
            "HC_ROS_DOMAIN_ID": "7",
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert override_res.stdout.strip().splitlines() == [
        "rmw_cyclonedds_cpp",
        "file:///tmp/c.xml",
        "7",
    ]
