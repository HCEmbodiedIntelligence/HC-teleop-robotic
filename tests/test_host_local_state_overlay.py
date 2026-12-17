"""Regression tests for separating runtime/local_state.yaml from tracked middleware/config.yaml."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess

import yaml

from middleware.core.config import ConfigStore
from middleware.core.host_state import load_host_config_raw

REPO_ROOT = Path(__file__).resolve().parents[1]


def test_local_state_overlay_keeps_tracked_config_untouched(tmp_path: Path, monkeypatch) -> None:
    tracked_cfg = REPO_ROOT / "middleware" / "config.yaml"
    original_bytes = tracked_cfg.read_bytes()
    local_state = tmp_path / "local_state.yaml"
    monkeypatch.setenv("HC_LOCAL_STATE_FILE", str(local_state))

    store = ConfigStore(tracked_cfg)
    cfg = store.load()
    assert cfg["robot_profiles"]["active"] == "x1"

    # Simulate X1L runtime mutations saved via Web Dashboard
    cfg["robot_profiles"]["active"] = "x1l"
    cfg["ros"]["domain_id"] = 0
    cfg["simulation"]["with_control"] = False
    cfg["server"].setdefault("auth", {})["enabled"] = False
    store.save(cfg)

    # Git-tracked middleware/config.yaml MUST remain byte-for-byte untouched!
    assert tracked_cfg.read_bytes() == original_bytes
    assert local_state.is_file()

    saved_delta = yaml.safe_load(local_state.read_text(encoding="utf-8"))
    assert saved_delta["robot_profiles"]["active"] == "x1l"
    assert saved_delta["ros"]["domain_id"] == 0
    assert saved_delta["simulation"]["with_control"] is False
    assert saved_delta["server"]["auth"]["enabled"] is False
    # Unchanged keys (e.g. vr.pose_port) are not duplicated into local_state.yaml
    assert "vr" not in saved_delta

    # Reload via ConfigStore, load_host_config_raw, profile_cli, runtime_mode, and adapters.core.runtime_config
    reloaded = ConfigStore(tracked_cfg).load()
    assert reloaded["robot_profiles"]["active"] == "x1l"
    assert reloaded["ros"]["domain_id"] == 0
    assert reloaded["camera"]["encoder_backend"] == "jetson"
    assert load_host_config_raw(tracked_cfg)["ros"]["domain_id"] == 0

    env = os.environ.copy()
    env["HC_LOCAL_STATE_FILE"] = str(local_state)
    env["HC_RUNTIME_MODE"] = "teleop"
    env.pop("ROS_DOMAIN_ID", None)
    env["PYTHONPATH"] = f"{REPO_ROOT}:{REPO_ROOT / '.deps'}:{REPO_ROOT / 'upload_client'}"

    active_out = subprocess.check_output(
        ["/usr/bin/python3", "-m", "middleware.profile_cli", "active", "--config", str(tracked_cfg)],
        env=env,
        text=True,
    ).strip()
    assert active_out == "x1l"

    domain_out = subprocess.check_output(
        ["/usr/bin/python3", "-m", "adapters.core.runtime_config", "domain", str(tracked_cfg)],
        env=env,
        text=True,
    ).strip()
    assert domain_out == "0"

    mode_out = subprocess.check_output(
        ["/usr/bin/python3", "-m", "middleware.core.runtime_mode", str(tracked_cfg)],
        env=env,
        text=True,
    ).strip()
    assert mode_out == "0"
