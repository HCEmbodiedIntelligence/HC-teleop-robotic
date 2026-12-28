"""Tests for .deb read-only profile overlays and upgrade-aware .middleware.defaults.yaml."""
from __future__ import annotations

from pathlib import Path
import yaml

from middleware.core.config import ConfigStore, resolve_safety_tuning_defaults


def test_deb_readonly_profile_saves_to_runtime_override_and_reloads(tmp_path: Path, monkeypatch):
    robots_root = tmp_path / "opt_pkg/adapters/robots"
    bot_dir = robots_root / "x1"
    bot_dir.mkdir(parents=True)
    mw_file = bot_dir / "middleware.yaml"
    mw_file.write_text(
        yaml.safe_dump({"ros": {"intervention": {"max_arm_velocity_rad_s": 0.9}}}, sort_keys=False),
        encoding="utf-8",
    )
    runtime_dir = tmp_path / "var_lib_hc"
    monkeypatch.setenv("HC_TELEOP_RUNTIME_DIR", str(runtime_dir))

    cfg_path = tmp_path / "config.yaml"
    store = ConfigStore(cfg_path)
    cfg = store.load()
    cfg["robot_profiles"] = {"root": str(robots_root), "active": "x1"}
    cfg = store.save(cfg)

    # Simulate root-owned read-only .deb profile directory
    mw_file.chmod(0o444)
    bot_dir.chmod(0o555)
    try:
        cfg["ros"]["intervention"]["max_arm_velocity_rad_s"] = 1.65
        saved = store.save(cfg)
        assert saved["ros"]["intervention"]["max_arm_velocity_rad_s"] == 1.65

        override_file = runtime_dir / "robot_overrides/x1/middleware.yaml"
        assert override_file.is_file()
        assert not (bot_dir / ".middleware.defaults.yaml").exists()

        # Reloading from a fresh ConfigStore picks up the saved override while defaults stay at factory 0.9
        reloaded_store = ConfigStore(cfg_path)
        reloaded = reloaded_store.load()
        assert reloaded["ros"]["intervention"]["max_arm_velocity_rad_s"] == 1.65
        defaults = resolve_safety_tuning_defaults(reloaded, cfg_path.parent, profile_override="x1")
        assert defaults["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == 0.9
    finally:
        bot_dir.chmod(0o755)
        mw_file.chmod(0o644)


def test_deb_upgrade_refreshes_stale_middleware_defaults_snapshot(tmp_path: Path):
    robots_root = tmp_path / "robots"
    bot_dir = robots_root / "x1_deb"
    bot_dir.mkdir(parents=True)
    mw_file = bot_dir / "middleware.yaml"
    mw_file.write_text(
        yaml.safe_dump({"ros": {"intervention": {"max_arm_velocity_rad_s": 0.8}}}, sort_keys=False),
        encoding="utf-8",
    )
    cfg_path = tmp_path / "config.yaml"
    store = ConfigStore(cfg_path)
    cfg = store.load()
    cfg["robot_profiles"] = {"root": str(robots_root), "active": "x1_deb"}
    cfg = store.save(cfg)

    # User edits v1 -> creates .middleware.defaults.yaml stamped with saved v1 sha256
    cfg["ros"]["intervention"]["max_arm_velocity_rad_s"] = 1.4
    store.save(cfg)
    assert (bot_dir / ".middleware.defaults.yaml").is_file()
    v1_defaults = resolve_safety_tuning_defaults(store.value, cfg_path.parent, profile_override="x1_deb")
    assert v1_defaults["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == 0.8

    # Simulate `dpkg -i` upgrading middleware.yaml to v2 factory default 1.15
    mw_file.write_text(
        yaml.safe_dump({"ros": {"intervention": {"max_arm_velocity_rad_s": 1.15}}}, sort_keys=False),
        encoding="utf-8",
    )
    v2_defaults = resolve_safety_tuning_defaults(store.value, cfg_path.parent, profile_override="x1_deb")
    assert v2_defaults["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == 1.15

    # Next user edit after upgrade refreshes .middleware.defaults.yaml to v2 (1.15), not stale v1 (0.8)
    cfg2 = store.load()
    assert cfg2["ros"]["intervention"]["max_arm_velocity_rad_s"] == 1.15
    cfg2["ros"]["intervention"]["max_arm_velocity_rad_s"] = 1.9
    store.save(cfg2)
    refreshed = resolve_safety_tuning_defaults(store.value, cfg_path.parent, profile_override="x1_deb")
    assert refreshed["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == 1.15
