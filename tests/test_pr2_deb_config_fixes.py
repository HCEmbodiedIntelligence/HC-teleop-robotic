"""Tests for .deb read-only sparse profile overlays, upgrade-aware defaults, and strict camera int validation."""
from __future__ import annotations

import hashlib
from pathlib import Path
import pytest
import yaml

from middleware.core.config import ConfigError, ConfigStore, resolve_safety_tuning_defaults, validate_config


def _expected_override_path(runtime_dir: Path, robots_root: Path, profile_id: str) -> Path:
    root_hash = hashlib.sha256(str(robots_root.resolve()).encode("utf-8")).hexdigest()[:8]
    return runtime_dir / "robot_overrides" / f"{profile_id}-{root_hash}" / "middleware.yaml"


def test_deb_readonly_sparse_override_preserves_upgrades_and_cleans_up_on_reset(tmp_path: Path, monkeypatch):
    robots_root = tmp_path / "opt_pkg/adapters/robots"
    bot_dir = robots_root / "x1"
    bot_dir.mkdir(parents=True)
    mw_file = bot_dir / "middleware.yaml"
    mw_file.write_text(
        yaml.safe_dump(
            {
                "camera": {"fps": 20},
                "ros": {
                    "intervention": {"max_arm_velocity_rad_s": 0.9},
                    "subscriptions": [{"topic": "/v1/state", "type": "std_msgs/msg/String"}],
                },
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )
    runtime_dir = tmp_path / "var_lib_hc"
    monkeypatch.setenv("HC_TELEOP_RUNTIME_DIR", str(runtime_dir))

    cfg_path = tmp_path / "config.yaml"
    store = ConfigStore(cfg_path)
    cfg = store.load()
    cfg["robot_profiles"] = {"root": str(robots_root), "active": "x1"}
    cfg = store.save(cfg)

    override_file = _expected_override_path(runtime_dir, robots_root, "x1")

    # Simulate root-owned read-only .deb profile directory
    mw_file.chmod(0o444)
    bot_dir.chmod(0o555)
    try:
        # 1. Pure host-config edit must NOT create a profile override file.
        cfg["ros"]["domain_id"] = 27
        cfg = store.save(cfg)
        assert not override_file.exists()

        # 2. Customizing one robot field writes ONLY a sparse diff (not camera/subscriptions).
        cfg["ros"]["intervention"]["max_arm_velocity_rad_s"] = 1.65
        saved = store.save(cfg)
        assert saved["ros"]["intervention"]["max_arm_velocity_rad_s"] == 1.65
        assert override_file.is_file()
        assert not (bot_dir / ".middleware.defaults.yaml").exists()
        raw_override = yaml.safe_load(override_file.read_text(encoding="utf-8"))
        assert raw_override == {"ros": {"intervention": {"max_arm_velocity_rad_s": 1.65}}}

        # 3. Reload picks up saved override while factory defaults remain at 0.9.
        reloaded_store = ConfigStore(cfg_path)
        reloaded = reloaded_store.load()
        assert reloaded["ros"]["intervention"]["max_arm_velocity_rad_s"] == 1.65
        assert reloaded["camera"]["fps"] == 20
        defaults = resolve_safety_tuning_defaults(reloaded, cfg_path.parent, profile_override="x1")
        assert defaults["defaults"]["ros.intervention.max_arm_velocity_rad_s"] == 0.9
    finally:
        bot_dir.chmod(0o755)
        mw_file.chmod(0o644)

    # 4. Simulate dpkg upgrade to v2 updating camera.fps & subscriptions while factory max_arm_velocity=1.1.
    mw_file.write_text(
        yaml.safe_dump(
            {
                "camera": {"fps": 30},
                "ros": {
                    "intervention": {"max_arm_velocity_rad_s": 1.1},
                    "subscriptions": [{"topic": "/v2/state", "type": "std_msgs/msg/String"}],
                },
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )
    mw_file.chmod(0o444)
    bot_dir.chmod(0o555)
    try:
        upgraded_store = ConfigStore(cfg_path)
        upgraded = upgraded_store.load()
        # Untouched v2 factory upgrades shine through automatically!
        assert upgraded["camera"]["fps"] == 30
        assert [s["topic"] for s in upgraded["ros"]["subscriptions"]] == ["/v2/state"]
        # User's sparse delta is preserved.
        assert upgraded["ros"]["intervention"]["max_arm_velocity_rad_s"] == 1.65

        # 5. Resetting customized value back to v2 factory default removes the override file cleanly.
        upgraded["ros"]["intervention"]["max_arm_velocity_rad_s"] = 1.1
        upgraded_store.save(upgraded)
        assert not override_file.exists()
    finally:
        bot_dir.chmod(0o755)
        mw_file.chmod(0o644)


def test_deb_readonly_overrides_are_scoped_by_profile_root_and_root_safe(tmp_path: Path, monkeypatch):
    root_a = tmp_path / "tree_a/robots"
    root_b = tmp_path / "tree_b/robots"
    for r, vel in ((root_a, 0.7), (root_b, 1.2)):
        d = r / "x1"
        d.mkdir(parents=True)
        (d / "middleware.yaml").write_text(
            yaml.safe_dump({"ros": {"intervention": {"max_arm_velocity_rad_s": vel}}}, sort_keys=False),
            encoding="utf-8",
        )
    runtime_dir = tmp_path / "runtime"
    monkeypatch.setenv("HC_TELEOP_RUNTIME_DIR", str(runtime_dir))
    monkeypatch.setenv("HC_PROFILE_READONLY_OVERRIDE", "1")

    cfg_path = tmp_path / "config.yaml"
    store = ConfigStore(cfg_path)
    cfg = store.load()
    cfg["robot_profiles"] = {"root": str(root_a), "active": "x1"}
    cfg = store.save(cfg)
    cfg["ros"]["intervention"]["max_arm_velocity_rad_s"] = 1.85
    store.save(cfg)

    # Switching robot_profiles.root to tree_b with the same profile id "x1" must NOT apply tree_a's override.
    cfg["robot_profiles"] = {"root": str(root_b), "active": "x1"}
    switched = store.save(cfg)
    assert switched["ros"]["intervention"]["max_arm_velocity_rad_s"] == 1.2

    # Simulate running as root (geteuid() == 0) with writable tree_a: existing override is STILL respected,
    # and /opt-like paths do not get mutated in place.
    monkeypatch.delenv("HC_PROFILE_READONLY_OVERRIDE", raising=False)
    monkeypatch.setattr("middleware.core.config.os.geteuid", lambda: 0, raising=False)
    cfg_back = store.load()
    cfg_back["robot_profiles"] = {"root": str(root_a), "active": "x1"}
    loaded_as_root = store.apply_profile(cfg_back)
    assert loaded_as_root["ros"]["intervention"]["max_arm_velocity_rad_s"] == 1.85
    # Underlying factory file in tree_a was never mutated.
    assert yaml.safe_load((root_a / "x1/middleware.yaml").read_text(encoding="utf-8"))["ros"]["intervention"][
        "max_arm_velocity_rad_s"
    ] == 0.7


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


@pytest.mark.parametrize("bad_val", [float("nan"), float("inf"), float("-inf"), True, False, 12.5, "abc"])
def test_camera_and_stream_dimensions_reject_non_finite_and_bool(bad_val):
    for field in ("width", "height", "fps"):
        with pytest.raises(ConfigError, match=f"camera\\.{field}"):
            validate_config({"camera": {field: bad_val}})
        with pytest.raises(ConfigError, match=f"camera\\.streams\\[0\\]\\.{field}"):
            validate_config(
                {
                    "camera": {
                        "streams": [
                            {
                                "id": "cam0",
                                "topic": "/cam/color/image_raw",
                                "type": "sensor_msgs/msg/Image",
                                field: bad_val,
                            }
                        ]
                    }
                }
            )
