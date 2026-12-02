"""Run the real entry script through profile selection without starting a ROS node."""

import json
import os
from pathlib import Path
import shutil
import subprocess

import pytest

from middleware.platform_device.startup import startup_profile


ROOT = Path(__file__).resolve().parents[1]


def write_device(path, token, profile="HC_REALMAN"):
    path.parent.mkdir(parents=True, exist_ok=True)
    cfg = {"base_url": "http://127.0.0.1", "name": "display-only", "mode": "live",
           "video_source": "gateway", "token_file": str(token)}
    if profile:
        cfg["robot_profile"] = profile
    path.write_text(json.dumps(cfg))


@pytest.fixture
def launcher(tmp_path):
    if not Path("/opt/ros/humble/setup.bash").is_file():
        pytest.skip("entry script requires ROS Humble environment")
    app = tmp_path / "checkout"
    tools = app / "tools/runtime"
    tools.mkdir(parents=True)
    # This fixture contains neither a service launcher nor a robot driver.
    (tools / "verify_checkout.py").write_text("# verified fixture\n")
    middleware = app / "middleware"
    middleware.mkdir()
    (middleware / "__init__.py").write_text(f"__path__.append({str(ROOT / 'middleware')!r})")
    real_cli = ROOT / "middleware/profile_cli.py"
    (middleware / "profile_cli.py").write_text(
        "import json, os, runpy, sys\n"
        "from pathlib import Path\n"
        f"load_selection = runpy.run_path({str(real_cli)!r})['load_selection']\n"
        "if __name__ == '__main__':\n"
        "    selection, _ = load_selection(Path(sys.argv[-1]))\n"
        "    state = dict(profile=selection, device=os.getenv('HC_TELEOP_DEVICE_CONFIG'),\n"
        "                 initial_disable=os.getenv('HC_CONTROL_START_DISABLED'), motion=os.getenv('HC_MOTION_INSTALL'))\n"
        "    Path(os.environ['TEST_STATE']).write_text(json.dumps(state))\n"
        "    sys.exit(74)\n"
    )
    shutil.copy2(ROOT / "run.sh", app / "run.sh")
    shutil.copy2(ROOT / "middleware/config.yaml", middleware / "config.yaml")
    home = tmp_path / "home"
    device = home / ".config/hc-platform-teleop/live.json"
    token = home / "site token"
    write_device(device, token)
    token.write_text("fixture only")
    marker = tmp_path / "state.json"

    def run(*args, expected_code=74, **overrides):
        env = dict(HOME=str(home), PATH=os.defpath, LANG="C.UTF-8", HC_WIFI_PREFLIGHT="0",
                   ROS_DOMAIN_ID="222", TEST_STATE=str(marker), **overrides)
        result = subprocess.run([str(app / "run.sh"), *args], cwd=app, env=env, capture_output=True,
                                text=True, timeout=10)
        assert result.returncode == expected_code, result.stderr
        return json.loads(marker.read_text()) if expected_code == 74 else result.stderr

    return run, device, token


def test_bound_realman_is_selected_by_plain_teleop_but_not_sim(launcher):
    run, device, _ = launcher
    assert run("teleop") == {"profile": "HC_REALMAN", "device": str(device), "initial_disable": "1", "motion": None}
    assert run("sim")["device"] is None
    assert run("teleop", HC_TELEOP_DEVICE_CONFIG="")["device"] == ""


def test_explicit_device_and_robot_selections_take_precedence(launcher, tmp_path):
    run, _, token = launcher
    other = tmp_path / "explicit.json"
    write_device(other, token, "site_b")
    assert run("teleop", HC_TELEOP_DEVICE_CONFIG=str(other))["profile"] == "site_b"
    forced = run("teleop", HC_TELEOP_DEVICE_CONFIG=str(other), HC_ROBOT_NAME="configured")
    assert (forced["profile"], forced["device"]) == ("configured", str(other))
    custom = tmp_path / "alternate.yaml"
    custom.write_text("robot_profiles: {active: custom, root: robots}\n")
    explicit = run("teleop", "--config", str(custom))
    assert (explicit["profile"], explicit["device"]) == ("custom", None)
    assert run("teleop", HC_MIDDLEWARE_CONFIG=str(custom))["device"] is None
    assert run("teleop", HC_ROBOT_NAME="other")["device"] is None


def test_ordinary_lan_without_binding_or_token(launcher):
    run, device, token = launcher
    token.unlink()
    assert run("teleop")["device"] is None
    token.touch()
    assert run("teleop")["device"] is None
    device.unlink()
    assert run("teleop")["device"] is None


def test_xdg_config_home_can_select_site_binding(launcher, tmp_path):
    run, _, token = launcher
    xdg = tmp_path / "config elsewhere"
    path = xdg / "hc-platform-teleop/live.json"
    write_device(path, token)
    result = run("teleop", XDG_CONFIG_HOME=str(xdg))
    assert (result["device"], result["profile"]) == (str(path), "HC_REALMAN")


def test_only_automatic_live_configs_with_unambiguous_profile_are_used(tmp_path):
    token = tmp_path / "token"
    device = tmp_path / "live.json"
    token.write_text("fixture only")
    write_device(device, token, None)
    kwargs = dict(explicit_device=False, selected_profile="default", explicit_profile=False)
    assert startup_profile(json.loads(device.read_text()), **kwargs) is None
    assert startup_profile(json.loads(device.read_text()), **dict(kwargs, explicit_profile=True)) == "default"
    cfg = json.loads(device.read_text())
    cfg.update(mode="observe", robot_profile="default")
    device.write_text(json.dumps(cfg))
    assert startup_profile(json.loads(device.read_text()), **kwargs) is None
    assert startup_profile(json.loads(device.read_text()), **dict(kwargs, explicit_device=True)) == "default"


def test_motion_overlay_belongs_to_selected_site_and_yields_to_explicit_settings(launcher, tmp_path):
    run, device, _ = launcher
    overlay = tmp_path / "site overlay"
    overlay.mkdir()
    (overlay / "setup.bash").touch()
    cfg = json.loads(device.read_text())
    device.write_text(json.dumps({**cfg, "motion_install": str(overlay)}))
    assert run("teleop")["motion"] == str(overlay)
    assert run("teleop", HC_MOTION_INSTALL="/explicit")["motion"] == "/explicit"
    assert run("sim")["motion"] is None
    assert run("teleop", HC_ROBOT_NAME="other")["motion"] is None
    assert run("teleop", HC_TELEOP_DEVICE_CONFIG=str(device), HC_ROBOT_NAME="other")["motion"] is None
    device.write_text(json.dumps({**cfg, "mode": "observe", "motion_install": str(overlay)}))
    assert run("teleop", HC_TELEOP_DEVICE_CONFIG=str(device))["motion"] is None
    device.write_text(json.dumps({**cfg, "motion_install": "relative/overlay"}))
    assert "absolute local overlay" in run("teleop", expected_code=1)
    assert run("teleop", HC_MOTION_INSTALL="/explicit")["motion"] == "/explicit"
