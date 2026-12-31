#!/usr/bin/env python3
"""Headless PyBullet + isolated ROS 2 quantitative smoke probe (`hc-smoke v1`).

Exercises the production control stack end-to-end on a localhost-isolated ROS 2
domain (never touching real-robot LAN domain 14):
  1. Launches `simulation/general_sim_robot_control_node_ros2.py --headless`
     with production `/io_teleop/* -> /{observation,action,control,status}/*`
     remappings.
  2. Launches `MiddlewareRuntime` with `isolated_control_process=True` (real
     `ControlProcess`, `command_mux`, `SafetyController`, and `RosBridge`).
  3. Runs deterministic `standard-teleop-safety-v1` scenario:
     - Pre-enable gating check (must forward 0 messages while disabled).
     - Explicit `/api/safety/resume` + smooth sinusoidal arm trajectory at
       `--rate-hz` (measures `control_hz`, `jitter_p99_ms`, `tracking_mae_rad`).
     - Software `/api/safety/stop` latency (`estop_stop_ms`) + post-stop stale
       command leak verification (`stale_leak_count`).
     - Real PyBullet self-collision guard probe via `adapters.core.collision_guard`
       (`collision_blocks`).
  4. Prints an `hc-smoke v1` block for PR descriptions (`tools/ci/pr_check.py`)
     and optionally writes JSON for `tools/ci/metric_gate.py`.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import signal
import statistics
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Mapping, Sequence

import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[2]
SCENARIO_NAME = "standard-teleop-safety-v1"
FORBIDDEN_DOMAINS = frozenset({14})
RUNTIME_DIRTY_PATHS = ("middleware", "adapters", "simulation", "interfaces", "run.sh")


def compute_jitter_p99_ms(timestamps_sec: Sequence[float]) -> float:
    """Return 99th-percentile absolute deviation from median inter-message period (ms)."""
    if len(timestamps_sec) < 3:
        return 0.0
    dts_ms = [(timestamps_sec[i] - timestamps_sec[i - 1]) * 1000.0 for i in range(1, len(timestamps_sec))]
    med = statistics.median(dts_ms)
    devs = sorted(abs(dt - med) for dt in dts_ms)
    idx = min(len(devs) - 1, int(math.ceil(0.99 * len(devs))) - 1)
    return round(devs[idx], 3)


def compute_tracking_mae(samples: Sequence[tuple[Mapping[str, float], Mapping[str, float]]]) -> float:
    """Compute mean absolute joint error (rad) across paired (target, observed) snapshots."""
    errors: list[float] = []
    for target, observed in samples:
        for name, tgt_val in target.items():
            if name in observed:
                errors.append(abs(float(tgt_val) - float(observed[name])))
    if not errors:
        return 0.0
    return round(sum(errors) / len(errors), 5)


def git_commit_and_dirty(root: Path = PROJECT_ROOT) -> tuple[str, bool]:
    """Return `(head_sha, has_uncommitted_runtime_changes)`."""
    sha = subprocess.check_output(
        ["git", "-C", str(root), "rev-parse", "HEAD"],
        text=True,
        stderr=subprocess.PIPE,
    ).strip()
    porcelain = subprocess.check_output(
        ["git", "-C", str(root), "status", "--porcelain", "--untracked-files=no", "--", *RUNTIME_DIRTY_PATHS],
        text=True,
        stderr=subprocess.PIPE,
    ).strip()
    return sha, bool(porcelain)


def load_profile_spec(profile_dir: Path) -> dict[str, Any]:
    """Load joint names, initial positions, URDF path, and arm roots for a profile."""
    cfg_path = profile_dir / "arm_teleop.yaml"
    if not cfg_path.is_file():
        cfg_path = profile_dir / "vr_configs.yml"
    if not cfg_path.is_file():
        raise FileNotFoundError(f"Profile config missing in {profile_dir}")
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
    robot_cfg = cfg.get("robot") if isinstance(cfg.get("robot"), dict) else {}
    urdf_rel = cfg.get("urdf_path") or robot_cfg.get("urdf_path")
    if not urdf_rel:
        raise ValueError(f"urdf_path missing in {cfg_path}")
    urdf_path = (profile_dir / urdf_rel).resolve()

    arms = cfg.get("arms") or {}
    arm_joints: list[str] = []
    arm_roots: dict[str, str] = {}
    for side in ("right", "left"):
        side_cfg = arms.get(side) or {}
        names = list(side_cfg.get("joint_names") or [])
        arm_joints.extend(names)
        root_link = side_cfg.get("generic_task_base_link") or side_cfg.get("base_link")
        if root_link:
            arm_roots[side] = str(root_link)

    init_map_raw = robot_cfg.get("initial_joints") or cfg.get("initial_joints") or {}
    initial_joints = {str(k): float(v) for k, v in init_map_raw.items()} if isinstance(init_map_raw, dict) else {}
    for name in arm_joints:
        initial_joints.setdefault(name, 0.0)

    return {
        "config_path": cfg_path,
        "urdf_path": urdf_path,
        "arm_joints": arm_joints,
        "arm_roots": arm_roots,
        "initial_joints": initial_joints,
    }


def format_smoke_block(result: Mapping[str, Any]) -> str:
    """Format a machine-parseable `hc-smoke v1` block matching `tools/ci/pr_check.py`."""
    commit_str = str(result["commit"])
    if result.get("dirty"):
        commit_str += " (uncommitted changes)"
    lines = [
        "```",
        "hc-smoke v1",
        f"commit: {commit_str}",
        f"profile: {result['profile']}",
        f"scenario: {result['scenario']}",
        f"seconds: {result['seconds']}",
        f"exit: {result['exit']}",
        f"control_hz: {float(result['control_hz']):.2f}",
        f"jitter_p99_ms: {float(result['jitter_p99_ms']):.3f}",
        f"tracking_mae_rad: {float(result['tracking_mae_rad']):.5f}",
        f"estop_stop_ms: {float(result['estop_stop_ms']):.2f}",
        f"stale_leak_count: {int(result['stale_leak_count'])}",
        f"collision_blocks: {int(result['collision_blocks'])}",
        f"crashes: {int(result['crashes'])}",
        "```",
    ]
    return "\n".join(lines)


def run_collision_guard_probe(spec: Mapping[str, Any]) -> int:
    """Verify real `adapters.core.collision_guard` detects an induced self-collision."""
    import pybullet as bullet

    sys.path.insert(0, str(PROJECT_ROOT))
    from adapters.core.collision_guard import collision_for_command, initialize_collision_safety

    client = bullet.connect(bullet.DIRECT)
    if client < 0:
        raise RuntimeError("Failed to connect PyBullet DIRECT client for collision probe")
    try:
        robot_id = bullet.loadURDF(
            str(spec["urdf_path"]),
            basePosition=[0.0, 0.0, 0.0],
            useFixedBase=True,
            physicsClientId=client,
        )
        joint_by_name: dict[str, int] = {}
        dof_by_joint: dict[int, int] = {}
        parent_by_link: dict[int, int] = {}
        link_by_name: dict[str, int] = {}
        link_name_by_index: dict[int, str] = {-1: bullet.getBodyInfo(robot_id, physicsClientId=client)[0].decode("utf-8")}
        link_by_name[link_name_by_index[-1]] = -1

        dof_idx = 0
        for j in range(bullet.getNumJoints(robot_id, physicsClientId=client)):
            info = bullet.getJointInfo(robot_id, j, physicsClientId=client)
            j_name = info[1].decode("utf-8")
            j_type = info[2]
            link_name = info[12].decode("utf-8")
            parent_idx = int(info[16])
            joint_by_name[j_name] = j
            parent_by_link[j] = parent_idx
            link_by_name[link_name] = j
            link_name_by_index[j] = link_name
            if j_type in (bullet.JOINT_REVOLUTE, bullet.JOINT_PRISMATIC):
                dof_by_joint[j] = dof_idx
                dof_idx += 1

        for name, val in spec["initial_joints"].items():
            if name in joint_by_name:
                bullet.resetJointState(robot_id, joint_by_name[name], float(val), physicsClientId=client)

        class _Logger:
            def info(self, _msg: str) -> None:
                pass

            def warn(self, _msg: str) -> None:
                pass

        class _GuardNode:
            def __init__(self) -> None:
                self.physics_client = client
                self.robot_id = robot_id
                self.urdf_path = spec["urdf_path"]
                self.parent_by_link = parent_by_link
                self.joint_by_name = joint_by_name
                self.dof_by_joint = dof_by_joint
                self.link_by_name = link_by_name
                self.link_name_by_index = link_name_by_index
                self.initial_joints = dict(spec["initial_joints"])
                self.generic_task_base_indices = {
                    side: link_by_name[link] for side, link in spec["arm_roots"].items() if link in link_by_name
                }
                self.control = {"collision_ignore_graph_distance": 2}
                self.collision_enabled = True
                self.collision_min_distance = 0.03
                self.collision_home_tolerance = 0.005
                self.collision_escape_epsilon = 0.002
                self.collision_check_intra_arm = True
                self.collision_check_inter_arm = True
                self.collision_check_arm_body = True
                self.collision_clearances: dict[tuple[int, int], float] = {}
                self.collision_pairs: list[tuple[int, int]] = []
                self.collision_links: set[int] = set()
                self._logger = _Logger()

            def get_logger(self) -> _Logger:
                return self._logger

        node = _GuardNode()
        if "right" not in node.generic_task_base_indices or "left" not in node.generic_task_base_indices:
            return 0
        initialize_collision_safety(node)

        # Sweep deterministic inward shoulder/elbow poses to induce a real arm-body or inter-arm collision.
        arm_joints = list(spec["arm_joints"])
        blocks = 0
        candidate_offsets = (
            (0.0, -1.2, 0.0, 1.5),
            (0.0, 1.2, 0.0, 1.5),
            (1.2, -1.0, 0.8, 1.8),
            (-1.2, 1.0, -0.8, 1.8),
            (0.8, -1.4, 1.2, 2.0),
            (-0.8, 1.4, -1.2, 2.0),
        )
        half = len(arm_joints) // 2
        right_j = arm_joints[:half]
        left_j = arm_joints[half:]
        for o0, o1, o2, o3 in candidate_offsets:
            cmd = dict(spec["initial_joints"])
            for idx, delta in enumerate((o0, o1, o2, o3)):
                if idx < len(right_j):
                    cmd[right_j[idx]] = cmd.get(right_j[idx], 0.0) + delta
                if idx < len(left_j):
                    cmd[left_j[idx]] = cmd.get(left_j[idx], 0.0) - delta
            if collision_for_command(node, cmd) is not None:
                blocks += 1
                break
        return blocks
    finally:
        if bullet.isConnected(client):
            bullet.disconnect(client)


def _sim_remappings() -> list[str]:
    return [
        "--ros-args",
        "-r", "/io_teleop/joint_states:=/observation/joint_states",
        "-r", "/io_teleop/joint_cmd:=/action/joint_states",
        "-r", "/io_teleop/target_joint_from_vr:=/control/solver/target_joint_from_vr",
        "-r", "/io_teleop/target_finger_joints:=/action/hands/joint_targets",
        "-r", "/io_teleop/target_ee_poses:=/action/ee_poses",
        "-r", "/io_teleop/target_gripper_status:=/action/hands/gripper_status",
        "-r", "/io_teleop/hardware_ready:=/status/hardware/ready",
    ]


def _stop_subprocess(proc: subprocess.Popen[str]) -> None:
    if proc.poll() is not None:
        return
    try:
        proc.send_signal(signal.SIGTERM)
        proc.wait(timeout=4.0)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            proc.kill()
            proc.wait(timeout=2.0)
        except Exception:
            pass


def run_live_smoke(
    *,
    profile: str,
    seconds: int,
    domain_id: int,
    rate_hz: float,
    startup_timeout: float,
) -> dict[str, Any]:
    """Run headless PyBullet + isolated MiddlewareRuntime closed-loop smoke test."""
    if domain_id in FORBIDDEN_DOMAINS:
        raise ValueError(f"Refusing to run smoke test on real-robot domain {domain_id}")

    profile_dir = (PROJECT_ROOT / "adapters" / "robots" / profile).resolve()
    spec = load_profile_spec(profile_dir)
    commit, dirty = git_commit_and_dirty(PROJECT_ROOT)

    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    os.environ["HC_RUNTIME_MODE"] = "teleop"
    os.environ["HC_MANAGED_CONTROL"] = "0"
    os.environ.pop("HC_ROBOT_NAME", None)
    os.environ.pop("HC_ISOLATED_CONTROL_PROCESS", None)

    if str(PROJECT_ROOT) not in sys.path:
        sys.path.insert(0, str(PROJECT_ROOT))
    if str(PROJECT_ROOT / "upload_client") not in sys.path:
        sys.path.insert(0, str(PROJECT_ROOT / "upload_client"))
    deps_dir = PROJECT_ROOT / ".deps"
    if deps_dir.is_dir() and str(deps_dir) not in sys.path:
        sys.path.insert(0, str(deps_dir))

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from aiohttp.test_utils import TestClient, TestServer
    import middleware.core.app as app_module
    from middleware.core.app import MiddlewareRuntime
    from middleware.core.config import ConfigStore, validate_config

    sim_env = os.environ.copy()
    sim_env["ROS_LOCALHOST_ONLY"] = "1"
    sim_env["ROS_DOMAIN_ID"] = str(domain_id)
    sim_env["PYTHONUNBUFFERED"] = "1"
    sim_cmd = [
        sys.executable,
        str(PROJECT_ROOT / "simulation" / "general_sim_robot_control_node_ros2.py"),
        "--profile",
        str(profile_dir),
        "--headless",
        *_sim_remappings(),
    ]
    sim_proc = subprocess.Popen(
        sim_cmd,
        cwd=str(PROJECT_ROOT),
        env=sim_env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )

    ready_event = threading.Event()
    sim_lines: list[str] = []

    def _drain_sim() -> None:
        assert sim_proc.stdout is not None
        for line in sim_proc.stdout:
            sim_lines.append(line.rstrip("\n"))
            if "HC_SIMULATION_READY" in line:
                ready_event.set()

    drain_thread = threading.Thread(target=_drain_sim, daemon=True)
    drain_thread.start()

    crashes = 0
    stale_leak_count = 0
    action_timestamps: list[float] = []
    tracking_pairs: list[tuple[dict[str, float], dict[str, float]]] = []
    estop_stop_ms = 0.0
    collision_blocks = 0
    active_elapsed = float(seconds)

    probe_ctx = None
    probe_node = None
    executor = None
    spin_stop = threading.Event()
    spin_thread = None

    try:
        if not ready_event.wait(timeout=startup_timeout):
            tail = "\n".join(sim_lines[-20:])
            raise RuntimeError(f"Headless PyBullet did not emit HC_SIMULATION_READY within {startup_timeout}s:\n{tail}")
        if sim_proc.poll() is not None:
            raise RuntimeError(f"Headless PyBullet exited early with code {sim_proc.returncode}")

        lock = threading.Lock()
        latest_obs: dict[str, float] = {}
        latest_cmd: dict[str, float] = {}
        phase = {"mode": "pre_enable"}

        class _SmokeProbeNode(Node):
            def __init__(self, context: Any) -> None:
                super().__init__(f"hc_smoke_probe_{os.getpid()}", context=context)
                self.vr_pub = self.create_publisher(JointState, "/control/vr/joint_states", 10)
                self.create_subscription(JointState, "/action/joint_states", self._on_action, 50)
                self.create_subscription(JointState, "/observation/joint_states", self._on_obs, 50)

            def _on_action(self, msg: JointState) -> None:
                now = time.monotonic()
                with lock:
                    m = phase["mode"]
                    if m in ("pre_enable", "post_stop"):
                        nonlocal stale_leak_count
                        stale_leak_count += 1
                    elif m == "active":
                        action_timestamps.append(now)

            def _on_obs(self, msg: JointState) -> None:
                with lock:
                    for name, pos in zip(msg.name, msg.position):
                        latest_obs[name] = float(pos)

            def publish_vr(self, targets: Mapping[str, float]) -> None:
                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = list(targets.keys())
                msg.position = [float(targets[k]) for k in msg.name]
                self.vr_pub.publish(msg)
                with lock:
                    latest_cmd.clear()
                    latest_cmd.update({k: float(v) for k, v in targets.items()})

        with tempfile.TemporaryDirectory(prefix="hc-smoke-") as tmp_str:
            tmp_path = Path(tmp_str)
            os.environ["HC_MIDDLEWARE_LOG_DIR"] = str(tmp_path / "logs")
            config = validate_config({
                "robot_profiles": {"active": ""},
                "vr": {"enabled": False},
                "camera": {"enabled": False},
                "ros": {
                    "enabled": True,
                    "domain_id": domain_id,
                    "isolated_control_process": True,
                    "intervention": {"legacy_topics": False},
                    "command_mux": {
                        "enabled": True,
                        "source": "vr",
                        "vr_topic": "/control/vr/joint_states",
                        "output_topic": "/action/joint_states",
                        "hardware_ready_topic": "/status/hardware/ready",
                    },
                    "recording": {"directory": str(tmp_path / "records")},
                    "subscriptions": [
                        {"topic": "/observation/joint_states", "type": "sensor_msgs/msg/JointState", "outputs": []},
                        {"topic": "/action/joint_states", "type": "sensor_msgs/msg/JointState", "outputs": []},
                    ],
                },
                "uploads": {"queue_directory": str(tmp_path / "uploads")},
            })
            store = ConfigStore(tmp_path / "config.yaml")
            store.save(config)
            runtime = MiddlewareRuntime(config, tmp_path)
            orig_cls = app_module.MiddlewareRuntime
            app_module.MiddlewareRuntime = lambda *_a, **_kw: runtime  # type: ignore[assignment]

            async def _run_scenario() -> None:
                nonlocal estop_stop_ms, active_elapsed, probe_ctx, probe_node, executor, spin_thread
                app = app_module.create_app(store)
                async with TestClient(TestServer(app)) as client:
                    # Start isolated probe context AFTER MiddlewareRuntime spawns ControlProcess.
                    probe_ctx = rclpy.Context()
                    probe_ctx.init()
                    probe_node = _SmokeProbeNode(context=probe_ctx)
                    executor = SingleThreadedExecutor(context=probe_ctx)
                    executor.add_node(probe_node)

                    def _spin() -> None:
                        while not spin_stop.is_set() and probe_ctx.ok():
                            try:
                                executor.spin_once(timeout_sec=0.01)
                            except Exception:
                                break

                    spin_thread = threading.Thread(target=_spin, daemon=True)
                    spin_thread.start()
                    # Exercise the same full startup interval as an operator, with
                    # the probe still counting any premature commands as leaks.
                    deadline = time.monotonic() + startup_timeout
                    while time.monotonic() < deadline:
                        with lock:
                            has_obs = bool(latest_obs)
                        st = runtime.ros.status()
                        if (st.get("state") == "running" and has_obs
                                and runtime.startup_readiness.status()["ready"]):
                            break
                        await asyncio.sleep(0.05)
                    else:
                        raise RuntimeError(f"Startup readiness timed out: {runtime.startup_readiness.status()}")

                    with lock:
                        base_pose = {
                            j: latest_obs.get(j, spec["initial_joints"].get(j, 0.0))
                            for j in spec["arm_joints"]
                        }

                    # Stage 1: Pre-enable gating check (must block all VR commands while OFF).
                    with lock:
                        phase["mode"] = "pre_enable"
                    for _ in range(10):
                        probe_node.publish_vr({k: v + 0.05 for k, v in base_pose.items()})
                        await asyncio.sleep(0.04)
                    await asyncio.sleep(0.1)

                    # Stage 2: Explicit resume + smooth sinusoidal closed-loop tracking.
                    resp = await client.post("/api/safety/resume", json={"reason": "hc-smoke resume"})
                    if resp.status != 202:
                        raise RuntimeError(f"/api/safety/resume returned HTTP {resp.status}")
                    resume_deadline = time.monotonic() + 3.0
                    while not runtime.ros.status().get("command_mux", {}).get("output_enabled"):
                        if time.monotonic() >= resume_deadline:
                            raise RuntimeError("command_mux did not enable output after /api/safety/resume")
                        await asyncio.sleep(0.01)

                    with lock:
                        phase["mode"] = "active"
                    dt = 1.0 / max(10.0, rate_hz)
                    t_start = time.monotonic()
                    next_tick = t_start
                    settle_sec = min(1.5, seconds * 0.25)
                    while True:
                        now = time.monotonic()
                        elapsed = now - t_start
                        if elapsed >= seconds:
                            break
                        wave = 0.08 * math.sin(2.0 * math.pi * 0.25 * elapsed)
                        target = {
                            j: base_pose[j] + (wave if idx % 3 == 0 else 0.5 * wave)
                            for idx, j in enumerate(spec["arm_joints"])
                        }
                        probe_node.publish_vr(target)
                        if elapsed >= settle_sec:
                            with lock:
                                if latest_obs:
                                    tracking_pairs.append((dict(target), dict(latest_obs)))
                        next_tick += dt
                        sleep_for = next_tick - time.monotonic()
                        if sleep_for > 0:
                            await asyncio.sleep(sleep_for)
                    active_elapsed = max(0.001, time.monotonic() - t_start)

                    # Stage 3: Software e-stop latency + post-stop stale leak check.
                    with lock:
                        phase["mode"] = "stopping"
                    t_stop = time.monotonic()
                    stop_resp = await client.post("/api/safety/stop", json={"reason": "hc-smoke estop"})
                    if stop_resp.status != 202:
                        raise RuntimeError(f"/api/safety/stop returned HTTP {stop_resp.status}")
                    stop_deadline = time.monotonic() + 2.0
                    while runtime.ros.status().get("command_mux", {}).get("output_enabled"):
                        if time.monotonic() >= stop_deadline:
                            raise RuntimeError("command_mux remained enabled after /api/safety/stop")
                        await asyncio.sleep(0.005)
                    estop_stop_ms = (time.monotonic() - t_stop) * 1000.0

                    # Brief DDS flush grace before verifying zero post-stop stale leaks.
                    await asyncio.sleep(0.08)
                    with lock:
                        phase["mode"] = "post_stop"
                    for _ in range(15):
                        probe_node.publish_vr({k: v + 0.12 for k, v in base_pose.items()})
                        await asyncio.sleep(0.03)
                    await asyncio.sleep(0.05)
                    with lock:
                        phase["mode"] = "done"

            try:
                asyncio.run(_run_scenario())
            finally:
                app_module.MiddlewareRuntime = orig_cls  # type: ignore[assignment]

        # Stage 4: Self-collision guard verification on the profile URDF.
        collision_blocks = run_collision_guard_probe(spec)

        if sim_proc.poll() is not None and sim_proc.returncode != 0:
            crashes += 1
    except Exception:
        crashes += 1
        raise
    finally:
        spin_stop.set()
        if spin_thread is not None:
            spin_thread.join(timeout=2.0)
        if executor is not None and probe_node is not None:
            try:
                executor.remove_node(probe_node)
                probe_node.destroy_node()
            except Exception:
                pass
        if probe_ctx is not None and probe_ctx.ok():
            try:
                probe_ctx.shutdown()
            except Exception:
                pass
        _stop_subprocess(sim_proc)
        drain_thread.join(timeout=2.0)

    control_hz = len(action_timestamps) / active_elapsed if active_elapsed > 0 else 0.0
    jitter_p99_ms = compute_jitter_p99_ms(action_timestamps)
    tracking_mae_rad = compute_tracking_mae(tracking_pairs)

    return {
        "commit": commit,
        "dirty": dirty,
        "profile": profile,
        "scenario": SCENARIO_NAME,
        "seconds": seconds,
        "exit": 0 if crashes == 0 else 1,
        "control_hz": round(control_hz, 2),
        "jitter_p99_ms": jitter_p99_ms,
        "tracking_mae_rad": tracking_mae_rad,
        "estop_stop_ms": round(estop_stop_ms, 2),
        "stale_leak_count": stale_leak_count,
        "collision_blocks": collision_blocks,
        "crashes": crashes,
    }


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--profile", default="x1", help="Built-in robot profile under adapters/robots/ (default: x1)")
    parser.add_argument("--seconds", type=int, default=8, help="Active closed-loop tracking duration in seconds (default: 8)")
    parser.add_argument("--rate-hz", type=float, default=100.0, help="Target VR command rate in Hz (default: 100)")
    parser.add_argument("--domain", type=int, default=229, help="Isolated localhost ROS_DOMAIN_ID (default: 229, never 14)")
    parser.add_argument("--startup-timeout", type=float, default=30.0, help="PyBullet startup timeout in seconds")
    parser.add_argument("--json-out", type=Path, help="Optional path to write JSON metrics for tools/ci/metric_gate.py")
    args = parser.parse_args(argv)

    result = run_live_smoke(
        profile=args.profile,
        seconds=args.seconds,
        domain_id=args.domain,
        rate_hz=args.rate_hz,
        startup_timeout=args.startup_timeout,
    )
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    print("\n" + format_smoke_block(result), flush=True)
    return 0 if result["exit"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
