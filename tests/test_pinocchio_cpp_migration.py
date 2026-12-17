"""End-to-end regression tests for C++ Pinocchio FK/IK, recording twist, and hc_pinocchio_sim_node."""
from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

PROJECT = Path(__file__).resolve().parents[1]


def test_urdf_arm_kinematics_uses_cpp_pinocchio_with_exact_parity():
    import yaml
    from middleware.core.recording.arm_kinematics import UrdfArmKinematics

    rng = np.random.default_rng(20261217)
    for robot in ("x1", "x1l"):
        profile_dir = PROJECT / "adapters" / "robots" / robot
        teleop = yaml.safe_load((profile_dir / "arm_teleop.yaml").read_text())
        urdf = (profile_dir / teleop["robot"]["urdf_path"]).resolve()
        ee_links = {
            side: str(teleop["arms"][side]["ee_link"])
            for side in ("left", "right")
        }
        kin = UrdfArmKinematics(urdf, "base_link", ee_links)
        assert kin._cpp_kin is not None, f"C++ PinocchioArmKinematics not loaded for {robot}"
        kin_py = UrdfArmKinematics(urdf, "base_link", ee_links)
        kin_py._cpp_kin = None

        joint_names = sorted(
            {name for names in kin.required_joints.values() for name in names}
        )
        for _ in range(40):
            positions = {name: float(rng.uniform(-1.5, 1.5)) for name in joint_names}
            velocities = {name: float(rng.uniform(-2.0, 2.0)) for name in joint_names}

            for arm in ("left", "right"):
                p_cpp, q_cpp = kin.fk(arm, positions)
                p_py, q_py = kin_py.fk(arm, positions)
                np.testing.assert_allclose(p_cpp, p_py, atol=1e-12, rtol=1e-12)
                dot = abs(sum(a * b for a, b in zip(q_cpp, q_py)))
                assert abs(dot - 1.0) < 1e-12

                (p_cpp2, q_cpp2), (v_cpp, w_cpp) = kin.fk_and_twist(arm, positions, velocities)
                (p_py2, q_py2), (v_py, w_py) = kin_py.fk_and_twist(arm, positions, velocities)
                np.testing.assert_allclose(p_cpp2, p_py2, atol=1e-12, rtol=1e-12)
                np.testing.assert_allclose(v_cpp, v_py, atol=1e-12, rtol=1e-12)
                np.testing.assert_allclose(w_cpp, w_py, atol=1e-12, rtol=1e-12)
                dot2 = abs(sum(a * b for a, b in zip(q_cpp2, q_py2)))
                assert abs(dot2 - 1.0) < 1e-12


def test_robot_arm_teleop_node_runs_with_pybullet_blocked():
    """Verify arm_controller / RobotArmTeleopNode runs 100% without pybullet in sys.modules."""
    script = """
import builtins, os, sys
import numpy as np
from pathlib import Path

real_import = builtins.__import__
def forbid_pybullet(name, *args, **kwargs):
    if name == "pybullet" or name.startswith("pybullet."):
        raise ImportError("pybullet import is forbidden in teleop controller")
    return real_import(name, *args, **kwargs)
builtins.__import__ = forbid_pybullet

os.environ["ROS_DOMAIN_ID"] = "197"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["HC_RUNTIME_MODE"] = "simulation"

import rclpy
from adapters.core.arm_teleop_node import RobotArmTeleopNode

rclpy.init()
try:
    cfg = Path("adapters/robots/x1l/arm_teleop.yaml").resolve()
    node = RobotArmTeleopNode(str(cfg))
    assert node._pinocchio_kinematics is not None
    assert node.physics_client is None
    assert "pybullet" not in sys.modules

    # Exercise link FK, Jacobian, C++ solve_waist (must return writeable ndarray for yaw_offset), and collision guard
    torso_pos, torso_ori = node._link_pose(node.body.torso_index)
    assert torso_pos.flags.writeable and torso_ori.flags.writeable
    seed = np.array([-0.45, 0.90, -0.45, 0.0], dtype=float)
    q_waist = node._solve_waist(torso_pos + np.array([0.0, 0.0, -0.04]), torso_ori, seed)
    assert q_waist.flags.writeable, "solve_waist must return a writeable array for in-place yaw_offset clip"
    q_waist[3] = 0.02
    from adapters.core.collision_guard import collision_for_command
    assert len(q_waist) == 4 and np.all(np.isfinite(q_waist))
    assert collision_for_command(node, dict(node.initial_joints)) is None
    node.destroy_node()
finally:
    rclpy.shutdown()
assert "pybullet" not in sys.modules
"""
    env = os.environ.copy()
    env["PYTHONPATH"] = f"{PROJECT}:{PROJECT / '.deps'}:" + env.get("PYTHONPATH", "")
    subprocess.run(
        ["/usr/bin/python3", "-c", script],
        cwd=PROJECT,
        env=env,
        check=True,
        timeout=25,
    )


def test_hc_pinocchio_sim_node_ros2_end_to_end():
    """Launch native C++ hc_pinocchio_sim_node and verify 100 Hz feedback, NaN-safe cmd, base pose, reset, and viewer frames."""
    from adapters.core._pinocchio_cpp import find_pinocchio_sim_binary

    sim_bin = find_pinocchio_sim_binary(PROJECT)
    assert sim_bin is not None and sim_bin.is_file(), f"Missing hc_pinocchio_sim_node binary: {sim_bin}"

    with tempfile.TemporaryDirectory(prefix="hc-pinsim-") as tmp:
        tmp_path = Path(tmp)
        demand_file = tmp_path / "viewer.enabled"
        demand_file.touch()
        sock_path = tmp_path / "f.sock"

        frames: list[dict] = []
        stop_server = threading.Event()
        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        srv.bind(str(sock_path))
        srv.listen(2)
        srv.settimeout(0.2)

        def accept_frames():
            while not stop_server.is_set():
                try:
                    conn, _ = srv.accept()
                except socket.timeout:
                    continue
                except OSError:
                    break
                with conn:
                    buf = b""
                    conn.settimeout(0.2)
                    while not stop_server.is_set():
                        try:
                            chunk = conn.recv(65536)
                        except socket.timeout:
                            continue
                        except OSError:
                            break
                        if not chunk:
                            break
                        buf += chunk
                        while b"\n" in buf:
                            line, buf = buf.split(b"\n", 1)
                            if line.strip():
                                frames.append(json.loads(line.decode("utf-8")))

        t_srv = threading.Thread(target=accept_frames, daemon=True)
        t_srv.start()

        domain_id = "198"
        profile = PROJECT / "adapters" / "robots" / "x1l"
        bash_cmd = (
            "source /opt/ros/humble/setup.bash; "
            "if [ -f runtime/motion/install/setup.bash ]; then source runtime/motion/install/setup.bash; "
            "elif [ -f install_motion/setup.bash ]; then source install_motion/setup.bash; fi; "
            'exec "$@"'
        )
        cmd = [
            "/bin/bash",
            "-c",
            bash_cmd,
            "hc-pinsim-test",
            str(sim_bin),
            "--profile",
            str(profile),
            "--headless",
            "--viewer-demand-file",
            str(demand_file),
            "--viewer-frame-sock",
            str(sock_path),
            "--ros-args",
            "-r",
            "/io_teleop/joint_states:=/observation/joint_states",
            "-r",
            "/io_teleop/joint_cmd:=/action/joint_states",
            "-r",
            "/io_teleop/target_base_move:=/action/base/command",
            "-r",
            "/io_teleop/hardware_ready:=/status/hardware/ready",
        ]
        env = os.environ.copy()
        env.update(
            ROS_DOMAIN_ID=domain_id,
            ROS_LOCALHOST_ONLY="1",
            RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
            HC_RUNTIME_MODE="simulation",
        )
        env.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)
        env.pop("FASTDDS_DEFAULT_PROFILES_FILE", None)

        proc = subprocess.Popen(
            cmd,
            cwd=PROJECT,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        try:
            ready = False
            deadline = time.monotonic() + 10.0
            assert proc.stdout is not None
            while time.monotonic() < deadline:
                line = proc.stdout.readline()
                if not line:
                    break
                if "HC_SIMULATION_READY" in line:
                    ready = True
                    break
            assert ready, "hc_pinocchio_sim_node did not print HC_SIMULATION_READY"

            probe = """
import math, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray
from std_srvs.srv import Trigger

rclpy.init()
node = Node("pinsim_probe")
obs = []
poses = []
hw_ready = []

node.create_subscription(JointState, "/observation/joint_states", lambda m: obs.append(m), 20)
node.create_subscription(PoseStamped, "/observation/base/pose", lambda m: poses.append(m), 20)
node.create_subscription(Bool, "/status/hardware/ready", lambda m: hw_ready.append(m.data), 10)
cmd_pub = node.create_publisher(JointState, "/action/joint_states", 10)
base_pub = node.create_publisher(Float64MultiArray, "/action/base/command", 10)
reset_cli = node.create_client(Trigger, "io_teleop_reset_robot")

t0 = time.monotonic()
while time.monotonic() - t0 < 2.0 and (
    len(obs) < 15
    or not poses
    or not hw_ready
    or cmd_pub.get_subscription_count() == 0
    or base_pub.get_subscription_count() == 0
):
    rclpy.spin_once(node, timeout_sec=0.02)

assert len(obs) >= 15, f"Too few joint_states: {len(obs)}"
assert hw_ready and hw_ready[-1] is True
jmap0 = dict(zip(obs[-1].name, obs[-1].position))
assert "Joint1_R" in jmap0 and "JGJ_Joint" in jmap0, list(jmap0.keys())
orig_waist = jmap0["JGJ_Joint"]

# Send NaN for JGJ_Joint and -0.75 for Joint1_R -> Joint1_R moves, JGJ_Joint stays unchanged!
cmd = JointState()
cmd.name = ["Joint1_R", "JGJ_Joint"]
cmd.position = [-0.75, float("nan")]
base_cmd = Float64MultiArray()
base_cmd.data = [0.0, 0.2, 0.0]
for _ in range(15):
    cmd_pub.publish(cmd)
    base_pub.publish(base_cmd)
    t_step = time.monotonic() + 0.015
    while time.monotonic() < t_step:
        rclpy.spin_once(node, timeout_sec=0.002)

t_drain = time.monotonic() + 0.08
while time.monotonic() < t_drain:
    rclpy.spin_once(node, timeout_sec=0.002)

jmap1 = dict(zip(obs[-1].name, obs[-1].position))
assert abs(jmap1["Joint1_R"] - (-0.75)) < 1e-4, jmap1["Joint1_R"]
assert abs(jmap1["JGJ_Joint"] - orig_waist) < 1e-6, (jmap1["JGJ_Joint"], orig_waist)
assert poses[-1].pose.position.x > 0.01, poses[-1].pose.position.x

# Test io_teleop_reset_robot Trigger service
assert reset_cli.wait_for_service(timeout_sec=2.0)
fut = reset_cli.call_async(Trigger.Request())
rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
assert fut.result().success is True

t_drain = time.monotonic() + 0.08
while time.monotonic() < t_drain:
    rclpy.spin_once(node, timeout_sec=0.002)
jmap2 = dict(zip(obs[-1].name, obs[-1].position))
assert abs(jmap2["Joint1_R"] - (-0.75)) > 0.1, "Joint1_R did not reset back to home"

node.destroy_node()
rclpy.shutdown()
"""
            subprocess.run(
                ["/usr/bin/python3", "-c", probe],
                cwd=PROJECT,
                env=env,
                check=True,
                timeout=20,
            )

            assert len(frames) >= 5, f"Expected viewer frames over UNIX socket, got {len(frames)}"
            last = frames[-1]
            assert "positions" in last and "Joint1_R" in last["positions"]
            assert "base_pose" in last and len(last["base_pose"]) == 2
            assert "markers" in last and "ee_actual_right" in last["markers"]
        finally:
            stop_server.set()
            srv.close()
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=2)
