"""Source-time authorization, native RealMan mapping and isolated egress contracts."""

import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from middleware.platform_device.input import InputWindow
from middleware.platform_device.right_gripper import GrantWindow, output_domains, right_value, sample_tag

ROOT = Path(__file__).resolve().parents[1]
CFG = dict(mode="live", video_source="gateway", right_gripper_output=dict(control_domain=221, hardware_domain=222))


def msg(tag, value, joint="right_gripper"):
    return SimpleNamespace(header=SimpleNamespace(frame_id=tag), name=[joint], position=[value])


def test_scoped_config_defaults_and_invalid_domains():
    assert output_domains({}) is None
    assert output_domains(CFG) == (221, 222)
    for update in (dict(mode="observe"), dict(watchdog_ms=181), dict(max_lag_ms=101),
                   dict(observation_domain=221), dict(right_gripper_output=dict(control_domain=10, hardware_domain=10)),
                   dict(right_gripper_output=dict(control_domain=221, hardware_domain=221))):
        with pytest.raises(ValueError):
            output_domains(dict(CFG, **update))


def test_newest_grant_and_stop_fence_final_writer():
    clock = [3.0]
    granted = [True]
    state = GrantWindow(lambda: clock[0])
    allow = lambda: granted[0]
    out = []

    def publish(m, guard):
        if guard():
            out.append(m.position[0])
            return True
        return False

    for tag in ("base", "older", "newer"):
        state.accept(tag, 3.1, allow)
    state.deliver(msg("base", 1.), publish)
    state.deliver(msg("newer", 0.), publish)
    state.deliver(msg("older", 1.), publish)
    state.deliver(msg("newer", 1.), publish)
    assert out == [0.]
    state.accept("lost", 3.1, allow)

    def revoke_before_write(m, guard):
        granted[0] = False
        return publish(m, guard)

    state.deliver(msg("lost", 1.), revoke_before_write)
    assert out == [0.]
    granted[0] = True
    state.accept("stale", 3.1, allow)
    clock[0] = 3.1
    state.deliver(msg("stale", 1.), publish)
    state.accept("stopped", 4.0, allow)
    state.stop()
    state.deliver(msg("stopped", 1.), publish)
    state.accept("new-generation", 4.0, allow)
    state.deliver(msg("new-generation", 1.), publish)
    assert out == [0.]
    for name, value in (("right_joint1", 1.), ("left_gripper", 1.), ("right_gripper", 0.5)):
        assert right_value(msg("", value, name)) is None


def test_native_gateway_to_original_v23_mapping_and_sample_deadline():
    pytest.importorskip("rclpy")
    from builtin_interfaces.msg import Time
    from adapters.core.arm_teleop_node import RobotArmTeleopNode
    from adapters.core.vr_input import decode_vr_frame
    from middleware.core.control.legacy_control import LegacyTopicControl
    from middleware.core.protocol import decode_pose_packet
    from middleware.platform_device.bench import frame
    from middleware.platform_device.sink import RightGripperLive

    cfg = yaml.safe_load((ROOT / "adapters/robots/HC_REALMAN/arm_teleop.yaml").read_text())
    arm = SimpleNamespace(grip_target=None)
    topic = Mock()
    mapper = SimpleNamespace(
        config=cfg, backend="v23", grip_controllers={"right": "right"}, arms={"right": arm},
        finger_pubs={"right": topic}, tag_right_grip=True,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
        _input_fresh=lambda arm, now: True)
    sink = RightGripperLive(CFG)
    sink.udp, sink.state = Mock(), {"pose_port": 40001}
    clock = [10.]
    sender = InputWindow(100, 180, lambda: clock[0])
    sender.clock.record(9.9, 9.93, 1000)
    sender.arm(bounded=True)
    from time import monotonic
    outputs = []
    for seq, (trigger, expected, decisive) in enumerate(
            [(0.1, 1., True), (0.9, 0., True), (0.5, 0., False), (0.1, 1., True), (0.1, 1., True)], 1):
        clock[0] += .15 if seq == 1 else .01
        sample = frame("s", seq, 1175 + (seq - 1) * 10)
        sample["controllers"][1]["buttons"][0] = trigger
        packet = sender.sample(sample, "hc-pico-v2")
        remaining = sender.sample_deadline - clock[0]
        assert 0 < remaining < .1
        sink.send_accepted(packet, monotonic() + remaining, lambda: True)
        native = decode_pose_packet(sink.udp.sendto.call_args.args[0])
        payload = json.dumps(native.as_dict())
        assert decode_vr_frame(payload).inputs["right"].header.frame_id == ""
        parsed = decode_vr_frame(payload, tag_right_grip=True)
        assert parsed.inputs["left"].header.frame_id == ""
        arm.joy, arm.trigger_present = parsed.inputs["right"], "right" in parsed.trigger_present
        RobotArmTeleopNode._update_grippers(mapper, {}, clock[0])
        source = topic.publish.call_args.args[0]
        final = LegacyTopicControl.select(source, source.name)
        assert right_value(final) == expected
        assert final.header.frame_id == (sample_tag(native.sequence, native.vr_timestamp) if decisive else "")
        sink.window.deliver(final, lambda m, guard: outputs.append(right_value(m)) if guard() else False)
    assert outputs == [0., 1.]
