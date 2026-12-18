"""Live authority is separate from the kinematic engines. Call under the bridge lock."""
from __future__ import annotations

import math
from pathlib import Path

import yaml

from .profiles import resolve_resource_path


def hardware_timeout(profile) -> float:
    path = resolve_resource_path(profile.teleop_relpath)
    cfg = path.with_name("middleware.yaml")
    if not cfg.is_file():
        return 0.5
    data = yaml.safe_load(cfg.read_text(encoding="utf-8"))
    mux = data.get("ros", {}).get("command_mux", {})
    timeout = float(mux.get("hardware_ready_timeout_sec", 0.5))
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("硬件就绪超时配置无效")
    return timeout


class PanelInterlock:
    """Gate each publication on real driver readiness and the latest motion grant."""

    # /status/control/ownership is normally published every 100 ms.
    OWNERSHIP_TIMEOUT_S = 0.5

    def __init__(self, engine, hands, chassis, instance_id: str = ""):
        self.engine, self.hands, self.chassis = engine, hands, chassis
        self.hardware_timeout = hardware_timeout(engine.profile)
        self.instance_id = instance_id
        self.generation = None
        self.ownership_stamp = 0
        self.owner_at = self.ready_at = -math.inf
        self.state = "UNKNOWN"
        self.latched = False
        self.closed = False
        self.stop_generation = 0

    def abort(self):
        self.engine.abort_immediately()
        self.hands.abort_immediately()
        if self.chassis.active_actions:
            self.chassis.abort_immediately(emit_zero_burst=True)

    def stop(self):
        self.stop_generation += 1
        self.latched = True
        self.abort()
        self.refresh(self.owner_at)

    def resume_accepted(self):
        # Require a new grant and a new hardware sample after explicit recovery.
        self.latched = False
        self.state = "UNKNOWN"
        self.ready_at = self.owner_at = -math.inf
        self.abort()
        self.refresh(0.0)

    def hardware(self, ready: bool, now: float):
        self.refresh(now)
        self.ready_at = now if ready else -math.inf
        self.refresh(now)

    def ownership(self, data: dict, now: float) -> bool:
        if not isinstance(data, dict):
            return False
        stamp = data.get("published_stamp_ns")
        instance = data.get("controller_instance_id")
        epoch = data.get("epoch")
        if (type(stamp) is not int or stamp <= self.ownership_stamp
                or not isinstance(instance, str) or not instance
                or (self.instance_id and instance != self.instance_id)
                or type(epoch) is not int or epoch < 0):
            return False
        self.refresh(now)  # A gap invalidates the previous press even between ticks.
        self.instance_id = instance
        generation = (instance, data.get("session_id"), epoch, data.get("intervention_id"))
        if self.generation != generation:
            self.abort()
        self.generation = generation
        self.ownership_stamp = stamp
        self.owner_at = now
        self.state = str(data.get("state", "UNKNOWN")).upper()
        if self.state == "AUTO" and (
            data.get("source") != "motion" or data.get("phase") != "grant"
            or not data.get("session_id")
        ):
            self.state = "BLOCKED"
        self.refresh(now)
        return True

    def refresh(self, now: float) -> bool:
        ready = 0 <= now - self.ready_at <= self.hardware_timeout
        state = self.state if 0 <= now - self.owner_at <= self.OWNERSHIP_TIMEOUT_S else "STALE"
        if self.closed or self.latched:
            state = "ESTOP" if self.latched else "CLOSED"
        elif state == "AUTO" and not ready:
            state = "NOT_READY"
        # Never infer /status/hardware/ready from legacy_control.feedback_ready.
        self.engine.hardware_ready = self.chassis.hardware_ready = ready
        self.engine.update_ownership(state, "motion" if state == "AUTO" else "")
        self.hands.update_ownership(state)
        self.chassis.update_ownership(state)
        if state != "AUTO" and self.chassis.active_actions:
            self.chassis.abort_immediately(emit_zero_burst=True)
        return state == "AUTO"


def sample_positions(names, positions) -> dict:
    if (not isinstance(names, (list, tuple)) or not names or len(names) != len(positions)
            or not all(isinstance(n, str) and n for n in names) or len(set(names)) != len(names)):
        return {}
    return dict(zip(names, positions))


def describe_ownership_block(state: str) -> str:
    """Translate raw ownership interlock state into a clear Chinese next-step prompt."""
    s = str(state or "UNKNOWN").upper()
    if s in {"NOT_READY", "ESTOP", "FAULT"}:
        return "当前处于安全锁定或硬件未就绪状态，请先点击「① 解除安全锁」，再点击「② 开启面板控制 (AUTO)」"
    if s in {"OFF", "HOLD"}:
        return "当前尚未开启面板控制，请先点击上方「② 开启面板控制 (AUTO)」"
    if s in {"UNKNOWN", "STALE"}:
        return "尚未收到机器人控制状态，请等待连接就绪后点击「② 开启面板控制 (AUTO)」"
    if s == "BLOCKED":
        return "当前控制授权未生效，请先点击「① 解除安全锁」再点击「② 开启面板控制 (AUTO)」"
    return f"当前控制状态为 {s}，请先点击上方「② 开启面板控制 (AUTO)」"
