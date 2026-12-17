"""State shared by a single robot connection and its widgets."""
from __future__ import annotations

from .profiles import RobotWaistProfile
from .feedback import RobotClockAnchor
from .body import WaistJogEngine
from .hands import HandJogEngine
from .chassis import ArmDragStateTracker, ChassisJogEngine
from .client import MiddlewareHttpClient


class JogSession:
    def __init__(self, args, profile: RobotWaistProfile, robot_ip: str, domain_id: int,
                 http_client: MiddlewareHttpClient, instance_id: str = "", fastdds_xml: str | None = None):
        self.args = args
        self.profile = profile
        self.robot_ip = robot_ip
        self.domain_id = domain_id
        self.http_client = http_client
        self.instance_id = instance_id
        self.fastdds_xml = fastdds_xml
        self.engine = WaistJogEngine(profile)
        self.engine.set_jog_speed_deg_s(args.speed_deg_s or profile.default_speed_deg_s)
        self.hand_engine = HandJogEngine(profile.teleop_relpath)
        self.drag_tracker = ArmDragStateTracker()
        self.chassis_engine = ChassisJogEngine()
        self.clock_anchor = RobotClockAnchor()
