"""Select the device binding for an ordinary real-robot startup without connecting to hardware or the network."""

import argparse
import json
import os
from pathlib import Path
import sys

from middleware.core.robot.robot_profiles import validate_profile_id


def has_device_credential(cfg):
    token_file = cfg.get("token_file")
    if token_file:
        path = Path(token_file).expanduser()
        try:
            return path.is_file() and path.stat().st_size > 0
        except FileNotFoundError:
            return False
    return bool(os.environ.get("HC_TELEOP_ROBOT_TOKEN"))


def startup_profile(cfg, *, explicit_device, selected_profile, explicit_profile):
    """Return the profile for the managed Agent, or None to keep a local-only launch."""
    if not isinstance(cfg, dict):
        raise ValueError("device config must contain a JSON object")
    bound = cfg.get("robot_profile")
    if bound is not None:
        if not isinstance(bound, str):
            raise ValueError("robot_profile must be a profile ID")
        bound = validate_profile_id(bound)

    if not explicit_device:
        if cfg.get("mode") != "live" or not has_device_credential(cfg):
            return None
        if not bound and not explicit_profile:
            print("[HC] Set robot_profile in the local live.json to use its device binding.", file=sys.stderr)
            return None
        if bound and explicit_profile and bound != selected_profile:
            print("[HC] Local device binding belongs to a different profile; starting LAN teleoperation.", file=sys.stderr)
            return None

    return selected_profile if explicit_profile or not bound else bound


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", type=Path)
    parser.add_argument("middleware", type=Path)
    parser.add_argument("--explicit-profile", action="store_true")
    args = parser.parse_args()

    from middleware.profile_cli import load_selection

    explicit_device = "HC_TELEOP_DEVICE_CONFIG" in os.environ
    selected, _ = load_selection(args.middleware.resolve())
    cfg = json.loads(args.device.read_text(encoding="utf-8"))
    profile = startup_profile(cfg, explicit_device=explicit_device, selected_profile=selected,
                              explicit_profile=args.explicit_profile or bool(os.environ.get("HC_ROBOT_NAME")))
    if profile is not None:
        motion = None
        if (cfg.get("mode") == "live" and cfg.get("robot_profile") == profile
                and cfg.get("motion_install") is not None and "HC_MOTION_INSTALL" not in os.environ
                and has_device_credential(cfg)):
            motion = cfg["motion_install"]
            if (not isinstance(motion, str) or not Path(motion).is_absolute()
                    or not (Path(motion) / "setup.bash").is_file()):
                raise ValueError("motion_install requires an absolute local overlay containing setup.bash")
        sys.stdout.buffer.write(os.fsencode(profile) + b"\0" + os.fsencode(motion or "") + b"\0")


if __name__ == "__main__":
    main()
