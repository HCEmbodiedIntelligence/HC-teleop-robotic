"""Resolve actual startup choices without importing ROS or the web application."""
import argparse
import os
from pathlib import Path
import yaml


def backend(config, override=None):
    value = override or config.get('control', {}).get('backend', 'v23')
    if value not in {'v23', 'motion'}:
        raise ValueError('control backend must be v23 or motion')
    return value


def unified_profile(profile_dir):
    """Use one explicit backend choice for middleware, controller and simulation."""
    profile = Path(profile_dir)
    teleop = profile / 'arm_teleop.yaml'
    if teleop.is_file():
        from adapters.core.profile_inheritance import load_profile_yaml

        config = load_profile_yaml(teleop)
    else:
        config = {}
    return (profile / 'robot_api.yaml').is_file() and backend(config, os.environ.get('HC_CONTROL_BACKEND')) == 'motion'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('field', choices=['backend', 'domain'])
    parser.add_argument('config')
    args = parser.parse_args()
    if args.field == 'backend':
        config = yaml.safe_load(Path(args.config).read_text()) or {}
        print(backend(config, os.environ.get('HC_CONTROL_BACKEND')))
    else:
        from middleware.core.host_state import load_host_config_raw
        config = load_host_config_raw(args.config)
        value = config.get('ros', {}).get('domain_id', 14)
        if type(value) is not int or not 0 <= value <= 232:
            raise ValueError('ROS domain must be an integer from 0 through 232')
        print(value)


if __name__ == '__main__':
    main()
