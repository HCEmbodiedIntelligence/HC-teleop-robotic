"""Exercise site configuration without modifying production paths or starting ROS."""
import hashlib
from pathlib import Path
import shutil
import subprocess

import yaml

from middleware.core import host_state
from middleware.core.config import ConfigStore
from tools.runtime.cpu_topology import find_topology_env_file

ROOT = Path(__file__).resolve().parents[1]


def site(tmp_path, monkeypatch):
    base = tmp_path / 'site folder'
    config = base / 'middleware/config.yaml'
    config.parent.mkdir(parents=True)
    config.write_text((ROOT / 'middleware/config.yaml').read_text().replace('../adapters/robots', '../robots'))
    profile = base / 'robots/x1/middleware.yaml'
    profile.parent.mkdir(parents=True)
    shutil.copyfile(ROOT / 'adapters/robots/x1/middleware.yaml', profile)
    monkeypatch.setenv('HC_TELEOP_CONFIG_DIR', str(base))
    monkeypatch.setenv('HC_TELEOP_RUNTIME_DIR', str(tmp_path / 'runtime'))
    for key in ('HC_LOCAL_STATE_FILE', 'HC_MIDDLEWARE_CONFIG', 'HC_ROBOT_CONFIG_ROOT', 'HC_ROBOT_NAME'):
        monkeypatch.delenv(key, raising=False)
    return base, config, profile


def test_site_overlays_and_runtime_are_disjoint(tmp_path, monkeypatch):
    base, config, profile = site(tmp_path, monkeypatch)
    original = (config.read_bytes(), profile.read_bytes())
    assert host_state.default_config_path() == config
    store = ConfigStore(config)
    cfg = store.load()
    cfg['ros']['domain_id'] = 94
    cfg['safety']['stop_on_startup'] = not cfg['safety']['stop_on_startup']
    store.save(cfg)
    assert (base / 'state/local_state.yaml').is_file()
    assert store._profile_override_path(cfg).is_relative_to(base / 'state/robot_overrides')
    assert store._profile_override_path(cfg).is_file()
    assert (config.read_bytes(), profile.read_bytes()) == original
    assert ConfigStore(config).load()['safety'] == cfg['safety']
    assert host_state.resolve_runtime_path('../runtime/data', config.parent) == tmp_path / 'runtime/data'
    assert host_state.resolve_runtime_path('../robots', config.parent) == base / 'robots'
    monkeypatch.setenv('HC_LOCAL_STATE_FILE', 'off')
    assert host_state.resolve_local_state_path(config) is None
    monkeypatch.setenv('HC_MIDDLEWARE_CONFIG', str(tmp_path / 'custom.yaml'))
    assert host_state.default_config_path() == tmp_path / 'custom.yaml'


def test_upgrade_reads_migrated_factory_hash(tmp_path, monkeypatch):
    base, config, _ = site(tmp_path, monkeypatch)
    key = hashlib.sha256(b'/opt/hc-teleop-robotic/adapters/robots').hexdigest()[:8]
    override = base / f'state/robot_overrides/x1-{key}/middleware.yaml'
    override.parent.mkdir(parents=True)
    store = ConfigStore(config)
    cfg = store.load()
    updated = not cfg['safety']['stop_on_startup']
    override.write_text(yaml.safe_dump({'safety': {'stop_on_startup': updated}}))
    assert store.load()['safety']['stop_on_startup'] is updated
    assert store._profile_override_path(cfg) == override


def test_shell_python_site_defaults_and_explicit_overrides(tmp_path, monkeypatch):
    base, config, _ = site(tmp_path, monkeypatch)
    for key in ('HC_CPU_TOPOLOGY_FILE', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE'):
        monkeypatch.delenv(key, raising=False)
    cpu = base / 'cpu_topology.env'
    dds = base / 'shm_profile.xml'
    cpu.touch()
    dds.touch()
    def launch():
        return subprocess.check_output(['bash', '-ec', '''
        source tools/runtime/common_env.sh
        hc_init_runtime_paths "$PWD"
        hc_configure_rmw
        echo "$HC_DEFAULT_MIDDLEWARE_CONFIG"
        echo "$(hc_find_cpu_topology_file "$PWD")"
        echo "$FASTRTPS_DEFAULT_PROFILES_FILE"
        '''], cwd=ROOT, text=True).splitlines()
    assert find_topology_env_file(ROOT) == cpu
    assert launch() == list(map(str, (config, cpu, dds)))
    monkeypatch.setenv('HC_CPU_TOPOLOGY_FILE', str(config))
    monkeypatch.setenv('FASTRTPS_DEFAULT_PROFILES_FILE', str(cpu))
    assert find_topology_env_file(ROOT) == config
    assert launch() == list(map(str, (config, config, cpu)))


def test_defaults_to_service_user_home(tmp_path, monkeypatch):
    monkeypatch.delenv('HC_TELEOP_CONFIG_DIR', raising=False)
    monkeypatch.delenv('HC_MIDDLEWARE_CONFIG', raising=False)
    monkeypatch.setenv('HOME', str(tmp_path))
    folder = tmp_path / 'HC-teleop-config'
    config = folder / 'middleware/config.yaml'
    config.parent.mkdir(parents=True)
    config.touch()
    assert host_state.default_config_path() == config
    actual = subprocess.check_output(['bash', '-ec',
        'source tools/runtime/common_env.sh; hc_init_runtime_paths "$PWD"; echo "$HC_DEFAULT_MIDDLEWARE_CONFIG"'],
        cwd=ROOT, text=True)
    assert actual.strip() == str(config)


def test_cpu_file_cannot_run_shell_commands(tmp_path, monkeypatch):
    marker = tmp_path / 'executed'
    cpu = tmp_path / 'cpu_topology.env'
    cpu.write_text(f'HC_CONTROL_CPU="$(touch {marker})"\n')
    monkeypatch.setenv('HC_CPU_TOPOLOGY_FILE', str(cpu))
    result = subprocess.run(['bash', '-ec',
        'source tools/runtime/common_env.sh; hc_load_cpu_topology "$PWD"'],
        cwd=ROOT, capture_output=True, text=True)
    assert not marker.exists()
    assert result.returncode and 'cpu_topology.env' in result.stderr


def test_managed_restart_preserves_effective_site_domain(tmp_path, monkeypatch):
    import asyncio
    from types import SimpleNamespace
    from unittest.mock import AsyncMock
    from middleware.core.app import MiddlewareRuntime
    from middleware.core.config import validate_config
    domain = '211'
    monkeypatch.setenv('ROS_DOMAIN_ID', domain)
    monkeypatch.setenv('HC_RUNTIME_MODE', 'teleop')
    cfg = validate_config({'ros': {'domain_id': 13}})
    runtime = MiddlewareRuntime(cfg, tmp_path)
    runtime.config['ros']['domain_id'] = int(domain)
    runtime.control_runtime = SimpleNamespace(enabled=True)
    runtime.stop = AsyncMock()
    runtime.start = AsyncMock()
    asyncio.run(runtime.restart(cfg))
    import os
    assert os.environ['ROS_DOMAIN_ID'] == domain
