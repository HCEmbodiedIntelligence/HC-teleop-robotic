"""Exercise the version gate against real temporary Git repositories."""
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess

import pytest

script = Path(__file__).with_name('verify_checkout.py')
if not script.is_file():
    script = Path(__file__).resolve().parents[1] / 'tools/runtime/verify_checkout.py'
spec = importlib.util.spec_from_file_location('verify_checkout', script)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def git(path, *args):
    return subprocess.check_output(['git', '-C', str(path),
        '-c', 'user.name=Version test', '-c', 'user.email=test@example.invalid',
        *args], text=True, stderr=subprocess.PIPE).strip()


@pytest.fixture
def checkout(tmp_path):
    child = tmp_path / 'src/humanoid_motion_server'
    child.mkdir(parents=True)
    git(tmp_path, 'init')
    git(child, 'init')
    source = child / 'source.txt'
    source.write_text('first\n')
    git(child, 'add', 'source.txt')
    git(child, 'commit', '-m', 'First')
    pin = git(child, 'rev-parse', 'HEAD')
    git(tmp_path, 'update-index', '--add', '--cacheinfo',
        f'160000,{pin},src/humanoid_motion_server')
    git(tmp_path, 'commit', '-m', 'Pin child')
    return tmp_path, child, source, pin


def test_matching_pin_passes(checkout):
    root, _, _, pin = checkout
    assert module.verify_checkout(root)['motion_server_commit'] == pin


def test_changed_revision_is_rejected(checkout):
    root, child, source, _ = checkout
    source.write_text('second\n')
    git(child, 'commit', '-am', 'Second')
    with pytest.raises(ValueError, match='revision mismatch'):
        module.verify_checkout(root)


def test_dirty_tracked_child_is_rejected(checkout):
    root, _, source, _ = checkout
    source.write_text('local change\n')
    with pytest.raises(ValueError, match='tracked local changes'):
        module.verify_checkout(root)


def run_until_config_check(root, flag):
    """Use the real gate. A missing config stops the launcher before any ROS setup."""
    target = root / 'tools/runtime/verify_checkout.py'
    target.parent.mkdir(parents=True)
    shutil.copyfile(script, target)
    shutil.copyfile(Path(__file__).resolve().parents[1] / 'run.sh', root / 'run.sh')
    env = dict(PATH=os.defpath, HOME=str(root), ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='187')
    if flag is not None:
        env['HC_VERIFY_SOURCE_ON_START'] = flag
    return subprocess.run(
        ['bash', 'run.sh', 'teleop', '--config', 'missing.yaml'], cwd=root,
        env=env, text=True, capture_output=True, timeout=10,
    )


@pytest.mark.parametrize('flag', [None, '1', 'false', '0'])
def test_source_verification_is_opt_out_only(checkout, flag):
    root, _, source, _ = checkout
    source.write_text('changed since staging\n')
    result = run_until_config_check(root, flag)
    if flag == '0':
        assert result.returncode == 2, result.stdout + result.stderr
        assert 'Middleware config not found' in result.stderr
    else:
        assert result.returncode == 1, result.stdout + result.stderr
        assert 'tracked local changes' in result.stdout


@pytest.mark.parametrize('manifest', [False, True])
def test_source_opt_out_does_not_skip_packaged_install_checks(tmp_path, manifest):
    if manifest:
        (tmp_path / 'PACKAGE_MANIFEST.json').write_text('{}')
    result = run_until_config_check(tmp_path, '0')
    assert result.returncode == 1, result.stdout + result.stderr
    assert '[version-check] BLOCKED:' in result.stdout
    assert 'PACKAGE_MANIFEST.json' in result.stdout


def write_manifest(root, artifacts):
    (root / 'PACKAGE_MANIFEST.json').write_text(json.dumps({
        'schema_version': 'hc-teleop-package-manifest/v1',
        'main_commit': 'a' * 40,
        'motion_server_commit': 'b' * 40,
        'required_artifacts': artifacts,
    }))


@pytest.mark.parametrize('artifacts', [[''], [' \t'], [None], [False], [7], ['7', ' ']])
def test_manifest_rejects_invalid_artifact_entries(tmp_path, artifacts):
    # Even if the stringified name exists, the JSON entry must be a path string.
    (tmp_path / '7').write_bytes(b'artifact')
    write_manifest(tmp_path, artifacts)
    with pytest.raises(ValueError, match='required_artifacts'):
        module.verify_checkout(tmp_path)


def test_ci_allows_empty_artifact_list_but_not_blank_entries(tmp_path):
    write_manifest(tmp_path, [])
    with pytest.raises(ValueError, match='required_artifacts'):
        module.verify_checkout(tmp_path)
    assert module.verify_checkout(tmp_path, allow_missing_native=True)['source'] == 'package_manifest'
    write_manifest(tmp_path, [' '])
    with pytest.raises(ValueError, match='required_artifacts'):
        module.verify_checkout(tmp_path, allow_missing_native=True)


def test_rejects_stale_motion_binary_and_unmarked_builds(checkout, tmp_path):
    root, _, _, pin = checkout
    install = tmp_path / 'overlay'
    binary = install / 'humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node'
    binary.parent.mkdir(parents=True)
    binary.write_bytes(b'first build')
    revisions = module.verify_checkout(root)
    with pytest.raises(ValueError, match='bootstrap_colcon'):
        module.verify_motion_build(install, revisions)
    module.verify_motion_build(install, revisions, stamp=True)
    module.verify_motion_build(install, revisions)
    with pytest.raises(ValueError, match='motion build mismatch'):
        module.verify_motion_build(install, dict(revisions, motion_server_commit='0' * 40))
    binary.write_bytes(b'stale binary')
    with pytest.raises(ValueError, match='motion build mismatch'):
        module.verify_motion_build(install, revisions)


def test_also_rejects_dirty_or_uninitialized_pinned_interfaces(checkout):
    root, _, _, _ = checkout
    iface = root / 'src/humanoid_motion_interfaces'
    iface.mkdir()
    git(iface, 'init')
    source = iface / 'schema.msg'
    source.write_text('float64 state')
    git(iface, 'add', 'schema.msg')
    git(iface, 'commit', '-m', 'Schema')
    pin = git(iface, 'rev-parse', 'HEAD')
    git(root, 'update-index', '--add', '--cacheinfo', f'160000,{pin},src/humanoid_motion_interfaces')
    git(root, 'commit', '-m', 'Pin interfaces')
    assert module.verify_checkout(root)['motion_interfaces_commit'] == pin
    source.write_text('float64 changed')
    with pytest.raises(ValueError, match='interfaces'):
        module.verify_checkout(root)
    shutil.rmtree(iface)
    with pytest.raises(ValueError, match='interfaces'):
        module.verify_checkout(root)


def test_production_overlay_checks_final_binary_and_source_revision(tmp_path):
    import hashlib
    install = tmp_path / 'install_motion'
    binary = install / 'humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node'
    binary.parent.mkdir(parents=True)
    binary.write_bytes(b'relocated executable')
    rel = str(binary.relative_to(tmp_path))
    write_manifest(tmp_path, [rel])
    path = tmp_path / 'PACKAGE_MANIFEST.json'
    data = json.loads(path.read_text())
    data.update(motion_interfaces_commit='c' * 40, artifact_sha256={rel: hashlib.sha256(binary.read_bytes()).hexdigest()})
    path.write_text(json.dumps(data))
    stamp = install / '.hc-motion-build.json'
    source = dict(motion_server_commit='b' * 40, motion_interfaces_commit='c' * 40, node_sha256='0' * 64)
    stamp.write_text(json.dumps(source))
    module.verify_packaged_motion(tmp_path, install)
    stamp.write_text(json.dumps(dict(source, motion_interfaces_commit='d' * 40)))
    with pytest.raises(ValueError, match='motion_interfaces_commit'):
        module.verify_packaged_motion(tmp_path, install)
    with pytest.raises(ValueError, match='verified install_motion'):
        module.verify_packaged_motion(tmp_path, tmp_path / 'other')
    data.pop('artifact_sha256')
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='digest'):
        module.verify_packaged_motion(tmp_path, install)
