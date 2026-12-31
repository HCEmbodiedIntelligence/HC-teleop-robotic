#!/usr/bin/env python3
"""Reject a motion-server checkout that differs from the parent repository pin.

Verification is local and read-only. Only the build step writes a build stamp.
Run before starting robot control, while output is disabled.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess

_HEX_COMMIT_RE = re.compile(r'^[0-9a-fA-F]{7,64}$')


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open('rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def _verify_package_manifest(root: Path, *, allow_missing_native: bool = False) -> dict[str, str]:
    manifest_path = root / 'PACKAGE_MANIFEST.json'
    if not manifest_path.is_file():
        raise ValueError(f'not a git checkout and missing {manifest_path.name}')
    try:
        data = json.loads(manifest_path.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f'invalid {manifest_path.name}: {exc}') from exc
    if not isinstance(data, dict) or data.get('schema_version') != 'hc-teleop-package-manifest/v1':
        raise ValueError(f'unsupported {manifest_path.name} schema_version')
    if data.get('allow_missing_native') and not allow_missing_native:
        raise ValueError(
            f'{manifest_path.name} was built with allow_missing_native=true and is not eligible for production runtime'
        )
    main_commit = str(data.get('main_commit') or '').strip()
    motion_commit = str(data.get('motion_server_commit') or '').strip()
    if not main_commit or not motion_commit:
        raise ValueError(f'{manifest_path.name} missing main_commit or motion_server_commit')
    if not _HEX_COMMIT_RE.match(main_commit) or not _HEX_COMMIT_RE.match(motion_commit):
        raise ValueError(
            f'{manifest_path.name} contains non-SHA commit pin (main={main_commit!r}, motion_server={motion_commit!r})'
        )
    required_artifacts = data.get('required_artifacts')
    if not isinstance(required_artifacts, list) or (not required_artifacts and not allow_missing_native):
        raise ValueError(f'{manifest_path.name} has empty or invalid required_artifacts')
    sha_map = data.get('artifact_sha256')
    if sha_map is not None and not isinstance(sha_map, dict):
        raise ValueError(f'{manifest_path.name} has invalid artifact_sha256 map')
    for index, rel in enumerate(required_artifacts):
        if not isinstance(rel, str) or not rel.strip():
            raise ValueError(f'{manifest_path.name} has invalid required_artifacts[{index}]: expected non-blank path')
        rel_str = rel.strip()
        candidate = root / rel_str
        if candidate.is_symlink():
            raise ValueError(f'packaged artifact is a symlink: {rel_str}')
        target = candidate.resolve()
        if not target.is_relative_to(root) or not target.is_file():
            raise ValueError(f'packaged artifact missing: {rel_str}')
        if target.stat().st_size <= 0:
            raise ValueError(f'packaged artifact is empty (0 bytes): {rel_str}')
        if isinstance(sha_map, dict):
            expected_sha = str(sha_map.get(rel_str) or '').strip().lower()
            if not expected_sha:
                raise ValueError(f'{manifest_path.name} missing sha256 for required artifact: {rel_str}')
            actual_sha = _sha256_file(target)
            if actual_sha != expected_sha:
                raise ValueError(
                    f'packaged artifact sha256 mismatch for {rel_str}: expected={expected_sha} actual={actual_sha}'
                )
    return {
        'main_commit': main_commit,
        'motion_server_commit': motion_commit,
        'package_version': str(data.get('package_version') or ''),
        'source': 'package_manifest',
    }


def verify_checkout(root: Path, *, allow_missing_native: bool = False) -> dict[str, str]:
    """Return the verified main/submodule commits, rejecting mixed revisions."""
    root = root.resolve()
    if not (root / '.git').exists():
        return _verify_package_manifest(root, allow_missing_native=allow_missing_native)
    def git(path: Path, *args: str) -> str:
        return subprocess.check_output(
            ['git', '-C', str(path), *args], text=True,
            stderr=subprocess.PIPE, timeout=10).strip()
    main = git(root, 'rev-parse', 'HEAD')
    entry = git(root, 'ls-tree', 'HEAD', 'src/humanoid_motion_server').split()
    if len(entry) < 4 or entry[:2] != ['160000', 'commit']:
        raise ValueError('parent revision has no motion-server submodule pin')
    child = root / 'src/humanoid_motion_server'
    if not (child / '.git').exists():
        raise ValueError(
            'motion-server submodule is not initialized (missing src/humanoid_motion_server/.git); '
            'run `git submodule update --init src/humanoid_motion_server`'
        )
    actual = git(child, 'rev-parse', 'HEAD')
    if actual != entry[2]:
        raise ValueError(f'motion-server revision mismatch: expected={entry[2]} actual={actual}')
    if git(child, 'status', '--porcelain', '--untracked-files=no'):
        raise ValueError('motion-server has tracked local changes; cannot verify a unified version')
    result = {'main_commit': main, 'motion_server_commit': actual}
    iface = root / 'src/humanoid_motion_interfaces'
    pin = git(root, 'ls-tree', 'HEAD', 'src/humanoid_motion_interfaces').split()
    if pin:
        if pin[:2] != ['160000', 'commit'] or not (iface / '.git').exists():
            raise ValueError('motion interfaces submodule is not initialized, run git submodule update --init')
        if git(iface, 'rev-parse', 'HEAD') != pin[2] or git(iface, 'status', '--porcelain', '--untracked-files=no'):
            raise ValueError('motion interfaces revision mismatch or tracked local changes')
        result['motion_interfaces_commit'] = pin[2]
    return result


def verify_motion_build(install: Path, revisions: dict[str, str], *, stamp: bool = False) -> None:
    """Tie a colcon overlay to the checked-out source and its installed binary."""
    server = install / 'humanoid_motion_server/lib/humanoid_motion_server'
    if not server.is_dir():
        server = install / 'lib/humanoid_motion_server'
    binary = server / 'humanoid_motion_control_node'
    marker = install / '.hc-motion-build.json'
    rebuild = 'run ./bootstrap_colcon.sh build for the selected HC_MOTION_INSTALL'
    if not binary.is_file() or not binary.stat().st_size:
        raise ValueError(f'missing motion binary {binary}, {rebuild}')
    expected = {key: value for key, value in revisions.items() if key.startswith('motion_')}
    expected['node_sha256'] = _sha256_file(binary)
    if stamp:
        import tempfile
        with tempfile.NamedTemporaryFile(dir=install, mode='w', delete=False) as out:
            json.dump(expected, out, sort_keys=True)
        Path(out.name).chmod(0o644)
        Path(out.name).replace(marker)
        return
    if not marker.is_file():
        raise ValueError(f'unverified motion build in {install}, {rebuild}')
    if json.loads(marker.read_text(encoding='utf-8')) != expected:
        raise ValueError(f'motion build mismatch in {install}, {rebuild}')


def verify_packaged_motion(root: Path, install: Path) -> None:
    """After manifest verification, check provenance of the selected production overlay."""
    if install.resolve() != (root / 'install_motion').resolve():
        raise ValueError('packaged runtime requires its verified install_motion directory')
    manifest = json.loads((root / 'PACKAGE_MANIFEST.json').read_text())
    node = 'install_motion/humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node'
    # strip and patchelf run after the source build. The final binary's hash
    # is verified by _verify_package_manifest, the stamp ties both source pins.
    if node not in manifest['required_artifacts'] or not (manifest.get('artifact_sha256') or {}).get(node):
        raise ValueError('package lacks the motion node digest')
    stamp = json.loads((install / '.hc-motion-build.json').read_text())
    for key in ('motion_server_commit', 'motion_interfaces_commit'):
        value = manifest.get(key)
        if not isinstance(value, str) or not _HEX_COMMIT_RE.fullmatch(value) or stamp.get(key) != value:
            raise ValueError(f'packaged motion build mismatch for {key}')


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path,
                        default=Path(__file__).resolve().parents[2])
    parser.add_argument('--allow-missing-native', action='store_true',
                        help='Allow CI test manifests built with --allow-missing-native')
    builds = parser.add_mutually_exclusive_group()
    builds.add_argument('--motion-install', type=Path, help='Verify the installed source-built motion overlay')
    builds.add_argument('--stamp-built-motion', type=Path, help='Record the output of a successful colcon build')
    args = parser.parse_args()
    try:
        result = verify_checkout(args.root, allow_missing_native=args.allow_missing_native)
        if args.motion_install or args.stamp_built_motion:
            if result.get('source') == 'package_manifest':
                if args.stamp_built_motion:
                    raise ValueError('cannot stamp an installed package')
                verify_packaged_motion(args.root, args.motion_install)
            else:
                verify_motion_build(args.motion_install or args.stamp_built_motion, result,
                                    stamp=bool(args.stamp_built_motion))
    except (ValueError, subprocess.SubprocessError, OSError) as error:
        print(f'[version-check] BLOCKED: {error}')
        return 1
    print('[version-check] ' + json.dumps(result))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
