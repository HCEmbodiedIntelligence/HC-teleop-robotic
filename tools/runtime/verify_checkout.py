#!/usr/bin/env python3
"""Reject a motion-server checkout that differs from the parent repository pin.

This check is local and read-only: it never fetches, checks out, or repairs code.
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
    return {'main_commit': main, 'motion_server_commit': actual}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path,
                        default=Path(__file__).resolve().parents[2])
    parser.add_argument('--allow-missing-native', action='store_true',
                        help='Allow CI test manifests built with --allow-missing-native')
    args = parser.parse_args()
    try:
        result = verify_checkout(args.root, allow_missing_native=args.allow_missing_native)
    except (ValueError, subprocess.SubprocessError, OSError) as error:
        print(f'[version-check] BLOCKED: {error}')
        return 1
    print('[version-check] ' + json.dumps(result))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
