#!/usr/bin/env python3
"""Reject a motion-server checkout that differs from the parent repository pin.

This check is local and read-only: it never fetches, checks out, or repairs code.
Run before starting robot control, while output is disabled.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess


def _verify_package_manifest(root: Path) -> dict[str, str]:
    manifest_path = root / 'PACKAGE_MANIFEST.json'
    if not manifest_path.is_file():
        raise ValueError(f'not a git checkout and missing {manifest_path.name}')
    try:
        data = json.loads(manifest_path.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f'invalid {manifest_path.name}: {exc}') from exc
    if not isinstance(data, dict) or data.get('schema_version') != 'hc-teleop-package-manifest/v1':
        raise ValueError(f'unsupported {manifest_path.name} schema_version')
    main_commit = str(data.get('main_commit') or '').strip()
    motion_commit = str(data.get('motion_server_commit') or '').strip()
    if not main_commit or not motion_commit:
        raise ValueError(f'{manifest_path.name} missing main_commit or motion_server_commit')
    required_artifacts = data.get('required_artifacts') or []
    if isinstance(required_artifacts, list):
        for rel in required_artifacts:
            rel_str = str(rel or '').strip()
            if not rel_str:
                continue
            target = (root / rel_str).resolve()
            if not target.is_relative_to(root) or not target.exists():
                raise ValueError(f'packaged artifact missing: {rel_str}')
    return {
        'main_commit': main_commit,
        'motion_server_commit': motion_commit,
        'package_version': str(data.get('package_version') or ''),
        'source': 'package_manifest',
    }


def verify_checkout(root: Path) -> dict[str, str]:
    """Return the verified main/submodule commits, rejecting mixed revisions."""
    root = root.resolve()
    if not (root / '.git').exists():
        return _verify_package_manifest(root)
    def git(path: Path, *args: str) -> str:
        return subprocess.check_output(
            ['git', '-C', str(path), *args], text=True,
            stderr=subprocess.PIPE, timeout=10).strip()
    main = git(root, 'rev-parse', 'HEAD')
    entry = git(root, 'ls-tree', 'HEAD', 'src/humanoid_motion_server').split()
    if len(entry) < 4 or entry[:2] != ['160000', 'commit']:
        raise ValueError('parent revision has no motion-server submodule pin')
    child = root / 'src/humanoid_motion_server'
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
    args = parser.parse_args()
    try:
        result = verify_checkout(args.root)
    except (ValueError, subprocess.SubprocessError, OSError) as error:
        print(f'[version-check] BLOCKED: {error}')
        return 1
    print('[version-check] ' + json.dumps(result))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
