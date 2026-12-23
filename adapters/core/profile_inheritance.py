"""YAML profile inheritance (`extends:`) and overlay sync/check helpers."""
from __future__ import annotations

import argparse
import copy
from pathlib import Path
from typing import Any

import yaml


REPO_ROOT = Path(__file__).resolve().parents[2]
ROBOTS_ROOT = REPO_ROOT / "adapters" / "robots"


def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    """Deep-merge dicts recursively; lists and scalars in `override` replace `base`."""
    result = copy.deepcopy(base)
    for key, val in override.items():
        if isinstance(val, dict) and isinstance(result.get(key), dict):
            result[key] = _deep_merge(result[key], val)
        else:
            result[key] = copy.deepcopy(val)
    return result


def _resolve_extends_target(ref: str, current_dir: Path, robots_root: Path) -> Path:
    ref_path = Path(ref)
    if ref_path.is_absolute():
        return ref_path
    local = (current_dir / ref_path).resolve()
    if local.is_file():
        return local
    shared = (robots_root / ref_path).resolve()
    if shared.is_file():
        return shared
    # Also support bare relative paths such as `_base_hc_humanoid/base_arm_teleop.yaml`
    # when a profile directory was copied to a temp folder in tests.
    return local


def _load_yaml_with_extends(
    path: Path,
    *,
    robots_root: Path,
    visiting: set[Path],
) -> dict[str, Any]:
    resolved = path.resolve()
    if resolved in visiting:
        raise ValueError(f"Circular profile inheritance detected involving {resolved}")
    raw = yaml.safe_load(resolved.read_text(encoding="utf-8"))
    if raw is None:
        return {}
    if not isinstance(raw, dict):
        raise ValueError(f"Profile YAML root must be a mapping: {resolved}")
    extends = raw.get("extends")
    if not extends:
        return dict(raw)
    refs = [extends] if isinstance(extends, str) else list(extends)
    if not all(isinstance(item, str) and item.strip() for item in refs):
        raise ValueError(f"Invalid extends entry in {resolved}: {extends!r}")
    next_visiting = set(visiting) | {resolved}
    merged: dict[str, Any] = {}
    for ref in refs:
        base_path = _resolve_extends_target(ref.strip(), resolved.parent, robots_root)
        if not base_path.is_file():
            raise FileNotFoundError(
                f"Base profile YAML {ref!r} referenced by {resolved} was not found"
            )
        merged = _deep_merge(
            merged,
            _load_yaml_with_extends(base_path, robots_root=robots_root, visiting=next_visiting),
        )
    overlay = {k: v for k, v in raw.items() if k != "extends"}
    return _deep_merge(merged, overlay)


def load_profile_yaml(
    path: str | Path,
    *,
    robots_root: Path | None = None,
) -> dict[str, Any]:
    """Load a robot profile YAML, recursively resolving any `extends:` base files."""
    root = Path(robots_root).resolve() if robots_root is not None else ROBOTS_ROOT
    return _load_yaml_with_extends(Path(path), robots_root=root, visiting=set())


def compile_profile_overlay(
    profile_dir: str | Path,
    *,
    robots_root: Path | None = None,
) -> dict[str, dict[str, Any]]:
    """Compile `<profile_dir>/overlay.yaml` against its `base:` files."""
    pdir = Path(profile_dir).resolve()
    root = Path(robots_root).resolve() if robots_root is not None else ROBOTS_ROOT
    overlay_path = pdir / "overlay.yaml"
    if not overlay_path.is_file():
        raise FileNotFoundError(f"overlay.yaml not found in {pdir}")
    overlay = yaml.safe_load(overlay_path.read_text(encoding="utf-8")) or {}
    if not isinstance(overlay, dict):
        raise ValueError(f"overlay.yaml must be a mapping: {overlay_path}")
    bases = overlay.get("bases") or {}
    sections = overlay.get("files") or {}
    compiled: dict[str, dict[str, Any]] = {}
    for filename, patch in sections.items():
        base_ref = bases.get(filename)
        if base_ref:
            base_path = _resolve_extends_target(str(base_ref), pdir, root)
            base_data = load_profile_yaml(base_path, robots_root=root)
        else:
            base_data = {}
        patch_data = patch if isinstance(patch, dict) else {}
        compiled[str(filename)] = _deep_merge(base_data, patch_data)
    return compiled


def check_profile_overlay_sync(
    profile_dir: str | Path,
    *,
    robots_root: Path | None = None,
) -> list[str]:
    """Return list of drift messages if generated YAML files diverge from base + overlay."""
    pdir = Path(profile_dir).resolve()
    compiled = compile_profile_overlay(pdir, robots_root=robots_root)
    drifts: list[str] = []
    for filename, expected in compiled.items():
        target = pdir / filename
        if not target.is_file():
            drifts.append(f"{target.name}: missing generated file")
            continue
        actual = yaml.safe_load(target.read_text(encoding="utf-8")) or {}
        if actual != expected:
            drifts.append(f"{target.name}: content differs from base + overlay.yaml")
    return drifts


def sync_profile_overlay(
    profile_dir: str | Path,
    *,
    robots_root: Path | None = None,
) -> list[Path]:
    """Materialize `<profile_dir>/arm_teleop.yaml` and `middleware.yaml` from base + overlay."""
    pdir = Path(profile_dir).resolve()
    compiled = compile_profile_overlay(pdir, robots_root=robots_root)
    written: list[Path] = []
    for filename, data in compiled.items():
        target = pdir / filename
        header = (
            "# Generated from adapters/robots/_base_hc_humanoid/ + overlay.yaml.\n"
            "# Edit overlay.yaml or the shared base YAML, then run:\n"
            "#   python3 -m adapters.core.profile_inheritance --sync\n"
        )
        body = yaml.safe_dump(data, allow_unicode=True, sort_keys=False)
        target.write_text(header + body, encoding="utf-8")
        written.append(target)
    return written


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Sync or verify robot profile overlays.")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--sync", action="store_true", help="Regenerate profile YAMLs from overlays")
    group.add_argument("--check", action="store_true", help="Verify generated YAMLs match overlays")
    parser.add_argument("--profile", action="append", default=[], help="Profile ID(s) to process")
    args = parser.parse_args(argv)

    profiles = args.profile or sorted(
        p.parent.name for p in ROBOTS_ROOT.glob("*/overlay.yaml")
    )
    if args.sync:
        for pid in profiles:
            written = sync_profile_overlay(ROBOTS_ROOT / pid)
            print(f"[overlay] synced {pid}: {[p.name for p in written]}")
        return 0
    errors: list[str] = []
    for pid in profiles:
        for msg in check_profile_overlay_sync(ROBOTS_ROOT / pid):
            errors.append(f"{pid}/{msg}")
    if errors:
        for err in errors:
            print(f"[overlay DRIFT] {err}")
        return 1
    print(f"[overlay] all {len(profiles)} profile(s) in sync: {profiles}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
