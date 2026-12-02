#!/usr/bin/env python3
"""Zero-trust pull request gate for HC-teleop-robotic (CONTRIBUTING.md).

Executed by `.github/workflows/pr-check.yml` on `pull_request_target` using the
base branch copy of this script (never checking out or executing PR code), and
also runnable locally:

    python3 tools/ci/pr_check.py --body body.md --head <sha> --files files.tsv --local

`files.tsv` rows (tab-separated):
    path <TAB> status <TAB> binary(true|false) <TAB> blob_sha [<TAB> additions <TAB> deletions]

Standard library only.
"""
from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from typing import Callable, Iterable, Sequence

REQUIRED_SECTIONS = (
    "What is in it",
    "Safety & Blast Radius",
    "Tested",
    "Not tested",
    "AI use",
)

ALL_HEADINGS = (
    "What is in it",
    "Safety & Blast Radius",
    "Tested",
    "Regression run",
    "Not tested",
    "AI use",
    "Why not split",
    "Handoff delta",
)

# Exact placeholder lines from .github/pull_request_template.md (normalized without leading bullet).
TEMPLATE_PLACEHOLDERS = frozenset({
    "按模块/文件列出主要变更；如涉及 interfaces/hardware_interface_v2.yaml 或 submodule 指针请明确注明",
    "是否触及 /action/*、command_mux/permit、急停/碰撞守卫、ROS 域隔离或外部硬件契约；说明最坏失效后果与回滚方式",
    "环境（OS、/usr/bin/python3 版本、ROS 2 版本或无 ROS、硬件）:",
    "环境（OS、/usr/bin/python3 版本、ROS 2 版本或无 ROS、硬件）：",
    "命令与真实计数（例如 `./tools/ci/run_fast_tests.sh`: N passed, 0 failed, M skipped；列出 skipped 原因）:",
    "命令与真实计数（例如 `./tools/ci/run_fast_tests.sh`: N passed, 0 failed, M skipped；列出 skipped 原因）：",
    "N/A（或粘贴 main / PR 两份 hc-smoke v1 块）",
    "诚实列出未验证范围（例如：真机 X1/OpenArmX/RealMan、Jetson NVENC、PICO VR 实机、Windows 客户端）",
    "none / 工具名、精确模型名与承担范围（例如：Claude Code / Claude Opus 4，负责实现与单测）",
    "说明不可拆分原因",
    "指出 HANDOFF.md 需要更新的具体条目",
})

# Configurable banned-model patterns in **AI use**.
# Empty by default (mandatory disclosure + strict test/review policy); populate regexes if needed.
BANNED_MODELS: tuple[str, ...] = ()

# Prohibited artifact extensions (recordings, media, compiled binaries, archives, weights, keys).
PROHIBITED_EXTENSIONS = re.compile(
    r"\.(mcap|bag|db3|mp4|avi|mkv|mov|parquet|so|dll|exe|dylib|pyd|zip|tar|gz|bz2|xz|7z|"
    r"pem|key|p12|pfx|jks|pkl|pt|pth|onnx|ckpt)$",
    re.IGNORECASE,
)

PROHIBITED_FILENAMES = re.compile(
    r"(^|/)(\.env(\.[^/]+)?|credentials\.json|token\.json|secrets\.ya?ml|id_rsa|id_ed25519)$",
    re.IGNORECASE,
)

# Built-in tracked robot profile mesh allowlist.
ALLOWED_MESH_PREFIXES = (
    "adapters/robots/openarmx/meshes/",
    "adapters/robots/x1/meshes/",
    "adapters/robots/x1l/meshes/",
    "adapters/robots/HC_REALMAN/meshes/",
)
ALLOWED_MESH_EXTENSIONS = re.compile(r"\.(stl|dae|obj|urdf|xacro)$", re.IGNORECASE)
MAX_MESH_BYTES = 10 << 20  # 10 MiB

ALLOWED_FIXTURE_PREFIXES = (
    "tests/fixtures/",
    "upload_client/tests/fixtures/",
)
MAX_BINARY_BYTES = 1 << 20  # 1 MiB

# Size guardrails (non-test, non-doc, non-fixture code churn).
WARN_CHANGED_LINES = 400
HARD_CHANGED_LINES = 800

# Submodule paths that require explicit acknowledgement when bumped.
SUBMODULE_PATHS = frozenset({
    "src/humanoid_motion_interfaces",
    "src/humanoid_motion_server",
})

# Safety/runtime paths gated by hc-smoke v1 (enforced when --require-smoke is passed in Phase 2).
SMOKE_GATED_PREFIXES = (
    "middleware/core/control/",
    "adapters/core/",
    "adapters/v23/",
    "simulation/",
)
SMOKE_GATED_EXACT = frozenset({
    "interfaces/hardware_interface_v2.yaml",
    "run.sh",
})

# Smoke comparison thresholds (Phase 2).
SMOKE_REQUIRED_FIELDS = (
    "commit",
    "profile",
    "scenario",
    "seconds",
    "exit",
    "control_hz",
    "jitter_p99_ms",
    "tracking_mae_rad",
    "estop_stop_ms",
    "stale_leak_count",
    "crashes",
)
SMOKE_MIN_HZ_RATIO = 0.85
SMOKE_MAX_JITTER_RATIO = 1.35
SMOKE_MAX_MAE_RATIO = 1.25
SMOKE_MAX_ESTOP_RATIO = 1.25
SMOKE_MAX_ESTOP_ABS_MS = 100.0


def is_test_path(path: str) -> bool:
    p = path.replace("\\", "/")
    base = os.path.basename(p)
    return (
        p.startswith("tests/")
        or p.startswith("upload_client/tests/")
        or p.startswith("windows_client/tests/")
        or (p.startswith("tools/ci/") and base.startswith("test_"))
    )


def is_doc_or_meta_path(path: str) -> bool:
    p = path.replace("\\", "/")
    return (
        p.startswith("docs/")
        or p.startswith(".github/")
        or p.endswith(".md")
        or p in (".gitignore", ".gitattributes")
    )


def is_smoke_gated_path(path: str) -> bool:
    p = path.replace("\\", "/")
    if is_test_path(p) or is_doc_or_meta_path(p):
        return False
    return p in SMOKE_GATED_EXACT or p.startswith(SMOKE_GATED_PREFIXES)


def counts_toward_size_budget(path: str) -> bool:
    p = path.replace("\\", "/")
    if is_test_path(p) or is_doc_or_meta_path(p):
        return False
    if p.startswith(ALLOWED_MESH_PREFIXES) or p.startswith(ALLOWED_FIXTURE_PREFIXES):
        return False
    if p.endswith((".lock", ".svg", ".png", ".jpg", ".jpeg")):
        return False
    return True


def extract_section(body: str, section: str) -> str | None:
    """Return raw text under `**section**` until the next known heading or EOF.

    HTML comments are stripped first so commented-out template sections (e.g.
    `<!-- **Why not split** ... -->`) never truncate or satisfy real headings.
    """
    cleaned = re.sub(r"<!--.*?-->", "", body, flags=re.DOTALL)
    next_heading = "|".join(re.escape(h) for h in ALL_HEADINGS)
    pattern = (
        r"\*\*" + re.escape(section) + r"\*\*[ \t]*\n"
        r"(.*?)(?=\n\*\*(?:" + next_heading + r")\*\*|\Z)"
    )
    match = re.search(pattern, cleaned, re.DOTALL)
    return match.group(1) if match else None


def section_has_content(body: str, section: str) -> bool:
    """Return True if `**section**` exists and contains at least one non-placeholder line."""
    raw_block = extract_section(body, section)
    if raw_block is None:
        return False
    stripped = re.sub(r"<!--.*?-->", "", raw_block, flags=re.DOTALL)
    for raw_line in stripped.splitlines():
        line = re.sub(r"^\s*[-*•]+\s*", "", raw_line).strip()
        if not line:
            continue
        if line in TEMPLATE_PLACEHOLDERS:
            continue
        # Reject empty key-only lines copied from template like "环境（...）:" with nothing after it.
        if any(line == ph.rstrip(":：") + suffix for ph in TEMPLATE_PLACEHOLDERS for suffix in ("", ":", "：")):
            continue
        return True
    return False


def parse_smoke_blocks(body: str) -> list[dict[str, str]]:
    """Parse `hc-smoke v1` blocks from PR body."""
    blocks: list[dict[str, str]] = []
    for match in re.finditer(r"hc-smoke v1[ \t]*\n(.*?)(?=hc-smoke v1|```|\Z)", body, re.DOTALL):
        block: dict[str, str] = {}
        for line in match.group(1).splitlines():
            key, sep, val = line.partition(":")
            if sep:
                block[key.strip().lower()] = val.strip()
        if block:
            blocks.append(block)
    return blocks


def parse_float(value: str | None) -> float | None:
    if not value:
        return None
    m = re.match(r"^\s*([+-]?\d+(?:\.\d+)?)", value)
    return float(m.group(1)) if m else None


def validate_smoke_fields(block: dict[str, str], label: str) -> list[str]:
    problems: list[str] = []
    sha = (block.get("commit") or "?").split()[0]
    prefix = f"{label} `hc-smoke v1` block ({sha})"
    for field in SMOKE_REQUIRED_FIELDS:
        if not block.get(field):
            problems.append(f"{prefix} is missing `{field}`")
    numeric_fields = (
        "seconds",
        "exit",
        "control_hz",
        "jitter_p99_ms",
        "tracking_mae_rad",
        "estop_stop_ms",
        "stale_leak_count",
        "crashes",
    )
    for field in numeric_fields:
        if block.get(field) and parse_float(block[field]) is None:
            problems.append(f"{prefix} has non-numeric `{field}`: {block[field]}")
    return problems


def check(
    body: str,
    head: str,
    files: Sequence[tuple[str, str, bool, Callable[[], int], int, int]],
    is_main_ancestor: Callable[[str], bool],
    *,
    test_only: bool = False,
    handoff_approved: bool = False,
    require_smoke: bool = False,
    banned_models: Iterable[str] = BANNED_MODELS,
) -> tuple[list[str], list[str]]:
    """Return `(problems, warnings)` for a PR.

    `files` entries: `(path, status, binary, size_fn, additions, deletions)`.
    """
    body = body.replace("\r\n", "\n")
    problems: list[str] = []
    warnings: list[str] = []

    # 1. Required sections and placeholder check.
    for section in REQUIRED_SECTIONS:
        if not section_has_content(body, section):
            problems.append(
                f"the **{section}** section is missing, empty, or still contains template placeholders"
            )

    # 2. Optional banned model check inside **AI use**.
    ai_block = extract_section(body, "AI use") or ""
    banned_list = list(banned_models)
    if banned_list and ai_block:
        matched: set[str] = set()
        for pattern in banned_list:
            for found in re.findall(pattern, ai_block, re.IGNORECASE):
                matched.add((found if isinstance(found, str) else found[0]).lower())
        if matched:
            problems.append(
                "**AI use** names a disallowed model ("
                + ", ".join(sorted(matched))
                + "); see CONTRIBUTING.md"
            )

    # 3. File policy, binary limits, HANDOFF.md isolation, submodule acknowledgement, and churn budget.
    code_changed_lines = 0
    touched_handoff = False
    has_non_doc_change = False
    touched_submodules: list[str] = []

    for raw_path, status, binary, size_fn, additions, deletions in files:
        path = raw_path.replace("\\", "/")
        if path == "HANDOFF.md":
            touched_handoff = True
        elif not is_doc_or_meta_path(path):
            has_non_doc_change = True

        if path in SUBMODULE_PATHS:
            touched_submodules.append(path)

        if counts_toward_size_budget(path):
            code_changed_lines += max(0, additions) + max(0, deletions)

        if status == "removed":
            continue

        if PROHIBITED_FILENAMES.search(path):
            problems.append(f"`{path}` looks like a secret/credential file and must not be committed")
            continue

        in_allowed_mesh = path.startswith(ALLOWED_MESH_PREFIXES) and bool(ALLOWED_MESH_EXTENSIONS.search(path))
        in_allowed_fixture = path.startswith(ALLOWED_FIXTURE_PREFIXES)

        if PROHIBITED_EXTENSIONS.search(path):
            problems.append(
                f"`{path}` has a prohibited artifact/binary extension (recordings, media, compiled libraries, archives, or keys are not allowed)"
            )
            continue

        if in_allowed_mesh:
            if size_fn() > MAX_MESH_BYTES:
                problems.append(f"`{path}` exceeds the {MAX_MESH_BYTES >> 20} MiB robot mesh limit")
        elif binary:
            if not (in_allowed_fixture and size_fn() <= MAX_BINARY_BYTES):
                problems.append(
                    f"`{path}` is a binary file outside tests/fixtures/ or exceeds {MAX_BINARY_BYTES >> 20} MiB"
                )

    if touched_handoff and has_non_doc_change and not handoff_approved:
        problems.append(
            "feature PRs must not edit `HANDOFF.md` directly (reduces multi-AI merge conflicts); "
            "report stale entries under **Handoff delta** in the PR description instead"
        )

    if touched_submodules:
        ack_text = (extract_section(body, "What is in it") or "") + "\n" + (extract_section(body, "Tested") or "")
        for sub in touched_submodules:
            short = os.path.basename(sub)
            if sub not in ack_text and short not in ack_text and "verify_checkout" not in ack_text:
                problems.append(
                    f"submodule pointer `{sub}` changed without mentioning it in **What is in it** or **Tested** "
                    f"(verify with `tools/runtime/verify_checkout.py`)"
                )

    if code_changed_lines > HARD_CHANGED_LINES and not section_has_content(body, "Why not split"):
        problems.append(
            f"PR changes {code_changed_lines} non-test code lines (limit: {HARD_CHANGED_LINES}); "
            "split into smaller/stacked PRs or add a **Why not split** section explaining why it cannot be split"
        )
    elif code_changed_lines > WARN_CHANGED_LINES:
        warnings.append(
            f"PR changes {code_changed_lines} non-test code lines (recommended target: <= {WARN_CHANGED_LINES}); "
            "consider splitting into smaller PRs for faster review"
        )

    # 4. Quantitative headless simulation smoke regression gate (Phase 2).
    if require_smoke and not test_only and any(is_smoke_gated_path(p) for p, *_ in files):
        blocks = parse_smoke_blocks(body)
        pr_blocks = [
            b for b in blocks
            if len((b.get("commit") or "").split()[0]) >= 7
            and head.startswith(b["commit"].split()[0])
        ]
        clean_pr = [
            b for b in pr_blocks
            if "uncommitted" not in (b.get("commit") or "").lower()
            and (b.get("dirty") or "false").lower() != "true"
        ]
        base_candidates = [
            b for b in blocks
            if b not in pr_blocks and len((b.get("commit") or "").split()[0]) >= 7
        ]
        main_blocks = [
            b for b in base_candidates
            if is_main_ancestor(b["commit"].split()[0])
        ]

        if not clean_pr:
            problems.append(
                "this PR touches control/simulation/interface runtime paths: **Regression run** requires an "
                f"`hc-smoke v1` block for head commit `{head[:12]}` with no uncommitted changes "
                "(rerun `tools/ci/hc_smoke.py` after every push)"
            )
        if not main_blocks:
            problems.append(
                "**Regression run** requires a baseline `hc-smoke v1` block from a commit on `main` "
                "with the same profile, scenario, and seconds"
            )
        if clean_pr:
            pr_b = clean_pr[-1]
            pr_field_errs = validate_smoke_fields(pr_b, "PR")
            problems.extend(pr_field_errs)
            if not pr_field_errs:
                exit_val = parse_float(pr_b["exit"])
                if exit_val is None or int(exit_val) != 0:
                    problems.append(f"PR `hc-smoke v1` exited non-zero: {pr_b['exit']}")
                crashes_val = parse_float(pr_b["crashes"])
                if crashes_val is None or int(crashes_val) > 0:
                    problems.append(f"PR `hc-smoke v1` reported crashes: {pr_b['crashes']}")
                stale_val = parse_float(pr_b["stale_leak_count"])
                if stale_val is None or int(stale_val) > 0:
                    problems.append(
                        f"PR `hc-smoke v1` detected stale command leaks: {pr_b['stale_leak_count']}"
                    )
                estop_pr = parse_float(pr_b["estop_stop_ms"])
                if estop_pr is not None and estop_pr > SMOKE_MAX_ESTOP_ABS_MS:
                    problems.append(
                        f"PR `hc-smoke v1` e-stop latency {estop_pr:.1f} ms exceeds hard limit {SMOKE_MAX_ESTOP_ABS_MS:.0f} ms"
                    )

                if main_blocks:
                    matched_main = next(
                        (
                            b for b in main_blocks
                            if b.get("profile") == pr_b.get("profile")
                            and b.get("scenario") == pr_b.get("scenario")
                            and b.get("seconds") == pr_b.get("seconds")
                        ),
                        None,
                    )
                    if matched_main is None:
                        problems.append(
                            "main and PR `hc-smoke v1` runs must match on `profile`, `scenario`, and `seconds`"
                        )
                    else:
                        main_field_errs = validate_smoke_fields(matched_main, "main")
                        problems.extend(main_field_errs)
                        if not main_field_errs:
                            hz_pr, hz_main = parse_float(pr_b["control_hz"]), parse_float(matched_main["control_hz"])
                            if hz_pr is not None and hz_main and hz_pr < SMOKE_MIN_HZ_RATIO * hz_main:
                                problems.append(
                                    f"PR `control_hz` regressed ({hz_pr:.1f} Hz vs main {hz_main:.1f} Hz)"
                                )
                            jit_pr, jit_main = parse_float(pr_b["jitter_p99_ms"]), parse_float(matched_main["jitter_p99_ms"])
                            if jit_pr is not None and jit_main and jit_pr > SMOKE_MAX_JITTER_RATIO * jit_main:
                                problems.append(
                                    f"PR `jitter_p99_ms` regressed ({jit_pr:.2f} ms vs main {jit_main:.2f} ms)"
                                )
                            mae_pr, mae_main = parse_float(pr_b["tracking_mae_rad"]), parse_float(matched_main["tracking_mae_rad"])
                            if mae_pr is not None and mae_main and mae_pr > SMOKE_MAX_MAE_RATIO * mae_main:
                                problems.append(
                                    f"PR `tracking_mae_rad` regressed ({mae_pr:.4f} rad vs main {mae_main:.4f} rad)"
                                )
                            estop_main = parse_float(matched_main["estop_stop_ms"])
                            if estop_pr is not None and estop_main and estop_pr > SMOKE_MAX_ESTOP_RATIO * estop_main:
                                problems.append(
                                    f"PR `estop_stop_ms` regressed ({estop_pr:.1f} ms vs main {estop_main:.1f} ms)"
                                )

    return problems, warnings


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--body", required=True, help="Path to PR description markdown")
    parser.add_argument("--head", required=True, help="Full PR head commit SHA")
    parser.add_argument("--files", required=True, help="Path to TSV file list")
    parser.add_argument("--repo", default=os.environ.get("REPO", ""), help="owner/repo for GitHub API mode")
    parser.add_argument("--local", action="store_true", help="Use local git instead of GitHub API")
    parser.add_argument("--test-only", action="store_true", help="Waive smoke check for approved test-only revision")
    parser.add_argument("--handoff-approved", action="store_true", help="Allow HANDOFF.md edits alongside code changes")
    parser.add_argument("--require-smoke", action="store_true", help="Enforce hc-smoke v1 blocks on gated paths")
    args = parser.parse_args(argv)

    with open(args.body, encoding="utf-8") as fh:
        body = fh.read()

    def blob_size(sha: str) -> int:
        if not sha or sha == "0" * 40:
            return 0
        if args.local:
            proc = subprocess.run(["git", "cat-file", "-s", sha], capture_output=True, text=True)
        else:
            proc = subprocess.run(
                ["gh", "api", f"repos/{args.repo}/git/blobs/{sha}", "--jq", ".size"],
                capture_output=True,
                text=True,
            )
        return int(proc.stdout.strip()) if proc.returncode == 0 and proc.stdout.strip().isdigit() else (1 << 62)

    files: list[tuple[str, str, bool, Callable[[], int], int, int]] = []
    with open(args.files, encoding="utf-8") as fh:
        for line in fh:
            parts = line.rstrip("\r\n").split("\t")
            if len(parts) < 4:
                continue
            path, status, binary_str, sha = parts[:4]
            additions = int(parts[4]) if len(parts) > 4 and parts[4].isdigit() else 0
            deletions = int(parts[5]) if len(parts) > 5 and parts[5].isdigit() else 0
            files.append((path, status, binary_str.lower() == "true", lambda s=sha: blob_size(s), additions, deletions))

    def is_main_ancestor(sha: str) -> bool:
        if args.local:
            return subprocess.run(
                ["git", "merge-base", "--is-ancestor", sha, "origin/main"],
                capture_output=True,
            ).returncode == 0
        proc = subprocess.run(
            ["gh", "api", f"repos/{args.repo}/compare/{sha}...main", "--jq", ".status"],
            capture_output=True,
            text=True,
        )
        return proc.returncode == 0 and proc.stdout.strip() in ("ahead", "identical")

    problems, warnings = check(
        body,
        args.head,
        files,
        is_main_ancestor,
        test_only=args.test_only,
        handoff_approved=args.handoff_approved,
        require_smoke=args.require_smoke,
    )

    for warn in warnings:
        print(f"::warning::{warn}")

    if problems:
        print("PR checks failed (see CONTRIBUTING.md):")
        for item in problems:
            print(f" - {item}")
        return 1

    print("PR checks passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
