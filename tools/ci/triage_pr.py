#!/usr/bin/env python3
"""Deterministic PR auto-triage, label state machine, and live testing-queue builder.

Used by:
- `.github/workflows/auto-triage.yml` (single-PR label sync on PR / merge-check events)
- `.github/workflows/testing-feed.yml` (publishes `queue.json` onto orphan `testing-feed` branch)

Standard library only; never checks out or executes untrusted PR code.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime, timezone
from typing import Any, Iterable, Sequence

FAST_CI_CHECK = "Fast checks (Ubuntu, no ROS)"
ROS_CI_CHECK = "ROS 2 isolated & PyBullet smoke (Ubuntu, Humble)"
PR_CHECK_NAME = "PR description"
REQUIRED_CHECKS = (FAST_CI_CHECK, ROS_CI_CHECK, PR_CHECK_NAME)

DEFAULT_MAINTAINER_ASSOCIATIONS = frozenset({"OWNER", "MEMBER", "COLLABORATOR"})

MANAGED_LABELS = frozenset({
    # Subsystems
    "area:control",
    "area:v23-ik",
    "area:motion",
    "area:media",
    "area:recording",
    "area:profiles",
    "area:sim",
    "area:upload",
    "area:windows",
    "area:interfaces",
    "area:frontend",
    "area:tests",
    "area:docs-ci",
    # Risk tiers & safety flag
    "tier:0",
    "tier:1",
    "tier:2",
    "tier:3",
    "safety-critical",
    # Hardware coverage blind spots (not covered by free GitHub Ubuntu runners)
    "needs:real-robot-test",
    "needs:jetson-test",
    "needs:windows-test",
    "needs:vr-test",
    # Review & merge queue state machine
    "needs-rebase",
    "needs-pr-check",
    "needs-1st-check",
    "needs-2nd-check",
    "needs-human-safety-signoff",
    "checks-disagree",
    "ready-to-merge",
})

BODY_TEST_SECTION_RE = re.compile(
    r"\*\*(?:Safety & Blast Radius|Tested|Regression run|Not tested|AI use)\*\*",
    re.IGNORECASE,
)
HEAD_SHA_RE = re.compile(r"^\s*head\s*:\s*(?:\[?`?([0-9a-fA-F]{7,40})`?\]?)", re.IGNORECASE)
VERDICT_RE = re.compile(r"^\s*verdict\s*:\s*(.+?)\s*$", re.IGNORECASE)

JETSON_RE = re.compile(r"\b(jetson|nvenc|tegra|orin|xavier)\b", re.IGNORECASE)
VR_RE = re.compile(r"\b(pico|headset|vrdata|vr_gateway|vr_input|openxr)\b", re.IGNORECASE)
REAL_ROBOT_HW_RE = re.compile(
    r"\b(real[- ]?robot|real[- ]?hardware|physical[- ]?robot|bench[- ]?test|hc_x1|x1[- ]?real|realman[- ]?real|openarmx[- ]?real)\b",
    re.IGNORECASE,
)
WINDOWS_HW_RE = re.compile(r"\b(windows\s*(?:10|11)|win32|win64|inno\s*setup|windows_client)\b", re.IGNORECASE)

TIER3_PREFIXES = (
    "middleware/core/control/",
    "adapters/core/",
    "adapters/v23/",
    "src/humanoid_motion_",
)
TIER3_EXACT = frozenset({
    "interfaces/hardware_interface_v2.yaml",
    "run.sh",
    "run_generic_controller.sh",
})

TIER2_PREFIXES = (
    "middleware/core/media/",
    "middleware/core/recording/",
    "middleware/core/robot/",
    "middleware/core/uploads/",
    "middleware/platform_device/",
    "simulation/",
    "tools/camera/",
    "adapters/robots/",
    "adapters/nodes/",
)
TIER2_EXACT = frozenset({
    "tools/build_native.sh",
    "tools/run_cameras.sh",
    "tools/run_motion.sh",
    "tools/run_robot_driver.sh",
    "bootstrap_colcon.sh",
    "colcon_defaults.yaml",
})


def is_test_path(path: str) -> bool:
    p = path.replace("\\", "/")
    base = os.path.basename(p)
    return (
        p.startswith("tests/")
        or p.startswith("upload_client/tests/")
        or p.startswith("windows_client/tests/")
        or (p.startswith("tools/ci/") and base.startswith("test_"))
    )


def is_docs_or_ci_path(path: str) -> bool:
    p = path.replace("\\", "/")
    return (
        p.startswith(".github/")
        or p.startswith("docs/")
        or p.endswith(".md")
        or p in (".gitignore", ".gitattributes")
        or (p.startswith("tools/ci/") and not is_test_path(p))
    )


def classify_areas(files: Sequence[str]) -> list[str]:
    areas: set[str] = set()
    for raw in files:
        p = raw.replace("\\", "/")
        if is_test_path(p):
            areas.add("area:tests")
            continue
        if is_docs_or_ci_path(p):
            areas.add("area:docs-ci")
        if p.startswith("middleware/core/control/") or p == "run.sh":
            areas.add("area:control")
        if p.startswith(("adapters/core/", "adapters/v23/")) or p == "run_generic_controller.sh":
            areas.add("area:v23-ik")
        if (
            p.startswith("src/humanoid_motion_")
            or p in (
                "bootstrap_colcon.sh",
                "colcon_defaults.yaml",
                "adapters/nodes/motion_teleop_bridge.py",
                "adapters/nodes/unified_motion_teleop.py",
                "tools/run_motion.sh",
            )
        ):
            areas.add("area:motion")
        if p.startswith(("middleware/core/media/", "tools/camera/")) or p == "tools/run_cameras.sh":
            areas.add("area:media")
        if (
            p.startswith("middleware/core/recording/")
            or p == "tools/setup_lerobot.sh"
            or (p.startswith("tools/diagnostics/") and "mcap" in p)
        ):
            areas.add("area:recording")
        if (
            p.startswith(("middleware/core/robot/", "adapters/robots/"))
            or p in ("middleware/profile_cli.py", "middleware/config.yaml", "middleware/config.x1_jetson.yaml")
        ):
            areas.add("area:profiles")
        if (
            p.startswith("simulation/")
            or p in ("middleware/core/robot/simulation.py", "tools/runtime/simulation_viewer.py")
        ):
            areas.add("area:sim")
        if p.startswith(("upload_client/", "middleware/core/uploads/", "middleware/platform_device/")):
            areas.add("area:upload")
        if p.startswith("windows_client/"):
            areas.add("area:windows")
        if p.startswith("interfaces/"):
            areas.add("area:interfaces")
        if p.startswith("middleware/core/static/"):
            areas.add("area:frontend")
    return sorted(areas)


def classify_test_tier(files: Sequence[str], existing_labels: set[str] | None = None) -> int:
    labels = existing_labels or set()
    if "safety-critical" in labels:
        return 3
    non_meta = [p.replace("\\", "/") for p in files if not is_test_path(p) and not is_docs_or_ci_path(p)]
    if not non_meta:
        return 0
    if any(p in TIER3_EXACT or p.startswith(TIER3_PREFIXES) for p in non_meta):
        return 3
    if any(p in TIER2_EXACT or p.startswith(TIER2_PREFIXES) for p in non_meta):
        return 2
    return 1


def classify_hardware_needs(files: Sequence[str], title: str, body: str, tier: int) -> set[str]:
    """Identify hardware environments outside GitHub free Ubuntu runner coverage."""
    needs: set[str] = set()
    intro = BODY_TEST_SECTION_RE.split(body or "", maxsplit=1)[0][:1500]
    text = f"{title}\n{intro}"
    norm = [p.replace("\\", "/") for p in files if not is_test_path(p) and not is_docs_or_ci_path(p)]

    if tier >= 3 or any(p.startswith(("interfaces/", "adapters/robots/", "src/humanoid_motion_")) for p in norm):
        needs.add("needs:real-robot-test")
    if any(
        p in (
            "middleware/core/media/jetson_h264.py",
            "middleware/config.x1_jetson.yaml",
            "tools/diagnostics/check_jetson_encoder.py",
        )
        for p in norm
    ) or (norm and JETSON_RE.search(text)):
        needs.add("needs:jetson-test")
    if any(p.startswith("windows_client/") for p in norm):
        needs.add("needs:windows-test")
    if any(
        p in (
            "middleware/core/media/vr_gateway.py",
            "middleware/core/media/vr_pose_handler.py",
            "adapters/core/vr_input.py",
        )
        for p in norm
    ) or (any(p.startswith(("middleware/core/media/", "adapters/core/")) for p in norm) and VR_RE.search(text)):
        needs.add("needs:vr-test")

    return needs


def build_testing_hint(areas: Sequence[str], tier: int, hw_needs: set[str]) -> str:
    tier_desc = {
        0: "Tier 0: diff review + ./tools/ci/run_fast_tests.sh",
        1: "Tier 1: detached worktree merge + full diff review + ./tools/ci/run_fast_tests.sh",
        2: "Tier 2: Tier 1 + ./tools/ci/run_ros_tests.sh + hc_smoke.py comparison",
        3: "Tier 3 (SAFETY-CRITICAL): Tier 2 + safety invariant audit + mandatory human maintainer sign-off",
    }[tier]
    short_areas = [a.removeprefix("area:") for a in areas[:3]] or ["general"]
    hw_str = ", ".join(sorted(n.removeprefix("needs:") for n in hw_needs)) or "CI-covered"
    return f"{tier_desc} [{', '.join(short_areas)}; {hw_str}]"


def parse_merge_checks(
    comments: Sequence[dict[str, Any]],
    pr_author: str,
    head_sha: str,
    *,
    maintainers: set[str] | None = None,
) -> dict[str, Any]:
    """Parse `merge-check` comments matching `TESTING.md` for the PR's current head commit.

    Rules:
    - First non-empty line is `merge-check`.
    - `head:` line carries a >=7-hex prefix of `head_sha`.
    - `verdict:` starts with `safe to merge` or `not yet`.
    - PR author's own comments never count; latest valid check per account wins.
    - Maintainer status is verified via explicit `maintainers` allowlist when set,
      or GitHub `author_association` in OWNER/MEMBER/COLLABORATOR otherwise.
    """
    head_low = (head_sha or "").lower()
    author_low = (pr_author or "").lower()
    maint_set = {m.lower() for m in maintainers} if maintainers else None
    by_user: dict[str, dict[str, Any]] = {}

    for comment in comments:
        user = (comment.get("author") or "").strip()
        if not user or user.lower() == author_low:
            continue
        body = comment.get("body") or ""
        lines = [ln.strip() for ln in body.splitlines() if ln.strip()]
        if not lines or lines[0].lower() != "merge-check":
            continue

        sha_match = None
        verdict = None
        env_lines: list[str] = []
        for ln in lines[1:]:
            if sha_match is None:
                m = HEAD_SHA_RE.match(ln)
                if m:
                    sha_match = m.group(1).lower()
            if verdict is None:
                vm = VERDICT_RE.match(ln)
                if vm:
                    vtxt = vm.group(1).strip().lower()
                    if vtxt.startswith("safe to merge"):
                        verdict = "safe"
                    elif vtxt.startswith("not yet"):
                        verdict = "not_yet"
            if ln.lower().startswith(("env", "hardware", "smoke:")):
                env_lines.append(ln)

        if not sha_match or not verdict or not head_low.startswith(sha_match):
            continue

        assoc = (comment.get("author_association") or "").upper()
        is_maintainer = (
            user.lower() in maint_set
            if maint_set is not None
            else assoc in DEFAULT_MAINTAINER_ASSOCIATIONS
        )

        # Only credit hardware verification lines (never match "untested hardware: real robot").
        hw_text = "\n".join(env_lines)
        by_user[user.lower()] = {
            "user": user,
            "verdict": verdict,
            "maintainer": is_maintainer,
            "tested_real_robot": bool(REAL_ROBOT_HW_RE.search(hw_text)),
            "tested_jetson": bool(JETSON_RE.search(hw_text)),
            "tested_windows": bool(WINDOWS_HW_RE.search(hw_text)),
            "tested_vr": bool(VR_RE.search(hw_text)),
        }

    safe_entries = [v for v in by_user.values() if v["verdict"] == "safe"]
    not_yet_entries = [v for v in by_user.values() if v["verdict"] == "not_yet"]
    maintainer_safe = sorted(v["user"] for v in safe_entries if v["maintainer"])

    return {
        "safe_users": sorted(v["user"] for v in safe_entries),
        "not_yet_users": sorted(v["user"] for v in not_yet_entries),
        "maintainer_safe_users": maintainer_safe,
        "safe_count": len(safe_entries),
        "not_yet_count": len(not_yet_entries),
        "maintainer_safe_count": len(maintainer_safe),
        "tested_real_robot": any(v["tested_real_robot"] for v in safe_entries),
        "tested_jetson": any(v["tested_jetson"] for v in safe_entries),
        "tested_windows": any(v["tested_windows"] for v in safe_entries),
        "tested_vr": any(v["tested_vr"] for v in safe_entries),
    }


def extract_gate_statuses(check_runs: Sequence[dict[str, Any]]) -> dict[str, str]:
    """Return latest conclusion/status for each required CI / PR check."""
    latest: dict[str, dict[str, Any]] = {}
    for run in check_runs:
        name = run.get("name")
        if name not in REQUIRED_CHECKS:
            continue
        ts = run.get("completed_at") or run.get("started_at") or ""
        prev = latest.get(name)
        if prev is None or ts >= (prev.get("completed_at") or prev.get("started_at") or ""):
            latest[name] = run

    out: dict[str, str] = {}
    for name in REQUIRED_CHECKS:
        rec = latest.get(name)
        out[name] = (rec.get("conclusion") or rec.get("status") or "UNKNOWN").upper() if rec else "MISSING"
    return out


def is_ready_to_merge(tier: int, merge_checks: dict[str, Any]) -> bool:
    if merge_checks["not_yet_count"] > 0:
        return False
    if merge_checks["safe_count"] < 2:
        return False
    if tier >= 3 and merge_checks["maintainer_safe_count"] < 1:
        return False
    return True


def compute_managed_labels(
    *,
    files: Sequence[str],
    title: str,
    body: str,
    existing_labels: set[str],
    is_draft: bool,
    is_conflicting: bool,
    gate_states: dict[str, str],
    merge_checks: dict[str, Any],
) -> set[str]:
    desired: set[str] = set()
    areas = classify_areas(files)
    tier = classify_test_tier(files, existing_labels)
    hw_needs = classify_hardware_needs(files, title, body, tier)

    desired.update(areas)
    desired.add(f"tier:{tier}")
    if tier >= 3:
        desired.add("safety-critical")

    if is_conflicting:
        desired.add("needs-rebase")
    if gate_states.get(PR_CHECK_NAME) in ("FAILURE", "TIMED_OUT", "ACTION_REQUIRED"):
        desired.add("needs-pr-check")

    gates_green = (
        not is_draft
        and not is_conflicting
        and all(gate_states.get(chk) == "SUCCESS" for chk in REQUIRED_CHECKS)
        and "duplicate" not in existing_labels
        and "off-goal" not in existing_labels
    )

    if gates_green:
        safe = merge_checks["safe_count"]
        not_yet = merge_checks["not_yet_count"]
        maint_safe = merge_checks["maintainer_safe_count"]

        if safe >= 1 and not_yet >= 1:
            desired.add("checks-disagree")
        elif is_ready_to_merge(tier, merge_checks):
            desired.add("ready-to-merge")
        elif not_yet == 0:
            if safe >= 2 and tier >= 3 and maint_safe == 0:
                desired.add("needs-human-safety-signoff")
            elif safe == 1:
                desired.add("needs-2nd-check")
                if tier >= 3 and maint_safe == 0:
                    desired.add("needs-human-safety-signoff")
            else:
                desired.add("needs-1st-check")
                if tier >= 3:
                    desired.add("needs-human-safety-signoff")

        if "ready-to-merge" not in desired:
            if "needs:real-robot-test" in hw_needs and not merge_checks["tested_real_robot"]:
                desired.add("needs:real-robot-test")
            if "needs:jetson-test" in hw_needs and not merge_checks["tested_jetson"]:
                desired.add("needs:jetson-test")
            if "needs:windows-test" in hw_needs and not merge_checks["tested_windows"]:
                desired.add("needs:windows-test")
            if "needs:vr-test" in hw_needs and not merge_checks["tested_vr"]:
                desired.add("needs:vr-test")

    return desired


class GitHubClient:
    def __init__(self, token: str):
        self.token = token

    def _request(self, method: str, url: str, data: Any = None) -> Any:
        headers = {
            "Authorization": f"Bearer {self.token}",
            "Accept": "application/vnd.github+json",
            "X-GitHub-Api-Version": "2022-11-28",
            "User-Agent": "hc-teleop-triage-automation",
        }
        payload = None
        if data is not None:
            headers["Content-Type"] = "application/json"
            payload = json.dumps(data).encode("utf-8")
        req = urllib.request.Request(url, data=payload, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=30) as resp:
                raw = resp.read().decode("utf-8")
                return json.loads(raw) if raw else None
        except urllib.error.HTTPError as exc:
            err_body = exc.read().decode("utf-8", errors="replace")
            raise RuntimeError(f"GitHub API {method} {url} failed ({exc.code}): {err_body[:400]}") from exc

    def rest(self, method: str, path: str, data: Any = None) -> Any:
        return self._request(method, f"https://api.github.com/{path.lstrip('/')}", data=data)

    def rest_paginated(self, path: str, max_pages: int = 10) -> list[Any]:
        items: list[Any] = []
        sep = "&" if "?" in path else "?"
        for page in range(1, max_pages + 1):
            batch = self.rest("GET", f"{path}{sep}per_page=100&page={page}")
            if not batch:
                break
            items.extend(batch)
            if len(batch) < 100:
                break
        return items

    def graphql(self, query: str, variables: dict[str, Any] | None = None) -> dict[str, Any]:
        res = self._request(
            "POST",
            "https://api.github.com/graphql",
            data={"query": query, "variables": variables or {}},
        )
        if res.get("errors"):
            raise RuntimeError(f"GraphQL error: {res['errors'][:2]}")
        return res["data"]


def sync_pr_labels(
    gh: GitHubClient,
    repo: str,
    number: int,
    current: set[str],
    desired: set[str],
) -> tuple[list[str], list[str]]:
    to_add = sorted(desired - current)
    to_remove = sorted((current & MANAGED_LABELS) - desired)
    if to_add:
        gh.rest("POST", f"repos/{repo}/issues/{number}/labels", data={"labels": to_add})
    for lbl in to_remove:
        enc = urllib.parse.quote(lbl, safe="")
        try:
            gh.rest("DELETE", f"repos/{repo}/issues/{number}/labels/{enc}")
        except RuntimeError:
            pass
    return to_add, to_remove


def parse_maintainers_env(raw: str | None) -> set[str] | None:
    if not raw:
        return None
    cleaned = {item.strip().lstrip("@").lower() for item in raw.split(",") if item.strip()}
    return cleaned or None


def cmd_triage_one(gh: GitHubClient, repo: str, pr_number: int, maintainers: set[str] | None) -> None:
    pr = gh.rest("GET", f"repos/{repo}/pulls/{pr_number}")
    if pr.get("state") != "open":
        print(f"PR #{pr_number} is {pr.get('state')}; skipping.")
        return

    files = [f["filename"] for f in gh.rest_paginated(f"repos/{repo}/pulls/{pr_number}/files")]
    raw_comments = gh.rest_paginated(f"repos/{repo}/issues/{pr_number}/comments")
    comments = [
        {
            "author": (c.get("user") or {}).get("login", ""),
            "author_association": c.get("author_association", ""),
            "body": c.get("body") or "",
        }
        for c in raw_comments
    ]

    head_sha = (pr.get("head") or {}).get("sha", "")
    checks_resp = gh.rest("GET", f"repos/{repo}/commits/{head_sha}/check-runs?per_page=100")
    gate_states = extract_gate_statuses(checks_resp.get("check_runs", []))

    existing_labels = {l["name"] for l in pr.get("labels", [])}
    mc = parse_merge_checks(comments, (pr.get("user") or {}).get("login", ""), head_sha, maintainers=maintainers)

    desired = compute_managed_labels(
        files=files,
        title=pr.get("title") or "",
        body=pr.get("body") or "",
        existing_labels=existing_labels,
        is_draft=bool(pr.get("draft")),
        is_conflicting=(pr.get("mergeable_state") == "dirty" or pr.get("mergeable") is False),
        gate_states=gate_states,
        merge_checks=mc,
    )
    added, removed = sync_pr_labels(gh, repo, pr_number, existing_labels, desired)
    print(f"PR #{pr_number}: added={added} removed={removed} gates={gate_states} checks={mc['safe_count']}/{mc['not_yet_count']}")


STAGE_A_QUERY = """
query($q: String!, $cursor: String) {
  search(query: $q, type: ISSUE, first: 50, after: $cursor) {
    pageInfo { hasNextPage endCursor }
    nodes {
      ... on PullRequest {
        number
        title
        url
        isDraft
        baseRefName
        headRefOid
        updatedAt
        author { login }
        labels(first: 40) { nodes { name } }
        commits(last: 1) {
          nodes {
            commit {
              statusCheckRollup {
                contexts(first: 50) {
                  nodes {
                    ... on CheckRun {
                      name
                      conclusion
                      status
                      startedAt
                      completedAt
                    }
                  }
                }
              }
            }
          }
        }
      }
    }
  }
}
"""


def fetch_details_batch(gh: GitHubClient, owner: str, name: str, numbers: Sequence[int]) -> dict[int, dict[str, Any]]:
    details: dict[int, dict[str, Any]] = {}
    for start in range(0, len(numbers), 15):
        chunk = numbers[start : start + 15]
        fields = "\n".join(
            f"""
            pr_{n}: pullRequest(number: {n}) {{
              body
              mergeable
              files(first: 100) {{ nodes {{ path }} }}
              comments(last: 100) {{
                nodes {{
                  author {{ login }}
                  authorAssociation
                  body
                }}
              }}
            }}
            """
            for n in chunk
        )
        query = f"query($owner: String!, $name: String!) {{ repository(owner: $owner, name: $name) {{ {fields} }} }}"
        data = gh.graphql(query, {"owner": owner, "name": name})
        repo_data = data.get("repository") or {}
        for n in chunk:
            if repo_data.get(f"pr_{n}"):
                details[n] = repo_data[f"pr_{n}"]
    return details


def build_feed_payload(
    *,
    repo: str,
    candidates: Sequence[dict[str, Any]],
    details: MappingLike,
    maintainers: set[str] | None,
    sync_fn: Any = None,
) -> dict[str, Any]:
    items: list[dict[str, Any]] = []
    ready_to_merge: list[dict[str, Any]] = []

    for pr in candidates:
        num = pr["number"]
        det = details.get(num)
        if not det or det.get("mergeable") == "CONFLICTING":
            continue
        files = [f["path"] for f in (det.get("files") or {}).get("nodes", [])]
        comments = [
            {
                "author": (c.get("author") or {}).get("login", ""),
                "author_association": c.get("authorAssociation", ""),
                "body": c.get("body") or "",
            }
            for c in (det.get("comments") or {}).get("nodes", [])
        ]
        author = (pr.get("author") or {}).get("login", "")
        head_sha = pr["headRefOid"]
        labels = set(pr["_labels"])
        body = det.get("body") or ""

        areas = classify_areas(files)
        tier = classify_test_tier(files, labels)
        hw_needs = classify_hardware_needs(files, pr["title"], body, tier)
        mc = parse_merge_checks(comments, author, head_sha, maintainers=maintainers)

        if sync_fn is not None:
            desired = compute_managed_labels(
                files=files,
                title=pr["title"],
                body=body,
                existing_labels=labels,
                is_draft=False,
                is_conflicting=False,
                gate_states=pr["_gate_states"],
                merge_checks=mc,
            )
            sync_fn(num, labels, desired)

        if is_ready_to_merge(tier, mc):
            ready_to_merge.append({
                "number": num,
                "title": pr["title"],
                "url": pr["url"],
                "head_sha": head_sha,
                "test_tier": tier,
                "checked_by": mc["safe_users"],
                "maintainer_signoffs": mc["maintainer_safe_users"],
            })
            continue

        # Exclude PRs blocked solely by `not yet` unless checks disagree.
        if mc["not_yet_count"] > 0 and mc["safe_count"] == 0:
            continue

        needs_human = tier >= 3 and mc["maintainer_safe_count"] == 0
        remaining_hw = sorted(
            n for n in hw_needs
            if not (
                (n == "needs:real-robot-test" and mc["tested_real_robot"])
                or (n == "needs:jetson-test" and mc["tested_jetson"])
                or (n == "needs:windows-test" and mc["tested_windows"])
                or (n == "needs:vr-test" and mc["tested_vr"])
            )
        )
        items.append({
            "number": num,
            "title": pr["title"],
            "url": pr["url"],
            "author": author,
            "base": pr["baseRefName"],
            "head_sha": head_sha,
            "updated_at": pr["updatedAt"],
            "safety_critical": tier >= 3,
            "test_tier": tier,
            "areas": areas,
            "hardware_needs": remaining_hw,
            "safe_checks": mc["safe_count"],
            "not_yet_checks": mc["not_yet_count"],
            "maintainer_signoffs": mc["maintainer_safe_users"],
            "needs_human_safety_signoff": needs_human,
            "checked_by": mc["safe_users"],
            "disagrees": mc["safe_count"] >= 1 and mc["not_yet_count"] >= 1,
            "testing_hint": build_testing_hint(areas, tier, set(remaining_hw)),
        })

    # Priority: safety-critical -> disagrees -> awaiting maintainer signoff -> 1-check-away -> newer -> higher tier.
    items.sort(
        key=lambda x: (
            0 if x["safety_critical"] else 1,
            0 if x["disagrees"] else (1 if (x["safe_checks"] >= 2 and x["needs_human_safety_signoff"]) else (2 if x["safe_checks"] == 1 else 3)),
            -x["number"],
            -x["test_tier"],
        )
    )
    ready_to_merge.sort(key=lambda x: x["number"])

    return {
        "schema_version": 1,
        "repo": repo,
        "generated_at": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "counts": {
            "gate_passing_candidates": len(candidates),
            "needing_tests": len(items),
            "ready_to_merge": len(ready_to_merge),
        },
        "items": items,
        "ready_to_merge": ready_to_merge,
    }


MappingLike = dict[int, dict[str, Any]]


def cmd_build_feed(
    gh: GitHubClient,
    repo: str,
    out_path: str,
    max_pages: int,
    sync_labels: bool,
    maintainers: set[str] | None,
) -> None:
    owner, name = repo.split("/", 1)
    search_q = f"repo:{repo} is:pr is:open -is:draft base:main -label:duplicate -label:off-goal sort:updated-desc"
    cursor = None
    all_open: list[dict[str, Any]] = []

    for _ in range(max_pages):
        data = gh.graphql(STAGE_A_QUERY, {"q": search_q, "cursor": cursor})
        conn = data["search"]
        all_open.extend(n for n in conn["nodes"] if n and "number" in n)
        if not conn["pageInfo"]["hasNextPage"]:
            break
        cursor = conn["pageInfo"]["endCursor"]

    candidates: list[dict[str, Any]] = []
    for pr in all_open:
        if pr["isDraft"] or pr["baseRefName"] != "main":
            continue
        labels = {l["name"] for l in pr["labels"]["nodes"]}
        if "duplicate" in labels or "off-goal" in labels:
            continue
        commits = pr["commits"]["nodes"]
        contexts: list[dict[str, Any]] = []
        if commits and commits[0]["commit"].get("statusCheckRollup"):
            for ctx in commits[0]["commit"]["statusCheckRollup"]["contexts"]["nodes"]:
                if ctx and "name" in ctx:
                    contexts.append({
                        "name": ctx["name"],
                        "conclusion": ctx.get("conclusion"),
                        "status": ctx.get("status"),
                        "completed_at": ctx.get("completedAt"),
                        "started_at": ctx.get("startedAt"),
                    })
        gate_states = extract_gate_statuses(contexts)
        if not all(gate_states.get(chk) == "SUCCESS" for chk in REQUIRED_CHECKS):
            continue
        pr["_labels"] = labels
        pr["_gate_states"] = gate_states
        candidates.append(pr)

    details = fetch_details_batch(gh, owner, name, [p["number"] for p in candidates])
    sync_fn = (lambda num, cur, des: sync_pr_labels(gh, repo, num, cur, des)) if sync_labels else None
    feed = build_feed_payload(
        repo=repo,
        candidates=candidates,
        details=details,
        maintainers=maintainers,
        sync_fn=sync_fn,
    )
    feed["counts"]["total_open_scanned"] = len(all_open)

    with open(out_path, "w", encoding="utf-8") as fh:
        json.dump(feed, fh, indent=2)
        fh.write("\n")
    print(f"Wrote {out_path}: {feed['counts']}")


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="HC-teleop-robotic PR triage and testing-feed builder")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p1 = sub.add_parser("triage-one", help="Sync managed labels on one open PR")
    p1.add_argument("--repo", required=True)
    p1.add_argument("--pr", type=int, required=True)
    p1.add_argument("--maintainers", default=os.environ.get("HC_SAFETY_MAINTAINERS", ""))

    p2 = sub.add_parser("build-feed", help="Generate queue.json for gate-passing PRs needing verification")
    p2.add_argument("--repo", required=True)
    p2.add_argument("--out", required=True)
    p2.add_argument("--max-pages", type=int, default=20)
    p2.add_argument("--sync-labels", action="store_true")
    p2.add_argument("--maintainers", default=os.environ.get("HC_SAFETY_MAINTAINERS", ""))

    args = parser.parse_args(argv)
    token = os.environ.get("GITHUB_TOKEN") or os.environ.get("GH_TOKEN")
    if not token:
        print("GITHUB_TOKEN is required", file=sys.stderr)
        return 2

    gh = GitHubClient(token)
    maintainers = parse_maintainers_env(args.maintainers)
    if args.cmd == "triage-one":
        cmd_triage_one(gh, args.repo, args.pr, maintainers)
    else:
        cmd_build_feed(gh, args.repo, args.out, args.max_pages, args.sync_labels, maintainers)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
