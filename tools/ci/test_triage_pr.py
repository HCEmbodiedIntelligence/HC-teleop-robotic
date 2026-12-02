"""Unit tests for tools/ci/triage_pr.py."""
from __future__ import annotations

import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import triage_pr  # noqa: E402

HEAD_SHA = "abcdef1234567890abcdef1234567890abcdef12"
ALL_GREEN = {chk: "SUCCESS" for chk in triage_pr.REQUIRED_CHECKS}


def make_comment(author: str, verdict: str, *, head: str = HEAD_SHA[:12], assoc: str = "NONE", env_line: str = "Ubuntu 22.04"):
    return {
        "author": author,
        "author_association": assoc,
        "body": (
            "merge-check\n"
            f"head: {head}\n"
            "tier: Tier 3\n"
            "merge: clean\n"
            f"verdict: {verdict}\n"
            f"env / tool and model: {env_line} / manual\n"
        ),
    }


class TriagePrTests(unittest.TestCase):
    def test_classify_areas_and_tiers(self) -> None:
        self.assertEqual(triage_pr.classify_test_tier(["docs/DAGGER.md", "tests/test_vr_data.py"]), 0)
        self.assertEqual(triage_pr.classify_test_tier(["upload_client/humanoid_upload/queue.py"]), 1)
        self.assertEqual(triage_pr.classify_test_tier(["middleware/core/recording/topic_recorder.py"]), 2)
        self.assertEqual(triage_pr.classify_test_tier(["middleware/core/control/safety_controller.py"]), 3)
        self.assertEqual(triage_pr.classify_test_tier(["interfaces/hardware_interface_v2.yaml"]), 3)

        areas = triage_pr.classify_areas([
            "middleware/core/control/ros_bridge.py",
            "windows_client/lan.py",
            "tests/test_control_ownership.py",
        ])
        self.assertEqual(areas, ["area:control", "area:tests", "area:windows"])

    def test_parse_merge_checks_ignores_author_and_stale_head(self) -> None:
        comments = [
            make_comment("pr-author", "safe to merge", assoc="OWNER"),  # author self-approval ignored
            make_comment("verifier-a", "safe to merge", head="1111111"),  # stale commit ignored
            make_comment("verifier-b", "not yet: missing test"),
            make_comment("verifier-b", "safe to merge", assoc="CONTRIBUTOR"),  # latest wins
            make_comment("maint-1", "safe to merge", assoc="MEMBER", env_line="real-robot bench X1"),
        ]
        mc = triage_pr.parse_merge_checks(comments, "pr-author", HEAD_SHA)
        self.assertEqual(mc["safe_users"], ["maint-1", "verifier-b"])
        self.assertEqual(mc["not_yet_users"], [])
        self.assertEqual(mc["maintainer_safe_users"], ["maint-1"])
        self.assertTrue(mc["tested_real_robot"])

    def test_tier3_requires_human_maintainer_signoff(self) -> None:
        # Two non-maintainer safe checks on a Tier 3 control PR must NOT enter ready-to-merge.
        comments = [
            make_comment("ai-verifier-1", "safe to merge", assoc="NONE"),
            make_comment("ai-verifier-2", "safe to merge", assoc="CONTRIBUTOR"),
        ]
        mc = triage_pr.parse_merge_checks(comments, "author", HEAD_SHA)
        labels = triage_pr.compute_managed_labels(
            files=["middleware/core/control/control_ownership.py"],
            title="control: tighten permit expiry",
            body="body",
            existing_labels=set(),
            is_draft=False,
            is_conflicting=False,
            gate_states=ALL_GREEN,
            merge_checks=mc,
        )
        self.assertIn("tier:3", labels)
        self.assertIn("safety-critical", labels)
        self.assertIn("needs-human-safety-signoff", labels)
        self.assertNotIn("ready-to-merge", labels)

        # Adding 1 maintainer safe check unlocks ready-to-merge.
        comments.append(make_comment("lead-eng", "safe to merge", assoc="OWNER", env_line="real-robot X1"))
        mc2 = triage_pr.parse_merge_checks(comments, "author", HEAD_SHA)
        labels2 = triage_pr.compute_managed_labels(
            files=["middleware/core/control/control_ownership.py"],
            title="control: tighten permit expiry",
            body="body",
            existing_labels=set(),
            is_draft=False,
            is_conflicting=False,
            gate_states=ALL_GREEN,
            merge_checks=mc2,
        )
        self.assertIn("ready-to-merge", labels2)
        self.assertNotIn("needs-human-safety-signoff", labels2)
        self.assertNotIn("needs:real-robot-test", labels2)

    def test_disagreement_and_tier1_dual_signoff(self) -> None:
        mc_disagree = triage_pr.parse_merge_checks(
            [
                make_comment("rev-1", "safe to merge"),
                make_comment("rev-2", "not yet: race condition"),
            ],
            "author",
            HEAD_SHA,
        )
        labels = triage_pr.compute_managed_labels(
            files=["upload_client/humanoid_upload/queue.py"],
            title="upload: retry backoff",
            body="body",
            existing_labels=set(),
            is_draft=False,
            is_conflicting=False,
            gate_states=ALL_GREEN,
            merge_checks=mc_disagree,
        )
        self.assertIn("checks-disagree", labels)
        self.assertNotIn("ready-to-merge", labels)

        # Tier 1 PR with 2 independent safe checks (even non-maintainer) becomes ready-to-merge.
        mc_tier1 = triage_pr.parse_merge_checks(
            [
                make_comment("rev-1", "safe to merge"),
                make_comment("rev-2", "safe to merge"),
            ],
            "author",
            HEAD_SHA,
        )
        labels_ok = triage_pr.compute_managed_labels(
            files=["upload_client/humanoid_upload/queue.py"],
            title="upload: retry backoff",
            body="body",
            existing_labels=set(),
            is_draft=False,
            is_conflicting=False,
            gate_states=ALL_GREEN,
            merge_checks=mc_tier1,
        )
        self.assertIn("tier:1", labels_ok)
        self.assertIn("ready-to-merge", labels_ok)

    def test_build_feed_priority_ordering(self) -> None:
        candidates = [
            {
                "number": 10,
                "title": "docs: clarify readme",
                "url": "https://example/10",
                "baseRefName": "main",
                "headRefOid": HEAD_SHA,
                "updatedAt": "2026-12-02T00:00:00Z",
                "author": {"login": "a"},
                "_labels": set(),
                "_gate_states": ALL_GREEN,
            },
            {
                "number": 11,
                "title": "control: estop fence",
                "url": "https://example/11",
                "baseRefName": "main",
                "headRefOid": HEAD_SHA,
                "updatedAt": "2026-12-02T00:00:00Z",
                "author": {"login": "b"},
                "_labels": set(),
                "_gate_states": ALL_GREEN,
            },
            {
                "number": 12,
                "title": "upload: ready item",
                "url": "https://example/12",
                "baseRefName": "main",
                "headRefOid": HEAD_SHA,
                "updatedAt": "2026-12-02T00:00:00Z",
                "author": {"login": "c"},
                "_labels": set(),
                "_gate_states": ALL_GREEN,
            },
        ]
        details = {
            10: {"body": "", "mergeable": "MERGEABLE", "files": {"nodes": [{"path": "README.md"}]}, "comments": {"nodes": []}},
            11: {"body": "", "mergeable": "MERGEABLE", "files": {"nodes": [{"path": "middleware/core/control/safety_controller.py"}]}, "comments": {"nodes": []}},
            12: {
                "body": "",
                "mergeable": "MERGEABLE",
                "files": {"nodes": [{"path": "upload_client/humanoid_upload/queue.py"}]},
                "comments": {
                    "nodes": [
                        {"author": {"login": "r1"}, "authorAssociation": "NONE", "body": make_comment("r1", "safe to merge")["body"]},
                        {"author": {"login": "r2"}, "authorAssociation": "NONE", "body": make_comment("r2", "safe to merge")["body"]},
                    ]
                },
            },
        }
        feed = triage_pr.build_feed_payload(repo="org/repo", candidates=candidates, details=details, maintainers=None)
        self.assertEqual([i["number"] for i in feed["items"]], [11, 10])
        self.assertTrue(feed["items"][0]["safety_critical"])
        self.assertEqual([r["number"] for r in feed["ready_to_merge"]], [12])


if __name__ == "__main__":
    unittest.main()
