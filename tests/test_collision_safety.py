import unittest

import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from adapters.core import collision_safety
from adapters.core.collision_safety import (
    aabb_distance,
    build_protected_pairs,
    calibrate_pybullet_clearances,
    calibrated_clearance,
    collision_deficit,
    create_native_collision_guard,
    descendants,
    evaluate_pybullet_collision,
    improves_collision_clearance,
    tree_distance,
)


class CollisionSafetyTests(unittest.TestCase):
    def setUp(self):
        # body(0)-torso(1), right root(2)-r1(3)-r2(4)-r3(5),
        # left root(6)-l1(7)-l2(8)-l3(9)
        self.parents = {
            0: -1,
            1: 0,
            2: 1,
            3: 2,
            4: 3,
            5: 4,
            6: 1,
            7: 6,
            8: 7,
            9: 8,
        }

    def test_aabb_distance(self):
        first = ((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
        self.assertEqual(aabb_distance(first, ((0.5, 0.5, 0.5), (2, 2, 2))), 0.0)
        self.assertAlmostEqual(
            aabb_distance(first, ((2.0, 3.0, 1.0), (3.0, 4.0, 2.0))),
            5**0.5,
        )

    def test_tree_helpers(self):
        self.assertEqual(descendants(self.parents, 2), {3, 4, 5})
        self.assertEqual(tree_distance(self.parents, 3, 5), 2)
        self.assertEqual(tree_distance(self.parents, 5, 9), 8)

    def test_protected_pairs_ignore_only_nearby_kinematic_neighbors(self):
        right, left, pairs = build_protected_pairs(
            {-1, *self.parents}, self.parents, 2, 6, ignore_graph_distance=2
        )
        self.assertEqual(right, {3, 4, 5})
        self.assertEqual(left, {7, 8, 9})
        self.assertNotIn((3, 4), pairs)
        self.assertNotIn((3, 2), pairs)
        self.assertIn((-1, 5), pairs)
        self.assertIn((3, 7), pairs)
        self.assertIn((1, 5), pairs)

    def test_intra_arm_pairs_can_be_disabled_without_disabling_body_or_inter_arm(self):
        right, left, pairs = build_protected_pairs(
            {-1, *self.parents},
            self.parents,
            2,
            6,
            ignore_graph_distance=2,
            check_intra_arm=False,
        )
        self.assertFalse(
            any(first in right and second in right for first, second in pairs)
        )
        self.assertFalse(
            any(first in left and second in left for first, second in pairs)
        )
        self.assertIn((3, 7), pairs)
        self.assertIn((-1, 5), pairs)

    def test_home_clearance_is_calibrated_but_not_ignored(self):
        self.assertEqual(calibrated_clearance(0.02, None, 0.004), 0.02)
        self.assertAlmostEqual(calibrated_clearance(0.02, 0.007, 0.004), 0.003)
        self.assertEqual(calibrated_clearance(0.02, -0.001, 0.004), 0.0)

    def test_only_monotonic_escape_is_allowed_inside_protected_zone(self):
        current = ("body", "arm", 0.005, 0.02)
        improving = ("body", "arm", 0.006, 0.02)
        worsening = ("body", "arm", 0.004, 0.02)

        self.assertAlmostEqual(collision_deficit(current), 0.015)
        self.assertTrue(improves_collision_clearance(current, improving, 1e-5))
        self.assertFalse(improves_collision_clearance(current, worsening, 1e-5))
        self.assertFalse(improves_collision_clearance(None, improving, 1e-5))

    def test_no_humanoid_motion_server_fallback_import(self):
        source = Path("adapters/core/collision_safety.py").read_text(encoding="utf-8")
        self.assertNotIn("humanoid_motion_server", source)

    def test_create_native_collision_guard_respects_disabled_flag(self):
        with patch.dict(os.environ, {"HC_NATIVE_EXT": "0"}):
            self.assertIsNone(
                create_native_collision_guard(
                    "robot.urdf", {}, [("a", "b")], 0.02, 0.008, 1e-5
                )
            )
        self.assertIsNone(
            create_native_collision_guard(None, {}, [("a", "b")], 0.02, 0.008, 1e-5)
        )

    def test_shared_pybullet_calibration_and_evaluation_cache_aabbs(self):
        aabbs = {
            0: ((0.0, 0.0, 0.0), (0.1, 0.1, 0.1)),
            1: ((0.004, 0.0, 0.0), (0.104, 0.1, 0.1)),
            2: ((0.5, 0.5, 0.5), (0.6, 0.6, 0.6)),
        }
        closest = {
            (0, 1): [(0,) * 8 + (0.005,)],
            (0, 2): [(0,) * 8 + (0.4,)],
        }
        aabb_calls: list[int] = []

        def fake_get_aabb(_robot_id, link_idx, **_kwargs):
            aabb_calls.append(link_idx)
            return aabbs[link_idx]

        def fake_closest(_a, _b, _dist, *, linkIndexA, linkIndexB, **_kwargs):
            return closest.get((linkIndexA, linkIndexB), [])

        fake_bullet = SimpleNamespace(
            getAABB=fake_get_aabb, getClosestPoints=fake_closest
        )
        clearances, adjusted = calibrate_pybullet_clearances(
            fake_bullet,
            1,
            0,
            [(0, 1), (0, 2)],
            0.02,
            0.002,
            collision_links={0, 1, 2},
        )
        self.assertEqual(adjusted, 1)
        self.assertAlmostEqual(clearances[(0, 1)], 0.003)
        self.assertEqual(clearances[(0, 2)], 0.02)
        self.assertEqual(len(aabb_calls), 3)

        # Tighten live distance on (0, 1) to 0.001 so it violates 0.003 clearance.
        closest[(0, 1)] = [(0,) * 8 + (0.001,)]
        aabb_calls.clear()
        worst = evaluate_pybullet_collision(
            fake_bullet,
            1,
            0,
            clearances,
            {0: "base", 1: "r1", 2: "l1"},
            collision_links={0, 1, 2},
        )
        self.assertEqual(len(aabb_calls), 3)
        self.assertEqual(worst, ("base", "r1", 0.001, 0.003))
        self.assertIs(collision_safety.evaluate_pybullet_collision, evaluate_pybullet_collision)


if __name__ == "__main__":
    unittest.main()
