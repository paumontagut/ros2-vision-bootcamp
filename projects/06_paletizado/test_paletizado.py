"""Unit tests of project 06 (no ROS): measurement, placement strategies, arm sequence.

    python3 projects/06_paletizado/test_paletizado.py
"""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "snippets"), str(ROOT / "pipeline_ws/src/bootcamp_sim"),
                str(ROOT / "pipeline_ws/src/projects/bootcamp_p06_palletizing")]

from algo_utils import place_rectangles  # noqa: E402
from bootcamp_sim.sim_core import Camera, SimObject, World, render  # noqa: E402
from bootcamp_p06_palletizing.logic import (STRATEGIES, Placement, approach_conflicts, arm_sequence,  # noqa: E402
                                            check_plan, measure_boxes, min_gap, parallax_factor,
                                            place_in_order, plan_pallet, upper_bound)


def top_down_world(*boxes) -> World:
    cam = Camera(width=640, height=480, fx=500.0, fy=500.0, mount_x=1.0, mount_z=2.0, pitch=math.pi / 2)
    return World(objects=list(boxes), camera=cam, floor="plain")


class TestMeasurement(unittest.TestCase):
    def measure(self, method, h=0.3):
        w = top_down_world(SimObject("b", x=1.3, y=0.5, yaw=0.4, size=(0.30, 0.20, h), color="blue"))
        bgr, depth = render(w)
        c = w.camera
        return measure_boxes(bgr, depth, c.fx, c.fy, c.cx, c.cy, 2.0, method)

    def test_corrected_size_within_a_few_mm(self):
        (m,) = self.measure("corrected")
        self.assertAlmostEqual(m.length, 0.30, delta=0.006)
        self.assertAlmostEqual(m.width, 0.20, delta=0.006)
        self.assertAlmostEqual(m.height, 0.30, delta=0.003)

    def test_scaling_at_floor_overestimates_by_parallax(self):
        (m,) = self.measure("top_floor")
        expected = 0.30 * parallax_factor(2.0, 0.30)
        self.assertAlmostEqual(m.length, expected, delta=0.008)

    def test_silhouette_is_worse_than_top_face(self):
        (s,) = self.measure("silhouette")
        (t,) = self.measure("top_floor")
        self.assertGreater(s.length, t.length)

    def test_two_boxes_two_measurements(self):
        w = top_down_world(SimObject("a", x=0.8, y=-0.4, size=(0.2, 0.1, 0.1)),
                           SimObject("b", x=1.3, y=0.4, size=(0.3, 0.2, 0.2), color="green"))
        bgr, depth = render(w)
        c = w.camera
        self.assertEqual(len(measure_boxes(bgr, depth, c.fx, c.fy, c.cx, c.cy, 2.0)), 2)

    def test_empty_floor(self):
        w = top_down_world()
        bgr, depth = render(w)
        c = w.camera
        self.assertEqual(measure_boxes(bgr, depth, c.fx, c.fy, c.cx, c.cy, 2.0), [])


class TestPlanning(unittest.TestCase):
    SIZES = [(0.40, 0.30), (0.45, 0.30), (0.30, 0.20), (0.35, 0.25), (0.40, 0.40), (0.25, 0.20),
             (0.35, 0.25), (0.45, 0.20), (0.30, 0.30), (0.40, 0.35), (0.20, 0.15), (0.30, 0.25)]

    def test_every_strategy_gives_a_valid_plan(self):
        for s in STRATEGIES:
            for rot in (True, False):
                r = plan_pallet(self.SIZES, (1.2, 0.8), s, rot, 0.01, iterations=30)
                self.assertEqual(check_plan(r.placements, (1.2, 0.8), 0.01), [], s)
                self.assertEqual(len(r.placements) + len(r.unplaced), len(self.SIZES))
                self.assertGreaterEqual(min_gap(r.placements), 0.01 - 1e-9)
                self.assertLessEqual(r.occupancy, upper_bound(self.SIZES) + 1e-9)

    def test_corner_mode_matches_snippet(self):
        sizes = [(0.5, 0.25), (0.25, 0.25), (0.75, 0.5), (0.5, 0.5), (0.125, 0.25)]
        order = sorted(range(len(sizes)), key=lambda i: sizes[i][0] * sizes[i][1], reverse=True)
        mine = place_in_order(sizes, order, 1.25, 0.75, True, "corner")
        ref = place_rectangles(sizes, 1.25, 0.75, True)
        self.assertEqual(sorted(mine[0]), sorted(ref[0]))
        self.assertEqual(sorted(mine[1]), sorted(ref[1]))

    def test_bottom_left_fills_a_hole_that_corner_misses(self):
        # tall box, then a short one next to it leaves a hole above the short one
        sizes = [(0.2, 0.8), (0.2, 0.2), (0.2, 0.2), (0.2, 0.6)]
        order = [0, 1, 2, 3]
        corner = place_in_order(sizes, order, 0.6, 0.8, False, "corner")
        bl = place_in_order(sizes, order, 0.6, 0.8, False, "bottom_left")
        self.assertLessEqual(len(bl[1]), len(corner[1]))

    def test_perfect_fit_is_found(self):
        sizes = [(0.6, 0.4)] * 4
        for s in STRATEGIES:
            r = plan_pallet(sizes, (1.2, 0.8), s, True, 0.0, iterations=5)
            self.assertAlmostEqual(r.occupancy, 1.0, places=9, msg=s)

    def test_random_search_never_worse_than_bottom_left(self):
        rng = np.random.default_rng(1)
        for _ in range(5):
            sizes = [(rng.uniform(0.15, 0.5), rng.uniform(0.1, 0.4)) for _ in range(15)]
            bl = plan_pallet(sizes, strategy="bottom_left")
            rs = plan_pallet(sizes, strategy="random_search", iterations=20)
            self.assertGreaterEqual(rs.occupancy, bl.occupancy - 1e-12)

    def test_rotation_disabled_keeps_orientation(self):
        r = plan_pallet([(0.9, 0.2)], (1.2, 0.8), "bottom_left", allow_rotation=False, margin=0.0)
        self.assertFalse(r.placements[0].rotated)
        self.assertAlmostEqual(r.placements[0].length, 0.9)

    def test_too_big_box_is_unplaced(self):
        r = plan_pallet([(1.3, 0.9)], strategy="greedy")
        self.assertEqual(r.unplaced, [0])

    def test_unknown_strategy(self):
        with self.assertRaises(ValueError):
            plan_pallet([(0.1, 0.1)], strategy="magic")


class TestSequence(unittest.TestCase):
    def test_far_first_has_no_blocked_approach(self):
        # a column of boxes in front of the arm
        boxes = [Placement(i, 0.5, 0.2 * i, 0.2, 0.15) for i in range(4)]
        arm = (0.6, -0.4)
        far = arm_sequence(boxes, arm)
        self.assertEqual([p.index for p in far], [3, 2, 1, 0])
        self.assertEqual(approach_conflicts(far, arm), 0)
        self.assertEqual(approach_conflicts(far[::-1], arm), 3)


if __name__ == "__main__":
    unittest.main()
