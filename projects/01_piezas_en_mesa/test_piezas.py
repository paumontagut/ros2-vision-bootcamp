"""Tests of the project 01 logic (no ROS).

    python3 projects/01_piezas_en_mesa/test_piezas.py
    cd projects/01_piezas_en_mesa && python3 -m unittest
"""

import math
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np
import yaml

REPO = Path(__file__).resolve().parent.parent.parent
SRC = REPO / "pipeline_ws" / "src"
PKG = SRC / "projects" / "bootcamp_p01_piezas"
for p in (SRC / "bootcamp_sim", SRC / "bootcamp_pipeline", PKG):
    sys.path.insert(0, str(p))

from bootcamp_sim.sim_core import R_LINK_TO_OPT, camera_pose_world, render, world_from_dict  # noqa: E402
from bootcamp_p01_piezas.logic import (Config, HomographyLocator, PinholeLocator,  # noqa: E402
                                       camera_center_from_marks, detect_marks, detect_pieces, order_corners,
                                       order_pieces, path_length, quat_to_matrix, run_pipeline, split_touching,
                                       two_opt)

PARAMS = yaml.safe_load((PKG / "config" / "params.yaml").read_text())["pieces_locator"]["ros__parameters"]
MARKS = np.reshape(PARAMS["marks_world"], (4, 2))


def load_world():
    return world_from_dict(yaml.safe_load((PKG / "worlds" / "table_pieces.yaml").read_text()))


class SceneTest(unittest.TestCase):
    """End to end on the rendered table: both methods within 2 mm after height correction."""

    @classmethod
    def setUpClass(cls):
        cls.world = load_world()
        cls.img, _ = render(cls.world)
        cls.gt = [o for o in cls.world.objects if o.size[2] > 0.01]
        R_wl, t_wl = camera_pose_world(cls.world)
        cls.K = cls.world.camera.K
        cls.pinhole = PinholeLocator(cls.K, R_wl @ R_LINK_TO_OPT.T, t_wl)
        marks = detect_marks(cls.img)
        cls.homog = HomographyLocator(marks, MARKS, camera_center_from_marks(marks, MARKS, cls.K))

    def errors(self, result):
        return [min(math.hypot(o.x - p.xy[0], o.y - p.xy[1]) for o in self.gt) for p in result.pieces]

    def test_marks_found_in_order(self):
        marks = detect_marks(self.img)
        self.assertIsNotNone(marks)
        self.assertLess(marks[0][0], marks[1][0])      # TL left of TR
        self.assertLess(marks[0][1], marks[3][1])      # TL above BL

    def test_camera_center_from_marks(self):
        c = camera_center_from_marks(detect_marks(self.img), MARKS, self.K)
        np.testing.assert_allclose(c, [0.40, 0.0, 1.0], atol=2e-3)

    def test_touching_pair_split_and_partial_flagged(self):
        pieces = detect_pieces(self.img, PARAMS["colors"], PARAMS["min_area"])
        self.assertEqual(sum(p.color == "blue" and not p.partial for p in pieces), 3)
        self.assertEqual([p.color for p in pieces if p.partial], ["green"])

    def test_both_methods_accurate_with_height_correction(self):
        for loc in (self.pinhole, self.homog):
            res = run_pipeline(self.img, loc, Config())
            self.assertEqual(len(res.pieces), 10)
            self.assertLess(max(self.errors(res)), 0.002)

    def test_without_correction_parallax_is_visible(self):
        res = run_pipeline(self.img, self.pinhole, Config(height_correction=False))
        self.assertGreater(max(self.errors(res)), 0.010)


class GeometryTest(unittest.TestCase):
    def test_pinhole_center_pixel_hits_below_camera(self):
        R = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]])   # optical looking down
        loc = PinholeLocator(np.array([[500, 0, 320], [0, 500, 240], [0, 0, 1.0]]), R, [0.4, 0.0, 1.0])
        np.testing.assert_allclose(loc.to_base(320, 240, 0.0), [0.4, 0.0], atol=1e-9)
        # 50 px right of the center at 1 m: 0.1 m to the robot's right (-y)
        np.testing.assert_allclose(loc.to_base(370, 240, 0.0), [0.4, -0.1], atol=1e-9)
        # same pixel, plane 0.5 m higher: half the offset
        np.testing.assert_allclose(loc.to_base(370, 240, 0.5), [0.4, -0.05], atol=1e-9)

    def test_homography_height_correction_scales_toward_nadir(self):
        px = np.array([[0, 0], [100, 0], [100, 100], [0, 100]], float)
        loc = HomographyLocator(px, px / 100.0, camera_center=[0.5, 0.5, 1.0])
        np.testing.assert_allclose(loc.to_base(100, 50, 0.0), [1.0, 0.5])
        np.testing.assert_allclose(loc.to_base(100, 50, 0.2), [0.9, 0.5])

    def test_order_corners(self):
        pts = [[90, 10], [10, 90], [10, 10], [90, 90]]
        np.testing.assert_array_equal(order_corners(pts), [[10, 10], [90, 10], [90, 90], [10, 90]])

    def test_quaternion_identity_and_quarter_turn(self):
        np.testing.assert_allclose(quat_to_matrix(0, 0, 0, 1), np.eye(3))
        s = math.sqrt(0.5)
        np.testing.assert_allclose(quat_to_matrix(0, 0, s, s) @ [1, 0, 0], [0, 1, 0], atol=1e-12)

    def test_split_two_squares_touching_at_a_corner(self):
        m = np.zeros((100, 140), np.uint8)
        cv2.rectangle(m, (10, 30), (50, 70), 255, -1)
        single = m.copy()
        sq = cv2.boxPoints(((77, 50), (40, 40), 45)).astype(np.int32)
        cv2.fillConvexPoly(m, sq, 255)
        self.assertEqual(cv2.connectedComponents(m)[0], 2)            # one blob
        self.assertEqual(len(split_touching(m)), 2)
        self.assertEqual(len(split_touching(single)), 1)


class OrderTest(unittest.TestCase):
    pts = np.array([[0.5, 0.0], [0.1, 0.0], [0.3, 0.0], [0.2, 0.3]])
    cols = ["red", "blue", "red", "green"]

    def test_nearest_and_greedy(self):
        self.assertEqual(order_pieces(self.pts, self.cols, "nearest"), [1, 2, 3, 0])
        # greedy goes on from the last piece: from (0.3, 0) the piece at (0.5, 0) is closer
        self.assertEqual(order_pieces(self.pts, self.cols, "greedy"), [1, 2, 0, 3])

    def test_color_priority_first(self):
        order = order_pieces(self.pts, self.cols, "color", color_priority=("green", "red", "blue"))
        self.assertEqual([self.cols[i] for i in order], ["green", "red", "red", "blue"])

    def test_two_opt_never_worse(self):
        rng = np.random.default_rng(3)
        pts = rng.uniform(0, 1, (12, 2))
        greedy = order_pieces(pts, ["red"] * 12, "greedy")
        better = two_opt(pts, greedy, (0, 0))
        self.assertLessEqual(path_length(pts, better, (0, 0)), path_length(pts, greedy, (0, 0)) + 1e-12)
        self.assertEqual(sorted(better), list(range(12)))

    def test_empty_and_unknown(self):
        self.assertEqual(order_pieces([], [], "greedy"), [])
        with self.assertRaises(ValueError):
            order_pieces(self.pts, self.cols, "random")


if __name__ == "__main__":
    unittest.main()
