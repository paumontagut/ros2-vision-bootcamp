"""Quick checks for the snippets. Run with: python3 -m unittest test_snippets (inside snippets/)."""

import math
import unittest

import cv2
import numpy as np

import algo_utils as A
import vision_utils as V


class VisionTest(unittest.TestCase):
    def setUp(self):
        self.img = np.zeros((240, 320, 3), np.uint8)
        cv2.rectangle(self.img, (40, 60), (100, 120), (0, 0, 255), -1)    # red square, center (70, 90)
        cv2.circle(self.img, (240, 160), 30, (255, 0, 0), -1)             # blue circle

    def test_detects_red_and_blue(self):
        dets = V.detect_colors(self.img, ("red", "blue"))
        labels = {d.label: d for d in dets}
        self.assertIn("red", labels)
        self.assertIn("blue", labels)
        self.assertAlmostEqual(labels["red"].cx, 70, delta=1.5)
        self.assertAlmostEqual(labels["red"].cy, 90, delta=1.5)
        self.assertAlmostEqual(labels["blue"].cx, 240, delta=1.5)

    def test_min_area_filters_noise(self):
        noisy = self.img.copy()
        noisy[5, 5] = (0, 0, 255)
        self.assertEqual(len(V.find_blobs(V.color_mask(noisy, "red"), min_area=50)), 1)

    def test_draw_keeps_shape(self):
        out = V.draw_detections(self.img, V.detect_colors(self.img))
        self.assertEqual(out.shape, self.img.shape)

    def test_median_depth_ignores_zeros(self):
        depth = np.full((100, 100), 800, np.uint16)
        depth[40:60, 40:60] = 0
        self.assertEqual(V.median_depth(depth, (0, 0, 100, 100)), 800.0)

    def test_pixel_to_3d_center_is_on_axis(self):
        p = V.pixel_to_3d(320, 240, 2.0, 600, 600, 320, 240)
        np.testing.assert_allclose(p, [0, 0, 2.0])

    def test_homography_maps_corners(self):
        px = [(0, 0), (100, 0), (100, 50), (0, 50)]
        world = [(0, 0), (1.0, 0), (1.0, 0.5), (0, 0.5)]
        H = V.plane_homography(px, world)
        np.testing.assert_allclose(V.pixel_to_plane(H, 50, 25), [0.5, 0.25], atol=1e-4)


class AlgoTest(unittest.TestCase):
    def test_transform_roundtrip(self):
        T = A.make_transform(A.rot_z(math.pi / 2), [1, 2, 3])
        p = np.array([0.5, -1.0, 2.0])
        np.testing.assert_allclose(A.apply_transform(A.invert_transform(T), A.apply_transform(T, p)), p)

    def test_rot2d_quarter_turn(self):
        np.testing.assert_allclose(A.rot2d(math.pi / 2) @ [1, 0], [0, 1], atol=1e-12)

    def test_nearest_first_and_route(self):
        pts = [(5, 0), (1, 0), (3, 0)]
        self.assertEqual(A.nearest_first(pts, (0, 0)), [1, 2, 0])
        self.assertEqual(A.greedy_route(pts, (0, 0)), [1, 2, 0])

    def test_assignment(self):
        cost = np.array([[4, 1], [2, 3]])
        self.assertEqual(A.optimal_assignment(cost), [(0, 1), (1, 0)])
        self.assertEqual(A.greedy_assignment(cost), [(0, 1), (1, 0)])

    def test_tracker_keeps_ids(self):
        tr = A.CentroidTracker(max_dist=20, max_missed=1)
        first = tr.update([(10, 10), (100, 100)])
        second = tr.update([(12, 11), (103, 98)])
        self.assertEqual(set(first), set(second))
        tr.update([])
        tr.update([])
        self.assertEqual(tr.tracks, {})

    def test_astar(self):
        grid = [[0, 0, 0], [1, 1, 0], [0, 0, 0]]
        path = A.astar(grid, (0, 0), (2, 0))
        self.assertEqual(path[0], (0, 0))
        self.assertEqual(path[-1], (2, 0))
        self.assertEqual(len(path), 7)
        self.assertIsNone(A.astar([[0, 1], [1, 0]], (0, 0), (1, 1)))

    def test_place_rectangles(self):
        placed, unplaced = A.place_rectangles([(60, 40), (60, 40), (200, 200)], 120, 80)
        self.assertEqual(len(placed), 2)
        self.assertEqual(unplaced, [2])
        rects = [p[1:] for p in placed]
        self.assertFalse(A.rects_overlap(rects[0], rects[1]))

    def test_exp_filter(self):
        f = A.ExpFilter(alpha=0.5)
        f.update([0, 0])
        np.testing.assert_allclose(f.update([2, 2]), [1, 1])


if __name__ == "__main__":
    unittest.main()
