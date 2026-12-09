"""Quick checks for the snippets. Run with: python3 -m unittest test_snippets (inside snippets/)."""

import math
import unittest
from pathlib import Path

import cv2
import numpy as np

import algo_utils as A
import control_utils as C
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


class GeometryTest(unittest.TestCase):
    K = np.array([[600, 0, 320], [0, 600, 240], [0, 0, 1]], float)

    def test_marker_pose_recovers_known_pose(self):
        R_true = cv2.Rodrigues(np.array([math.radians(210), 0, 0]))[0] @ cv2.Rodrigues(np.array([0, math.radians(15), 0]))[0]
        t_true = np.array([0.05, -0.02, 0.8])
        img, _ = cv2.projectPoints(V.marker_object_points(0.1), cv2.Rodrigues(R_true)[0], t_true, self.K, np.zeros(5))
        ok, rvec, tvec = V.marker_pose(img, 0.1, self.K)
        self.assertTrue(ok)
        np.testing.assert_allclose(tvec, t_true, atol=1e-6)
        np.testing.assert_allclose(cv2.Rodrigues(rvec)[0], R_true, atol=1e-6)

    def test_aruco_generate_detect_and_pose(self):
        img = np.full((480, 640), 255, np.uint8)
        img[190:290, 270:370] = V.aruco_marker_image(7, 100)
        corners, ids = V.detect_aruco(img)
        self.assertEqual(ids.ravel().tolist(), [7])
        ok, _, tvec = V.marker_pose(corners[0], 0.1, self.K)
        self.assertTrue(ok)
        self.assertAlmostEqual(tvec[2], 0.6, delta=0.02)   # 100 px for 0.1 m at f=600 -> 0.6 m

    def test_marker_pose_never_returns_nan(self):
        # Exactly head-on marker: IPPE_SQUARE alone gives NaN with ok=True here.
        img = np.full((480, 640), 90, np.uint8)
        x, y, side = 120 + int(150 * math.sin(38 * 0.05)) + 140, 180, 120
        cv2.rectangle(img, (x - 20, y - 20), (x + side + 20, y + side + 20), 255, -1)
        img[y:y + side, x:x + side] = V.aruco_marker_image(7, side)
        corners, _ = V.detect_aruco(img)
        ok, rvec, tvec = V.marker_pose(corners[0], 0.1, self.K)
        self.assertTrue(ok)
        self.assertTrue(np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec)))
        self.assertAlmostEqual(tvec[2], 0.5, delta=0.02)

    def test_rvec_to_quaternion(self):
        q = V.rvec_to_quaternion([0, 0, math.pi / 2])
        np.testing.assert_allclose(q, [0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)], atol=1e-12)
        self.assertEqual(V.rvec_to_quaternion([0, 0, 0]), (0.0, 0.0, 0.0, 1.0))

    def test_shapes(self):
        img = np.zeros((200, 600), np.uint8)
        cv2.rectangle(img, (20, 50), (120, 150), 255, -1)
        cv2.circle(img, (300, 100), 50, 255, -1)
        cv2.fillPoly(img, [np.array([[450, 150], [550, 150], [500, 50]])], 255)
        contours, _ = cv2.findContours(img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        names = {V.shape_name(c) for c in contours}
        self.assertEqual(names, {"square", "circle", "triangle"})

    def test_template_and_nms(self):
        rng = np.random.default_rng(0)
        img = rng.integers(0, 50, (200, 300), dtype=np.uint8)
        tmpl = rng.integers(100, 255, (20, 20), dtype=np.uint8)
        img[40:60, 30:50] = tmpl
        img[120:140, 200:220] = tmpl
        hits = V.match_template(img, tmpl, 0.9)
        self.assertEqual(sorted(h[0] for h in hits), [(30, 40), (200, 120)])
        keep = V.nms([(0, 0, 10, 10), (1, 1, 11, 11), (50, 50, 60, 60)], [0.9, 0.8, 0.7])
        self.assertEqual(keep, [0, 2])
        self.assertAlmostEqual(V.iou((0, 0, 10, 10), (5, 0, 15, 10)), 1 / 3)


class ControlTest(unittest.TestCase):
    def test_pid_saturates_and_integrates(self):
        pid = C.PID(kp=2.0, ki=1.0, out_limit=1.0)
        self.assertEqual(pid.update(5.0, 0.1), 1.0)
        pid = C.PID(kp=0.0, ki=1.0)
        pid.update(1.0, 0.5)
        self.assertAlmostEqual(pid.update(1.0, 0.5), 1.0)

    def test_hysteresis(self):
        h = C.Hysteresis(on=0.30, off=0.40)
        self.assertEqual([h.update(x) for x in (0.5, 0.29, 0.35, 0.39, 0.41, 0.35)],
                         [False, True, True, True, False, False])

    def test_confirm_and_watchdog(self):
        c = C.ConfirmCounter(3)
        self.assertEqual([c.update(x) for x in (True, True, False, True, True, True)],
                         [False, False, False, False, False, True])
        w = C.Watchdog(0.5)
        self.assertTrue(w.expired(0.0))
        w.feed(1.0)
        self.assertFalse(w.expired(1.4))
        self.assertTrue(w.expired(1.6))

    def test_servo_sign_and_limits(self):
        lin, ang = C.servo_command(cx=600, area=100, image_width=640, target_area=5000)
        self.assertLess(ang, 0)          # object right -> turn right (negative z)
        self.assertEqual(lin, 0.0)       # too far off center -> do not drive
        lin, ang = C.servo_command(cx=320, area=100, image_width=640, target_area=5000)
        self.assertEqual(ang, 0.0)
        self.assertAlmostEqual(lin, 0.15)

    def test_go_to_point(self):
        self.assertEqual(C.go_to_point(0.01, 0.0)[2], True)
        lin, ang, _ = C.go_to_point(0.0, 1.0)
        self.assertEqual(lin, 0.0)
        self.assertGreater(ang, 0)

    def test_follower_state_machine(self):
        f = C.FollowerLogic(image_width=640, target_area=5000, confirm_frames=2, lost_timeout=0.5)
        self.assertEqual(f.step(None, 0.0)[0], "SEARCH")
        f.step((500, 1000), 0.1)
        self.assertEqual(f.step((500, 1000), 0.2)[0], "CENTER")
        self.assertEqual(f.step((330, 1000), 0.3)[0], "APPROACH")
        self.assertEqual(f.step((320, 4800), 0.4)[0], "DONE")
        self.assertEqual(f.step(None, 1.5)[0], "SEARCH")   # lost for more than the timeout

    def test_kalman_tracks_constant_velocity(self):
        k = C.KalmanCV2D(q=0.1, r=1.0)
        for i in range(30):
            k.predict(0.1)
            k.update([i * 1.0, 2.0 * i])
        np.testing.assert_allclose(k.x[2:], [10.0, 20.0], atol=0.5)    # velocity per second
        np.testing.assert_allclose(k.predict(0.1), [30.0, 60.0], atol=0.5)

    def test_quaternion_yaw_roundtrip(self):
        self.assertAlmostEqual(C.quaternion_to_yaw(*C.yaw_to_quaternion(1.2)), 1.2)
        self.assertAlmostEqual(C.wrap_angle(3 * math.pi), -math.pi)


class PackageCopiesTest(unittest.TestCase):
    """The ROS package uses copies of these modules. They must not drift apart."""

    def test_copies_are_identical(self):
        pkg = Path(__file__).resolve().parent.parent / "pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline"
        for src, dst in (("vision_utils.py", "vision.py"), ("algo_utils.py", "algo.py"), ("control_utils.py", "control.py")):
            self.assertEqual((Path(__file__).parent / src).read_text(), (pkg / dst).read_text(), f"{src} != {dst}")


if __name__ == "__main__":
    unittest.main()
