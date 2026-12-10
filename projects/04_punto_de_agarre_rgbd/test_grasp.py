#!/usr/bin/env python3
"""Tests of the grasp logic (no ROS). Run from anywhere:

    export PYTHONNOUSERSITE=1
    python3 projects/04_punto_de_agarre_rgbd/test_grasp.py
"""

import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE.parent.parent / "pipeline_ws" / "src"
for p in (SRC / "bootcamp_sim", SRC / "bootcamp_pipeline", SRC / "projects" / "bootcamp_p04_grasp", HERE):
    sys.path.insert(0, str(p))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

from bootcamp_sim.sim_core import optical_to_world, render, world_from_dict  # noqa: E402
from bootcamp_p04_grasp.logic import (GraspParams, axis_angle, axis_error, camera_to_base,  # noqa: E402
                                      cloud_in_base, depth_to_meters, detect_grasps, pca_yaw,
                                      project_to_image, rays_to_plane, rect_long_axis, split_touching,
                                      transform_from_quaternion)
from solve_offline import WORLD, corrupt_depth, ground_truth, match  # noqa: E402


def load_world():
    return world_from_dict(yaml.safe_load(WORLD.read_text()))


class GeometryTest(unittest.TestCase):
    def setUp(self):
        self.world = load_world()
        c = self.world.camera
        self.T = camera_to_base(c.mount_x, c.mount_y, c.mount_z, c.pitch)

    def test_camera_to_base_matches_simulator(self):
        pts = np.array([[0.1, -0.2, 0.8], [0.0, 0.0, 1.0], [-0.3, 0.1, 0.5]])
        ours = pts @ self.T[:3, :3].T + self.T[:3, 3]
        np.testing.assert_allclose(ours, optical_to_world(self.world, pts), atol=1e-9)

    def test_tf_quaternion_chain_equals_matrix(self):
        """base->camera_link (pitch) times camera_link->optical (-0.5, 0.5, -0.5, 0.5) as sim_world publishes it."""
        c = self.world.camera
        a = transform_from_quaternion((c.mount_x, c.mount_y, c.mount_z),
                                      (0.0, math.sin(c.pitch / 2), 0.0, math.cos(c.pitch / 2)))
        b = transform_from_quaternion((0, 0, 0), (-0.5, 0.5, -0.5, 0.5))
        np.testing.assert_allclose(a @ b, self.T, atol=1e-9)

    def test_depth_units_and_invalid(self):
        d = np.array([[0, 1000], [1500, 65535]], np.uint16)
        m = depth_to_meters(d)
        self.assertTrue(np.isnan(m[0, 0]))
        self.assertAlmostEqual(float(m[0, 1]), 1.0)
        f = depth_to_meters(np.array([[0.0, np.nan, 2.0]], np.float32))
        self.assertTrue(np.isnan(f[0, 0]) and np.isnan(f[0, 1]))
        self.assertAlmostEqual(float(f[0, 2]), 2.0)

    def test_backprojection_round_trip(self):
        K = self.world.camera.K
        depth = np.full((480, 640), 0.9, np.float32)
        cloud = cloud_in_base(depth, K, self.T)
        px = project_to_image(cloud[[100, 300], [50, 600]], K, self.T)
        np.testing.assert_allclose(px, [[50, 100], [600, 300]], atol=1e-3)   # float32 cloud

    def test_rays_hit_the_plane_where_depth_says(self):
        K = self.world.camera.K
        _, depth = render(self.world)
        cloud = cloud_in_base(depth_to_meters(depth), K, self.T)
        v, u = 470, 20                                           # a floor pixel, z = 0
        p = rays_to_plane(np.array([float(u)]), np.array([float(v)]), K, self.T, 0.0)[0]
        np.testing.assert_allclose(p, cloud[v, u], atol=3e-3)    # depth is rounded to mm


class AngleTest(unittest.TestCase):
    def test_axis_angle_folds(self):
        self.assertAlmostEqual(axis_angle(math.radians(100)), math.radians(-80))
        self.assertAlmostEqual(axis_angle(math.radians(-90)), math.radians(90))

    def test_axis_error_is_modulo_pi(self):
        self.assertAlmostEqual(axis_error(math.radians(89), math.radians(-89)), math.radians(2))

    def test_rect_and_pca_on_rotated_rectangle(self):
        yaw = 0.4
        gx, gy = np.meshgrid(np.linspace(-0.06, 0.06, 60), np.linspace(-0.02, 0.02, 20))
        local = np.column_stack([gx.ravel(), gy.ravel()])
        R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        pts = local @ R.T + [0.5, 0.1]
        center, length, width, est, _ = rect_long_axis(pts)
        np.testing.assert_allclose(center, [0.5, 0.1], atol=1e-4)
        self.assertAlmostEqual(length, 0.12, places=3)
        self.assertAlmostEqual(width, 0.04, places=3)
        self.assertLess(axis_error(est, yaw), 1e-3)
        self.assertLess(axis_error(pca_yaw(pts), yaw), 1e-3)


class SegmentationTest(unittest.TestCase):
    def test_watershed_splits_two_touching_squares(self):
        m = np.zeros((140, 160), np.uint8)
        cv2.rectangle(m, (10, 20), (70, 80), 1, -1)
        cv2.rectangle(m, (66, 64), (126, 124), 1, -1)            # touches with a short contact
        parts = split_touching(m, 0.6, 100)
        self.assertEqual(len(parts), 2)
        self.assertGreater(min(p.sum() for p in parts), 3000)

    def test_one_box_is_not_split(self):
        m = np.zeros((100, 160), np.uint8)
        cv2.rectangle(m, (10, 30), (140, 60), 1, -1)             # long and thin
        self.assertEqual(len(split_touching(m, 0.6, 100)), 1)


class PipelineTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.world = load_world()
        c = cls.world.camera
        cls.K, cls.T = c.K, camera_to_base(c.mount_x, c.mount_y, c.mount_z, c.pitch)
        cls.bgr, cls.depth = render(cls.world)
        cls.truth = ground_truth(cls.world)

    def check(self, depth, params, xy_mm=5.0, z_mm=5.0, yaw_deg=2.0, width_mm=5.0):
        grasps, _ = detect_grasps(self.bgr, depth, self.K, self.T, params)
        pairs = match(grasps, self.truth)
        self.assertEqual(len(pairs), len(self.truth), "every box must be found once")
        for g, t in pairs:
            self.assertLess(np.hypot(*(g.position[:2] - t.xyz[:2])) * 1000, xy_mm, t.name)
            self.assertLess(abs(g.position[2] - t.xyz[2]) * 1000, z_mm, t.name)
            self.assertLess(math.degrees(axis_error(g.yaw, t.yaw)), yaw_deg, t.name)
            self.assertLess(abs(g.width - t.width) * 1000, width_mm, t.name)
        return {t.name: g for g, t in pairs}

    def test_clean_frame(self):
        found = self.check(self.depth, GraspParams())
        self.assertFalse(found["blue_big"].graspable)            # 10 cm wide, 10 cm gripper
        self.assertTrue(found["green_a"].graspable)

    def test_noisy_frame_with_median_and_erosion(self):
        noisy = corrupt_depth(self.depth, np.random.default_rng(7), 10.0, True, 0.03)
        self.check(noisy, GraspParams(statistic="median", erode_px=2))

    def test_quaternion_is_pure_yaw(self):
        grasps, _ = detect_grasps(self.bgr, self.depth, self.K, self.T)
        x, y, z, w = grasps[0].quaternion()
        self.assertEqual((x, y), (0.0, 0.0))
        self.assertAlmostEqual(2 * math.atan2(z, w), grasps[0].yaw)


if __name__ == "__main__":
    unittest.main()
