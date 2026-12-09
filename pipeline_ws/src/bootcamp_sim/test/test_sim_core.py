"""Checks of the simulator geometry. Run: python3 -m unittest discover -s test (inside bootcamp_sim/)."""

import math
import os
import sys
import unittest

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from bootcamp_sim.sim_core import (Robot, SimObject, World, optical_to_world, render,  # noqa: E402
                                   top_view, world_from_dict, world_to_optical)


def load(name):
    with open(os.path.join(HERE, "..", "worlds", f"{name}.yaml")) as f:
        return world_from_dict(yaml.safe_load(f))


class GeometryTest(unittest.TestCase):
    def test_roundtrip(self):
        w = load("arena")
        w.robot.x, w.robot.y, w.robot.yaw = 0.3, -0.2, 0.7
        p = np.array([[1.0, 2.0, 0.3], [2.0, -1.0, 0.0]])
        np.testing.assert_allclose(optical_to_world(w, world_to_optical(w, p)), p, atol=1e-12)

    def test_point_straight_ahead_projects_to_center_column(self):
        w = World()
        o = world_to_optical(w, np.array([[3.0, 0.0, 0.0]]))[0]
        self.assertAlmostEqual(o[0], 0.0)          # no lateral offset: x_optical = 0
        self.assertGreater(o[2], 0)                # in front of the camera

    def test_floor_depth_matches_geometry(self):
        w = World()
        _, depth = render(w)
        u, v = 320, 400                            # a floor pixel below the center
        z = depth[v, u] / 1000.0
        p = optical_to_world(w, np.array([[(u + 0.5 - 320) / 500 * z, (v + 0.5 - 240) / 500 * z, z]]))[0]
        self.assertAlmostEqual(p[2], 0.0, delta=0.002)   # the back-projected point lies on the floor

    def test_table_camera_looks_down(self):
        w = load("table")
        o = world_to_optical(w, np.array([[0.40, 0.0, 0.0]]))[0]
        np.testing.assert_allclose(o, [0.0, 0.0, 1.0], atol=1e-3)   # table point under the lens, 1 m away
        o = world_to_optical(w, np.array([[0.40, 0.10, 0.0]]))[0]
        self.assertLess(o[0], 0)                   # world +y (left of the robot) is image left

    def test_aruco_pose_accuracy(self):
        sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "..", "snippets"))
        import vision_utils as V
        w = World(objects=[SimObject("m", "aruco", 1.5, 0.2, math.pi, (0.15, 0, 0), marker_id=5, z_center=0.3)])
        img, _ = render(w)
        corners, ids = V.detect_aruco(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        self.assertEqual(ids.ravel().tolist(), [5])
        ok, _, t = V.marker_pose(corners[0], 0.15, w.camera.K)
        truth = world_to_optical(w, np.array([[1.5, 0.2, 0.3]]))[0]
        # head-on marker: planar PnP ambiguity, expect a few cm at 1.5 m (under 3% of the distance)
        self.assertLess(np.linalg.norm(t - truth), 0.03 * np.linalg.norm(truth))

    def test_box_depth_is_front_face(self):
        w = World(objects=[SimObject("b", "box", 2.0, 0.0, 0.0, (0.2, 0.2, 0.3), "red")])
        img, depth = render(w)
        ys, xs = np.where((img[:, :, 2] > 100) & (img[:, :, 0] < 60) & (img[:, :, 1] < 60))
        z = np.median(depth[ys, xs]) / 1000.0
        front = world_to_optical(w, np.array([[1.9, 0.0, 0.15]]))[0][2]
        self.assertAlmostEqual(z, front, delta=0.05)


class DynamicsTest(unittest.TestCase):
    def test_robot_drives_straight(self):
        r = Robot()
        r.command(0.5, 0.0)
        for _ in range(100):
            r.step(0.01)
        self.assertAlmostEqual(r.x, 0.5, places=6)

    def test_speed_limits(self):
        r = Robot(max_v=0.5, max_w=1.0)
        r.command(3.0, -9.0)
        self.assertEqual((r.v, r.w), (0.5, -1.0))

    def test_conveyor_wraps(self):
        w = load("conveyor")
        o = w.find("c1")
        for _ in range(250):
            w.step(0.1)                            # 25 s at 0.1 m/s = 2.5 m, belt is 2 m long
        self.assertTrue(-1.0 <= o.x <= 1.0)

    def test_object_follows_path_loop(self):
        o = SimObject("t", "box", 0.0, 0.0, path=[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]], speed=0.5)
        for _ in range(20):
            o.step(0.1)                            # 1.0 m traveled: exactly at the second waypoint
        self.assertAlmostEqual(o.x, 1.0, places=6)
        self.assertAlmostEqual(o.y, 0.0, places=6)
        for _ in range(10):
            o.step(0.1)                            # 0.5 m more, going up toward (1, 1)
        self.assertAlmostEqual(o.y, 0.5, places=6)
        self.assertAlmostEqual(o.yaw, math.pi / 2)

    def test_top_view_shape(self):
        img = top_view(load("arena"), extent=(-1, 4, -2.5, 2.5), px_per_m=100)
        self.assertEqual(img.shape, (500, 500, 3))


if __name__ == "__main__":
    unittest.main()
