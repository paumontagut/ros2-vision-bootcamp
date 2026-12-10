"""Tests of the docking logic (no ROS).

    python3 projects/02_docking_aruco/test_docking.py
    cd projects/02_docking_aruco && python3 -m unittest
"""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
for p in (ROOT / "snippets", ROOT / "pipeline_ws" / "src" / "bootcamp_sim",
          ROOT / "pipeline_ws" / "src" / "projects" / "bootcamp_p02_docking", HERE):
    sys.path.insert(0, str(p))

import cv2  # noqa: E402

from bootcamp_p02_docking.logic import (  # noqa: E402
    DockingLogic, DockingParams, MarkerFilter, MarkerObs, Pose2D, T_base_optical, T_from_pose2d,
    T_from_quaternion, detect_markers, docking_errors, expected_visible, gate_command, marker_in_odom,
    select_target, standoff_goal)
from bootcamp_sim import sim_core  # noqa: E402


def obs(x, y, yaw, rng=1.0):
    return MarkerObs(x, y, yaw, 0.0, rng, 50.0)


class TestFrames(unittest.TestCase):
    def test_chain_matches_simulator(self):
        """The hand made chain odom <- base <- link <- optical equals the simulator's camera pose."""
        world = sim_core.World()
        world.robot.x, world.robot.y, world.robot.yaw = 1.2, -0.7, 0.9
        cam = world.camera
        T = T_from_pose2d(Pose2D(1.2, -0.7, 0.9)) @ T_base_optical(cam.mount_x, cam.mount_y, cam.mount_z, cam.pitch)
        p_opt = np.array([[0.3, -0.2, 2.0]])
        expected = sim_core.optical_to_world(world, p_opt)[0]
        np.testing.assert_allclose(T[:3, :3] @ p_opt[0] + T[:3, 3], expected, atol=1e-9)

    def test_quaternion_tf(self):
        T = T_from_quaternion((1, 2, 3), (0, 0, math.sin(0.25), math.cos(0.25)))
        np.testing.assert_allclose(T[:3, :3] @ [1, 0, 0], [math.cos(0.5), math.sin(0.5), 0], atol=1e-12)
        np.testing.assert_allclose(T[:3, 3], [1, 2, 3])

    def test_marker_pose_from_rendered_image(self):
        """Render a marker, run detection + PnP + chain, compare with the ground truth pose."""
        world = sim_core.World(objects=[sim_core.SimObject("m", kind="aruco", x=1.3, y=0.2, yaw=math.pi - 0.3,
                                                           size=(0.16, 0, 0), marker_id=7, z_center=0.3)])
        world.robot.yaw = 0.1
        bgr, _ = sim_core.render(world)
        dets = detect_markers(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), world.camera.K, None, 0.16)
        target, _ = select_target(dets, 7, 10)
        self.assertIsNotNone(target)
        cam = world.camera
        T = T_from_pose2d(Pose2D(0, 0, 0.1)) @ T_base_optical(cam.mount_x, cam.mount_y, cam.mount_z, cam.pitch)
        m = marker_in_odom(T, target.rvec, target.tvec)
        self.assertLess(math.hypot(m.x - 1.3, m.y - 0.2), 0.03)   # corners are integer pixels: error grows with range
        self.assertLess(abs((m.yaw - (math.pi - 0.3) + math.pi) % (2 * math.pi) - math.pi), math.radians(10))


class TestSelection(unittest.TestCase):
    def test_wrong_id_and_small_markers_are_ignored(self):
        world = sim_core.World(objects=[
            sim_core.SimObject("a", kind="aruco", x=2.0, y=0.4, yaw=math.pi, size=(0.16, 0, 0), marker_id=3),
            sim_core.SimObject("b", kind="aruco", x=2.0, y=-0.4, yaw=math.pi, size=(0.16, 0, 0), marker_id=7)])
        bgr, _ = sim_core.render(world)
        dets = detect_markers(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), world.camera.K, None, 0.16)
        target, ignored = select_target(dets, 7, 10)
        self.assertEqual(target.marker_id, 7)
        self.assertEqual([d.marker_id for d in ignored], [3])
        target, ignored = select_target(dets, 7, 1000)      # too small for that threshold
        self.assertIsNone(target)


class TestFilter(unittest.TestCase):
    def test_yaw_average_across_pi(self):
        f = MarkerFilter(alpha=0.5)
        f.update(obs(1, 0, math.radians(179)))
        f.update(obs(1, 0, math.radians(-179)))
        self.assertAlmostEqual(abs(f.pose().yaw), math.pi, places=6)

    def test_outlier_rejected_then_reset(self):
        f = MarkerFilter(alpha=0.5, gate=0.3, gate_rel=0.0, reset_after=3)
        f.update(obs(1, 0, 0))
        self.assertFalse(f.update(obs(3, 0, 0)))
        self.assertFalse(f.update(obs(3, 0, 0)))
        self.assertTrue(f.update(obs(3, 0, 0)))        # third in a row: the marker really moved
        self.assertAlmostEqual(f.pose().x, 3.0)


class TestGeometry(unittest.TestCase):
    def test_standoff_goal(self):
        g = standoff_goal(Pose2D(4.0, 1.0, math.pi), 0.4)
        self.assertAlmostEqual(g.x, 3.6)
        self.assertAlmostEqual(g.y, 1.0)
        self.assertAlmostEqual(g.yaw, 0.0)

    def test_errors_zero_at_goal(self):
        m = Pose2D(4.0, 1.0, 2.5)
        e = docking_errors(standoff_goal(m, 0.4), m, 0.4)
        for k in ("along", "lateral", "yaw"):
            self.assertAlmostEqual(e[k], 0.0, places=9)
        self.assertAlmostEqual(e["distance"], 0.4)

    def test_expected_visible(self):
        m = Pose2D(3.0, 0.0, math.pi)
        self.assertTrue(expected_visible(Pose2D(0, 0, 0), m, 0.1, math.radians(32)))
        self.assertFalse(expected_visible(Pose2D(0, 0, math.pi), m, 0.1, math.radians(32)))     # behind
        self.assertFalse(expected_visible(Pose2D(3.0, -2.0, math.pi / 2), m, 0.1, math.radians(32)))  # side view

    def test_watchdog_gate(self):
        self.assertEqual(gate_command(0.2, 0.5, False), (0.0, 0.0))
        self.assertEqual(gate_command(0.2, 0.5, True), (0.2, 0.5))


class TestStateMachine(unittest.TestCase):
    def run_ideal(self, logic, robot, marker, t0=0.0, t1=60.0, visible=lambda t: True, dt=0.05):
        """Perfect measurements and a perfect unicycle: checks the decisions, not the vision."""
        t = t0
        while t < t1 and logic.state not in ("DONE", "FAILED"):
            out = logic.step(t, robot, obs(marker.x, marker.y, marker.yaw, 2.0) if visible(t) else None)
            robot.x += out.v * math.cos(robot.yaw) * dt
            robot.y += out.v * math.sin(robot.yaw) * dt
            robot.yaw = (robot.yaw + out.w * dt + math.pi) % (2 * math.pi) - math.pi
            t += dt
        return t

    def test_docks_from_the_side(self):
        logic = DockingLogic(DockingParams())
        robot, marker = Pose2D(0.0, -1.5, 0.0), Pose2D(3.0, 0.5, math.pi)
        self.run_ideal(logic, robot, marker)
        self.assertEqual(logic.state, "DONE")
        e = docking_errors(robot, marker, 0.4)
        self.assertLess(e["position"], 0.02)
        self.assertLess(abs(e["yaw"]), math.radians(1.5))
        self.assertEqual([ev[2] for ev in logic.events], ["APPROACH", "ALIGN", "DONE"])

    def test_search_turns_and_times_out(self):
        logic = DockingLogic(DockingParams(search_timeout=5.0))
        out = logic.step(0.0, Pose2D(0, 0, 0), None)
        self.assertEqual((out.state, out.v), ("SEARCH", 0.0))
        self.assertGreater(out.w, 0.0)
        out = logic.step(5.1, Pose2D(0, 0, 0), None)
        self.assertEqual(out.state, "FAILED")

    def test_back_to_search_when_lost(self):
        logic = DockingLogic(DockingParams())
        robot, marker = Pose2D(0.0, 0.5, 0.0), Pose2D(3.0, 0.5, math.pi)
        self.run_ideal(logic, robot, marker, t1=3.0)
        self.assertEqual(logic.state, "APPROACH")
        # marker straight ahead (should be visible) but no measurements: back to SEARCH after lost_timeout
        self.run_ideal(logic, robot, marker, t0=3.0, t1=3.0 + logic.p.lost_timeout + 0.2, visible=lambda t: False)
        self.assertEqual(logic.state, "SEARCH")
        self.assertIn("perdido", logic.events[-1][3])

    def test_not_lost_when_out_of_view_on_purpose(self):
        """Marker outside the field of view during APPROACH is not a loss (odom keeps the goal)."""
        logic = DockingLogic(DockingParams())
        robot, marker = Pose2D(0.0, 0.5, 0.0), Pose2D(3.0, 0.5, math.pi)
        self.run_ideal(logic, robot, marker, t1=3.0)
        robot.yaw = math.pi / 2            # looking away from the marker
        logic.step(3.0, robot, None)
        out = logic.step(3.0 + logic.p.lost_timeout + 0.5, robot, None)
        self.assertEqual(out.state, "APPROACH")


if __name__ == "__main__":
    unittest.main()
