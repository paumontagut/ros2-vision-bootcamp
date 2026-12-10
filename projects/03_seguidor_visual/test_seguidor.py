"""Tests of the follower logic (no ROS).

    python3 projects/03_seguidor_visual/test_seguidor.py
    cd projects/03_seguidor_visual && python3 -m unittest
"""

import math
import sys
import unittest
from pathlib import Path

SRC = Path(__file__).resolve().parent.parent.parent / "pipeline_ws" / "src"
for p in ("bootcamp_pipeline", "bootcamp_sim", "projects/bootcamp_p03_follower"):
    sys.path.insert(0, str(SRC / p))

import numpy as np  # noqa: E402
import yaml  # noqa: E402
from bootcamp_sim.sim_core import render, world_from_dict  # noqa: E402

from bootcamp_p03_follower.logic import (  # noqa: E402
    HOLD, PREDICT, SEARCH, STOP, TRACK, CameraModel, FollowerConfig, FollowerCore, Observation, TargetSpec,
    choose_blob, distance_from_height, is_partial, level_to_odom, odom_to_level, perceive)
from bootcamp_pipeline.vision import Detection  # noqa: E402

WORLD = SRC / "projects" / "bootcamp_p03_follower" / "worlds" / "follow.yaml"


def fake_obs(u_err: float, dist: float, cam: CameraModel) -> Observation:
    """Observation of a target at distance dist straight ahead, u_err px off center."""
    det = Detection(cx=cam.cx + u_err, cy=cam.cy, area=1e4, bbox=(0, 0, 50, 70), angle=0.0)
    p = np.array([dist, 0.0, 0.0])
    return Observation(det=det, u_err=u_err, d_height=dist, d_area=dist, d_depth=dist, bearing=0.0, p_level=p)


class TestGeometry(unittest.TestCase):
    def test_pixel_level_round_trip(self):
        cam = CameraModel(pitch=0.2)
        p = cam.pixel_to_level(400.0, 300.0, 2.0)
        u, v = cam.level_to_pixel(p)
        self.assertAlmostEqual(u, 400.0, places=6)
        self.assertAlmostEqual(v, 300.0, places=6)

    def test_right_of_image_is_negative_y(self):
        p = CameraModel().pixel_to_level(500.0, 240.0, 1.0)
        self.assertLess(p[1], 0.0)          # REP 103: y is left, so right of the image is y < 0

    def test_odom_round_trip(self):
        cam, pose = CameraModel(), (1.0, 2.0, 0.7)
        p = level_to_odom(np.array([1.5, -0.3, 0.0]), pose, cam)
        back = odom_to_level(p, pose, cam, z=cam.mount_z)
        np.testing.assert_allclose(back[:2], [1.5, -0.3], atol=1e-9)

    def test_pinhole_height(self):
        self.assertAlmostEqual(distance_from_height(250.0, 0.5, 500.0), 1.0)


class TestPerception(unittest.TestCase):
    def setUp(self):
        with open(WORLD) as f:
            self.world = world_from_dict(yaml.safe_load(f))
        c = self.world.camera
        self.cam = CameraModel(pitch=c.pitch, mount_x=c.mount_x, mount_z=c.mount_z)

    def test_start_distance_is_one_meter(self):
        bgr, depth = render(self.world)
        obs = perceive(bgr, depth, self.cam, TargetSpec())
        self.assertIsNotNone(obs)
        for d in (obs.d_height, obs.d_area, obs.d_depth):
            self.assertAlmostEqual(d, 1.0, delta=0.03)
        self.assertLess(abs(obs.u_err), 3.0)

    def test_orange_is_not_red(self):
        self.world.find("target").color = "orange"
        bgr, depth = render(self.world)
        self.assertIsNone(perceive(bgr, depth, self.cam, TargetSpec()))

    def test_partial_and_gate(self):
        self.assertTrue(is_partial((100, 50, 20, 100), 640))       # too narrow
        self.assertTrue(is_partial((0, 50, 80, 100), 640))         # touches the border
        self.assertFalse(is_partial((100, 50, 70, 100), 640))
        a = Detection(100, 0, 5000, (0, 0, 1, 1), 0)
        b = Detection(400, 0, 9000, (0, 0, 1, 1), 0)
        self.assertIs(choose_blob([b, a], None), b)                # no prediction: largest
        self.assertIs(choose_blob([b, a], 120.0), a)               # nearest to the prediction
        self.assertIsNone(choose_blob([b], 120.0, gate_px=150))    # outside the gate


class TestFollower(unittest.TestCase):
    def setUp(self):
        self.cam, self.spec = CameraModel(), TargetSpec()

    def step(self, core, obs, t, pose=(0.0, 0.0, 0.0)):
        core.on_frame(obs, t, pose)
        return core.command(t, pose)

    def test_confirmation_and_turn_sign(self):
        core = FollowerCore(FollowerConfig(controller="p", confirm_frames=3), self.cam, self.spec)
        states = [self.step(core, fake_obs(100.0, 1.5, self.cam), k / 15).state for k in range(3)]
        self.assertEqual(states, [SEARCH, SEARCH, TRACK])
        cmd = self.step(core, fake_obs(100.0, 1.5, self.cam), 3 / 15)
        self.assertLess(cmd.w, 0.0)          # target on the right: turn right
        self.assertGreater(cmd.v, 0.0)       # too far: drive forward

    def test_watchdog_stop_then_search_toward_last_side(self):
        cfg = FollowerConfig(use_kalman=False, lost_timeout=0.5, stop_time=1.0)
        core = FollowerCore(cfg, self.cam, self.spec)
        for k in range(5):
            self.step(core, fake_obs(-80.0, 1.0, self.cam), k / 15)       # target on the left
        t = 5 / 15
        self.assertEqual(self.step(core, None, t).state, HOLD)
        cmd = self.step(core, None, t + 0.6)
        self.assertEqual((cmd.state, cmd.v, cmd.w), (STOP, 0.0, 0.0))
        cmd = self.step(core, None, t + 1.7)
        self.assertEqual(cmd.state, SEARCH)
        self.assertGreater(cmd.w, 0.0)       # last seen on the left: turn left
        self.assertEqual(core.losses, 1)

    def test_kalman_predicts_a_moving_target(self):
        core = FollowerCore(FollowerConfig(), self.cam, self.spec)
        pose = (0.0, 0.0, 0.0)
        for k in range(30):                  # target walks along +y at 0.3 m/s, 1.5 m ahead
            t = k / 15
            y = 0.3 * t
            p = odom_to_level((self.cam.mount_x + 1.5, y), pose, self.cam)
            obs = fake_obs(0.0, 1.5, self.cam)
            obs.p_level = np.array([p[0], p[1], 0.0])
            core.on_frame(obs, t, pose)
            core.command(t, pose)
        t_end = 29 / 15
        core.on_frame(None, t_end + 1 / 15, pose)
        cmd = core.command(t_end + 1.0, pose)
        self.assertEqual(cmd.state, PREDICT)
        self.assertAlmostEqual(cmd.predicted[1], 0.3 * (t_end + 1.0), delta=0.05)
        self.assertGreater(cmd.w, 0.0)       # it moved to the left: keep turning left while hidden

    def test_p_has_steady_lag_pi_does_not(self):
        """Target pulling away at 0.3 m/s: P settles with an offset, PI removes it."""
        for name, expect_lag in (("p", True), ("pi", False)):
            core = FollowerCore(FollowerConfig(controller=name), self.cam, self.spec)
            gap, t = 1.0, 0.0
            for _ in range(600):
                cmd = self.step(core, fake_obs(0.0, gap, self.cam), t)
                gap += (0.3 - cmd.v) / 15
                t += 1 / 15
            lag = gap - 1.0
            if expect_lag:
                self.assertAlmostEqual(lag, 0.3 / FollowerConfig().kp_lin, delta=0.03)
            else:
                self.assertLess(abs(lag), 0.02)

    def test_track_state_after_detection(self):
        core = FollowerCore(FollowerConfig(confirm_frames=1), self.cam, self.spec)
        self.assertEqual(self.step(core, fake_obs(0.0, 1.0, self.cam), 0.0).state, TRACK)
        self.assertTrue(math.isclose(self.step(core, fake_obs(0.0, 1.0, self.cam), 0.1).v, 0.0, abs_tol=1e-9))


if __name__ == "__main__":
    unittest.main()
