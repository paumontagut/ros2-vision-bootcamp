"""Unit tests of the conveyor logic (no ROS).

    python3 projects/05_cinta_transportadora/test_conveyor.py
    cd projects/05_cinta_transportadora && python3 -m unittest test_conveyor
"""

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
for p in (os.path.join(REPO, "pipeline_ws", "src", "bootcamp_sim"),
          os.path.join(REPO, "pipeline_ws", "src", "bootcamp_pipeline"),
          os.path.join(REPO, "pipeline_ws", "src", "projects", "bootcamp_p05_conveyor")):
    if p not in sys.path:
        sys.path.insert(0, p)

import numpy as np  # noqa: E402
import yaml  # noqa: E402
from bootcamp_sim.sim_core import R_LINK_TO_OPT, camera_pose_world, render, world_from_dict  # noqa: E402

from bootcamp_p05_conveyor.logic import (  # noqa: E402
    BeltSpeedEstimator, CentroidBaselineTracker, ConveyorPipeline, KalmanHungarianTracker, LineCounter,
    Piece, PipelineConfig, PlaneProjector, Track, detect_pieces, predict_crossing, quaternion_to_matrix)

WORLD = os.path.join(REPO, "pipeline_ws", "src", "projects", "bootcamp_p05_conveyor", "worlds", "conveyor_dense.yaml")


def load_world():
    with open(WORLD) as f:
        return world_from_dict(yaml.safe_load(f))


def projector(world, z=0.06):
    R_wl, t_wl = camera_pose_world(world)
    return PlaneProjector(world.camera.K, R_wl @ R_LINK_TO_OPT.T, t_wl, z, world.camera.width, world.camera.height)


def piece(x, y, color="red"):
    return Piece(x, y, color, 0.0, 0.0, 1000.0)


class TestGeometry(unittest.TestCase):
    def test_quaternion_identity_and_yaw(self):
        np.testing.assert_allclose(quaternion_to_matrix(0, 0, 0, 1), np.eye(3))
        R = quaternion_to_matrix(0, 0, np.sin(np.pi / 4), np.cos(np.pi / 4))      # yaw 90 degrees
        np.testing.assert_allclose(R @ [1, 0, 0], [0, 1, 0], atol=1e-12)

    def test_projector_round_trip_and_belt_direction(self):
        w = load_world()
        pr = projector(w)
        u, v = pr.to_pixel(0.3, -0.1)
        np.testing.assert_allclose(pr.to_plane(u, v), [0.3, -0.1], atol=1e-6)
        # the belt (+x) runs left to right in the image
        self.assertGreater(pr.to_pixel(0.5, 0.0)[0], pr.to_pixel(-0.5, 0.0)[0])

    def test_detection_matches_ground_truth(self):
        w = load_world()
        img, _ = render(w, noise=3.0, seed=0)
        dets = detect_pieces(img, projector(w))
        self.assertGreaterEqual(len(dets), 6)
        for d in dets:
            err = min(np.hypot(o.x - d.x, o.y - d.y) for o in w.objects)
            self.assertLess(err, 0.005)                                         # under 5 mm


class TestTracking(unittest.TestCase):
    def frames(self, dt, n, spacing=0.13, v=0.3):
        """Two red pieces 13 cm apart moving at v, sampled every dt."""
        return [(k * dt, [piece(-0.5 + v * k * dt, 0.0), piece(-0.5 - spacing + v * k * dt, 0.0)])
                for k in range(n)]

    def test_kalman_keeps_ids_through_a_jump(self):
        tr = KalmanHungarianTracker(max_dist=0.05)
        seq = self.frames(1 / 15, 10) + [(10 / 15 + 0.333, [piece(-0.5 + 0.3 * (10 / 15 + 0.333), 0.0),
                                                            piece(-0.63 + 0.3 * (10 / 15 + 0.333), 0.0)])]
        for t, dets in seq:
            tracks = tr.update(dets, t)
        front = max(tracks, key=lambda x: x.x)
        self.assertEqual(front.id, 0)
        self.assertEqual(sorted(t.id for t in tracks), [0, 1])

    def test_centroid_tracker_swaps_on_the_same_jump(self):
        tr = CentroidBaselineTracker(max_dist=0.05)
        for k in range(10):
            t = k / 15
            tracks = tr.update([piece(-0.5 + 0.3 * t, 0.0), piece(-0.63 + 0.3 * t, 0.0)], t)
        t = 10 / 15 + 0.333
        tracks = tr.update([piece(-0.5 + 0.3 * t, 0.0), piece(-0.63 + 0.3 * t, 0.0)], t)
        front = max((x for x in tracks if x.missed == 0), key=lambda x: x.x)
        self.assertNotEqual(front.id, 0)                                         # id 0 moved to the piece behind

    def test_color_gate(self):
        tr = KalmanHungarianTracker(max_dist=0.05)
        tr.update([piece(0.0, 0.0, "red")], 0.0)
        tracks = tr.update([piece(0.01, 0.0, "blue")], 0.1)
        self.assertEqual(len(tracks), 2)                                        # never joins different colors


class TestSpeedCountPredict(unittest.TestCase):
    def test_pooled_regression_recovers_speed(self):
        est = BeltSpeedEstimator(window=3.0, min_points=4)
        rng = np.random.default_rng(0)
        for k in range(40):
            t = k / 15
            for i, x0 in enumerate((-0.6, -0.2, 0.3)):                         # different offsets per track
                est.add(i, t, x0 + 0.15 * t + rng.normal(0, 0.002), 0.1 * i)
        vx, vy = est.estimate(39 / 15)
        self.assertAlmostEqual(vx, 0.15, delta=0.002)
        self.assertAlmostEqual(vy, 0.0, delta=0.002)

    def test_counter_hysteresis_and_once_per_id(self):
        c = LineCounter(0.0, 0.02)
        tr = Track(7, "red", -0.05, 0.0)
        hits = []
        for x in (-0.05, -0.01, 0.01, -0.01, 0.03, 0.01, 0.04, 0.10):           # jitters around the line
            tr.x = x
            hits.append(c.update(tr))
        self.assertEqual(sum(hits), 1)
        self.assertEqual(c.counts["red"], 1)
        late = Track(8, "blue", 0.1, 0.0)                                       # first seen past the line
        self.assertFalse(c.update(late))

    def test_predict_crossing(self):
        t, y = predict_crossing(0.25, 0.1, 10.0, 0.15, 0.0, 1.25)
        self.assertAlmostEqual(t, 10.0 + 1.0 / 0.15)
        self.assertAlmostEqual(y, 0.1)
        self.assertIsNone(predict_crossing(1.3, 0.0, 0.0, 0.15, 0.0, 1.25))
        self.assertIsNone(predict_crossing(0.0, 0.0, 0.0, 0.0, 0.0, 1.25))

    def test_pipeline_on_simulator(self):
        w = load_world()
        pipe = ConveyorPipeline(PipelineConfig(), projector(w))
        res = None
        for k in range(45):
            for _ in range(4):
                w.step(1 / 60)
            img, _ = render(w, noise=3.0, seed=k)
            res = pipe.process(img, w.time)
        self.assertIsNotNone(res.belt_v)
        self.assertAlmostEqual(res.belt_v[0], 0.15, delta=0.003)
        self.assertGreaterEqual(len(res.tracks), 6)


if __name__ == "__main__":
    unittest.main()
