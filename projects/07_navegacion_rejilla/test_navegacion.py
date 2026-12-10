"""Unit tests of the grid navigation logic (no ROS).

    PYTHONNOUSERSITE=1 python3 projects/07_navegacion_rejilla/test_navegacion.py
"""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

SRC = Path(__file__).resolve().parents[2] / "pipeline_ws" / "src"
for p in (SRC / "bootcamp_pipeline", SRC / "projects" / "bootcamp_p07_navigation"):
    sys.path.insert(0, str(p))

from bootcamp_pipeline.algo import astar as astar_reference  # noqa: E402
from bootcamp_p07_navigation.logic import (GridNavigator, GridSpec, ImageSpec, NavConfig,  # noqa: E402
                                           PurePursuit, build_map, distance_to_box, grid_astar,
                                           inflate, line_of_sight, mask_to_grid, nearest_free,
                                           nearest_reachable, path_length_cells, shortcut_path)


def wall_grid() -> np.ndarray:
    """20x20 free grid with a vertical wall at col 10 and a gap at the top."""
    g = np.zeros((20, 20), np.uint8)
    g[0:15, 10] = 1
    return g


class TestGeometry(unittest.TestCase):
    def test_cell_world_round_trip(self):
        spec = GridSpec(0.05, -0.5, -2.5, 100, 100)
        self.assertEqual(spec.world_to_cell(0.0, -2.0), (10, 10))
        x, y = spec.cell_to_world(10, 10)
        self.assertAlmostEqual(x, 0.025)
        self.assertAlmostEqual(y, -1.975)
        self.assertEqual(spec.world_to_cell(x, y), (10, 10))

    def test_image_to_grid_flips_rows(self):
        ims = ImageSpec((0.0, 1.0, 0.0, 1.0), 100.0)
        mask = np.zeros((100, 100), np.uint8)
        mask[:10, :10] = 255                       # top left of the image = high y, low x
        grid = mask_to_grid(mask, ims.grid_spec(0.1))
        self.assertEqual(grid[9, 0], 1)            # last row = high y
        self.assertEqual(grid[0, 0], 0)
        self.assertEqual(int(grid.sum()), 1)

    def test_build_map_detects_gray_and_goal(self):
        ims = ImageSpec((0.0, 2.0, 0.0, 2.0), 50.0)
        img = np.full((100, 100, 3), 245, np.uint8)
        img[40:60, 10:20] = (128, 128, 128)        # gray box
        img[10:30, 70:90] = (60, 170, 60)          # green goal
        m = build_map(img, ims, 0.1)
        self.assertGreater(m.grid.sum(), 0)
        self.assertAlmostEqual(m.goal_xy[0], 1.6, delta=0.05)
        self.assertAlmostEqual(m.goal_xy[1], 1.6, delta=0.05)

    def test_inflate_radius(self):
        g = np.zeros((21, 21), np.uint8)
        g[10, 10] = 1
        inf = inflate(g, 0.15, 0.05)               # 3 cells
        self.assertEqual(inf[10, 13], 1)
        self.assertEqual(inf[10, 14], 0)

    def test_distance_to_box(self):
        self.assertAlmostEqual(distance_to_box(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0), 0.5)
        self.assertEqual(distance_to_box(0.1, 0.1, 0.0, 0.0, 0.3, 1.0, 1.0), 0.0)


class TestSearch(unittest.TestCase):
    def test_astar4_matches_reference(self):
        g = wall_grid()
        res = grid_astar(g, (0, 0), (0, 19), connectivity=4)
        ref = astar_reference(g.tolist(), (0, 0), (0, 19))
        self.assertEqual(round(res.cost), len(ref) - 1)

    def test_8_neighbors_shorter_and_no_corner_cutting(self):
        g = wall_grid()
        r4 = grid_astar(g, (0, 0), (0, 19), connectivity=4)
        r8 = grid_astar(g, (0, 0), (0, 19), connectivity=8)
        self.assertLess(r8.cost, r4.cost)
        for a, b in zip(r8.path[:-1], r8.path[1:]):
            dr, dc = b[0] - a[0], b[1] - a[1]
            if dr and dc:
                self.assertEqual(g[a[0] + dr, a[1]], 0)
                self.assertEqual(g[a[0], a[1] + dc], 0)

    def test_dijkstra_same_cost_more_work(self):
        g = wall_grid()
        a = grid_astar(g, (0, 0), (0, 19), 8, 1.0)
        d = grid_astar(g, (0, 0), (0, 19), 8, 0.0)
        self.assertAlmostEqual(a.cost, d.cost)
        self.assertGreaterEqual(d.expanded, a.expanded)

    def test_no_path(self):
        g = wall_grid()
        g[:, 10] = 1
        self.assertIsNone(grid_astar(g, (0, 0), (0, 19)).path)

    def test_nearest_free_and_reachable(self):
        g = np.zeros((10, 10), np.uint8)
        g[4:7, 4:7] = 1
        self.assertIn(nearest_free(g, (5, 5)), [(3, 5), (7, 5), (5, 3), (5, 7)])
        g2 = np.zeros((10, 10), np.uint8)
        g2[:, 5] = 1                                # right half unreachable from (0, 0)
        self.assertLess(nearest_reachable(g2, (0, 0), (5, 8))[1], 5)


class TestSmoothing(unittest.TestCase):
    def test_shortcut_is_collision_free_and_shorter(self):
        g = wall_grid()
        path = grid_astar(g, (0, 0), (0, 19), 8).path
        short = shortcut_path(g, path)
        self.assertLess(len(short), len(path))
        self.assertLessEqual(path_length_cells(short), path_length_cells(path) + 1e-9)
        for a, b in zip(short[:-1], short[1:]):
            self.assertTrue(line_of_sight(g, a, b))

    def test_line_of_sight_blocked(self):
        self.assertFalse(line_of_sight(wall_grid(), (5, 0), (5, 19)))


class TestFollowing(unittest.TestCase):
    def test_pure_pursuit_reaches_goal(self):
        pp = PurePursuit(lookahead=0.3)
        pp.set_path([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)])
        x = y = yaw = 0.0
        done = False
        for _ in range(2000):
            v, w, done = pp.command(x, y, yaw)
            if done:
                break
            x += v * math.cos(yaw) * 0.02
            y += v * math.sin(yaw) * 0.02
            yaw += w * 0.02
        self.assertTrue(done)
        self.assertLess(math.hypot(x - 1.0, y - 1.0), 0.1)

    def test_turns_in_place_when_target_behind(self):
        pp = PurePursuit()
        pp.set_path([(0.0, 0.0), (-1.0, 0.0)])
        v, w, _ = pp.command(0.0, 0.0, 0.0)
        self.assertEqual(v, 0.0)
        self.assertNotEqual(w, 0.0)

    def test_navigator_replans_when_blocked(self):
        spec = GridSpec(0.05, 0.0, 0.0, 40, 40)
        nav = GridNavigator(NavConfig(robot_radius=0.05, safety_margin=0.0))
        nav.set_goal((1.8, 0.2))
        g = np.zeros((40, 40), np.uint8)
        self.assertTrue(nav.update_grid(g, spec, (0.2, 0.2)))
        self.assertFalse(nav.update_grid(g, spec, (0.2, 0.2)))     # nothing changed
        g[0:30, 20] = 1                                             # new wall across the path
        self.assertTrue(nav.update_grid(g, spec, (0.2, 0.2)))
        self.assertEqual(nav.replans, 1)
        self.assertEqual(nav.state, nav.FOLLOWING)


if __name__ == "__main__":
    unittest.main()
