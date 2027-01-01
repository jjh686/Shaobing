import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from rm_live_nav.scan_safety import (
    CorridorReport, PolarObservation, VisibilityConfig, evaluate_corridor,
    route_corridor,
)
from rm_live_nav.scan_scheduler import Pose2D


class ScanSafetyTest(unittest.TestCase):
    def setUp(self):
        self.config = VisibilityConfig()
        self.bins = int(math.ceil(2.0 * math.pi / self.config.visibility_bin_rad))
        self.path = [(0.0, 0.0), (5.0, 0.0)]
        self.robot = Pose2D(0.0, 0.0, 0.0)

    def all_returns(self, distance):
        return PolarObservation(np.full(self.bins, distance), self.config.visibility_bin_rad, 1)

    def test_corridor_is_forward_rectangle_with_margin(self):
        samples, status = route_corridor(self.path, self.robot, self.config)
        self.assertEqual(status, 'ok')
        self.assertAlmostEqual(samples[:, 0].min(), 0.35, places=6)
        self.assertAlmostEqual(samples[:, 0].max(), 2.6, places=6)
        self.assertAlmostEqual(samples[:, 1].min(), -0.42, places=6)
        self.assertAlmostEqual(samples[:, 1].max(), 0.42, places=6)

    def test_corridor_end_and_off_path_are_not_clear_claims(self):
        samples, status = route_corridor(self.path, Pose2D(4.8, 0.0, 0.0), self.config)
        self.assertEqual((len(samples), status), (0, 'no-route'))
        samples, status = route_corridor(self.path, Pose2D(1.0, 2.0, 0.0), self.config)
        self.assertEqual((len(samples), status), (0, 'off-path'))

    def test_dense_far_ring_proves_corridor_clear(self):
        samples, status = route_corridor(self.path, self.robot, self.config)
        self.assertEqual(status, 'ok')
        report = evaluate_corridor(samples, self.all_returns(8.0), self.config)
        self.assertEqual(report, CorridorReport('clear', len(samples), 0, 0))

    def test_empty_angular_bin_is_unobserved_not_free(self):
        samples = np.array([[1.0, 0.0]])
        observation = self.all_returns(8.0)
        missing = int(math.floor((0.0 + math.pi) / self.config.visibility_bin_rad))
        observation.nearest_range[missing] = np.inf
        report = evaluate_corridor(samples, observation, self.config)
        self.assertEqual(report.status, 'unobserved')
        self.assertEqual(report.unobserved_samples, 1)

    def test_no_observation_is_unobserved(self):
        report = evaluate_corridor(np.array([[1.0, 0.0]]), None, self.config)
        self.assertEqual(report.status, 'unobserved')

    def test_near_return_blocks_inside_clearance(self):
        samples = np.array([[1.0, 0.0]])
        observation = self.all_returns(8.0)
        center = int(math.floor((0.0 + math.pi) / self.config.visibility_bin_rad))
        observation.nearest_range[center] = 1.10
        report = evaluate_corridor(samples, observation, self.config)
        self.assertEqual(report.status, 'blocked')
        self.assertEqual(report.blocked_samples, 1)

    def test_return_just_outside_clearance_is_free(self):
        samples = np.array([[1.0, 0.0]])
        observation = self.all_returns(8.0)
        center = int(math.floor((0.0 + math.pi) / self.config.visibility_bin_rad))
        observation.nearest_range[center] = 1.13
        self.assertEqual(evaluate_corridor(samples, observation, self.config).status, 'clear')

    def test_lateral_samples_require_angular_coverage_beside_path(self):
        samples = np.array([[1.0, 0.42]])
        observation = self.all_returns(8.0)
        bearing = math.atan2(0.42, 1.0)
        index = int(math.floor((bearing + math.pi) / self.config.visibility_bin_rad))
        observation.nearest_range[index] = np.inf
        self.assertEqual(evaluate_corridor(samples, observation, self.config).status, 'unobserved')

    def test_polar_filter_ignores_floor_ceiling_and_blind_range(self):
        config = self.config
        points = np.array([
            [1.0, 0.0, 0.0],
            [1.0, 0.0, 4.0],
            [0.1, 0.0, 0.5],
            [0.2, 0.0, 0.5],
            [14.0, 0.0, 0.5],
            [2.0, 0.0, 0.5],
            [3.0, 0.0, 0.8],
            [0.0, 2.0, 0.5],
        ])
        observation = PolarObservation.from_points_base(points, config)
        finite = observation.nearest_range[np.isfinite(observation.nearest_range)]
        # 0.1 m is below the configured blind range; a 0.2 m obstacle must be
        # retained because the footprint reaches 0.30 m ahead.
        np.testing.assert_allclose(finite, [0.2, 2.0], atol=1e-9)

    def test_merge_keeps_nearest_return_and_frame_count(self):
        size = 4
        first = PolarObservation(np.array([np.inf, 3.0, np.inf, 5.0]), 0.1, 2)
        second = PolarObservation(np.array([2.0, np.inf, 4.0, 1.0]), 0.1, 3)
        merged = first.merged(second)
        np.testing.assert_allclose(merged.nearest_range, [2.0, 3.0, 4.0, 1.0])
        self.assertEqual(merged.frame_count, 5)
        with self.assertRaises(ValueError):
            first.merged(PolarObservation(np.zeros(4), 0.2, 1))

    def test_invalid_config_is_rejected(self):
        with self.assertRaises(ValueError):
            VisibilityConfig(coverage_range=1.0, lookahead_max=2.0)
        with self.assertRaises(ValueError):
            VisibilityConfig(corridor_half_width=0.0)

    def test_corridor_bends_with_the_planned_path(self):
        path = [(0.0, 0.0), (1.0, 0.0), (1.0, -2.0)]
        samples, status = route_corridor(path, self.robot, self.config)
        self.assertEqual(status, 'ok')
        self.assertLess(float(samples[:, 1].min()), -1.2)
        self.assertGreater(float(samples[:, 0].max()), 1.2)

    def test_obstacle_appearing_after_a_clear_observation_blocks(self):
        samples = np.array([[1.0, 0.0]])
        self.assertEqual(evaluate_corridor(
            samples, self.all_returns(8.0), self.config).status, 'clear')
        observation = self.all_returns(8.0)
        center = int(math.floor((0.0 + math.pi) / self.config.visibility_bin_rad))
        observation.nearest_range[center] = 1.10
        self.assertEqual(evaluate_corridor(
            samples, observation, self.config).status, 'blocked')


if __name__ == '__main__':
    unittest.main()
