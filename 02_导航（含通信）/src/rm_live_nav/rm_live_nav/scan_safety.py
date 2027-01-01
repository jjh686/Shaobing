"""Point-cloud based forward corridor safety checks for the rotating lidar.

This module deliberately has no ROS dependencies so the "observed clear"
logic can be unit tested without a live radar or controller.
"""
from dataclasses import dataclass
import math

import numpy as np

from .scan_scheduler import _point_at, _polyline_project, wrap_angle


@dataclass(frozen=True)
class VisibilityConfig:
    """Parameters for the padded forward corridor and the polar coverage test."""

    corridor_half_width: float = 0.42
    corridor_lateral_step: float = 0.14
    lookahead_min: float = 0.35
    lookahead_max: float = 2.60
    sample_step: float = 0.08
    max_path_deviation: float = 1.50
    min_obstacle_z: float = 0.08
    max_obstacle_z: float = 1.50
    sensor_min_range: float = 0.15
    coverage_range: float = 12.0
    visibility_bin_rad: float = math.radians(0.75)
    visibility_padding_bins: int = 1
    obstacle_clearance: float = 0.12

    def __post_init__(self):
        positive = (
            'corridor_half_width', 'corridor_lateral_step', 'lookahead_min',
            'lookahead_max', 'sample_step', 'max_path_deviation',
            'visibility_bin_rad', 'obstacle_clearance',
        )
        for name in positive:
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be positive and finite')
        if self.lookahead_max < self.lookahead_min:
            raise ValueError('lookahead_max must be >= lookahead_min')
        if not (math.isfinite(self.min_obstacle_z)
                and math.isfinite(self.max_obstacle_z)
                and self.max_obstacle_z > self.min_obstacle_z):
            raise ValueError('invalid obstacle height band')
        if not math.isfinite(self.sensor_min_range) or self.sensor_min_range < 0:
            raise ValueError('sensor_min_range must be non-negative')
        if not math.isfinite(self.coverage_range) or self.coverage_range <= self.lookahead_max:
            raise ValueError('coverage_range must exceed lookahead_max')
        if not isinstance(self.visibility_padding_bins, int) or self.visibility_padding_bins < 0:
            raise ValueError('visibility_padding_bins must be a non-negative integer')


def route_corridor(plan_points, robot, config):
    """Return (sample Nx2 points, status).

    The rectangle is centred on the robot's projection on the planned path and
    follows the path tangent for up to ``lookahead_max`` metres.  Status is
    ``ok``, ``no-route`` (near the end of the current plan) or ``off-path``.
    """
    points = np.asarray(plan_points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 2 or not np.isfinite(points).all():
        return np.empty((0, 2)), 'no-route'
    distance, s0, total = _polyline_project(points, robot.x, robot.y)
    if not math.isfinite(distance) or distance > config.max_path_deviation:
        return np.empty((0, 2)), 'off-path'
    s0 = min(max(float(s0), 0.0), total)
    remaining = total - s0
    if remaining < config.lookahead_min:
        return np.empty((0, 2)), 'no-route'
    first = min(total, s0 + config.lookahead_min)
    last = min(total, s0 + config.lookahead_max)
    span = last - first
    count = max(2, int(math.ceil(span / config.sample_step)) + 1)
    stations = np.linspace(first, last, count)
    lateral_count = 2 * int(math.ceil(config.corridor_half_width
                                      / config.corridor_lateral_step)) + 1
    lateral = np.linspace(-config.corridor_half_width,
                          config.corridor_half_width, lateral_count)
    samples = []
    for station in stations:
        base = np.asarray(_point_at(points, float(station)), dtype=float)
        ahead = np.asarray(_point_at(points, min(total, float(station) + 0.02)), dtype=float)
        behind = np.asarray(_point_at(points, max(0.0, float(station) - 0.02)), dtype=float)
        tangent = ahead - behind
        norm = float(np.linalg.norm(tangent))
        if norm <= 1e-9:
            continue
        tangent = tangent / norm
        left = np.array([-tangent[1], tangent[0]])
        for offset in lateral:
            samples.append(base + offset * left)
    if not samples:
        return np.empty((0, 2)), 'no-route'
    return np.asarray(samples, dtype=float), 'ok'


@dataclass(frozen=True)
class PolarObservation:
    """Nearest observed return in each horizontal angular bin (obstacle band)."""

    nearest_range: np.ndarray
    bin_width_rad: float
    frame_count: int

    @classmethod
    def from_points_base(cls, points, config, frame_count=1):
        size = int(math.ceil(2.0 * math.pi / config.visibility_bin_rad))
        nearest = np.full(size, np.inf, dtype=float)
        arr = np.asarray(points, dtype=float)
        if arr.ndim != 2 or arr.shape[1] != 3 or len(arr) == 0:
            return cls(nearest, config.visibility_bin_rad, frame_count)
        finite = np.isfinite(arr).all(axis=1)
        arr = arr[finite]
        radial = np.hypot(arr[:, 0], arr[:, 1])
        valid = ((arr[:, 2] >= config.min_obstacle_z)
                 & (arr[:, 2] <= config.max_obstacle_z)
                 & (radial >= config.sensor_min_range)
                 & (radial <= config.coverage_range))
        arr = arr[valid]
        radial = radial[valid]
        if len(arr):
            indices = np.floor((np.arctan2(arr[:, 1], arr[:, 0]) + math.pi)
                               / config.visibility_bin_rad).astype(np.int64) % size
            np.minimum.at(nearest, indices, radial)
        return cls(nearest, config.visibility_bin_rad, frame_count)

    def merged(self, other):
        if self.nearest_range.shape != other.nearest_range.shape or \
                abs(self.bin_width_rad - other.bin_width_rad) > 1e-12:
            raise ValueError('polar observations use different angular bins')
        return PolarObservation(np.minimum(self.nearest_range, other.nearest_range),
                                self.bin_width_rad,
                                self.frame_count + other.frame_count)


@dataclass(frozen=True)
class CorridorReport:
    status: str
    samples: int
    blocked_samples: int
    unobserved_samples: int


def evaluate_corridor(samples, observation, config):
    """Require ray evidence that the obstacle clearance around every sample is free.

    A finite return at or before the exit distance of the sample's safety disc
    means an obstruction.  An empty angular bin means unobserved, never free.
    """
    arr = np.asarray(samples, dtype=float)
    if arr.ndim != 2 or arr.shape[1] != 2 or len(arr) == 0:
        return CorridorReport('no-route', 0, 0, 0)
    if observation is None:
        return CorridorReport('unobserved', len(arr), 0, len(arr))
    nearest = np.asarray(observation.nearest_range, dtype=float)
    size = len(nearest)
    width = observation.bin_width_rad
    if size == 0 or not math.isfinite(width) or width <= 0 \
            or abs(width - config.visibility_bin_rad) > 1e-9:
        return CorridorReport('unobserved', len(arr), 0, len(arr))

    blocked = unobserved = 0
    radius = config.obstacle_clearance
    for x, y in arr:
        if not math.isfinite(x) or not math.isfinite(y):
            unobserved += 1
            continue
        rp = math.hypot(x, y)
        if rp <= radius:
            unobserved += 1
            continue
        bearing = math.atan2(y, x)
        half = math.asin(min(1.0, radius / rp))
        k = int(math.ceil(half / width)) + config.visibility_padding_bins
        center = int(math.floor((bearing + math.pi) / width))
        sample_blocked = False
        sample_unknown = False
        for offset in range(-k, k + 1):
            index = (center + offset) % size
            delta = abs(wrap_angle(-math.pi + (index + 0.5) * width - bearing))
            delta = min(delta, half)
            horizontal = rp * math.cos(delta)
            perpendicular = rp * math.sin(delta)
            exit_range = horizontal + math.sqrt(max(0.0, radius * radius
                                                    - perpendicular * perpendicular))
            distance = nearest[index]
            if not math.isfinite(distance):
                sample_unknown = True
            elif distance <= exit_range + 1e-9:
                sample_blocked = True
        if sample_blocked:
            blocked += 1
        elif sample_unknown:
            unobserved += 1
    if blocked:
        return CorridorReport('blocked', len(arr), blocked, unobserved)
    if unobserved:
        return CorridorReport('unobserved', len(arr), 0, unobserved)
    return CorridorReport('clear', len(arr), 0, 0)
