#!/usr/bin/env python3
"""Thread-safe data model, rasterizer and telemetry for the live nav dashboard.

This module deliberately has no ROS or Tk imports.  The ROS feed converts
messages into these plain objects; the Tk application renders them.  Keeping
the boundary here makes coordinate transforms and telemetry testable offline
(including on the Windows development copy of the repository).
"""

from __future__ import annotations

import csv
import math
import struct
import threading
import time
import zlib
from collections import deque
from dataclasses import dataclass, replace
from datetime import datetime
from pathlib import Path

import numpy as np


SENTINEL = -32768
BG_COLOR = (8, 12, 18)
UNKNOWN_COLOR = (40, 46, 58)
MAP_FREE_COLOR = (200, 207, 216)
MAP_OCCUPIED_COLOR = (22, 28, 38)
GLOBAL_COST_COLOR = np.array([255, 184, 77], dtype=np.float32)   # amber
LOCAL_COST_COLOR = np.array([255, 77, 109], dtype=np.float32)    # crimson

NAV_STATUS_NAMES = {
    0: "UNKNOWN",
    1: "ACCEPTED",
    2: "EXECUTING",
    3: "CANCELING",
    4: "SUCCEEDED",
    5: "CANCELED",
    6: "ABORTED",
}
NAV_STATUS_ZH = {
    0: "未知 UNKNOWN",
    1: "已受理 ACCEPTED",
    2: "执行中 EXECUTING",
    3: "取消中 CANCELING",
    4: "已到达 SUCCEEDED",
    5: "已取消 CANCELED",
    6: "已中止 ABORTED",
}

MISSION_BUSY_PHASES = ("sending", "active", "canceling")
MAX_ROUTE_WAYPOINTS = 50
_UNSET = object()

CSV_FIELDS = [
    "wall_time",
    "ros_stamp_s",
    "x_m",
    "y_m",
    "yaw_deg",
    "speed_mps",
    "omega_deg_s",
    "goal_x_m",
    "goal_y_m",
    "distance_to_goal_m",
    "plan_length_m",
    "plan_updates",
    "nav_status",
]


def wrap_angle(angle: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    wrapped = math.atan2(math.sin(angle), math.cos(angle))
    # atan2 lands exactly on -pi for odd multiples of pi; canonicalise to +pi.
    if wrapped <= -math.pi + 1e-12:
        return math.pi
    return wrapped


@dataclass(frozen=True)
class ViewTransform:
    """Top-down fixed-frame-to-canvas projection (+x right, +y up)."""

    width: int
    height: int
    center_x: float
    center_y: float
    pixels_per_m: float

    def world_to_pixel(self, x: float, y: float) -> tuple[float, float]:
        px = (x - self.center_x) * self.pixels_per_m + self.width / 2.0
        py = self.height / 2.0 - (y - self.center_y) * self.pixels_per_m
        return px, py

    def pixel_to_world(self, px: float, py: float) -> tuple[float, float]:
        x = (px - self.width / 2.0) / self.pixels_per_m + self.center_x
        y = self.center_y - (py - self.height / 2.0) / self.pixels_per_m
        return x, y

    @classmethod
    def fit_bounds(
        cls,
        width: int,
        height: int,
        xmin: float,
        ymin: float,
        xmax: float,
        ymax: float,
        padding: float = 0.04,
    ) -> "ViewTransform":
        width = max(int(width), 1)
        height = max(int(height), 1)
        xmin, xmax = sorted((float(xmin), float(xmax)))
        ymin, ymax = sorted((float(ymin), float(ymax)))
        world_w = max(xmax - xmin, 1e-3)
        world_h = max(ymax - ymin, 1e-3)
        usable_w = max(width * (1.0 - 2.0 * padding), 1.0)
        usable_h = max(height * (1.0 - 2.0 * padding), 1.0)
        ppm = max(min(usable_w / world_w, usable_h / world_h), 1e-6)
        return cls(width, height, (xmin + xmax) / 2.0, (ymin + ymax) / 2.0, ppm)

    def with_size(self, width: int, height: int) -> "ViewTransform":
        return replace(self, width=max(int(width), 1), height=max(int(height), 1))

    def zoomed(self, factor: float, min_ppm: float = 4.0, max_ppm: float = 800.0) -> "ViewTransform":
        ppm = min(max(self.pixels_per_m * factor, min_ppm), max_ppm)
        return replace(self, pixels_per_m=ppm)

    def panned(self, dx_pixels: float, dy_pixels: float) -> "ViewTransform":
        # Drag right/down moves the picture with the pointer.
        return replace(
            self,
            center_x=self.center_x - dx_pixels / self.pixels_per_m,
            center_y=self.center_y + dy_pixels / self.pixels_per_m,
        )


@dataclass(frozen=True, eq=False)
class GridLayer:
    """An OccupancyGrid-like layer.  ``data`` is (height, width), row 0 at y=0."""

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    frame_id: str
    data: np.ndarray
    received_mono: float = 0.0
    seq: int = 0


@dataclass(frozen=True)
class PlanData:
    points: tuple[tuple[float, float], ...] = ()
    length: float = 0.0
    frame_id: str = "map"
    received_mono: float = 0.0


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float
    speed: float
    omega: float
    stamp_ns: int
    received_mono: float


@dataclass(frozen=True)
class DashboardSnapshot:
    map: GridLayer | None
    global_costmap: GridLayer | None
    local_costmap: GridLayer | None
    plan: PlanData
    pose: Pose2D | None
    trail: tuple[tuple[float, float], ...]
    plan_count: int
    action_status: int | None
    action_status_mono: float | None
    now_mono: float


def path_length(points) -> float:
    total = 0.0
    previous = None
    for x, y in points:
        if previous is not None:
            total += math.hypot(float(x) - previous[0], float(y) - previous[1])
        previous = (float(x), float(y))
    return total


@dataclass(frozen=True)
class RoutePose:
    """One operator-selected waypoint in the fixed (map) frame."""

    x: float
    y: float
    yaw: float


def route_poses(
    points,
    fallback_yaw: float = 0.0,
    final_yaw: float | None = None,
    max_segment_length: float | None = None,
) -> tuple[RoutePose, ...]:
    """Turn operator-selected points into ordered single-goal poses.

    Intermediate points face the next point, while the last point faces
    ``final_yaw`` (or ``fallback_yaw`` when omitted), so a route ends in an
    explicit heading instead of keeping the last approach direction.  When
    ``max_segment_length`` is set, long segments are split into shorter goals
    along the same line; the inserted poses inherit that segment's heading.
    """
    clean = tuple((float(x), float(y)) for x, y in points)
    if not clean:
        return ()
    end_yaw = wrap_angle(float(fallback_yaw if final_yaw is None else final_yaw))
    limit = None
    if max_segment_length is not None:
        limit = float(max_segment_length)
        if not math.isfinite(limit) or limit <= 0.0:
            raise ValueError("max_segment_length must be a finite positive number")
    if len(clean) == 1:
        return (RoutePose(clean[0][0], clean[0][1], end_yaw),)

    poses: list[RoutePose] = []
    for index, (x, y) in enumerate(clean):
        if index + 1 >= len(clean):
            poses.append(RoutePose(x, y, end_yaw))
            break
        nx, ny = clean[index + 1]
        dx, dy = nx - x, ny - y
        distance = math.hypot(dx, dy)
        yaw = wrap_angle(math.atan2(dy, dx))
        divisions = 1
        if limit is not None and distance > limit:
            divisions = int(math.ceil(distance / limit))
        for sub_index in range(divisions):
            fraction = sub_index / divisions
            poses.append(RoutePose(x + dx * fraction, y + dy * fraction, yaw))
    return tuple(poses)


def validate_route_poses(poses, max_points: int = MAX_ROUTE_WAYPOINTS):
    """Validate action poses before they can enter the outbound queue."""
    try:
        items = tuple(poses)
    except TypeError:
        return False, "航点数据无法读取"
    if not items:
        return False, "没有航点"
    if len(items) > max_points:
        return False, f"航点过多（最多 {max_points} 个）"
    clean = []
    for index, pose in enumerate(items, start=1):
        try:
            x = float(pose.x)
            y = float(pose.y)
            yaw = float(pose.yaw)
        except (AttributeError, TypeError, ValueError):
            return False, f"第 {index} 个航点缺少 x/y/yaw"
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            return False, f"第 {index} 个航点包含非有限数值"
        clean.append(RoutePose(x, y, wrap_angle(yaw)))
    return True, tuple(clean)


class RouteEditor:
    """Operator waypoint list; pure model, shared by tests and the GUI."""

    def __init__(
        self,
        min_spacing_m: float = 0.15,
        max_points: int = MAX_ROUTE_WAYPOINTS,
    ) -> None:
        self.min_spacing_m = float(min_spacing_m)
        self.max_points = int(max_points)
        self._points: list[tuple[float, float]] = []

    @property
    def points(self) -> tuple[tuple[float, float], ...]:
        return tuple(self._points)

    @property
    def length(self) -> float:
        return path_length(self._points)

    def add(self, x: float, y: float) -> tuple[bool, str]:
        try:
            x, y = float(x), float(y)
        except (TypeError, ValueError):
            return False, "航点坐标无效"
        if not (math.isfinite(x) and math.isfinite(y)):
            return False, "航点坐标不是有限数值"
        if len(self._points) >= self.max_points:
            return False, f"最多添加 {self.max_points} 个航点"
        if self._points:
            px, py = self._points[-1]
            distance = math.hypot(x - px, y - py)
            if distance < self.min_spacing_m:
                return (
                    False,
                    f"距上一航点仅 {distance:.2f} m，至少需要 {self.min_spacing_m:.2f} m",
                )
        self._points.append((x, y))
        return True, f"已添加第 {len(self._points)} 个航点"

    def undo(self) -> bool:
        if not self._points:
            return False
        self._points.pop()
        return True

    def clear(self) -> None:
        self._points.clear()

    def poses(self, fallback_yaw: float = 0.0) -> tuple[RoutePose, ...]:
        return route_poses(self._points, fallback_yaw=fallback_yaw)

    def execution_poses(
        self,
        fallback_yaw: float = 0.0,
        max_segment_length: float | None = None,
    ) -> tuple[RoutePose, ...]:
        """Return the expanded goal sequence used by the dashboard executor."""
        return route_poses(
            self._points,
            fallback_yaw=fallback_yaw,
            max_segment_length=max_segment_length,
        )


@dataclass(frozen=True)
class MissionStatus:
    mission_id: int = 0
    phase: str = "idle"
    message: str = ""
    waypoint_count: int = 0
    waypoint_index: int = 0
    remaining: int | None = None
    distance_remaining: float | None = None
    updated_mono: float = 0.0

    @property
    def busy(self) -> bool:
        return self.phase in MISSION_BUSY_PHASES


class MissionBook:
    """Thread-safe hand-off of mission state from ROS callbacks to the GUI."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._status = MissionStatus()

    def snapshot(self) -> MissionStatus:
        with self._lock:
            return self._status

    def reserve(self, waypoint_count: int, message: str) -> int | None:
        with self._lock:
            if self._status.busy:
                return None
            mission_id = self._status.mission_id + 1
            count = int(waypoint_count)
            self._status = MissionStatus(
                mission_id=mission_id,
                phase="sending",
                message=message,
                waypoint_count=count,
                remaining=count,
                distance_remaining=None,
                updated_mono=time.monotonic(),
            )
            return mission_id

    def update(
        self,
        mission_id: int,
        phase: str,
        message: str,
        remaining=_UNSET,
        distance_remaining=_UNSET,
        waypoint_index=_UNSET,
    ) -> bool:
        with self._lock:
            current = self._status
            if current.mission_id != int(mission_id):
                return False
            self._status = replace(
                current,
                phase=str(phase),
                message=str(message),
                remaining=current.remaining if remaining is _UNSET else (
                    None if remaining is None else int(remaining)
                ),
                distance_remaining=(
                    current.distance_remaining
                    if distance_remaining is _UNSET
                    else (
                        None
                        if distance_remaining is None
                        else float(distance_remaining)
                    )
                ),
                waypoint_index=current.waypoint_index if waypoint_index is _UNSET else int(waypoint_index),
                updated_mono=time.monotonic(),
            )
            return True


def compose_pose(
    parent_pose: tuple[float, float, float],
    child_pose: tuple[float, float, float],
) -> tuple[float, float, float]:
    """Pose of child in grandparent given parent-in-grandparent and child-in-parent."""
    px, py, pyaw = parent_pose
    cx, cy, cyaw = child_pose
    c, s = math.cos(pyaw), math.sin(pyaw)
    return (
        px + c * cx - s * cy,
        py + s * cx + c * cy,
        wrap_angle(pyaw + cyaw),
    )


def grid_world_bounds(
    layer: GridLayer,
    frame_pose: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> tuple[float, float, float, float]:
    """Axis-aligned fixed-frame bounds of a (possibly rotated) grid."""
    origin_pose = compose_pose(frame_pose, (layer.origin_x, layer.origin_y, layer.origin_yaw))
    ox, oy, yaw = origin_pose
    w = layer.width * layer.resolution
    h = layer.height * layer.resolution
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [
        (ox + c * dx - s * dy, oy + s * dx + c * dy)
        for dx, dy in ((0.0, 0.0), (w, 0.0), (w, h), (0.0, h))
    ]
    xs = [p[0] for p in corners]
    ys = [p[1] for p in corners]
    return min(xs), min(ys), max(xs), max(ys)


class DashboardState:
    """Latest read-only view of the live ROS data, safe across threads."""

    def __init__(self, trail_limit: int = 5000):
        self._lock = threading.RLock()
        self.map: GridLayer | None = None
        self.global_costmap: GridLayer | None = None
        self.local_costmap: GridLayer | None = None
        self.plan = PlanData()
        self.pose: Pose2D | None = None
        self._trail: deque[tuple[float, float]] = deque(maxlen=trail_limit)
        self.plan_count = 0
        self.action_status: int | None = None
        self.action_status_mono: float | None = None
        self._seq = 0

    def _next_seq(self) -> int:
        self._seq += 1
        return self._seq

    def set_map(self, layer: GridLayer) -> None:
        with self._lock:
            self.map = replace(layer, seq=self._next_seq())

    def set_global_costmap(self, layer: GridLayer) -> None:
        with self._lock:
            self.global_costmap = replace(layer, seq=self._next_seq())

    def set_local_costmap(self, layer: GridLayer) -> None:
        with self._lock:
            self.local_costmap = replace(layer, seq=self._next_seq())

    def set_plan(self, points, frame_id: str, received_mono: float) -> None:
        clean = tuple(
            (float(x), float(y))
            for x, y in points
            if math.isfinite(float(x)) and math.isfinite(float(y))
        )
        plan = PlanData(clean, path_length(clean), frame_id, received_mono)
        with self._lock:
            self.plan = plan
            self.plan_count += 1

    def set_action_status(self, status: int, received_mono: float) -> None:
        with self._lock:
            self.action_status = int(status)
            self.action_status_mono = float(received_mono)

    def clear_trail(self) -> None:
        with self._lock:
            self._trail.clear()
            if self.pose is not None:
                self._trail.append((self.pose.x, self.pose.y))

    def set_pose(
        self,
        x: float,
        y: float,
        yaw: float,
        received_mono: float,
        stamp_ns: int = 0,
    ) -> None:
        x, y, yaw = float(x), float(y), float(yaw)
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            return
        with self._lock:
            prev = self.pose
            if prev is not None:
                # TF lookups can return the same transform repeatedly.  Do not
                # make stale data look fresh or fabricate motion from it.
                if stamp_ns > 0 and prev.stamp_ns > 0 and stamp_ns <= prev.stamp_ns:
                    return
            speed = 0.0
            omega = 0.0
            if prev is not None:
                if stamp_ns > 0 and prev.stamp_ns > 0:
                    dt = (stamp_ns - prev.stamp_ns) / 1e9
                else:
                    dt = received_mono - prev.received_mono
                dx = x - prev.x
                dy = y - prev.y
                dist = math.hypot(dx, dy)
                discontinuous = dist > max(0.4, 6.0 * max(dt, 0.0) + 0.05)
                if discontinuous:
                    # Relocalisation / replay jump: old trail is from another pose.
                    self._trail.clear()
                    speed = 0.0
                    omega = 0.0
                elif 0.0 < dt <= 1.0:
                    raw_speed = dist / dt
                    raw_omega = wrap_angle(yaw - prev.yaw) / dt
                    speed = 0.65 * prev.speed + 0.35 * raw_speed
                    omega = 0.65 * prev.omega + 0.35 * raw_omega
                # A long pause with a continuous pose keeps the trail but
                # reports zero speed rather than a bogus distance/time value.
            pose = Pose2D(x, y, yaw, speed, omega, int(stamp_ns), float(received_mono))
            self.pose = pose
            if not self._trail:
                self._trail.append((x, y))
            else:
                tx, ty = self._trail[-1]
                if math.hypot(x - tx, y - ty) >= 0.01:
                    self._trail.append((x, y))

    def snapshot(self) -> DashboardSnapshot:
        with self._lock:
            return DashboardSnapshot(
                map=self.map,
                global_costmap=self.global_costmap,
                local_costmap=self.local_costmap,
                plan=self.plan,
                pose=self.pose,
                trail=tuple(self._trail),
                plan_count=self.plan_count,
                action_status=self.action_status,
                action_status_mono=self.action_status_mono,
                now_mono=time.monotonic(),
            )


def sample_layer(
    layer: GridLayer,
    view: ViewTransform,
    frame_pose: tuple[float, float, float],
) -> np.ndarray:
    """Sample a grid at canvas pixel centres, returning int16 values.

    Pixels outside the grid are SENTINEL.  ``frame_pose`` is the pose of the
    layer's header frame in the dashboard's fixed frame, so rolling costmaps in
    ``odom`` are drawn at the right place in ``map``.
    """
    if layer.width <= 0 or layer.height <= 0 or layer.resolution <= 0:
        return np.full((view.height, view.width), SENTINEL, dtype=np.int16)
    ori = compose_pose(frame_pose, (layer.origin_x, layer.origin_y, layer.origin_yaw))
    ox, oy, yaw = ori
    c, s = math.cos(yaw), math.sin(yaw)
    w, h = view.width, view.height
    xs = view.center_x + (np.arange(w, dtype=np.float64) + 0.5 - w / 2.0) / view.pixels_per_m
    ys = view.center_y - (np.arange(h, dtype=np.float64) + 0.5 - h / 2.0) / view.pixels_per_m
    dx = xs[None, :] - ox
    dy = ys[:, None] - oy
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    ix = np.floor(lx / layer.resolution).astype(np.int64)
    iy = np.floor(ly / layer.resolution).astype(np.int64)
    valid = (ix >= 0) & (ix < layer.width) & (iy >= 0) & (iy < layer.height)
    out = np.full((h, w), SENTINEL, dtype=np.int16)
    if valid.any():
        data = layer.data
        if data.shape != (layer.height, layer.width):
            raise ValueError(
                f"grid data shape {data.shape} != expected {(layer.height, layer.width)}"
            )
        out[valid] = data[iy[valid], ix[valid]].astype(np.int16, copy=False)
    return out


def _apply_map(rgb: np.ndarray, values: np.ndarray) -> None:
    inside = values != SENTINEL
    unknown = inside & (values < 0)
    known = inside & (values >= 0)
    if unknown.any():
        rgb[unknown] = UNKNOWN_COLOR
    if known.any():
        t = np.clip(values[known].astype(np.float32), 0.0, 100.0)[:, None] / 100.0
        free = np.asarray(MAP_FREE_COLOR, dtype=np.float32)[None, :]
        occupied = np.asarray(MAP_OCCUPIED_COLOR, dtype=np.float32)[None, :]
        rgb[known] = np.clip(free * (1.0 - t) + occupied * t, 0, 255).astype(np.uint8)


def _blend_cost(
    rgb: np.ndarray,
    values: np.ndarray,
    color: np.ndarray,
    max_alpha: float,
    lethal_alpha: float,
) -> None:
    mask = values > 0
    if not mask.any():
        return
    cost = np.clip(values[mask].astype(np.float32), 0.0, 100.0) / 100.0
    alpha = max_alpha * np.power(cost, 0.65, dtype=np.float32)
    alpha = np.where(cost >= 0.99, np.maximum(alpha, lethal_alpha), alpha)
    src = rgb[mask].astype(np.float32)
    dst = src * (1.0 - alpha[:, None]) + color[None, :] * alpha[:, None]
    rgb[mask] = np.clip(dst, 0.0, 255.0).astype(np.uint8)


class SceneRenderer:
    """Caches the map/global-costmap base; recomposites only when layers change."""

    def __init__(self) -> None:
        self._base_key = None
        self._base_rgb: np.ndarray | None = None
        self._local_key = None
        self._rgb: np.ndarray | None = None

    def render(
        self,
        map_layer: GridLayer | None,
        global_layer: GridLayer | None,
        local_layer: GridLayer | None,
        view: ViewTransform,
        transforms: dict[str, tuple[float, float, float] | None],
    ) -> np.ndarray:
        """Return an HxWx3 uint8 image.

        ``transforms[frame_id]`` is the pose of that frame in the fixed frame.
        A missing/None transform skips that layer instead of guessing where it is.
        """
        if view.width <= 0 or view.height <= 0:
            raise ValueError("view must have positive width and height")

        def layer_tf(layer: GridLayer | None):
            if layer is None:
                return None
            return transforms.get(layer.frame_id)

        map_tf = layer_tf(map_layer)
        global_tf = layer_tf(global_layer)
        base_key = (
            map_layer.seq if map_layer else None,
            global_layer.seq if global_layer else None,
            view,
            map_tf,
            global_tf,
        )
        if base_key != self._base_key or self._base_rgb is None:
            rgb = np.empty((view.height, view.width, 3), dtype=np.uint8)
            rgb[...] = np.asarray(BG_COLOR, dtype=np.uint8)
            if map_layer is not None and map_tf is not None:
                _apply_map(rgb, sample_layer(map_layer, view, map_tf))
            if global_layer is not None and global_tf is not None:
                _blend_cost(
                    rgb,
                    sample_layer(global_layer, view, global_tf),
                    GLOBAL_COST_COLOR,
                    max_alpha=0.28,
                    lethal_alpha=0.62,
                )
            self._base_rgb = rgb
            self._base_key = base_key
            self._local_key = None

        base = self._base_rgb
        if local_layer is None:
            self._rgb = base
            self._local_key = None
            return base

        local_tf = layer_tf(local_layer)
        local_key = (local_layer.seq, local_tf, view)
        if local_key != self._local_key or self._rgb is None:
            if local_tf is None:
                self._rgb = base
            else:
                rgb = base.copy()
                _blend_cost(
                    rgb,
                    sample_layer(local_layer, view, local_tf),
                    LOCAL_COST_COLOR,
                    max_alpha=0.55,
                    lethal_alpha=0.86,
                )
                self._rgb = rgb
            self._local_key = local_key
        return self._rgb


def rgb_to_ppm(rgb: np.ndarray) -> bytes:
    if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
        raise ValueError("expected HxWx3 uint8 RGB")
    h, w, _ = rgb.shape
    return b"P6\n%d %d\n255\n" % (w, h) + np.ascontiguousarray(rgb).tobytes()


def rgb_to_png(rgb: np.ndarray, level: int = 3) -> bytes:
    """Encode HxWx3 uint8 RGB as a plain 8-bit truecolor PNG.

    Tk's PhotoImage accepts PNG (base64 ``data=``) on every platform supported
    by the robot and development machines, while binary PPM is not portable
    through the Tcl image data option.
    """
    if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
        raise ValueError("expected HxWx3 uint8 RGB")
    h, w, _ = rgb.shape
    rows = np.ascontiguousarray(rgb).reshape(h, w * 3)
    raw = b"".join(b"\x00" + row.tobytes() for row in rows)

    def chunk(kind: bytes, payload: bytes) -> bytes:
        return (
            struct.pack(">I", len(payload))
            + kind
            + payload
            + struct.pack(">I", zlib.crc32(kind + payload) & 0xFFFFFFFF)
        )

    header = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(raw, level))
        + chunk(b"IEND", b"")
    )


class TelemetryWriter:
    """CSV evidence log sampled from the same snapshots the GUI displays."""

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = open(self.path, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._fh)
        self._writer.writerow(CSV_FIELDS)
        self._fh.flush()
        self.rows = 0

    def write(self, snapshot: DashboardSnapshot, wall_time: datetime | None = None) -> bool:
        pose = snapshot.pose
        if pose is None:
            return False
        now = wall_time or datetime.now().astimezone()
        goal = snapshot.plan.points[-1] if snapshot.plan.points else None
        dist = math.hypot(pose.x - goal[0], pose.y - goal[1]) if goal else None
        status = (
            NAV_STATUS_NAMES.get(snapshot.action_status, f"STATUS_{snapshot.action_status}")
            if snapshot.action_status is not None
            else ""
        )
        self._writer.writerow(
            [
                now.isoformat(timespec="milliseconds"),
                f"{pose.stamp_ns / 1e9:.9f}" if pose.stamp_ns > 0 else "",
                f"{pose.x:.4f}",
                f"{pose.y:.4f}",
                f"{math.degrees(wrap_angle(pose.yaw)):.2f}",
                f"{pose.speed:.4f}",
                f"{math.degrees(pose.omega):.2f}",
                f"{goal[0]:.4f}" if goal else "",
                f"{goal[1]:.4f}" if goal else "",
                f"{dist:.4f}" if dist is not None else "",
                f"{snapshot.plan.length:.4f}" if snapshot.plan.points else "",
                snapshot.plan_count if snapshot.plan.points else 0,
                status,
            ]
        )
        self.rows += 1
        if self.rows % 10 == 0:
            self._fh.flush()
        return True

    def close(self) -> None:
        if not self._fh.closed:
            self._fh.flush()
            self._fh.close()
