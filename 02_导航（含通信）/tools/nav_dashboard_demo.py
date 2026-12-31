#!/usr/bin/env python3
"""Synthetic feed for previewing the dashboard without a robot or ROS.

Everything produced here is generated in-process and is explicitly badged
"DEMO" by the GUI.  It is never an acceptable substitute for a live recording
of the real robot and must not be used as evidence data.
"""

from __future__ import annotations

import math
import threading
import time

import numpy as np

from nav_dashboard_core import (
    DashboardState,
    GridLayer,
    MissionBook,
    path_length,
    validate_route_poses,
    wrap_angle,
)


class DemoFeed:
    mode = "demo"

    RES = 0.1
    WIDTH = 140
    HEIGHT = 100
    HALF_WINDOW_CELLS = 30          # 6 m local costmap, as in pb_real_nav2.yaml
    PAD_CELLS = 40
    ROBOT_SPEED = 0.55              # close to the configured MPPI vx_max
    HOLD_SECONDS = 2.0

    WAYPOINTS = (
        (1.2, 1.2),
        (2.6, 1.2),
        (3.0, 1.8),
        (3.0, 4.9),
        (3.8, 5.8),
        (5.4, 7.6),
        (8.3, 7.7),
        (10.0, 7.1),
        (10.0, 3.9),
        (11.4, 2.9),
        (12.4, 2.9),
    )

    def __init__(self, state: DashboardState, allow_goals: bool = False):
        self.state = state
        self.writes_enabled = bool(allow_goals)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._padded_cost: np.ndarray | None = None
        self._path_len = path_length(self.WAYPOINTS)
        self._mission = MissionBook()
        self._demo_deadline: float | None = None

    # ---- Feed interface shared with RosFeed -------------------------------
    def transform_for(self, frame_id: str):
        # The synthetic scene is authored directly in the map frame.
        if frame_id in ("map", "odom"):
            return (0.0, 0.0, 0.0)
        return None

    # ---- optional write interface (DEMO only, never touches ROS) -----------
    def goals_available(self) -> bool:
        return self.writes_enabled

    def mission_status(self):
        return self._mission.snapshot()

    def send_route(self, poses, frame_id: str = "map"):
        if not self.writes_enabled:
            return False, "DEMO 当前为只读模式，请加 --allow-goals 预览手动航点"
        ok, result = validate_route_poses(poses)
        if not ok:
            return False, result
        if not str(frame_id).strip():
            return False, "缺少目标坐标系"
        count = len(result)
        mission_id = self._mission.reserve(count, "DEMO 模拟提交中…")
        if mission_id is None:
            return False, "已有航点任务正在处理，请等待结束或先取消"
        self._demo_deadline = time.monotonic() + 3.0
        self._mission.update(
            mission_id,
            "active",
            f"DEMO 模拟执行 {count} 个航点（未连接 ROS，车体动画仍走演示路线）",
            waypoint_index=1,
        )
        return True, f"DEMO 模拟发送 {count} 个航点（没有向机器人发送任何指令）"

    def cancel_route(self):
        if not self.writes_enabled:
            return False, "当前为只读模式"
        status = self._mission.snapshot()
        if not status.busy:
            return False, "当前没有正在处理的航点任务"
        self._demo_deadline = None
        self._mission.update(
            status.mission_id,
            "canceled",
            "DEMO 模拟取消（未连接 ROS）",
            remaining=0,
        )
        return True, "DEMO 已模拟取消"

    def start(self) -> None:
        self._prepare()
        self._thread = threading.Thread(target=self._run, name="nav-demo-feed", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    # ---- synthetic scene ---------------------------------------------------
    def _fill_rect(self, grid: np.ndarray, x0: float, y0: float, x1: float, y1: float) -> None:
        ix0 = max(0, int(round(x0 / self.RES)))
        ix1 = min(self.WIDTH, int(round(x1 / self.RES)))
        iy0 = max(0, int(round(y0 / self.RES)))
        iy1 = min(self.HEIGHT, int(round(y1 / self.RES)))
        grid[iy0:iy1, ix0:ix1] = 100

    def _make_occupancy(self) -> np.ndarray:
        occ = np.zeros((self.HEIGHT, self.WIDTH), dtype=np.int16)
        # Arena walls, 0.2 m thick.
        occ[:2, :] = 100
        occ[-2:, :] = 100
        occ[:, :2] = 100
        occ[:, -2:] = 100
        self._fill_rect(occ, 3.6, 2.4, 5.2, 4.2)     # obstacle A
        self._fill_rect(occ, 7.4, 3.0, 9.4, 6.4)     # obstacle B
        self._fill_rect(occ, 10.9, 4.6, 11.7, 5.6)   # obstacle C
        return occ

    def _inflate(self, occ: np.ndarray, radius_m: float = 0.4) -> np.ndarray:
        """Cheap Nav2-like inflation: 100 lethal, 99..1 decaying outwards."""
        h, w = occ.shape
        cost = np.zeros_like(occ, dtype=np.int16)
        lethal = occ >= 50
        cost[lethal] = 100
        max_r = int(math.ceil(radius_m / self.RES))
        for dy in range(-max_r, max_r + 1):
            for dx in range(-max_r, max_r + 1):
                if dx == 0 and dy == 0:
                    continue
                distance = math.hypot(dx * self.RES, dy * self.RES)
                if distance > radius_m:
                    continue
                value = int(round(99.0 * (1.0 - distance / radius_m) ** 1.6))
                if value < 1:
                    continue
                ty0, ty1 = max(0, dy), min(h, h + dy)
                tx0, tx1 = max(0, dx), min(w, w + dx)
                sy0, sy1 = max(0, -dy), min(h, h - dy)
                sx0, sx1 = max(0, -dx), min(w, w - dx)
                shifted = np.zeros_like(lethal)
                shifted[ty0:ty1, tx0:tx1] = lethal[sy0:sy1, sx0:sx1]
                target = shifted & ~lethal & (cost < value)
                cost[target] = value
        return cost

    def _prepare(self) -> None:
        occ = self._make_occupancy()
        self._occ = occ
        cost = self._inflate(occ)
        pad = self.PAD_CELLS
        self._padded_cost = np.pad(cost, pad, mode="constant", constant_values=0)
        now = time.monotonic()
        self.state.set_map(
            GridLayer(
                width=self.WIDTH,
                height=self.HEIGHT,
                resolution=self.RES,
                origin_x=0.0,
                origin_y=0.0,
                origin_yaw=0.0,
                frame_id="map",
                data=occ.copy(),
                received_mono=now,
            )
        )
        self.state.set_global_costmap(
            GridLayer(
                width=self.WIDTH,
                height=self.HEIGHT,
                resolution=self.RES,
                origin_x=0.0,
                origin_y=0.0,
                origin_yaw=0.0,
                frame_id="map",
                data=cost.copy(),
                received_mono=now,
            )
        )
        self.state.set_plan(self.WAYPOINTS, "map", now)
        self._update_local_costmap(self.WAYPOINTS[0][0], self.WAYPOINTS[0][1])
        self.state.set_pose(*self.WAYPOINTS[0], 0.0, now, time.time_ns())

    def _update_local_costmap(self, x: float, y: float) -> None:
        assert self._padded_cost is not None
        pad = self.PAD_CELLS
        half = self.HALF_WINDOW_CELLS
        width = 2 * half
        cx = int(math.floor(x / self.RES))
        cy = int(math.floor(y / self.RES))
        x0 = cx - half + pad
        y0 = cy - half + pad
        data = self._padded_cost[y0 : y0 + width, x0 : x0 + width].copy()
        # Frame is "odom" with identity map<-odom in this synthetic feed; it
        # deliberately exercises the same frame-transform path as the robot.
        self.state.set_local_costmap(
            GridLayer(
                width=width,
                height=width,
                resolution=self.RES,
                origin_x=(cx - half) * self.RES,
                origin_y=(cy - half) * self.RES,
                origin_yaw=0.0,
                frame_id="odom",
                data=data,
                received_mono=time.monotonic(),
            )
        )

    def _point_at(self, distance: float) -> tuple[float, float]:
        remaining = max(0.0, min(distance, self._path_len))
        for (x0, y0), (x1, y1) in zip(self.WAYPOINTS[:-1], self.WAYPOINTS[1:]):
            seg = math.hypot(x1 - x0, y1 - y0)
            if remaining <= seg or seg <= 1e-9:
                if seg <= 1e-9:
                    continue
                t = remaining / seg
                return x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
            remaining -= seg
        return self.WAYPOINTS[-1]

    def _pose_at(self, distance: float) -> tuple[float, float, float]:
        base_x, base_y = self._point_at(distance)
        ahead_x, ahead_y = self._point_at(min(distance + 0.35, self._path_len))
        if distance >= self._path_len - 1e-6 or math.hypot(ahead_x - base_x, ahead_y - base_y) < 1e-6:
            (x0, y0), (x1, y1) = self.WAYPOINTS[-2], self.WAYPOINTS[-1]
            heading = math.atan2(y1 - y0, x1 - x0)
        else:
            heading = math.atan2(ahead_y - base_y, ahead_x - base_x)
        # A small smooth lateral deviation makes the actual trail distinguishable
        # from the planner's green line (the robot never tracks it perfectly).
        lateral = 0.06 * math.sin(distance * 2.4)
        x = base_x - math.sin(heading) * lateral
        y = base_y + math.cos(heading) * lateral
        return x, y, wrap_angle(heading)

    def _run(self) -> None:
        speed = self.ROBOT_SPEED
        travel_seconds = self._path_len / speed
        cycle_seconds = travel_seconds + self.HOLD_SECONDS
        started = time.monotonic()
        cycle_seen = -1
        last_local = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            mission = self._mission.snapshot()
            if (
                mission.phase == "active"
                and self._demo_deadline is not None
                and now >= self._demo_deadline
            ):
                self._demo_deadline = None
                self._mission.update(
                    mission.mission_id,
                    "succeeded",
                    "DEMO 模拟完成（未连接 ROS，非实车证据）",
                    remaining=0,
                    distance_remaining=0.0,
                    waypoint_index=mission.waypoint_count,
                )
            elapsed = now - started
            cycle = int(elapsed // cycle_seconds)
            phase = elapsed - cycle * cycle_seconds
            if cycle != cycle_seen:
                cycle_seen = cycle
                if cycle > 0:
                    self.state.clear_trail()
                    self.state.set_plan(self.WAYPOINTS, "map", now)
            s = min(phase * speed, self._path_len)
            x, y, yaw = self._pose_at(s)
            finished = phase >= travel_seconds
            self.state.set_pose(x, y, yaw, now, time.time_ns())
            self.state.set_action_status(4 if finished else 2, now)
            if now - last_local >= 0.2:
                self._update_local_costmap(x, y)
                last_local = now
            self._stop.wait(0.05)
