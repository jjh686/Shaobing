#!/usr/bin/env python3
"""Offline tests for the standalone navigation dashboard.

Run with ``python3 tools/test_nav_dashboard.py`` on Ubuntu (needs numpy and
python3-tk, but does not need ROS or a graphical display).  These tests cover
coordinate transforms, raster compositing, state/telemetry and the synthetic
preview feed.  Real ROS topics/TF are verified separately on the robot.
"""

from __future__ import annotations

import csv
import math
import struct
import sys
import tempfile
import time
import unittest
import zlib
from dataclasses import replace
from pathlib import Path

import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from nav_dashboard_core import (  # noqa: E402
    BG_COLOR,
    CSV_FIELDS,
    GLOBAL_COST_COLOR,
    LOCAL_COST_COLOR,
    MAP_FREE_COLOR,
    MAX_ROUTE_WAYPOINTS,
    SENTINEL,
    DashboardState,
    GridLayer,
    MissionBook,
    RouteEditor,
    RoutePose,
    SceneRenderer,
    TelemetryWriter,
    ViewTransform,
    compose_pose,
    grid_world_bounds,
    route_poses,
    rgb_to_png,
    rgb_to_ppm,
    sample_layer,
    validate_route_poses,
    wrap_angle,
)
from nav_dashboard_demo import DemoFeed  # noqa: E402
from nav_live_dashboard import parse_args  # noqa: E402


class ViewTransformTests(unittest.TestCase):
    def test_fit_bounds_and_round_trip(self):
        view = ViewTransform.fit_bounds(1000, 600, 0, 0, 10, 6, padding=0.0)
        self.assertAlmostEqual(view.pixels_per_m, 100.0)
        self.assertAlmostEqual(view.center_x, 5.0)
        self.assertAlmostEqual(view.center_y, 3.0)
        self.assertEqual(view.world_to_pixel(5.0, 3.0), (500.0, 300.0))
        # +y in the map must go up on screen, so higher y is a smaller pixel row.
        self.assertEqual(view.world_to_pixel(6.0, 4.0), (600.0, 200.0))
        px, py = view.world_to_pixel(6.23, 2.71)
        wx, wy = view.pixel_to_world(px, py)
        self.assertAlmostEqual(wx, 6.23)
        self.assertAlmostEqual(wy, 2.71)

    def test_zoom_pan_and_resize(self):
        view = ViewTransform(400, 300, 2.0, 1.0, 50.0)
        zoomed = view.zoomed(2.0)
        self.assertAlmostEqual(zoomed.pixels_per_m, 100.0)
        self.assertEqual((zoomed.center_x, zoomed.center_y), (2.0, 1.0))
        self.assertAlmostEqual(view.zoomed(100000.0).pixels_per_m, 800.0)
        self.assertAlmostEqual(view.zoomed(0.00001).pixels_per_m, 4.0)
        panned = view.panned(50.0, 100.0)
        self.assertAlmostEqual(panned.center_x, 1.0)   # 50 px at 50 px/m
        self.assertAlmostEqual(panned.center_y, 3.0)
        resized = view.with_size(800, 600)
        self.assertEqual((resized.width, resized.height), (800, 600))
        self.assertEqual(resized.pixels_per_m, view.pixels_per_m)

    def test_padding_shrinks_view(self):
        view = ViewTransform.fit_bounds(1000, 600, 0, 0, 10, 6, padding=0.05)
        self.assertAlmostEqual(view.pixels_per_m, 90.0)


class GridTests(unittest.TestCase):
    def test_pose_compose_and_wrap(self):
        composed = compose_pose((10.0, 2.0, math.pi / 2), (1.0, 0.0, 0.0))
        self.assertAlmostEqual(composed[0], 10.0)
        self.assertAlmostEqual(composed[1], 3.0)
        self.assertAlmostEqual(composed[2], math.pi / 2)
        self.assertAlmostEqual(wrap_angle(3 * math.pi), math.pi)
        self.assertAlmostEqual(wrap_angle(-3 * math.pi), math.pi)

    def test_rotated_grid_bounds(self):
        layer = GridLayer(
            2, 1, 1.0, 0.0, 0.0, 0.0, "map",
            np.array([[100, 0]], dtype=np.int16),
        )
        bounds = grid_world_bounds(layer, (0.0, 0.0, math.pi / 2))
        for actual, expected in zip(bounds, (-1.0, 0.0, 0.0, 2.0)):
            self.assertAlmostEqual(actual, expected)
        # A non-zero origin and parent translation must also shift the bounds.
        shifted = GridLayer(
            4, 3, 1.0, 1.0, 2.0, 0.0, "map",
            np.zeros((3, 4), dtype=np.int16),
        )
        bounds = grid_world_bounds(shifted, (10.0, 20.0, math.pi / 2))
        for actual, expected in zip(bounds, (5.0, 21.0, 8.0, 25.0)):
            self.assertAlmostEqual(actual, expected)

    def test_sampling_respects_frame_rotation(self):
        layer = GridLayer(
            1, 1, 1.0, 0.0, 0.0, 0.0, "map",
            np.array([[100]], dtype=np.int16),
        )
        view = ViewTransform(100, 200, -0.5, 1.0, 100.0)
        samples = sample_layer(layer, view, (0.0, 0.0, math.pi / 2))
        self.assertEqual(samples.shape, (200, 100))
        # Pixel (col=50,row=150) is world (-0.5, 0.5); after the +90 deg frame
        # rotation it lies in the occupied local cell (0, 0).
        self.assertEqual(int(samples[150, 50]), 100)
        # Near the top of the view world y > 1 m, outside the rotated 1x1 grid.
        self.assertEqual(int(samples[50, 50]), SENTINEL)
        # Badly sized message data should fail loudly instead of mis-rendering.
        broken = GridLayer(2, 2, 1.0, 0.0, 0.0, 0.0, "map", np.zeros((1, 2), dtype=np.int16))
        with self.assertRaises(ValueError):
            sample_layer(broken, ViewTransform(10, 10, 1.0, 1.0, 10.0), (0.0, 0.0, 0.0))

    def test_layer_mapping_orientation(self):
        data = np.zeros((3, 4), dtype=np.int16)
        data[0, 0] = 100          # cell at the origin, i.e. bottom-left in map
        layer = GridLayer(4, 3, 1.0, 0.0, 0.0, 0.0, "map", data)
        view = ViewTransform(500, 400, 2.0, 1.5, 100.0)
        samples = sample_layer(layer, view, (0.0, 0.0, 0.0))
        # col 100 -> x=0.505, row 299 -> y=0.505; must hit data[0,0].
        self.assertEqual(int(samples[299, 100]), 100)
        self.assertEqual(int(samples[100, 400]), 0)    # cell near (3.5, 2.5)
        self.assertEqual(int(samples[5, 5]), SENTINEL)
        self.assertEqual(int(samples[395, 495]), SENTINEL)


class RendererTests(unittest.TestCase):
    def setUp(self):
        self.map = GridLayer(
            8, 8, 0.5, 0.0, 0.0, 0.0, "map",
            np.zeros((8, 8), dtype=np.int16),
        )
        self.global_layer = GridLayer(
            4, 4, 0.5, 0.0, 0.0, 0.0, "map",
            np.full((4, 4), 100, dtype=np.int16),
        )
        self.local_layer = GridLayer(
            2, 2, 0.5, 2.0, 2.0, 0.0, "odom",
            np.full((2, 2), 100, dtype=np.int16),
        )
        self.view = ViewTransform(200, 200, 2.0, 2.0, 50.0)
        self.transforms = {"map": (0.0, 0.0, 0.0), "odom": (1.0, 0.0, 0.0)}

    def test_costmaps_blend_in_fixed_frame(self):
        renderer = SceneRenderer()
        rgb = renderer.render(
            self.map, self.global_layer, self.local_layer, self.view, self.transforms
        )
        self.assertEqual(rgb.shape, (200, 200, 3))
        self.assertEqual(rgb.dtype, np.uint8)
        # (3.7, 3.2) is free, outside the global cost region and above local.
        self.assertEqual(tuple(int(v) for v in rgb[40, 185]), MAP_FREE_COLOR)
        # (0.5, 0.5) is inside the map-frame global cost region -> amber.
        global_pixel = tuple(int(v) for v in rgb[175, 25])
        self.assertGreater(global_pixel[0], global_pixel[2] + 60)
        self.assertGreater(global_pixel[0], 220)
        # (3.5, 2.5) is inside odom-frame local layer shifted +1 m in x.
        local_pixel = tuple(int(v) for v in rgb[75, 175])
        self.assertGreater(local_pixel[0], 220)
        self.assertGreater(local_pixel[0], local_pixel[1] + 90)
        self.assertGreater(local_pixel[0], local_pixel[2] + 70)
        # Raw colours really are the documented palette.
        self.assertEqual(tuple(int(v) for v in GLOBAL_COST_COLOR), (255, 184, 77))
        self.assertEqual(tuple(int(v) for v in LOCAL_COST_COLOR), (255, 77, 109))

    def test_missing_transform_skips_layer_instead_of_guessing(self):
        renderer = SceneRenderer()
        rgb = renderer.render(
            self.map, self.global_layer, self.local_layer, self.view,
            {"map": (0.0, 0.0, 0.0), "odom": None},
        )
        self.assertEqual(tuple(int(v) for v in rgb[75, 175]), MAP_FREE_COLOR)
        # A local-layer update must recomposite from the cached base.
        changed = GridLayer(
            2, 2, 0.5, 2.0, 2.0, 0.0, "odom",
            np.array([[0, 0], [0, 100]], dtype=np.int16),
        )
        changed = replace(changed, seq=99)
        rgb2 = renderer.render(
            self.map, self.global_layer, changed, self.view,
            {"map": (0.0, 0.0, 0.0), "odom": (1.0, 0.0, 0.0)},
        )
        self.assertEqual(tuple(int(v) for v in rgb2[75, 175]), MAP_FREE_COLOR)
        # Cell (1,1) of local layer -> world x 3.5..4.0, y 2.5..3.0.
        self.assertGreater(int(rgb2[65, 185][0]), int(rgb2[65, 185][1]) + 80)

    def test_rgb_to_ppm_header_and_payload(self):
        rgb = np.zeros((3, 2, 3), dtype=np.uint8)
        rgb[1, 0] = (1, 2, 3)
        ppm = rgb_to_ppm(rgb)
        self.assertTrue(ppm.startswith(b"P6\n2 3\n255\n"))
        self.assertEqual(len(ppm), len(b"P6\n2 3\n255\n") + 2 * 3 * 3)
        with self.assertRaises(ValueError):
            rgb_to_ppm(np.zeros((2, 2), dtype=np.uint8))
        with self.assertRaises(ValueError):
            rgb_to_ppm(np.zeros((2, 2, 3), dtype=np.float32))
        self.assertEqual(tuple(BG_COLOR), (8, 12, 18))

    def test_rgb_to_png_is_valid_and_round_trips_pixels(self):
        rgb = np.zeros((3, 2, 3), dtype=np.uint8)
        rgb[1, 0] = (1, 2, 3)
        png = rgb_to_png(rgb)
        self.assertTrue(png.startswith(b"\x89PNG\r\n\x1a\n"))
        pos, chunks = 8, {}
        while pos < len(png):
            length, kind = struct.unpack(">I4s", png[pos:pos + 8])
            payload = png[pos + 8:pos + 8 + length]
            crc = struct.unpack(">I", png[pos + 8 + length:pos + 12 + length])[0]
            self.assertEqual(crc, zlib.crc32(kind + payload) & 0xFFFFFFFF)
            chunks.setdefault(kind, []).append(payload)
            pos += 12 + length
        self.assertEqual(pos, len(png))
        self.assertEqual(chunks[b"IEND"], [b""])
        self.assertEqual(struct.unpack(">II", chunks[b"IHDR"][0][:8]), (2, 3))
        raw = zlib.decompress(b"".join(chunks[b"IDAT"]))
        self.assertEqual(len(raw), 3 * (1 + 2 * 3))
        self.assertTrue(all(raw[row * 7] == 0 for row in range(3)))
        self.assertEqual(raw[8:14], bytes([1, 2, 3, 0, 0, 0]))
        with self.assertRaises(ValueError):
            rgb_to_png(np.zeros((2, 2), dtype=np.uint8))


class StateTests(unittest.TestCase):
    def test_pose_telemetry_and_stamp_dedup(self):
        state = DashboardState()
        state.set_plan([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)], "map", 99.0)
        state.set_action_status(2, 99.0)
        state.set_pose(0.0, 0.0, 0.0, 100.0, stamp_ns=1_000_000_000)
        state.set_pose(0.1, 0.0, 0.1, 100.5, stamp_ns=1_500_000_000)
        snap = state.snapshot()
        self.assertAlmostEqual(snap.pose.x, 0.1)
        self.assertAlmostEqual(snap.pose.speed, 0.35 * 0.2, places=6)
        self.assertAlmostEqual(snap.pose.omega, 0.35 * 0.2, places=6)
        self.assertEqual(len(snap.trail), 2)
        self.assertAlmostEqual(snap.plan.length, 2.0)
        self.assertEqual(snap.plan_count, 1)
        self.assertEqual(snap.action_status, 2)
        # Same TF stamp must not refresh received_mono or fabricate motion.
        state.set_pose(0.0, 0.0, 0.0, 500.0, stamp_ns=1_500_000_000)
        again = state.snapshot()
        self.assertAlmostEqual(again.pose.x, 0.1)
        self.assertAlmostEqual(again.pose.received_mono, 100.5)
        # An older stamp is likewise ignored.
        state.set_pose(9.0, 9.0, 0.0, 501.0, stamp_ns=1_400_000_000)
        self.assertAlmostEqual(state.snapshot().pose.x, 0.1)

    def test_jump_clears_trail_and_pauses_report_zero_speed(self):
        state = DashboardState()
        state.set_pose(0.0, 0.0, 0.0, 0.0, stamp_ns=1_000_000_000)
        state.set_pose(0.1, 0.0, 0.0, 0.5, stamp_ns=1_500_000_000)
        self.assertGreater(state.snapshot().pose.speed, 0.0)
        # 10 m in 1 s is a relocalisation jump, not plausible travel.
        state.set_pose(10.0, 0.0, 0.0, 1.5, stamp_ns=2_500_000_000)
        after_jump = state.snapshot()
        self.assertEqual(after_jump.trail, ((10.0, 0.0),))
        self.assertEqual(after_jump.pose.speed, 0.0)
        self.assertEqual(after_jump.pose.omega, 0.0)
        # A long pause at the same spot keeps the trail but reports no motion.
        state.set_pose(10.001, 0.0, 0.0, 10.0, stamp_ns=11_000_000_000)
        paused = state.snapshot()
        self.assertEqual(paused.pose.speed, 0.0)
        self.assertEqual(len(paused.trail), 1)

    def test_plan_sanitises_nan_and_trail_is_bounded(self):
        state = DashboardState(trail_limit=8)
        state.set_plan(
            [(0.0, 0.0), (1.0, float("nan")), (1.0, 1.0), (float("inf"), 2.0)],
            "map", 1.0,
        )
        snapshot = state.snapshot()
        self.assertEqual(snapshot.plan.points, ((0.0, 0.0), (1.0, 1.0)))
        self.assertAlmostEqual(snapshot.plan.length, math.sqrt(2.0))
        for index in range(60):
            x = index * 0.05
            state.set_pose(x, 0.0, 0.0, index * 0.1, stamp_ns=int(index * 0.1e9) + 1)
        self.assertLessEqual(len(state.snapshot().trail), 8)
        state.clear_trail()
        cleared = state.snapshot()
        self.assertEqual(cleared.trail, ((2.95, 0.0),))
        self.assertIsNotNone(cleared.pose)
        self.assertAlmostEqual(cleared.pose.x, 2.95)
        # 清除只丢历史，不丢当前位姿；下一帧从当前点继续长出新轨迹。
        state.set_pose(3.05, 0.0, 0.0, 6.1, stamp_ns=6_050_000_000)
        self.assertEqual(state.snapshot().trail, ((2.95, 0.0), (3.05, 0.0)))

    def test_telemetry_csv_matches_snapshot(self):
        state = DashboardState()
        state.set_plan([(0.0, 0.0), (1.0, 0.0), (3.0, 4.0)], "map", 99.0)
        state.set_action_status(2, 99.0)
        state.set_pose(1.25, -2.5, math.pi / 2, 100.0, stamp_ns=1_500_000_000)
        snapshot = state.snapshot()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "nested" / "nav.csv"
            writer = TelemetryWriter(path)
            self.assertTrue(writer.write(snapshot))
            self.assertTrue(writer.write(snapshot))
            writer.close()
            with path.open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
                handle.seek(0)
                header = next(csv.reader(handle))
            self.assertEqual(header, CSV_FIELDS)
            self.assertEqual(len(rows), 2)
            row = rows[0]
            self.assertEqual(row["x_m"], "1.2500")
            self.assertEqual(row["y_m"], "-2.5000")
            self.assertEqual(row["yaw_deg"], "90.00")
            self.assertEqual(row["ros_stamp_s"], "1.500000000")
            self.assertEqual(row["goal_x_m"], "3.0000")
            self.assertEqual(row["goal_y_m"], "4.0000")
            self.assertAlmostEqual(float(row["plan_length_m"]), 1.0 + math.hypot(2.0, 4.0), places=4)
            self.assertEqual(row["plan_updates"], "1")
            self.assertEqual(row["nav_status"], "EXECUTING")
            self.assertAlmostEqual(float(row["distance_to_goal_m"]), math.hypot(1.75, 6.5), places=3)
            self.assertIn("T", row["wall_time"])
            # No pose -> no fabricated row.
            empty_writer = TelemetryWriter(Path(tmp) / "empty.csv")
            try:
                self.assertFalse(empty_writer.write(DashboardState().snapshot()))
            finally:
                empty_writer.close()
        # The adapter still never creates a topic publisher or enables the
        # chassis.  Action writes are opt-in behind --allow-goals (tested below).
        ros_source = (TOOLS_DIR / "nav_dashboard_ros.py").read_text(encoding="utf-8")
        self.assertNotIn("create_publisher", ros_source)
        self.assertNotIn("SetBool", ros_source)
        self.assertIn("ActionClient", ros_source)


class RouteModelTests(unittest.TestCase):
    def test_headings_follow_route_and_last_keeps_approach_heading(self):
        poses = route_poses([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])
        self.assertEqual(len(poses), 3)
        self.assertAlmostEqual(poses[0].yaw, 0.0)
        self.assertAlmostEqual(poses[1].yaw, math.pi / 2)
        self.assertAlmostEqual(poses[2].yaw, math.pi / 2)
        # A single point behaves like a normal goal, keeping the robot heading.
        single = route_poses([(1.0, 2.0)], fallback_yaw=-math.pi / 2)
        self.assertEqual(single, (RoutePose(1.0, 2.0, -math.pi / 2),))
        self.assertEqual(route_poses([]), ())

    def test_editor_validates_spacing_finite_values_and_limits(self):
        editor = RouteEditor(min_spacing_m=0.15, max_points=3)
        self.assertEqual(editor.add(0.0, 0.0)[0], True)
        self.assertEqual(editor.add(0.05, 0.0)[0], False)   # too close
        self.assertEqual(editor.add(float("nan"), 1.0)[0], False)
        self.assertEqual(editor.add(1.0, 0.0)[0], True)
        self.assertEqual(editor.add(1.0, 1.0)[0], True)
        self.assertEqual(editor.add(2.0, 2.0)[0], False)   # over limit
        self.assertAlmostEqual(editor.length, 2.0)
        self.assertEqual(len(editor.poses()), 3)
        self.assertTrue(editor.undo())
        self.assertEqual(len(editor.points), 2)
        editor.clear()
        self.assertEqual(editor.points, ())
        self.assertFalse(editor.undo())
        self.assertEqual(MAX_ROUTE_WAYPOINTS, 50)

    def test_action_pose_validation_rejects_bad_values(self):
        ok, clean = validate_route_poses(
            [RoutePose(1.0, 2.0, 4.0), RoutePose(-0.5, 0.25, 0.0)]
        )
        self.assertTrue(ok)
        self.assertEqual(len(clean), 2)
        self.assertAlmostEqual(clean[0].yaw, wrap_angle(4.0))
        for bad in (
            [],
            [RoutePose(float("nan"), 0.0, 0.0)],
            [RoutePose(0.0, float("inf"), 0.0)],
            [object()],
        ):
            self.assertFalse(validate_route_poses(bad)[0])
        too_many = [RoutePose(float(i), 0.0, 0.0) for i in range(51)]
        self.assertFalse(validate_route_poses(too_many)[0])

    def test_mission_book_is_single_flight_and_ignores_stale_callbacks(self):
        book = MissionBook()
        self.assertFalse(book.snapshot().busy)
        mission_id = book.reserve(3, "提交中")
        self.assertIsNotNone(mission_id)
        status = book.snapshot()
        self.assertTrue(status.busy)
        self.assertEqual((status.phase, status.remaining), ("sending", 3))
        # A second reserve cannot overtake the in-flight mission.
        self.assertIsNone(book.reserve(1, "重复"))
        self.assertTrue(book.update(mission_id, "active", "执行中"))
        self.assertEqual(book.snapshot().remaining, 3)
        self.assertFalse(book.update(mission_id + 99, "succeeded", "旧回调"))
        self.assertEqual(book.snapshot().phase, "active")
        self.assertTrue(book.update(mission_id, "succeeded", "完成", remaining=0))
        self.assertFalse(book.snapshot().busy)
        next_id = book.reserve(1, "下一趟")
        self.assertEqual(next_id, mission_id + 1)


class DemoFeedTests(unittest.TestCase):
    def test_demo_produces_complete_moving_scene(self):
        state = DashboardState()
        feed = DemoFeed(state)
        self.assertEqual(feed.mode, "demo")
        feed.start()
        try:
            deadline = time.monotonic() + 5.0
            snapshot = state.snapshot()
            while time.monotonic() < deadline:
                snapshot = state.snapshot()
                if (
                    snapshot.map is not None
                    and snapshot.local_costmap is not None
                    and snapshot.pose is not None
                    and len(snapshot.trail) >= 6
                ):
                    break
                time.sleep(0.05)
            self.assertIsNotNone(snapshot.map)
            self.assertEqual((snapshot.map.width, snapshot.map.height), (140, 100))
            self.assertIsNotNone(snapshot.global_costmap)
            self.assertIsNotNone(snapshot.local_costmap)
            self.assertEqual(snapshot.local_costmap.width, 60)
            self.assertEqual(snapshot.local_costmap.frame_id, "odom")
            self.assertGreaterEqual(len(snapshot.trail), 6)
            self.assertGreater(snapshot.plan.length, 19.0)
            self.assertEqual(snapshot.plan_count, 1)
            self.assertEqual(snapshot.action_status, 2)
            self.assertGreater(snapshot.pose.speed, 0.0)
            self.assertIsNotNone(feed.transform_for("odom"))
            self.assertIsNone(feed.transform_for("nonexistent"))
        finally:
            feed.stop()
        self.assertTrue(feed._thread is None or not feed._thread.is_alive())

    def test_default_demo_is_read_only_until_explicit_opt_in(self):
        read_only = DemoFeed(DashboardState())
        self.assertFalse(read_only.writes_enabled)
        self.assertFalse(read_only.goals_available())
        ok, message = read_only.send_route([RoutePose(1.0, 1.0, 0.0)], "map")
        self.assertFalse(ok)
        self.assertIn("只读", message)
        self.assertFalse(read_only.cancel_route()[0])

    def test_demo_opt_in_send_cancel_and_complete_are_simulated(self):
        state = DashboardState()
        feed = DemoFeed(state, allow_goals=True)
        self.assertTrue(feed.writes_enabled)
        self.assertTrue(feed.goals_available())
        poses = route_poses([(1.2, 1.2), (2.0, 1.2), (2.0, 2.0)])
        ok, message = feed.send_route(poses, "map")
        self.assertTrue(ok, message)
        self.assertIn("DEMO", message)
        active = feed.mission_status()
        self.assertEqual(active.phase, "active")
        self.assertEqual((active.waypoint_count, active.remaining), (3, 3))
        self.assertFalse(feed.send_route(poses, "map")[0])
        self.assertTrue(feed.cancel_route()[0])
        self.assertEqual(feed.mission_status().phase, "canceled")
        self.assertFalse(feed.mission_status().busy)
        # Cancel unlocks a new simulated mission; complete it without waiting 3 s.
        self.assertTrue(feed.send_route(poses[:1], "map")[0])
        feed._demo_deadline = time.monotonic() - 1.0
        feed.start()
        try:
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                result = feed.mission_status()
                if result.phase == "succeeded":
                    break
                time.sleep(0.02)
            self.assertEqual(feed.mission_status().phase, "succeeded")
            self.assertFalse(feed.mission_status().busy)
        finally:
            feed.stop()


class DashboardArgumentTests(unittest.TestCase):
    def test_goal_writes_are_opt_in_by_default(self):
        default = parse_args([])
        self.assertFalse(default.allow_goals)
        self.assertFalse(default.demo)
        self.assertEqual(default.through_action, "/navigate_through_poses")
        enabled = parse_args(["--allow-goals", "--demo"])
        self.assertTrue(enabled.allow_goals)
        self.assertTrue(enabled.demo)
        explicit_ros = parse_args(["--ros", "--allow-goals"])
        self.assertTrue(explicit_ros.ros)
        self.assertTrue(explicit_ros.allow_goals)
        self.assertFalse(explicit_ros.demo)
        through_status = parse_args(
            [
                "--allow-goals",
                "--action-status-topic",
                "/navigate_through_poses/_action/status",
                "--through-action",
                "/navigate_through_poses",
            ]
        )
        self.assertEqual(
            through_status.action_status_topic,
            "/navigate_through_poses/_action/status",
        )
        self.assertEqual(
            through_status.through_action,
            "/navigate_through_poses",
        )
        with self.assertRaises(SystemExit):
            parse_args(["--ros", "--demo"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
