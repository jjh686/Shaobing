import math
import struct
import unittest

from rm_live_nav.gimbal_sp import (SP_COMMAND_MODE_CONTROL, SP_COMMAND_SIZE,
                                    SP_STATUS_SIZE, SpStatusParser,
                                    pack_command, pack_release, sp_crc,
                                    target_world_yaw)
from rm_live_nav.scan_scheduler import (Pose2D, RouteBlindSpotScheduler,
                                        approach_offset, wrap_angle)


class ScanSchedulerTest(unittest.TestCase):
    def test_straight_route_keeps_default_view(self):
        scheduler = RouteBlindSpotScheduler()
        decision = scheduler.update([(0.0, 0.0), (4.0, 0.0)], Pose2D(0, 0, 0), 0.0)
        self.assertFalse(decision.scan_right)
        self.assertEqual(decision.target_offset, 0.0)

    def test_right_bend_requests_bounded_right_scan(self):
        scheduler = RouteBlindSpotScheduler()
        path = [(0.0, 0.0), (1.0, 0.0), (1.8, -0.6), (2.4, -1.4)]
        decision = scheduler.update(path, Pose2D(0, 0, 0), 0.0)
        self.assertTrue(decision.scan_right)
        self.assertAlmostEqual(decision.target_offset, math.radians(-75.0))
        self.assertGreater(decision.demand_deg, 15.0)

    def test_left_bend_keeps_default_view(self):
        scheduler = RouteBlindSpotScheduler()
        path = [(0.0, 0.0), (1.0, 0.0), (1.8, 0.6), (2.4, 1.4)]
        decision = scheduler.update(path, Pose2D(0, 0, 0), 0.0)
        self.assertFalse(decision.scan_right)

    def test_right_bend_detected_with_wrapped_heading(self):
        scheduler = RouteBlindSpotScheduler()
        yaw = math.radians(170.0)
        path = [(0.4 * math.cos(math.radians(165.0)),
                 0.4 * math.sin(math.radians(165.0))),
                (1.5 * math.cos(math.radians(140.0)),
                 1.5 * math.sin(math.radians(140.0)))]
        decision = scheduler.update(path, Pose2D(0, 0, yaw), 0.0)
        self.assertTrue(decision.scan_right)

    def test_hysteresis_hold_and_release(self):
        scheduler = RouteBlindSpotScheduler(enter_right_deg=15.0,
                                            exit_right_deg=6.0,
                                            min_hold_s=0.8,
                                            release_hold_s=0.4)
        turn = [(0.0, 0.0), (1.0, 0.0), (1.8, -0.6), (2.4, -1.4)]
        straight = [(0.0, 0.0), (3.0, 0.0)]
        self.assertTrue(scheduler.update(turn, Pose2D(0, 0, 0), 0.10).scan_right)
        self.assertTrue(scheduler.update(straight, Pose2D(0, 0, 0), 0.30).scan_right)
        # Cleared for 0.45s, but minimum right-scan hold (0.8s) not met yet.
        self.assertTrue(scheduler.update(straight, Pose2D(0, 0, 0), 0.75).scan_right)
        self.assertTrue(scheduler.update(straight, Pose2D(0, 0, 0), 0.89).scan_right)
        self.assertFalse(scheduler.update(straight, Pose2D(0, 0, 0), 0.91).scan_right)

    def test_finished_or_off_path_route_never_scans(self):
        scheduler = RouteBlindSpotScheduler()
        self.assertFalse(scheduler.update([(0.0, 0.0), (0.20, 0.0)],
                                          Pose2D(0, 0, 0), 0.0).scan_right)
        self.assertFalse(scheduler.update([(2.0, 5.0), (4.0, 5.0)],
                                          Pose2D(0, 0, 0), 0.1).scan_right)
        self.assertFalse(scheduler.update([], Pose2D(0, 0, 0), 0.2).scan_right)

    def test_relative_offset_is_rate_limited_and_wraps(self):
        current = 0.0
        step = math.radians(3.75)
        for _ in range(30):
            current = approach_offset(current, math.radians(-75.0), step)
        self.assertAlmostEqual(current, math.radians(-75.0), places=8)
        self.assertAlmostEqual(wrap_angle(math.pi), -math.pi, places=8)


def _status_frame(yaw=0.5, pitch=0.1, bullet_count=7):
    body = struct.pack("<2sB9fH", b"SP", 1,
                       1.0, 0.0, 0.0, 0.0,
                       yaw, 0.01, pitch, 0.02, 15.0, bullet_count)
    return body + struct.pack("<H", sp_crc(body))


class GimbalProtocolTest(unittest.TestCase):
    def test_command_pack_crc_and_release(self):
        frame = pack_command(0.25, 0.10, mode=SP_COMMAND_MODE_CONTROL,
                             yaw_vel=0.11, yaw_acc=0.12,
                             pitch_vel=0.13, pitch_acc=0.14)
        self.assertEqual(len(frame), SP_COMMAND_SIZE)
        self.assertEqual(frame[:2], b"SP")
        self.assertEqual(frame[2], 1)
        # SP_Command (firmware struct) is yaw, yaw_vel, yaw_acc,
        # pitch, pitch_vel, pitch_acc -- not yaw/pitch followed by velocities.
        fields = struct.unpack("<2sB6f", frame[:-2])
        self.assertEqual(fields[1], 1)
        for actual, expected in zip(fields[2:],
                                    (0.25, 0.11, 0.12, 0.10, 0.13, 0.14)):
            self.assertAlmostEqual(actual, expected, places=6)
        self.assertEqual(struct.unpack("<H", frame[-2:])[0], sp_crc(frame[:-2]))
        release = pack_release()
        self.assertEqual(len(release), SP_COMMAND_SIZE)
        self.assertEqual(release[2], 0)
        self.assertEqual(struct.unpack("<H", release[-2:])[0], sp_crc(release[:-2]))
        with self.assertRaises(ValueError):
            pack_command(float("nan"), 0.0)

    def test_status_parser_handles_noise_fragmentation_and_bad_crc(self):
        parser = SpStatusParser()
        frame = _status_frame()
        self.assertEqual(len(frame), SP_STATUS_SIZE)
        self.assertEqual(parser.feed(b"junk" + frame[:11]), [])
        parsed = parser.feed(frame[11:] + b"xx")
        self.assertEqual(len(parsed), 1)
        status = parsed[0]
        self.assertEqual(status.mode, 1)
        self.assertEqual(status.q, (1.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(status.yaw, 0.5, places=6)
        self.assertAlmostEqual(status.pitch, 0.1, places=6)
        self.assertAlmostEqual(status.bullet_speed, 15.0, places=6)
        self.assertEqual(status.bullet_count, 7)
        bad = bytearray(_status_frame(yaw=0.3))
        bad[-1] ^= 0xFF
        recovered = parser.feed(bytes(bad) + _status_frame(yaw=0.4))
        self.assertEqual(len(recovered), 1)
        self.assertAlmostEqual(recovered[0].yaw, 0.4, places=6)

    def test_world_target_preserves_relative_gimbal_offset(self):
        # Same chassis heading represented by SP yaw minus joint feedback.
        target = target_world_yaw(status_yaw=0.5, joint_yaw=-0.123,
                                  relative_offset=math.radians(-75.0))
        self.assertAlmostEqual(target, 0.5 + 0.123 - math.radians(75.0), places=8)
        # If the chassis turns +10 degrees while the stabilized gimbal stays
        # at the same world heading, joint feedback drops by 10 degrees and
        # the new world target moves by +10 degrees (the relative offset holds).
        turned = target_world_yaw(0.5, -0.123 - math.radians(10.0),
                                  math.radians(-75.0))
        self.assertAlmostEqual(turned - target,
                               math.radians(10.0), places=8)
        self.assertAlmostEqual(
            wrap_angle(target - 0.5 + (-0.123)), math.radians(-75.0), places=8)
        with self.assertRaises(ValueError):
            target_world_yaw(float("inf"), 0.0, 0.0)


if __name__ == "__main__":
    unittest.main()
