"""Route-aware gimbal scan requests (ROS and serial independent).

The Mid-360 on this robot is carried by the yaw gimbal and is normally biased
to the left.  A right-hand bend in the planned path therefore points into the
unseen side of the robot.  This module looks at the *planned path ahead* in the
robot frame and asks for a right-side look only when the route actually bends
to the right.  Straight and left-bending routes keep the normal forward/left
view.

The output is an offset relative to the chassis, not an absolute gyro angle.
The ROS bridge converts that offset to the gimbal's absolute SP target using
the live SP heading and calibrated yaw-joint feedback.
"""
from dataclasses import dataclass
import math


def wrap_angle(angle):
    """Wrap a finite angle to [-pi, pi)."""
    angle = float(angle)
    if not math.isfinite(angle):
        raise ValueError("angle must be finite")
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.x, self.y, self.yaw)):
            raise ValueError("pose must be finite")


@dataclass(frozen=True)
class ScanDecision:
    scan_right: bool
    target_offset: float
    demand_deg: float
    reason: str


def _polyline_project(points, x, y):
    """Return (nearest distance, arc position, total length) on a polyline."""
    cumulative = 0.0
    best_sq = float("inf")
    best_s = 0.0
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            continue
        length = math.sqrt(length_sq)
        t = ((x - ax) * dx + (y - ay) * dy) / length_sq
        t = min(1.0, max(0.0, t))
        px, py = ax + t * dx, ay + t * dy
        dsq = (x - px) ** 2 + (y - py) ** 2
        if dsq < best_sq:
            best_sq = dsq
            best_s = cumulative + t * length
        cumulative += length
    if best_sq == float("inf"):
        ax, ay = points[0]
        return math.hypot(x - ax, y - ay), 0.0, 0.0
    if len(points) == 2:
        return math.sqrt(best_sq), best_s, cumulative
    return math.sqrt(best_sq), best_s, cumulative


def _point_at(points, target_s):
    """Interpolate a polyline at arc distance target_s from its first point."""
    if target_s <= 0.0:
        return points[0]
    cumulative = 0.0
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        dx, dy = bx - ax, by - ay
        length = math.hypot(dx, dy)
        if length <= 1e-12:
            continue
        if cumulative + length >= target_s:
            t = (target_s - cumulative) / length
            return ax + t * dx, ay + t * dy
        cumulative += length
    return points[-1]


class RouteBlindSpotScheduler:
    """Hysteresis scheduler: look right only when the upcoming route does.

    Parameters are in SI units.  ``right_scan_offset_deg`` is relative to the
    chassis (negative yaw is clockwise / right) and intentionally cannot point
    behind the robot by default.
    """

    def __init__(self, lookahead_min_m=0.35, lookahead_max_m=2.0,
                 enter_right_deg=15.0, exit_right_deg=6.0,
                 right_scan_offset_deg=-75.0, min_hold_s=0.8,
                 release_hold_s=0.4, max_path_deviation_m=1.5):
        values = (lookahead_min_m, lookahead_max_m, enter_right_deg,
                  exit_right_deg, right_scan_offset_deg, min_hold_s,
                  release_hold_s, max_path_deviation_m)
        if not all(math.isfinite(float(v)) for v in values):
            raise ValueError("scheduler parameters must be finite")
        if not (0.05 <= lookahead_min_m < lookahead_max_m <= 8.0):
            raise ValueError("lookahead distances are out of range")
        if not (0.0 <= exit_right_deg < enter_right_deg <= 150.0):
            raise ValueError("right-turn thresholds are out of range")
        if not (-120.0 <= right_scan_offset_deg <= -5.0):
            raise ValueError("right scan offset must be a bounded rightward angle")
        if min_hold_s < 0.0 or release_hold_s < 0.0 or max_path_deviation_m <= 0.0:
            raise ValueError("hold/deadband values are out of range")
        self.lookahead_min_m = float(lookahead_min_m)
        self.lookahead_max_m = float(lookahead_max_m)
        self.enter_right_deg = float(enter_right_deg)
        self.exit_right_deg = float(exit_right_deg)
        self.right_scan_offset = math.radians(right_scan_offset_deg)
        self.min_hold_s = float(min_hold_s)
        self.release_hold_s = float(release_hold_s)
        self.max_path_deviation_m = float(max_path_deviation_m)
        self.reset()

    def reset(self):
        self.active = False
        self.active_since = None
        self.clear_since = None
        self.last_reason = "idle"

    def _inactive(self, reason, demand_deg=0.0):
        self.last_reason = reason
        return ScanDecision(False, 0.0, float(max(0.0, demand_deg)), reason)

    def update(self, path, robot_pose, now_s):
        """Consume the next planned-path sample.

        ``path`` is an ordered iterable of ``(x, y)`` poses in the same frame
        as ``robot_pose``.  ``now_s`` must be a finite monotonic timestamp.
        """
        if not math.isfinite(float(now_s)):
            raise ValueError("now_s must be finite")
        now_s = float(now_s)
        points = [(float(p[0]), float(p[1])) for p in path]
        if len(points) < 2 or not all(math.isfinite(v) for p in points for v in p):
            self.active = False
            self.clear_since = None
            return self._inactive("no-valid-plan")
        deviation, s0, total = _polyline_project(points, robot_pose.x, robot_pose.y)
        remaining = total - s0
        if deviation > self.max_path_deviation_m:
            self.active = False
            self.clear_since = None
            return self._inactive("off-planned-path")
        if remaining < self.lookahead_min_m:
            self.active = False
            self.clear_since = None
            return self._inactive("route-finished")

        end_s = min(total, s0 + self.lookahead_max_m)
        sample_start = s0 + self.lookahead_min_m
        sample_count = max(2, int((end_s - sample_start) / 0.10) + 1)
        bearings = []
        for i in range(sample_count):
            s = sample_start + (end_s - sample_start) * i / (sample_count - 1)
            px, py = _point_at(points, s)
            bearing = math.atan2(py - robot_pose.y, px - robot_pose.x)
            bearings.append(wrap_angle(bearing - robot_pose.yaw))
        # A clockwise (rightward) route appears as negative relative bearing.
        demand_rad = max(0.0, -min(bearings))
        demand_deg = math.degrees(demand_rad)

        if not self.active:
            if demand_deg >= self.enter_right_deg:
                self.active = True
                self.active_since = now_s
                self.clear_since = None
                self.last_reason = "right-side-route"
            else:
                return self._inactive("forward-left-view", demand_deg)
        elif demand_deg <= self.exit_right_deg:
            if self.clear_since is None:
                self.clear_since = now_s
            held_long_enough = now_s - self.active_since >= self.min_hold_s
            clear_long_enough = now_s - self.clear_since >= self.release_hold_s
            if held_long_enough and clear_long_enough:
                self.active = False
                self.active_since = None
                self.clear_since = None
                return self._inactive("right-side-clear", demand_deg)
        else:
            self.clear_since = None

        if self.active:
            self.last_reason = "right-side-route"
            return ScanDecision(True, self.right_scan_offset, demand_deg,
                                "right-side-route")
        return self._inactive("forward-left-view", demand_deg)


def approach_offset(current, target, max_step):
    """Move a bounded relative-angle setpoint by at most max_step radians."""
    values = (float(current), float(target), float(max_step))
    if not all(math.isfinite(v) for v in values) or max_step < 0.0:
        raise ValueError("invalid approach parameters")
    delta = wrap_angle(target - current)
    if abs(delta) <= max_step:
        return float(wrap_angle(target))
    return float(wrap_angle(current + math.copysign(max_step, delta)))
