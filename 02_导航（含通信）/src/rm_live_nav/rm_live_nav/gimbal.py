"""Gimbal joint-state validation and timestamped interpolation (ROS independent)."""
import math
from .geometry import JointHistory


def message_stamp_ns(msg):
    stamp = msg.header.stamp
    if stamp.sec < 0 or stamp.nanosec >= 1_000_000_000 or (stamp.sec == 0 and stamp.nanosec == 0):
        return None
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class JointStateTracker:
    """Accept fresh, uniquely named, finite gimbal samples and the validity flag."""
    def __init__(self, yaw_joint, pitch_joint=None, timeout=0.3, max_hold=0.1, capacity=200):
        if not yaw_joint or (pitch_joint is not None and
                             (not pitch_joint or yaw_joint == pitch_joint)):
            raise ValueError('Gimbal joint names must be nonempty and distinct')
        self.yaw_joint = yaw_joint
        self.pitch_joint = pitch_joint
        self.timeout = float(timeout)
        self.max_hold = float(max_hold)
        if not math.isfinite(self.timeout) or self.timeout <= 0 or \
                not math.isfinite(self.max_hold) or self.max_hold < 0 or self.max_hold > self.timeout:
            raise ValueError('Gimbal timeout/hold must be finite, positive and within timeout')
        self.history = JointHistory(capacity)
        self.valid = False
        self.valid_arrival = float('-inf')
        self.joint_arrival = float('-inf')

    def on_valid(self, msg, now_monotonic):
        self.valid = bool(msg.data)
        self.valid_arrival = now_monotonic

    def on_joint(self, msg, now_clock_ns, now_monotonic):
        stamp = message_stamp_ns(msg)
        if stamp is None:
            return False
        age = (now_clock_ns - stamp) * 1e-9
        if age < -0.05 or age > self.timeout:
            return False
        names = list(msg.name)
        if names.count(self.yaw_joint) != 1:
            return False
        yaw_index = names.index(self.yaw_joint)
        if yaw_index >= len(msg.position):
            return False
        yaw = float(msg.position[yaw_index])
        if self.pitch_joint is None:
            pitch = 0.0
        else:
            if names.count(self.pitch_joint) != 1:
                return False
            pitch_index = names.index(self.pitch_joint)
            if pitch_index >= len(msg.position):
                return False
            pitch = float(msg.position[pitch_index])
            if not math.isfinite(pitch):
                return False
        if not math.isfinite(yaw):
            return False
        if self.history.last_stamp is not None:
            if stamp == self.history.last_stamp:
                return False
            if stamp < self.history.last_stamp:
                self.history.clear()
                self.joint_arrival = float('-inf')
        if not self.history.push(stamp, yaw, pitch):
            return False
        self.joint_arrival = now_monotonic
        return True

    def fresh(self, now_clock_ns, now_monotonic):
        if not self.valid or now_monotonic - self.valid_arrival > self.timeout:
            return False
        if not self.history.samples or now_monotonic - self.joint_arrival > self.timeout:
            return False
        age = (now_clock_ns - self.history.last_stamp) * 1e-9
        return -0.05 <= age <= self.timeout

    def sample_at(self, stamp_ns, now_clock_ns, now_monotonic):
        if not self.fresh(now_clock_ns, now_monotonic):
            return None
        sample = self.history.at(stamp_ns)
        if sample is not None:
            return sample
        # Joint feedback can arrive after the LIO pose with the same wall time.
        # Hold the newest measured angle only for a short, bounded interval.
        last_stamp = self.history.last_stamp
        if last_stamp is not None and stamp_ns > last_stamp and \
                int(stamp_ns) - last_stamp <= int(self.max_hold * 1e9):
            return self.history.latest
        return None
