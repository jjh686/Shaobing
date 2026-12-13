#!/usr/bin/env python3
"""Auto-record ROS 2 bags when RMUL referee enters 5s countdown / match running."""

from datetime import datetime
from pathlib import Path
import signal
import subprocess
import sys

DEFAULT_TOPICS = [
    '/tf',
    '/tf_static',
    '/live/odometry',
    '/live/scan',
    '/diagnostics',
    '/measured_velocity',
    '/decision2027/state',
    '/decision2027/navigation_evidence',
    '/decision2027/intent',
    '/decision2027/navigation_status',
    '/decision2027/vision_mode_request',
    '/decision2027/chassis_mode_request',
]


def decide_recording_action(recording, game_valid, game_progress):
    """Return 'start', 'stop', or 'noop' based on referee game_progress.

    RM2027 0x0001 game_progress: 0=not started, 1=prepare, 2=self-check,
    3=5s countdown, 4=running, 5=settling.
    """
    if not game_valid:
        return 'noop'
    if not recording and game_progress in (3, 4):
        return 'start'
    if recording and game_progress in (0, 5):
        return 'stop'
    return 'noop'


def _create_recorder_node():
    import rclpy  # noqa: F401
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rm2027_decision.msg import DecisionState

    class MatchBagRecorder(Node):
        def __init__(self):
            super().__init__('match_bag_recorder')
            default_dir = str(Path.home() / 'rm_match_bags')
            self.output_dir = Path(
                self.declare_parameter('output_dir', default_dir).value or default_di
            ).expanduser().resolve()
            self.topics = list(self.declare_parameter('topics', DEFAULT_TOPICS).value)
            self.use_sim_time = bool(self.get_parameter('use_sim_time').value)
            self.proc = None
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(DecisionState, 'state', self.on_state, qos)
            self.get_logger().info(f'MatchBagRecorder ready, output_dir={self.output_dir}')

        def on_state(self, msg):
            action = decide_recording_action(self.proc is not None, msg.game_valid, msg.game_progress)
            if action == 'start':
                self.start_recording()
            elif action == 'stop':
                self.stop_recording()

        def start_recording(self):
            if self.proc is not None:
                return
            self.output_dir.mkdir(parents=True, exist_ok=True)
            bag_path = self.output_dir / f'match_{datetime.now().strftime("%Y%m%d_%H%M%S")}'
            cmd = [
                'ros2', 'bag', 'record', '-o', str(bag_path),
                '--include-hidden-topics', '--max-bag-size', str(256 * 1024 * 1024),
            ]
            if self.use_sim_time:
                cmd.append('--use-sim-time')
            cmd.extend(dict.fromkeys(self.topics))
            self.proc = subprocess.Popen(cmd)
            self.get_logger().info(f'Started match bag recording: {bag_path}')

        def stop_recording(self):
            proc, self.proc = self.proc, None
            if proc is None:
                return
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    try:
                        proc.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        proc.kill()
            self.get_logger().info('Stopped match bag recording')

        def destroy_node(self):
            self.stop_recording()
            super().destroy_node()

    return MatchBagRecorder()


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init()
    node = None
    try:
        node = _create_recorder_node()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
