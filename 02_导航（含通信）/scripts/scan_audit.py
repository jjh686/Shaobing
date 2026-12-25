#!/usr/bin/env python3
"""/live/scan 8 秒审计：查 near obstacle / 无有效回波 是哪种情况。

必须先 source 导航环境，确保 rclpy 和 /live/scan 都可用：

    cd "/home/wangjiaming/文档/GitHub/RM_11_13/02_导航（含通信）"
    source scripts/local_env.sh
    python3 scripts/scan_audit.py
    python3 scripts/scan_audit.py --seconds 10 --threshold 0.7

/live/scan 是 sensor-data QoS（Best Effort），所以这里必须用
qos_profile_sensor_data。用默认的可靠订阅会报
"offering incompatible QoS ... RELIABILITY" 并一帧都收不到。
"""

import argparse
import json
import math
import time


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--topic', default='/live/scan')
    parser.add_argument('--seconds', type=float, default=8.0)
    parser.add_argument('--threshold', type=float, default=0.7,
                        help='motion_gate 的 stop_radius，默认 0.7 m')
    args = parser.parse_args()

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
    except ImportError as exc:
        raise SystemExit('导入 ROS 失败：先在导航目录执行 source scripts/local_env.sh\n' + str(exc))

    rclpy.init()
    node = Node('scan_audit')
    stat = {
        'topic': args.topic,
        'seconds': args.seconds,
        'threshold_m': args.threshold,
        'frames': 0,
        'empty_frames': 0,
        'near_frames': 0,
        'min_range_m': None,
        'min_finite_count': None,
        'max_gap_s': None,
        'closest': None,
    }
    last_arrival = [None]
    t0 = time.monotonic()

    def callback(msg):
        now = time.monotonic()
        if last_arrival[0] is not None:
            gap = now - last_arrival[0]
            if stat['max_gap_s'] is None or gap > stat['max_gap_s']:
                stat['max_gap_s'] = round(gap, 4)
        last_arrival[0] = now
        stat['frames'] += 1

        ranges = list(msg.ranges)
        finite = []
        for index, value in enumerate(ranges):
            value = float(value)
            if math.isfinite(value) and value >= msg.range_min:
                finite.append((value, index))
        count = len(finite)
        if stat['min_finite_count'] is None or count < stat['min_finite_count']:
            stat['min_finite_count'] = count
        if count == 0:
            stat['empty_frames'] += 1
            return

        value, index = min(finite)
        if stat['min_range_m'] is None or value < stat['min_range_m']:
            stat['min_range_m'] = round(value, 4)
        if value < args.threshold:
            stat['near_frames'] += 1
            angle = msg.angle_min + index * msg.angle_increment
            angle_deg = math.degrees(angle) % 360.0
            if stat['closest'] is None or value < stat['closest']['range_m']:
                stat['closest'] = {
                    'range_m': round(value, 4),
                    'index': index,
                    'angle_deg': round(angle_deg, 2),
                }

    node.create_subscription(LaserScan, args.topic, callback, qos_profile_sensor_data)
    deadline = time.monotonic() + max(0.5, args.seconds)
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    elapsed = time.monotonic() - t0
    stat['actual_seconds'] = round(elapsed, 2)
    stat['average_hz'] = round(stat['frames'] / max(elapsed, 1e-9), 2)
    node.destroy_node()
    rclpy.shutdown()

    print(json.dumps(stat, ensure_ascii=False, indent=2))
    if stat['frames'] == 0:
        print('\n[x] 没收到任何 %s 消息：确认 launch 在跑、话题名正确、QoS 用的是 '
              'qos_profile_sensor_data。' % args.topic)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
