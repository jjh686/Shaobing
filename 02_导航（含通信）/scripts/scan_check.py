#!/usr/bin/env python3
"""把 /live/scan 按方位扇区汇总，一眼看出雷达哪边"瞎"。

为什么要它：`ros2 topic echo /live/scan` 打印的是从 angle_min=-π（正后方）
开始的 720 个数，前面十几个全是车屁股方向的墙，看不出左右两侧的情况。

用法：
  python3 scripts/scan_check.py              # 持续刷新，拿着箱子绕着车走就能看到
  python3 scripts/scan_check.py --once       # 只打一屏就退出
  python3 scripts/scan_check.py --sector 45  # 每 45° 一个扇区（默认 30°）
  python3 scripts/scan_check.py --topic /live/scan --quiet
"""
import argparse
import math
import sys

INF = float('inf')


def sector_label(deg):
    """0°=正前，90°=左，180°=后，270°=右（REP-103：+Y 朝左）。"""
    names = {
        0: '正前', 30: '左前', 60: '左前偏', 90: '正左', 120: '左后偏',
        150: '左后', 180: '正后', 210: '右后', 240: '右后偏', 270: '正右',
        300: '右前偏', 330: '右前',
    }
    d = int(round(deg)) % 360
    name = names.get(d, '')
    return '%3d° %s' % (d, name)


def summarize(msg, sector_deg, min_hits):
    step = math.radians(sector_deg)
    n_sect = max(1, int(round(2 * math.pi / step)))
    best = [INF] * n_sect
    hits = [0] * n_sect
    tot = [0] * n_sect
    valid = 0
    for i, r in enumerate(msg.ranges):
        a = (msg.angle_min + i * msg.angle_increment) % (2 * math.pi)  # 0=正前,逆时针
        k = int(a / step) % n_sect
        tot[k] += 1
        ok = (r == r) and (r != INF) and (msg.range_min <= r <= msg.range_max)
        if not ok:
            continue
        valid += 1
        hits[k] += 1
        if r < best[k]:
            best[k] = r
    return best, hits, tot, valid


def render(msg, best, hits, tot, valid, min_hits, extra=''):
    step = 360.0 / len(best)
    lines = []
    head = 'frame=%-14s 束=%-4d 有效=%-4d (%.0f%%)  range=[%.2f, %.0f] %s'
    lines.append(head % (msg.header.frame_id, len(msg.ranges), valid,
                         100.0 * valid / max(1, len(msg.ranges)),
                         msg.range_min, msg.range_max, extra))
    lines.append('%-14s %-12s %s' % ('方位', '最近障碍', '有效束'))
    for k in range(len(best)):
        deg = k * step
        if deg >= 359.9:
            break
        b = best[k]
        rng = '—' if b == INF else '%.2f m' % b
        mark = '' if hits[k] >= min_hits else '   ← 看不出东西'
        lines.append('%-14s %-12s %3d/%-3d%s' % (
            sector_label(deg), rng, hits[k], tot[k], mark))
    front = best[0] if best else INF
    left = best[int(round(len(best) * 0.25))] if best else INF
    right = best[int(round(len(best) * 0.75)) % len(best)] if best else INF

    def f(x):
        return '—' if x == INF else '%.2f' % x

    lines.append('')
    lines.append('  正前 %s m    正左 %s m    正右 %s m'
                 % (f(front), f(left), f(right)))
    return '\n'.join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--topic', default='/live/scan')
    ap.add_argument('--sector', type=float, default=30.0, help='扇区角度(默认 30°)')
    ap.add_argument('--min-hits', type=int, default=3,
                    help='一个扇区至少几束才算"看得见"(默认 3)')
    ap.add_argument('--once', action='store_true', help='打一屏就退出')
    ap.add_argument('--hz', type=float, default=2.0, help='刷新频率(默认 2)')
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = Node('scan_check')
    state = {'msg': None, 'n': 0}
    node.create_subscription(LaserScan, args.topic,
                             lambda m: (state.__setitem__('msg', m),
                                        state.__setitem__('n', state['n'] + 1)),
                             10)
    period = 1.0 / max(0.2, args.hz)
    import time
    t_end = time.time() + (3.0 if args.once else 1e9)
    last = 0.0
    try:
        while rclpy.spin_once(node, timeout_sec=0.1) is None:
            if state['msg'] is None:
                if time.time() > t_end:
                    print('[x] 3 秒内没收到 %s，先确认建图/导航起来了' % args.topic)
                    return 1
                continue
            now = time.time()
            if now - last < period:
                continue
            last = now
            m = state['msg']
            best, hits, tot, valid = summarize(m, args.sector, args.min_hits)
            text = render(m, best, hits, tot, valid, args.min_hits,
                          extra='帧#%d' % state['n'])
            if not args.once:
                sys.stdout.write('\033[H\033[J')
            print(text)
            if args.once:
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
