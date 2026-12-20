#!/usr/bin/env python3
"""雷达安装姿态自标定（不需要任何工装，上板跑一条命令）。

两步：
  1) 地面拟合 -> roll / pitch     （雷达静止，拟合脚下地面）
  2) 直线行驶 -> yaw              （遥控直行 1.2 m，用车轮前进方向定车头）

原理
----
地面法向 n（雷达系，指向天上）满足 R · n = [0,0,1]，R 是 base_from_lidar。
代入 R = Rz(yaw)·Ry(pitch)·Rx(roll)（和 rm_live_nav/geometry.py 一致）：
  地面只约束 roll/pitch，yaw 是绕重力轴的转动，地面看不见 -> 必须靠运动。
直行时，底盘速度方向就是车身 +X。把里程计速度转回雷达系：
  u = R_world_lidar(t)^T · v_world  ==  R^T · [1,0,0]   （与里程计初始化朝向无关）
把 R = Rz(yaw)·Ry(pitch)·Rx(roll) 代进去，w = Ry(pitch)Rx(roll)·u 应该落在水平面：
  yaw = atan2(-w_y, w_x)，而 w_z ≈ 0 正好当自检（查 roll/pitch/直行有没有走歪）。

用法
----
  # 先起建图（雷达 + point_lio + lio_frames 都在跑）
  bash scripts/run_mapping.sh
  # 另开一个终端
  python3 scripts/calibrate_mounting.py                # 交互式两步，最后问要不要写盘
  python3 scripts/calibrate_mounting.py --write        # 测完直接写 live_mounting.yaml
  python3 scripts/calibrate_mounting.py --ground       # 只测 roll/pitch（不用开车）
  python3 scripts/calibrate_mounting.py --yaw          # 只测 yaw（用 yaml 里已有的 pitch）
  python3 scripts/calibrate_mounting.py --selftest     # 不连 ROS，用合成点云验证算法
"""
import argparse
import math
import os
import shutil
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
YAML = ROOT / 'local' / 'live_mounting.yaml'
DEG = 180.0 / math.pi


# ----------------------------------------------------------------------------
# 纯数学部分（不依赖 ROS，可用 --selftest 验证）
# ----------------------------------------------------------------------------
def rpy_matrix(r, p, y):
    """Rz(y)·Ry(p)·Rx(r)，和 geometry.py 的 rpy_matrix 逐元素一致。"""
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def quat_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def normal_to_rp(n):
    """地面法向（雷达系，朝上）-> (roll, pitch)。yaw 未知，地面定不出来。"""
    n = np.asarray(n, dtype=float)
    n = n / np.linalg.norm(n)
    roll = math.atan2(n[1], n[2])
    pitch = math.atan2(-n[0], math.hypot(n[1], n[2]))
    return roll, pitch


def fit_plane(pts, height, rng, iters=1200, verbose=False):
    """RANSAC 找地面。返回 (n, d, inlier_ratio, rms)，平面方程 n·x + d = 0，
    n 指向传感器一侧（也就是朝上），d ≈ 传感器离地高度。"""
    pts = np.asarray(pts, dtype=np.float32)
    if len(pts) < 200:
        return None
    r = np.linalg.norm(pts[:, :2], axis=1)
    m = np.isfinite(pts).all(axis=1) & (r > 0.35) & (r < 6.0)
    p = pts[m]
    if len(p) < 200:
        return None
    if len(p) > 20000:
        p = p[rng.choice(len(p), 20000, replace=False)]

    best = None
    cands = []
    for _ in range(iters):
        i = rng.choice(len(p), 3, replace=False)
        a, b, c = p[i]
        n = np.cross(b - a, c - a)
        ln = np.linalg.norm(n)
        if ln < 1e-9:
            continue
        n = n / ln
        d = -float(n.dot(a))
        if d < 0:                      # 让法向指向原点（传感器）一侧
            n, d = -n, -d
        # 地面必须在脚底下：高度要接近先验，且法向偏上（45°下俯时 n_z ≈ cos45 ≈ 0.7）
        if not (height - 0.20 < d < height + 0.20):
            continue
        if n[2] < 0.30:
            continue
        cnt = int((np.abs(p.dot(n) + d) < 0.03).sum())
        if cnt >= 200:
            cands.append((cnt, n, d))
        if best is None or cnt > best[0]:
            best = (cnt, n, d)
    if verbose:
        cands.sort(key=lambda c: -c[0])
        print('  [调试] 候选平面 top%d：' % min(5, len(cands)))
        for cnt, nn, dd in cands[:min(5, len(cands))]:
            rr, pp = normal_to_rp(nn)
            print('    cnt=%6d  n=(%+.3f,%+.3f,%+.3f) d=%+.3f  -> roll %+6.1f  pitch %+6.1f'
                  % (cnt, nn[0], nn[1], nn[2], dd, rr * DEG, pp * DEG))
    if best is None or best[0] < 200:
        return None

    # 用内点做一次最小二乘精修
    _, n, d = best
    inl = p[np.abs(p.dot(n) + d) < 0.03]
    c0 = inl.mean(axis=0)
    u, s, vt = np.linalg.svd(inl - c0, full_matrices=False)
    n = vt[2]
    d = -float(n.dot(c0))
    if d < 0:
        n, d = -n, -d
    res = np.abs(inl.dot(n) + d)
    return n, d, len(inl) / max(len(p), 1), float(np.sqrt((res ** 2).mean()))


def yaw_from_motion(u, roll, pitch):
    """运动方向（雷达系）-> yaw。

    u = R^T·[1,0,0] 是"车身 +X 在雷达系下的指向"。R = Rz(yaw)·Rz0（Rz0 = Ry(p)Rx(r)）
    所以 u = Rz0^T·Rz(-yaw)·[1,0,0] = Rz0^T·[cos yaw, -sin yaw, 0]。
    反解：w = Rz0·u 应该落在水平面上，yaw = atan2(-w_y, w_x)。
    w_z 就是一致性检查的量，理想为 0。
    """
    u = np.asarray(u, dtype=float)
    u = u / np.linalg.norm(u)
    w = rpy_matrix(roll, pitch, 0.0).dot(u)
    return math.atan2(-w[1], w[0]), w


# ----------------------------------------------------------------------------
# YAML 写回（保留注释，只改两行）
# ----------------------------------------------------------------------------
def rejects_dynamic_config(path):
    if not path.is_file():
        return False
    for line in path.read_text(encoding='utf-8').splitlines():
        key, _, rest = line.partition(':')
        if key.strip() == 'fixed_gimbal':
            value = rest.split('#', 1)[0].strip().lower()
            if value in ('false', 'no', 'off', '0'):
                print('[x] %s 当前是 fixed_gimbal: false（雷达随云台转动）。\n'
                      '    这个脚本只测固定安装 T_base_lidar 的静态 roll/pitch/yaw；\n'
                      '    云台转动时需要另外实测 gimbal 下的外参：本车只随 yaw 时测\n'
                      '    yaw_pivot_m / lidar_translation_m / lidar_rotation_rpy_rad，\n'
                      '    若随 yaw+pitch 还需 pitch_pivot_m，拒绝把静态结果写进动态配置。'
                      % path, file=sys.stderr)
                return True
    return False


def patch_yaml(path, roll, pitch, yaw):
    if not path.is_file():
        raise SystemExit('[x] 找不到 %s' % path)
    if rejects_dynamic_config(path):
        raise SystemExit(2)
    bak = path.with_name(path.name + '.bak')
    shutil.copy2(path, bak)
    out, hit_r, hit_c = [], False, False
    for line in path.read_text(encoding='utf-8').splitlines():
        key = line.split(':', 1)[0].strip()
        if key == 'rotation_rpy_rad':
            line = ('rotation_rpy_rad: [%.6f, %.6f, %.6f]  '
                    '# T_base_lidar; Rz(yaw) Ry(pitch) Rx(roll)' % (roll, pitch, yaw))
            hit_r = True
        elif key == 'configured':
            line = 'configured: true  # auto-calibrated by calibrate_mounting.py'
            hit_c = True
        out.append(line)
    if not hit_r:
        raise SystemExit('[x] yaml 里没有 rotation_rpy_rad 这一行，先确认文件对不对')
    if not hit_c:
        out.insert(0, 'configured: true')
    path.write_text('\n'.join(out) + '\n', encoding='utf-8')
    return bak


def ground_cache_path(path):
    return path.parent / '.mounting_ground.json'


def save_ground_cache(path, roll, pitch, note=''):
    """把地面拟合结果存下来，这样 --ground 和 --yaw 可以分两次跑。"""
    import json
    data = {'roll': roll, 'pitch': pitch, 'note': note,
            'when': time.strftime('%Y-%m-%d %H:%M:%S')}
    try:
        ground_cache_path(path).write_text(
            json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
    except OSError as exc:
        print('  [!] 缓存地面结果失败：%s' % exc)


def load_ground_cache(path):
    import json
    try:
        data = json.loads(ground_cache_path(path).read_text(encoding='utf-8'))
        return float(data['roll']), float(data['pitch']), str(data.get('when', ''))
    except (OSError, ValueError, KeyError, TypeError):
        return None


def read_yaml_rpy(path):
    """读出现有的 rotation_rpy_rad（可能是 null）。"""
    for line in path.read_text(encoding='utf-8').splitlines():
        key, _, rest = line.partition(':')
        if key.strip() != 'rotation_rpy_rad':
            continue
        body = rest.split('#', 1)[0].strip().strip('[]')
        vals = [v.strip() for v in body.split(',')]
        if len(vals) != 3 or any(v == 'null' for v in vals):
            return None
        try:
            return [float(v) for v in vals]
        except ValueError:
            return None
    return None


# ----------------------------------------------------------------------------
# ROS 部分
# ----------------------------------------------------------------------------
def cloud_xyz(msg):
    """PointCloud2 -> (N,3) float32；字段不是 float32 就返回 None。"""
    fields = {f.name: f for f in msg.fields}
    if not all(k in fields for k in 'xyz'):
        return None
    if any(fields[k].datatype != 7 for k in 'xyz'):   # 7 == FLOAT32
        return None
    n, step = msg.width * msg.height, msg.point_step
    if n <= 0 or step <= 0:
        return None
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8, count=n * step)
    buf = buf.reshape(n, step)
    out = np.empty((n, 3), dtype=np.float32)
    for i, k in enumerate('xyz'):
        off = fields[k].offset
        out[:, i] = buf[:, off:off + 4].copy().view(np.float32).ravel()
    return out[np.isfinite(out).all(axis=1)]


def custom_xyz(msg):
    """livox CustomMsg -> (N,3)。"""
    pts = getattr(msg, 'points', None)
    if not pts:
        return None
    arr = np.fromiter((c for p in pts for c in (p.x, p.y, p.z)),
                      dtype=np.float32, count=len(pts) * 3)
    return arr.reshape(-1, 3)


def detect_type(node, topic):
    import rclpy
    for _ in range(40):
        rclpy.spin_once(node, timeout_sec=0.1)
        for name, types in node.get_topic_names_and_types():
            if name == topic:
                return types
    return []


ODOM_CANDIDATES = ('/aft_mapped_to_init', '/live/odometry', '/Odometry',
                   '/odom', '/lio/odom', '/state_estimation')


def _msg_class(type_name):
    try:
        if type_name == 'sensor_msgs/msg/PointCloud2':
            from sensor_msgs.msg import PointCloud2
            return PointCloud2
        if type_name == 'sensor_msgs/msg/Imu':
            from sensor_msgs.msg import Imu
            return Imu
        if type_name == 'nav_msgs/msg/Odometry':
            from nav_msgs.msg import Odometry
            return Odometry
        if type_name == 'livox_ros_driver2/msg/CustomMsg':
            from livox_ros_driver2.msg import CustomMsg
            return CustomMsg
    except ImportError:
        # 话题在、但这个终端的 PYTHONPATH 里没有该消息包：
        # 没 source 工作空间，或者 livox_ros_driver2 根本没编译。
        return None
    return None


def count_msgs(node, topic, seconds=1.5):
    """数一秒半内某话题的消息条数；话题不存在返回 None。"""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data

    types = detect_type(node, topic)
    if not types:
        return None
    cls = None
    for t in types:
        cls = _msg_class(t)
        if cls is not None:
            break
    if cls is None:
        return -1
    counter = {'n': 0}
    sub = node.create_subscription(
        cls, topic, lambda m: counter.__setitem__('n', counter['n'] + 1),
        qos_profile_sensor_data)
    t0 = time_now()
    while time_now() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_subscription(sub)
    return counter['n']


def diagnose(node):
    """没收到数据时把现场打出来：节点、相关话题、雷达帧率。"""
    import rclpy

    rclpy.spin_once(node, timeout_sec=0.2)
    nodes = sorted(node.get_node_names())
    topics = sorted(node.get_topic_names_and_types())
    print('')
    print('  诊断：')
    print('    节点 %d 个：%s' % (len(nodes), ', '.join(nodes) if nodes else '(一个都没看到)'))
    hit = [(n, t) for n, t in topics
           if any(k in n.lower() for k in ('lio', 'aft', 'odom', 'livox', 'imu'))]
    print('    相关话题 %d 个：' % len(hit))
    for n, t in hit:
        print('      %-46s %s' % (n, ','.join(t)))
    for t in ('/livox/imu', '/livox/lidar/pointcloud', '/livox/lidar'):
        c = count_msgs(node, t)
        if c is None:
            print('    %-24s 话题不存在' % t)
        elif c < 0:
            print('    %-24s 话题在，但这个终端里缺 %s 的 Python 组件'
                  % (t, 'livox_ros_driver2'))
        else:
            print('    %-24s 1.5 秒收到 %d 条' % (t, c))
    print('')


def collect_cloud(node, topic, seconds):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data

    types = detect_type(node, topic)
    if not types:
        raise SystemExit('[x] 找不到话题 %s\n    先确认建图已经起来了（bash scripts/run_mapping.sh），'
                         '\n    再看 ros2 topic list 里有没有它。' % topic)
    if 'sensor_msgs/msg/PointCloud2' in types:
        from sensor_msgs.msg import PointCloud2 as Msg
        parse = cloud_xyz
    elif 'livox_ros_driver2/msg/CustomMsg' in types:
        try:
            from livox_ros_driver2.msg import CustomMsg as Msg
        except ImportError:
            raise SystemExit(
                '[x] %s 是 CustomMsg 类型，但这个终端里没有 livox_ros_driver2 的 Python 包。\n'
                '    本仓库的编译产物不在 install/ 下，要先 source 它的环境脚本：\n'
                '      cd <仓库>/02_导航（含通信）\n'
                '      source scripts/local_env.sh\n'
                '    那个脚本会把 ~/.cache/rm_sentry_nav/install 和 livox 驱动加进来。' % topic)
        parse = custom_xyz
    else:
        raise SystemExit('[x] %s 的类型是 %s，不支持' % (topic, types))

    frames = []
    sub = node.create_subscription(Msg, topic, lambda m: frames.append(parse(m)), qos_profile_sensor_data)
    t0 = time_now()
    while time_now() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    good = [f for f in frames if f is not None and len(f)]
    if not good:
        raise SystemExit('[x] %d 秒内没收到有效点云' % seconds)
    return np.vstack(good), len(good)


def collect_motion(node, topics, distance, timeout, verbose=False):
    """记录里程计，直到位移达到 distance。给多个话题时用先出数据的那个。"""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry

    if isinstance(topics, str):
        topics = [topics]
    buffers = {t: [] for t in topics}
    subs = [node.create_subscription(
        Odometry, t, (lambda m, t=t: buffers[t].append(m)), qos_profile_sensor_data)
        for t in topics]
    t0 = time_now()
    p0 = None
    used = None
    ann = False
    while time_now() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
        if used is None:
            for t in topics:
                if buffers[t]:
                    used = t
                    print('  里程计话题：%s' % used)
                    break
            if used is None:
                if not ann and time_now() - t0 > 3.0:
                    ann = True
                    print('  等里程计中（这些都在试：%s）...' % ', '.join(topics))
                continue
        samples = buffers[used]
        q = samples[-1].pose.pose
        p = np.array([q.position.x, q.position.y, q.position.z])
        if p0 is None:
            p0 = p
            continue
        d = float(np.linalg.norm(p - p0))
        if verbose and len(samples) % 40 == 0:
            print('    ... 已移动 %.2f m' % d)
        if d >= distance:
            break
    for s in subs:
        node.destroy_subscription(s)
    if used is None:
        diagnose(node)
        raise SystemExit(
            '[x] 没收到里程计（试过 %s）\n'
            '    建图/里程计没在发位置。按顺序查：\n'
            '      1) 另开终端把建图拉起来：bash scripts/run_mapping.sh\n'
            '      2) point_lio 活着没有：ros2 node list | grep -i lio\n'
            '      3) 雷达有没有数据：ros2 topic hz /livox/lidar/pointcloud\n'
            '      4) 话题名不一样就手动指定：--odom-topic /你的话题'
            % ', '.join(topics))
    return buffers[used]


def collect_accel(node, topic, seconds, min_samples=30):
    """静止时读雷达自带 IMU 的加速度 -> 重力方向（雷达系），与地面拟合互相印证。

    加速度计静止时测到的是"向上的比力"，所以均值归一化之后就是地面法向 n。
    这个方法不依赖地面、不依赖高度先验，5 秒就能出结果，是判断 roll/pitch 最硬的一手。
    """
    import rclpy
    from sensor_msgs.msg import Imu
    samples = []

    def cb(msg):
        a = msg.linear_acceleration
        samples.append((a.x, a.y, a.z))

    sub = node.create_subscription(Imu, topic, cb, 100)
    end = time.monotonic() + seconds
    while time.monotonic() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_subscription(sub)
    if len(samples) < min_samples:
        return None, len(samples)
    return np.asarray(samples, dtype=float), len(samples)


def motion_direction(samples):
    """Σ R(q_i)^T Δp_i，按行进距离加权。返回 (u, 路径长度, 直线度)。"""
    u = np.zeros(3)
    path = 0.0
    prev = None
    for msg in samples:
        q = msg.pose.pose
        p = np.array([q.position.x, q.position.y, q.position.z])
        o = q.orientation
        if prev is not None:
            dp = p - prev[0]
            step = float(np.linalg.norm(dp))
            if step > 1e-4:
                u += quat_matrix(o.x, o.y, o.z, o.w).T.dot(dp)
                path += step
        prev = (p, msg)
    first = samples[0].pose.pose.position
    last = samples[-1].pose.pose.position
    net = math.dist((first.x, first.y, first.z), (last.x, last.y, last.z))
    return u, path, (path / net if net > 1e-6 else 0.0), net


def time_now():
    import time
    return time.time()


# ----------------------------------------------------------------------------
# 自检：不连 ROS，用合成地面 + 合成直行验证算法
# ----------------------------------------------------------------------------
def selftest():
    rng = np.random.default_rng(0)
    roll, pitch, yaw = 0.052, 0.7854, 0.26          # 3°, 45°, 15°
    R = rpy_matrix(roll, pitch, yaw)
    print('真值  roll=%.3f pitch=%.3f yaw=%.3f deg'
          % (roll * DEG, pitch * DEG, yaw * DEG))

    # 地面在雷达系下的点：基座系 z=0，t = [0.044, 0.04425, 0.39336]
    t = np.array([0.044, 0.04425, 0.39336])
    g = rng.uniform(-3.0, 3.0, size=(40000, 2))
    g = g[np.linalg.norm(g, axis=1) < 3.0]
    pb = np.column_stack([g, np.zeros(len(g))])
    pl = (pb - t).dot(R)                             # base -> lidar: R^T (p - t)
    pl += rng.normal(0, 0.005, pl.shape).astype(np.float32)
    # 再加一堵墙和一堆杂物，考 RANSAC
    wall = np.column_stack([rng.uniform(-2, 2, 4000), np.full(4000, 1.8), rng.uniform(0, 1.5, 4000)])
    pl = np.vstack([pl, (wall - t).dot(R)]).astype(np.float32)

    fit = fit_plane(pl, 0.39336, rng)
    if fit is None:
        print('[x] 地面拟合失败'); return 1
    n, d, ratio, rms = fit
    r2, p2 = normal_to_rp(n)
    print('拟合  高度 d=%.4f m (真值 %.4f)  内点比 %.2f  rms %.1f mm'
          % (d, 0.39336, ratio, rms * 1000))
    print('拟合  roll=%.3f pitch=%.3f deg  (误差 %.3f / %.3f)'
          % (r2 * DEG, p2 * DEG, abs(r2 - roll) * DEG, abs(p2 - pitch) * DEG))

    # 合成直行：世界系朝向随便取，车沿车身 +X 走 1.2 m
    R_wb = rpy_matrix(0.9, -1.1, 2.3)              # world_from_base，随便取
    R_wl = R_wb.dot(R)                             # world_from_lidar
    dp_world = R_wb.dot(np.array([0.01, 0.0, 0.0]))  # 车身 +X -> 世界
    u = np.zeros(3)
    for _ in range(120):
        u += R_wl.T.dot(dp_world)
    y2, w2 = yaw_from_motion(u, r2, p2)
    print('拟合  yaw=%.3f deg  (误差 %.3f)  w_z 残差 %.4f'
          % (y2 * DEG, abs(y2 - yaw) * DEG, w2[2]))
    ok = abs(r2 - roll) < 0.01 and abs(p2 - pitch) < 0.01 and abs(y2 - yaw) < 0.01
    print('自检 ' + ('通过' if ok else '失败'))
    return 0 if ok else 1


# ----------------------------------------------------------------------------
# 主流程
# ----------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description='雷达安装姿态自标定', add_help=True)
    ap.add_argument('--cloud-topic', default='/livox/lidar/pointcloud',
                    help='雷达点云(默认 /livox/lidar/pointcloud)')
    ap.add_argument('--odom-topic', default='auto',
                    help='里程计话题；auto = 自动试 %s' % ', '.join(ODOM_CANDIDATES))
    ap.add_argument('--mounting', default=str(YAML), help='外参 yaml 路径')
    ap.add_argument('--seconds', type=float, default=3.0, help='采点云秒数(默认 3)')
    ap.add_argument('--distance', type=float, default=1.2, help='直行距离 m(默认 1.2)')
    ap.add_argument('--timeout', type=float, default=25.0, help='直行最长等待秒数')
    ap.add_argument('--ground', action='store_true', help='只测 roll/pitch（地面拟合）')
    ap.add_argument('--accel', action='store_true',
                    help='只测 roll/pitch（读 IMU 加速度，不依赖地面，最快）')
    ap.add_argument('--yaw', action='store_true', help='只测 yaw(用 yaml 里已有 pitch)')
    ap.add_argument('--imu-topic', default='/livox/imu',
                    help='雷达 IMU(默认 /livox/imu)')
    ap.add_argument('--write', action='store_true', help='测完直接写回 yaml')
    ap.add_argument('--selftest', action='store_true', help='不连 ROS，验证算法')
    ap.add_argument('--diag', action='store_true',
                    help='不测，只打印现场：节点/话题/雷达帧率（排查"没收到里程计"）')
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    if not os.environ.get('ROS_DISTRO') and not os.environ.get('AMENT_PREFIX_PATH'):
        print('[!] 这个终端没有 ROS / 工作空间环境（ROS_DISTRO 和 AMENT_PREFIX_PATH 都是空的）。')
        print('    先执行这两行再重跑本脚本：')
        print('      cd <仓库>/02_导航（含通信）')
        print('      source scripts/local_env.sh')
        print('')

    if args.diag:
        import rclpy
        from rclpy.node import Node
        rclpy.init()
        node = Node('mounting_calib_diag')
        try:
            print('=' * 64)
            print('现场诊断（只订阅、不发布、不动车）')
            diagnose(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()
        return 0

    yaml_path = Path(args.mounting)
    if rejects_dynamic_config(yaml_path):
        return 2
    need_accel = args.accel
    need_ground = not args.yaw and not args.accel
    need_yaw = not args.ground and not args.accel

    # 已测到的值
    rpy = read_yaml_rpy(yaml_path) or [None, None, None]

    import rclpy
    from rclpy.node import Node
    rclpy.init()
    node = Node('mounting_calib')
    try:
        if need_accel:
            print('=' * 64)
            print('IMU 加速度 -> roll, pitch（不用开车、不用看地面）')
            print('  要求：车彻底停稳，人别碰车、别在上面放东西。')
            input('  准备好后按回车采集 %.0f 秒 IMU ...' % args.seconds)
            arr, n_s = collect_accel(node, args.imu_topic, args.seconds)
            if arr is None:
                print('  [x] 只收到 %d 个 IMU 样本，检查话题：ros2 topic hz %s'
                      % (n_s, args.imu_topic))
                return 1
            mean = arr.mean(axis=0)
            mag = float(np.linalg.norm(mean))
            jitter = float(np.linalg.norm(arr.std(axis=0)))
            g = mean / mag if mag > 1e-6 else np.array([0.0, 0.0, 1.0])
            if g[2] < 0:
                g = -g
            r, p = normal_to_rp(g)
            rpy[0], rpy[1] = r, p
            save_ground_cache(yaml_path, r, p, 'accel |a|=%.2f' % mag)
            print('')
            print('  样本 %d   抖动 %.3f' % (n_s, jitter))
            print('  |a| = %.3f g = %.2f m/s^2' % (mag, mag * 9.80665))
            print('  重力方向(雷达系) = [%+.3f, %+.3f, %+.3f]' % tuple(g))
            print('  roll  = %+.3f deg' % (r * DEG))
            print('  pitch = %+.3f deg' % (p * DEG))
            # Livox 驱动的 linear_acceleration 单位是 g（实测静止 |a|≈1.0），
            # 也有驱动按 m/s^2 发（≈9.8），两种都认。
            if mag < 0.5:
                print('  [!] |a| 太小：IMU 没在发真实加速度')
            elif mag < 3.0:
                if abs(mag - 1.0) > 0.12:
                    print('  [!] |a| = %.2f g，离 1.0 g 有点多：车没停稳？' % mag)
            elif abs(mag - 9.80665) > 0.8:
                print('  [!] |a| 离 9.8 m/s^2 有点多：车没停稳？')
            if jitter > 0.20:
                print('  [!] 抖动偏大，重测一次，过程中别碰车')
            print('')
            print('  对照：水平下俯 45° 且朝正前方 -> roll≈0、pitch≈+45')
            print('        roll≈±45、pitch≈0 -> 雷达是沿自身 X 轴歪的（座转了 90° 或装反）')
            print('  注意：roll/pitch 只说明雷达自身哪一边朝下；这 45° 是往车头倒')
            print('        还是往车侧倒，要靠 yaw 才能定 —— 还得跑 --yaw 那一步。')

        if need_ground:
            print('=' * 64)
            print('第 1 步 / 地面拟合 -> roll, pitch（不用开车）')
            print('  要求：车平稳放在地面，雷达周围 1 m 内别站人、别放东西；')
            print('        云台/炮管别伸到雷达正下方挡住地面。')
            input('  准备好后按回车开始采集 %.0f 秒点云 ...' % args.seconds)
            pts, frames = collect_cloud(node, args.cloud_topic, args.seconds)
            print('  收到 %d 帧 / %d 点' % (frames, len(pts)))
            if len(pts):
                lo = pts.min(axis=0)
                hi = pts.max(axis=0)
                print('  点云范围 X[%+.2f,%+.2f] Y[%+.2f,%+.2f] Z[%+.2f,%+.2f]'
                      % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
            h = 0.39336
            for line in yaml_path.read_text(encoding='utf-8').splitlines():
                if line.split(':', 1)[0].strip() == 'translation_m':
                    body = line.split(':', 1)[1].split('#', 1)[0].strip().strip('[]')
                    try:
                        h = float(body.split(',')[2])
                    except (IndexError, ValueError):
                        pass
            fit = fit_plane(pts, h, np.random.default_rng(1), verbose=True)
            if fit is None:
                print('  [x] 地面拟合失败：可能地面被挡住，或者先验高度 %.3f m 差太多' % h)
                return 1
            n, d, ratio, rms = fit
            r, p = normal_to_rp(n)
            rpy[0], rpy[1] = r, p
            print('')
            print('  地面高度 d   = %.4f m   (yaml 里的雷达高度 %.4f m)' % (d, h))
            print('  内点比例     = %.0f%%    rms = %.1f mm' % (ratio * 100, rms * 1000))
            print('  roll  = %+.3f deg' % (r * DEG))
            print('  pitch = %+.3f deg' % (p * DEG))
            if abs(d - h) > 0.06:
                print('  [!] 拟合高度和 yaml 里的差 %.0f mm，确认 translation_m[2] 对不对'
                      % (abs(d - h) * 1000))
            if abs(abs(p * DEG) - 45.0) > 8.0:
                print('  [!] pitch 离预期的 45° 有点远，确认一下装的是不是下俯 45°')
            if rms > 0.02:
                print('  [!] rms 偏大，地面可能不干净（有杂物/人在走动）')
            save_ground_cache(yaml_path, r, p, 'rms=%.1fmm d=%.3fm' % (rms * 1000, d))

        if need_yaw:
            if rpy[1] is None:
                cached = load_ground_cache(yaml_path)
                if cached is None:
                    print('[x] 还没有 pitch，先跑第 1 步（或者加 --ground 跑一次）')
                    return 1
                rpy[0], rpy[1] = cached[0], cached[1]
                print('  沿用 %s 那次 --ground 的结果：roll=%+.3f deg  pitch=%+.3f deg'
                      % (cached[2], rpy[0] * DEG, rpy[1] * DEG))
            print('')
            print('=' * 64)
            print('第 2 步 / 直线行驶 -> yaw')
            print('  要求：遥控器让车【直着】前进约 %.1f m，低速，中途别转向；' % args.distance)
            print('        走够距离脚本会自动停（最多等 %.0f 秒）。' % args.timeout)
            input('  准备好后按回车开始记录 ...')
            odom_topics = (list(ODOM_CANDIDATES) if args.odom_topic == 'auto'
                           else [args.odom_topic])
            samples = collect_motion(node, odom_topics, args.distance, args.timeout, True)
            u, path, straight, net = motion_direction(samples)
            if np.linalg.norm(u) < 1e-6:
                print('  [x] 没检测到位移，确认确实开动了')
                return 1
            y, w = yaw_from_motion(u, rpy[0], rpy[1])
            rpy[2] = y
            print('')
            print('  里程计样本 %d 个，路径长 %.2f m，净位移 %.2f m' % (len(samples), path, net))
            print('  yaw = %+.3f deg' % (y * DEG))
            print('  一致性检查：w_z 应≈0，实测 %+.3f' % w[2])
            if abs(w[2]) > 0.06:
                print('  [!] w_z 偏大：可能刚才转弯了、或者 roll/pitch 不准、或者地面是斜的。'
                      '\n      建议重跑第 1 步再走一次直线。')
            if straight > 1.25:
                print('  [!] 路径长 %.2f / 净位移 %.2f = %.2f，走得不直，yaw 会偏。'
                      % (path, net, straight))

        if rpy[0] is None or rpy[1] is None:
            print('[x] roll/pitch 还缺，先跑 --accel 或 --ground')
            return 1
        if rpy[2] is None:
            print('')
            print('=' * 64)
            print('只测到 roll/pitch（yaw 还要直行那一步）：')
            print('  rotation_rpy_rad: [%.6f, %.6f, null]  # yaw 未测' % (rpy[0], rpy[1]))
            print('  角度: roll %+.3f  pitch %+.3f' % (rpy[0] * DEG, rpy[1] * DEG))
            print('  补 yaw：python3 scripts/calibrate_mounting.py --yaw')
            return 0

        R = rpy_matrix(*rpy)
        print('')
        print('=' * 64)
        print('结果')
        print('  roll  = %+.4f rad = %+7.3f deg' % (rpy[0], rpy[0] * DEG))
        print('  pitch = %+.4f rad = %+7.3f deg' % (rpy[1], rpy[1] * DEG))
        print('  yaw   = %+.4f rad = %+7.3f deg' % (rpy[2], rpy[2] * DEG))
        print('  雷达 +X 在车身系指向 : [%+.3f, %+.3f, %+.3f]  (应指向 前下)'
              % tuple(R[:, 0]))
        print('  雷达 +Z 在车身系指向 : [%+.3f, %+.3f, %+.3f]  (应指向 前上)'
              % tuple(R[:, 2]))
        print('  yaml 行: rotation_rpy_rad: [%.6f, %.6f, %.6f]' % tuple(rpy))

        do_write = args.write
        if not do_write:
            try:
                do_write = input('\n写入 %s 并把 configured 置 true ? [y/N] ' % yaml_path.name)
            except EOFError:
                do_write = ''
            do_write = do_write.strip().lower() in ('y', 'yes', '1')
        if do_write:
            bak = patch_yaml(yaml_path, *rpy)
            print('已写入 %s（备份 %s）' % (yaml_path, bak))
            print('下一步：python3 scripts/check_environment.py --profile chassis')
            print('       然后重新起导航；车已能被自动控制前，先跑 L0/L1 两项。')
        else:
            print('没有写盘。确认无误后加 --write 或重新跑一次选 y。')
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
