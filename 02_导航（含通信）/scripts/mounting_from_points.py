#!/usr/bin/env python3
"""三点法求 MID-360 相对底盘 base_footprint 的安装姿态, 直接生成
local/live_mounting.yaml 里的 translation_m / rotation_rpy_rad。

在车体坐标系(base_footprint)下量三个点, 单位默认 mm:
  O   雷达原点(和 translation_m 用同一个点, 现在是壳体底面中心)
  PX  雷达 +X 轴方向上任取一点(取远一点, 1m 以上, 精度靠它)
  PZ  雷达 +Z 轴方向上任取一点

+Z 朝上, 所以 PZ 在 O 正上方, 量垂直高度差即可。

求法:
  ex = (PX-O)/|PX-O|,  ez = (PZ-O)/|PZ-O|,  ey = ez x ex
  R = [ex ey ez]  (雷达三轴在底盘系下的方向)
反解(与 rm_live_nav/geometry.py 的 rpy_matrix 一致, R = Rz*Ry*Rx):
  pitch = asin(-R[2][0])
  roll  = atan2(R[2][1], R[2][2])
  yaw   = atan2(R[1][0], R[0][0])

用法:
  python3 scripts/mounting_from_points.py -o 44 44.25 393 --px 751.1 44.25 -314.1 --pz 751.1 44.25 1100.1
  python3 scripts/mounting_from_points.py ... --write   # 直接写回 yaml(会先备份)
"""
import argparse
import math
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
YAML = ROOT / 'local' / 'live_mounting.yaml'
DEG = 180.0 / math.pi


def sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def norm(v):
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if n < 1e-9:
        raise SystemExit('两点重合, 无法定方向')
    return [v[0] / n, v[1] / n, v[2] / n]


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def main():
    ap = argparse.ArgumentParser(description='三点法求雷达安装外参', add_help=True)
    ap.add_argument('-o', '--origin', nargs=3, type=float, required=False, metavar=('X', 'Y', 'Z'),
                    help='雷达原点 O (默认 mm)')
    ap.add_argument('--px', nargs=3, type=float, metavar=('X', 'Y', 'Z'), help='雷达 +X 方向上的一点')
    ap.add_argument('--pz', nargs=3, type=float, metavar=('X', 'Y', 'Z'), help='雷达 +Z 方向上的一点')
    ap.add_argument('--m', action='store_true', help='输入单位用米(默认毫米)')
    ap.add_argument('--write', action='store_true', help='写回 local/live_mounting.yaml 并把 configured 置 true')
    ap.add_argument('--tolerance', type=float, default=0.05,
                    help='PX/PZ 两个方向的正交性容差, 默认 0.05(约 3 度)')
    args = ap.parse_args()

    if not (args.origin and args.px and args.pz):
        ap.print_help()
        return 2
    if YAML.is_file():
        for line in YAML.read_text(encoding='utf-8').splitlines():
            key, _, rest = line.partition(':')
            if key.strip() == 'fixed_gimbal':
                value = rest.split('#', 1)[0].strip().lower()
                if value in ('false', 'no', 'off', '0'):
                    print('[x] %s 当前是 fixed_gimbal: false（雷达随云台转动）。\n'
                          '    三点法只求固定安装 T_base_lidar，不能用于动态云台外参；\n'
                          '    请改用动态模式的 gimbal 字段并实测对应的枢轴/雷达相对位姿\n'
                          '    （本车只随 yaw 时测 yaw_pivot_m、lidar_translation_m、lidar_rotation_rpy_rad）。' % YAML,
                          file=sys.stderr)
                    return 2
    scale = 1.0 if args.m else 0.001
    o = [c * scale for c in args.origin]
    px = [c * scale for c in args.px]
    pz = [c * scale for c in args.pz]

    ex = norm(sub(px, o))
    ez = norm(sub(pz, o))
    if abs(dot(ex, ez)) > args.tolerance:
        print('[!] +X 和 +Z 两个方向不正交: cos = %.3f (容差 %.2f)'
              % (dot(ex, ez), args.tolerance), file=sys.stderr)
        print('    检查 PX/PZ 是不是真的沿雷达的两个轴量的, 或者量距太短。', file=sys.stderr)
        return 1
    ey = cross(ez, ex)
    ey = norm(ey)
    # 用正交化后的 ez 保证右手系严格成立
    ez = cross(ex, ey)
    r = [[ex[0], ey[0], ez[0]],
         [ex[1], ey[1], ez[1]],
         [ex[2], ey[2], ez[2]]]

    pitch = math.asin(max(-1.0, min(1.0, -r[2][0])))
    cp = math.cos(pitch)
    if abs(cp) < 1e-6:
        roll = 0.0
        yaw = math.atan2(-r[0][1], r[1][1])
    else:
        roll = math.atan2(r[2][1], r[2][2])
        yaw = math.atan2(r[1][0], r[0][0])

    # 自检: 用 rpy 重建 R, 和实测 R 对比
    back = rpy_matrix(roll, pitch, yaw)
    err = max(abs(back[i][j] - r[i][j]) for i in range(3) for j in range(3))

    print('=' * 62)
    print('雷达原点 O        : [%.4f, %.4f, %.4f] m' % tuple(o))
    print('雷达 +X 指向      : [%.3f, %.3f, %.3f]' % tuple(ex))
    print('雷达 +Z 指向      : [%.3f, %.3f, %.3f]' % tuple(ez))
    print('-' * 62)
    print('roll  = %+.4f rad = %+8.2f deg' % (roll, roll * DEG))
    print('pitch = %+.4f rad = %+8.2f deg' % (pitch, pitch * DEG))
    print('yaw   = %+.4f rad = %+8.2f deg' % (yaw, yaw * DEG))
    print('-' * 62)
    tilt = math.acos(max(-1.0, min(1.0, ez[2]))) * DEG
    print('雷达 +Z 与竖直方向夹角 : %.2f deg  (0 = 正装, 90 = 水平躺着, 180 = 倒装)' % tilt)
    if tilt > 175.0:
        print('[!] 接近倒装, 再确认一次方位')
    if err > 1e-6:
        print('[x] 自检失败: rpy 重建误差 %.2e, 说明两个方向不满足右手系' % err, file=sys.stderr)
        return 1
    print('自检: rpy 重建 R 的误差 %.1e  (OK)' % max(err, 1e-12))
    print('=' * 62)
    print('粘贴到 local/live_mounting.yaml:')
    print('  translation_m: [%.5f, %.5f, %.5f]' % tuple(o))
    print('  rotation_rpy_rad: [%.6f, %.6f, %.6f]' % (roll, pitch, yaw))

    if not args.write:
        print()
        print('确认无误后加 --write 直接写回 yaml(会先备份, 并把 configured 置为 true)')
        return 0

    if not YAML.is_file():
        print('[x] 找不到 %s' % YAML, file=sys.stderr)
        return 1
    shutil.copy2(YAML, YAML.with_suffix('.yaml.bak'))
    lines = YAML.read_text(encoding='utf-8').splitlines()
    out = []
    for line in lines:
        key = line.split(':', 1)[0].strip()
        if key == 'translation_m':
            line = 'translation_m: [%.5f, %.5f, %.5f]  # measured with mounting_from_points.py' % tuple(o)
        elif key == 'rotation_rpy_rad':
            line = ('rotation_rpy_rad: [%.6f, %.6f, %.6f]  '
                    '# T_base_lidar; Rz(yaw) Ry(pitch) Rx(roll)' % (roll, pitch, yaw))
        elif key == 'configured':
            line = 'configured: true'
        out.append(line)
    YAML.write_text('\n'.join(out) + '\n', encoding='utf-8')
    print('已写入 %s (备份: %s)' % (YAML, YAML.with_suffix('.yaml.bak')))
    print('下一步: bash scripts/run_live_exploration.sh navigation PORT')
    return 0


if __name__ == '__main__':
    sys.exit(main())
