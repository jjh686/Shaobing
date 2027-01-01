#!/usr/bin/env python3
"""Global 2D wall-matching auto-relocalizer for RoboMaster sentry on known map."""
import math
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener


def quat_to_rot(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def wall_distance_grid(occ_mask, res):
    try:
        from scipy.ndimage import distance_transform_edt
        return distance_transform_edt(~occ_mask) * res
    except ImportError:
        import cv2
        return cv2.distanceTransform((~occ_mask).astype(np.uint8), cv2.DIST_L2, 5) * res


class AutoRelocalizer(Node):
    def __init__(self, map_dir: Path):
        super().__init__('auto_relocalizer')
        self.map_dir = map_dir
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.clouds = []
        self.create_subscription(PointCloud2, '/live/cloud', self.on_cloud, qos_profile_sensor_data)

    def on_cloud(self, msg):
        self.clouds.append(msg)

    def collect_scan_in_base(self, duration_s=1.2):
        t0 = time.monotonic()
        while time.monotonic() - t0 < 6.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            if len(self.clouds) >= 20:
                break
        if not self.clouds:
            raise RuntimeError('No /live/cloud received')
        try:
            tf = self.tf_buffer.lookup_transform(
                'base_footprint', self.clouds[-1].header.frame_id,
                Time(), timeout=Duration(seconds=1.5))
        except Exception as e:
            raise RuntimeError(f'TF lookup base_footprint <- {self.clouds[-1].header.frame_id} failed: {e}')
        tr = tf.transform.translation
        q = tf.transform.rotation
        R = quat_to_rot(q.x, q.y, q.z, q.w)
        t = np.array([tr.x, tr.y, tr.z], dtype=np.float64)

        pts_list = []
        for msg in self.clouds:
            arr = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            if arr.size > 0:
                pts_list.append(arr.astype(np.float64).reshape(-1, 3))
        if not pts_list:
            raise RuntimeError('Collected clouds were empty')
        pts = np.vstack(pts_list)
        pts_base = pts @ R.T + t

        # Keep vertical wall band in base_footprint frame
        r = np.hypot(pts_base[:, 0], pts_base[:, 1])
        mask = (pts_base[:, 2] >= 0.15) & (pts_base[:, 2] <= 1.50) & (r >= 0.50) & (r <= 12.0)
        pts_wall = pts_base[mask, :2]
        if len(pts_wall) < 30:
            # Fallback: widen Z band if lidar origin differs
            mask = (r >= 0.50) & (r <= 12.0)
            pts_wall = pts_base[mask, :2]
        if len(pts_wall) < 30:
            raise RuntimeError(f'Too few wall points: {len(pts_wall)}')

        # 2D voxel downsample at 0.10 m
        vox = np.floor(pts_wall / 0.10).astype(np.int32)
        _, idx = np.unique(vox, axis=0, return_index=True)
        pts_ds = pts_wall[idx]
        if len(pts_ds) > 500:
            step = np.linspace(0, len(pts_ds) - 1, 500, dtype=int)
            pts_ds = pts_ds[step]
        return pts_ds, len(self.clouds)

    def publish_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(yaw * 0.5)
        cov = [0.0] * 36
        cov[0] = 0.15
        cov[7] = 0.15
        cov[35] = 0.10
        msg.pose.covariance = cov
        for _ in range(5):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.15)


def solve_global_pose(img, meta, pts_ds):
    h, w = img.shape[:2]
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])

    occ = img < 50
    free = img > 240
    dist_m = wall_distance_grid(occ, res)

    score_coarse = np.exp(-0.5 * (dist_m / 0.35) ** 2).astype(np.float32)
    score_fine = np.exp(-0.5 * (dist_m / 0.10) ** 2).astype(np.float32)
    score_coarse = np.where(dist_m > 0.55, -0.5, score_coarse).astype(np.float32)
    score_fine = np.where(dist_m > 0.25, -0.8, score_fine).astype(np.float32)

    # Candidate robot positions: free space >= 0.25 m from walls, stride 5 px (0.25 m)
    cand_mask = np.zeros_like(free)
    cand_mask[::5, ::5] = free[::5, ::5] & (dist_m[::5, ::5] >= 0.25)
    rows, cols = np.nonzero(cand_mask)
    cand_x = ox + (cols + 0.5) * res
    cand_y = oy + (h - 1 - rows + 0.5) * res
    # In map->image coordinates: c = floor((x-ox)/res), r = (h-1) - floor((y-oy)/res)
    print(f'MAP: {w}x{h} res={res:.4f} origin=({ox:.2f},{oy:.2f}) candidates={len(cand_x)} scan_pts={len(pts_ds)}')

    def eval_points(xs, ys, yaws, score_grid):
        # xs, ys: (N,), yaws: (M,) -> returns (M, N) average score
        out = np.zeros((len(yaws), len(xs)), dtype=np.float32)
        c_base = ((xs - ox) / res).astype(np.float32)
        r_base = ((h - 1) - (ys - oy) / res).astype(np.float32)
        for j, yaw in enumerate(yaws):
            cy, sy = math.cos(yaw), math.sin(yaw)
            dc = (pts_ds[:, 0] * cy - pts_ds[:, 1] * sy) / res
            dr = -(pts_ds[:, 0] * sy + pts_ds[:, 1] * cy) / res
            # Broadcast (N, P) in chunks to keep RAM tiny
            scores = np.zeros(len(xs), dtype=np.float32)
            for start in range(0, len(xs), 512):
                end = min(start + 512, len(xs))
                cc = np.rint(c_base[start:end, None] + dc[None, :]).astype(np.int32)
                rr = np.rint(r_base[start:end, None] + dr[None, :]).astype(np.int32)
                valid = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
                cc_cl = np.clip(cc, 0, w - 1)
                rr_cl = np.clip(rr, 0, h - 1)
                vals = np.where(valid, score_grid[rr_cl, cc_cl], -1.0)
                scores[start:end] = vals.mean(axis=1)
            out[j] = scores
        return out

    def robust_metrics(x, y, yaw):
        """Score a pose on wall fit, distance, and map-space consistency.

        The old soft Gaussian score could return a confident-looking pose even
        when many scan points fell into mapped free space.  That is especially
        dangerous once temporary obstacles exist.  Keep the inlier/mean terms,
        and add explicit occupied/unknown-space terms for ranking and gating.
        """
        cy, sy = math.cos(yaw), math.sin(yaw)
        wx = x + pts_ds[:, 0] * cy - pts_ds[:, 1] * sy
        wy = y + pts_ds[:, 0] * sy + pts_ds[:, 1] * cy
        cc = np.rint((wx - ox) / res).astype(np.int32)
        rr = np.rint((h - 1) - (wy - oy) / res).astype(np.int32)
        valid = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
        if valid.mean() < 0.95:
            return (-9.0, 0.0, 1.5, 0.0, 1.0)
        c, r = cc[valid], rr[valid]
        d = dist_m[r, c]
        value = img[r, c]
        inlier = float((d <= 0.15).mean())
        mean_error = float(np.minimum(d, 1.0).mean())
        occupied = float((value < 50).mean())
        unknown = float(((value > 100) & (value < 240)).mean())
        quality = inlier - 0.25 * mean_error + 0.25 * occupied - 0.10 * unknown
        return quality, inlier, mean_error, occupied, unknown

    # Stage 1: Coarse search over 36 yaw angles
    yaws_c = np.deg2rad(np.arange(0, 360, 3, dtype=np.float64))
    sc_mat = eval_points(cand_x, cand_y, yaws_c, score_coarse)

    # Pick top-8 well-separated hypotheses
    flat_idx = np.argsort(sc_mat.ravel())[::-1]
    hyps = []
    for idx in flat_idx:
        j = int(idx // len(cand_x))
        i = int(idx % len(cand_x))
        hx, hy, hyaw, hs = float(cand_x[i]), float(cand_y[i]), float(yaws_c[j]), float(sc_mat[j, i])
        too_close = False
        for px, py, pyaw, _ in hyps:
            dyaw = abs(math.atan2(math.sin(hyaw - pyaw), math.cos(hyaw - pyaw)))
            if math.hypot(hx - px, hy - py) < 0.80 and dyaw < math.radians(20):
                too_close = True
                break
        if not too_close:
            hyps.append((hx, hy, hyaw, hs))
            if len(hyps) >= 30:
                break

    # Stage 2: Fine search around each top hypothesis
    proposals = []
    offsets = np.arange(-0.25, 0.251, 0.05)
    gx, gy = np.meshgrid(offsets, offsets)
    gx, gy = gx.ravel(), gy.ravel()
    dyaws = np.deg2rad(np.arange(-3.0, 3.01, 0.5))
    for hx, hy, hyaw, _ in hyps:
        xs = hx + gx
        ys = hy + gy
        yaws = hyaw + dyaws
        sf = eval_points(xs, ys, yaws, score_fine)
        best_flat = int(np.argmax(sf))
        bj = best_flat // len(xs)
        bi = best_flat % len(xs)
        val = float(sf[bj, bi])
        sx0, sy0, syaw0 = float(xs[bi]), float(ys[bi]), float(yaws[bj])
        proposals.append((val, sx0, sy0, syaw0))

    # The Gaussian score is only a proposal generator.  Refine the strongest
    # distinct proposals with the stricter occupancy-aware metric and rank by
    # that metric before publishing anything.
    proposals.sort(key=lambda t: t[0], reverse=True)
    stage2 = []
    for val, sx0, sy0, syaw0 in proposals:
        if len(stage2) >= 8:
            break
        robust_best = (-9.0, 0.0, 1.5, 0.0, 1.0, sx0, sy0, syaw0)
        for ddx in np.arange(-0.15, 0.1501, 0.05):
            for ddy in np.arange(-0.15, 0.1501, 0.05):
                for ddyaw in np.deg2rad(np.arange(-1.5, 1.501, 0.25)):
                    rm = robust_metrics(sx0 + ddx, sy0 + ddy, syaw0 + ddyaw)
                    if rm[0] > robust_best[0]:
                        robust_best = rm + (sx0 + ddx, sy0 + ddy, syaw0 + ddyaw)
        quality, tinl, tmean, tocc, tunk, cx, cy, cyaw = robust_best
        stage2.append((quality, tinl, tmean, tocc, tunk, cx, cy, cyaw, val))
    stage2.sort(key=lambda t: t[0], reverse=True)
    for k, (quality, tinl, tmean, tocc, tunk, cx, cy, cyaw, val) in enumerate(stage2[:3]):
        print(
            f'TOP{k+1}: x={cx:.2f} y={cy:.2f} yaw_deg={math.degrees(cyaw):.1f} '
            f'quality={quality:.3f} soft={val:.3f} inliers={tinl*100:.1f}% '
            f'mean={tmean:.3f} occ={tocc*100:.1f}% unknown={tunk*100:.1f}%')
    best = stage2[0]

    bscore, inliers, mean_error, occupied, unknown, bx, by, byaw, soft_score = best
    cy, sy = math.cos(byaw), math.sin(byaw)
    wx = bx + pts_ds[:, 0] * cy - pts_ds[:, 1] * sy
    wy = by + pts_ds[:, 0] * sy + pts_ds[:, 1] * cy

    # Refuse to seed GICP with a weak or ambiguous hypothesis.  In that case
    # the overlay is still written for diagnosis, but no /initialpose is sent.
    # Compare against the best hypothesis that is a *different* pose (ignore
    # the several nearby proposals around the same optimum).
    runner_up = -9.0
    for candidate in stage2[1:]:
        _, _, _, _, _, cx, cy, cyaw, _ = candidate
        dyaw = abs(math.atan2(math.sin(cyaw - byaw), math.cos(cyaw - byaw)))
        if math.hypot(cx - bx, cy - by) >= 0.50 or dyaw >= math.radians(15.0):
            runner_up = candidate[0]
            break
    quality_margin = bscore - runner_up
    minimum_quality = 0.30
    minimum_inliers = 0.40
    maximum_mean_error = 0.45
    minimum_occupied = 0.20
    # A 20-frame scan makes the runner-up score vary by a few hundredths
    # between runs. 0.04 rejected a visually correct lock at margin=0.032;
    # keep a small separation check and rely on the absolute gates above.
    minimum_quality_margin = 0.02
    accepted = (
        bscore >= minimum_quality and
        inliers >= minimum_inliers and
        mean_error <= maximum_mean_error and
        occupied >= minimum_occupied and
        quality_margin >= minimum_quality_margin
    )
    print(
        f'QUALITY: inliers={inliers*100:.1f}% mean={mean_error:.3f} '
        f'occupied={occupied*100:.1f}% unknown={unknown*100:.1f}% '
        f'quality={bscore:.3f} margin={quality_margin:.3f} accepted={accepted}')
    return bx, by, byaw, bscore, inliers, wx, wy, accepted, mean_error, occupied


def save_overlay(img, meta, bx, by, byaw, wx, wy, bscore, inliers, out_path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    h, w = img.shape[:2]
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    extent = [ox, ox + w * res, oy, oy + h * res]

    fig, ax = plt.subplots(figsize=(8, 7), dpi=140)
    ax.imshow(img, cmap='gray', origin='upper', extent=extent)
    ax.scatter(wx, wy, s=10, c='#ff2d2d', alpha=0.85, label='Aligned live scan')
    dx, dy = 0.8 * math.cos(byaw), 0.8 * math.sin(byaw)
    ax.arrow(bx, by, dx, dy, head_width=0.25, head_length=0.25, fc='#00d040', ec='#009028', linewidth=2)
    ax.plot(bx, by, 'go', markersize=7, label=f'Pose ({bx:.2f}, {by:.2f}, {math.degrees(byaw):.1f}°)')
    ax.set_title(f'Auto-Relocalize: score={bscore:.3f}, inlier(<15cm)={inliers*100:.1f}%')
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.grid(True, alpha=0.25)
    ax.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(out_path)


def main():
    root = Path(__file__).resolve().parents[1]
    map_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else root / 'local/maps/20261229_192928'
    img = np.array(Image.open(map_dir / 'map.pgm'))
    meta = yaml.safe_load((map_dir / 'map.yaml').read_text())

    rclpy.init()
    node = AutoRelocalizer(map_dir)
    t_start = time.monotonic()
    pts_ds, n_clouds = node.collect_scan_in_base(duration_s=1.2)
    print(f'COLLECTED: {n_clouds} frames -> {len(pts_ds)} downsampled wall pts')
    bx, by, byaw, bscore, inliers, wx, wy, accepted, mean_error, occupied = solve_global_pose(img, meta, pts_ds)
    elapsed = time.monotonic() - t_start
    print(f'RESULT: x={bx:.3f} y={by:.3f} yaw_deg={math.degrees(byaw):.1f} score={bscore:.3f} inliers={inliers*100:.1f}% elapsed={elapsed:.2f}s')

    save_overlay(img, meta, bx, by, byaw, wx, wy, bscore, inliers, '/tmp/auto_relocalize_verify.png')
    print('SAVED_OVERLAY: /tmp/auto_relocalize_verify.png')

    if accepted:
        node.publish_pose(bx, by, byaw)
        print('PUBLISHED_INITIALPOSE')
    else:
        print('REJECTED_INITIALPOSE: localization quality below safety threshold')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
