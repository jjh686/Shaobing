"""Coordinate math and reachable frontier selection, independent of ROS."""
from collections import deque
from dataclasses import dataclass
import math
import numpy as np
from scipy import ndimage


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])


def quaternion_matrix(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(q).all() or abs(norm-1.) > 0.05:
        raise ValueError('Invalid orientation quaternion')
    x, y, z, w = q / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def matrix_quaternion(r):
    # scipy returns [x, y, z, w], matching ROS.
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(r).as_quat()


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Mounting:
    """Validated fixed lidar mount or gimbal-driven lidar mount geometry."""
    mode: str
    footprint: np.ndarray
    translation: object = None
    rotation_rpy: object = None
    yaw_joint: str = 'gimbal_yaw_joint'
    pitch_joint: str = 'gimbal_pitch_joint'
    yaw_pivot: object = None
    pitch_pivot: object = None
    lidar_translation: object = None
    lidar_rpy: object = None
    lidar_follows_pitch: bool = True

    @property
    def fixed(self):
        return self.mode == 'fixed'

    def base_lidar(self, yaw=0., pitch=0.):
        """Return (translation, rotation) of T_base_lidar for the given joints."""
        if self.fixed:
            return self.translation, rpy_matrix(self.rotation_rpy)
        if not math.isfinite(yaw):
            raise ValueError('Non-finite gimbal yaw angle')
        yaw_rotation = rpy_matrix((0., 0., yaw))
        if self.lidar_follows_pitch:
            if not math.isfinite(pitch):
                raise ValueError('Non-finite gimbal pitch angle')
            pitch_rotation = rpy_matrix((0., pitch, 0.))
            rotation = yaw_rotation @ pitch_rotation @ rpy_matrix(self.lidar_rpy)
            translation = self.yaw_pivot + yaw_rotation @ (
                self.pitch_pivot + pitch_rotation @ self.lidar_translation)
        else:
            # Radar is mounted on the yaw side only: pitch does not move it.
            rotation = yaw_rotation @ rpy_matrix(self.lidar_rpy)
            translation = self.yaw_pivot + yaw_rotation @ self.lidar_translation
        return translation, rotation


def _finite_vector(value, label):
    try:
        vector = np.asarray(value, dtype=float)
    except (TypeError, ValueError):
        raise ValueError(f'{label} must be a finite 3-vector') from None
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise ValueError(f'{label} must be a finite 3-vector')
    return vector


def validate_mounting(config):
    if not isinstance(config, dict) or config.get('configured') is not True or \
            config.get('footprint_confirmed') is not True:
        raise ValueError('Confirm measured mounting and protrusion-inclusive footprint in live_mounting.yaml')
    if config.get('parent_frame') != 'base_footprint' or config.get('child_frame') != 'front_mid360':
        raise ValueError('Expected base_footprint -> front_mid360')
    footprint = np.asarray(config['footprint_xy_m'], dtype=float)
    if footprint.ndim != 2 or footprint.shape[0] < 3 or footprint.shape[1] != 2 or not np.isfinite(footprint).all():
        raise ValueError('Invalid footprint polygon')
    # Require a convex CCW polygon containing the chassis origin.
    edges = np.roll(footprint, -1, axis=0)-footprint
    turns = np.cross(edges, np.roll(edges, -1, axis=0))
    sides = np.cross(edges, -footprint)
    if (turns <= 0).any() or (sides <= 0).any():
        raise ValueError('Footprint must be convex, counterclockwise and contain the chassis origin')
    fixed_gimbal = config.get('fixed_gimbal')
    if not isinstance(fixed_gimbal, bool):
        raise ValueError('fixed_gimbal must be true (fixed) or false (rotates with gimbal)')
    if fixed_gimbal:
        translation = _finite_vector(config.get('translation_m'), 'translation_m')
        rotation_rpy = _finite_vector(config.get('rotation_rpy_rad'), 'rotation_rpy_rad')
        return Mounting('fixed', footprint, translation=translation, rotation_rpy=rotation_rpy)
    gimbal = config.get('gimbal')
    if not isinstance(gimbal, dict) or gimbal.get('configured') is not True:
        raise ValueError('Confirm measured gimbal pivots and lidar mount; set gimbal.configured true')
    yaw_joint = gimbal.get('yaw_joint')
    if not isinstance(yaw_joint, str) or not yaw_joint.strip():
        raise ValueError('gimbal.yaw_joint must be nonempty')
    lidar_follows_pitch = gimbal.get('lidar_follows_pitch', True)
    if not isinstance(lidar_follows_pitch, bool):
        raise ValueError('gimbal.lidar_follows_pitch must be true (yaw+pitch) or false (yaw only)')
    pitch_joint = gimbal.get('pitch_joint')
    pitch_pivot = None
    if lidar_follows_pitch:
        if not isinstance(pitch_joint, str) or not pitch_joint.strip() or pitch_joint == yaw_joint:
            raise ValueError('gimbal.yaw_joint and gimbal.pitch_joint must be nonempty and distinct')
        pitch_pivot = _finite_vector(gimbal.get('pitch_pivot_m'), 'gimbal.pitch_pivot_m')
    else:
        pitch_joint = None
    return Mounting(
        'dynamic', footprint,
        yaw_joint=yaw_joint,
        pitch_joint=pitch_joint,
        yaw_pivot=_finite_vector(gimbal.get('yaw_pivot_m'), 'gimbal.yaw_pivot_m'),
        pitch_pivot=pitch_pivot,
        lidar_translation=_finite_vector(gimbal.get('lidar_translation_m'), 'gimbal.lidar_translation_m'),
        lidar_rpy=_finite_vector(gimbal.get('lidar_rotation_rpy_rad'), 'gimbal.lidar_rotation_rpy_rad'),
        lidar_follows_pitch=lidar_follows_pitch)


class JointHistory:
    """Strictly increasing gimbal joint samples with interpolation only."""
    def __init__(self, capacity=200):
        if capacity < 2:
            raise ValueError('JointHistory capacity must be at least 2')
        self.samples = deque(maxlen=capacity)

    def clear(self):
        self.samples.clear()

    @property
    def last_stamp(self):
        return self.samples[-1][0] if self.samples else None

    @property
    def latest(self):
        if not self.samples:
            return None
        return self.samples[-1][1], self.samples[-1][2]

    def push(self, stamp_ns, yaw, pitch):
        stamp = int(stamp_ns)
        if stamp <= 0 or not math.isfinite(yaw) or not math.isfinite(pitch):
            return False
        if self.samples and stamp <= self.samples[-1][0]:
            return False
        self.samples.append((stamp, wrap_angle(float(yaw)), float(pitch)))
        return True

    def at(self, stamp_ns):
        stamp = int(stamp_ns)
        if not self.samples or stamp < self.samples[0][0] or stamp > self.samples[-1][0]:
            return None
        for index, (sample_stamp, yaw, pitch) in enumerate(self.samples):
            if stamp == sample_stamp:
                return yaw, pitch
            if index and stamp < sample_stamp:
                before_stamp, before_yaw, before_pitch = self.samples[index - 1]
                fraction = (stamp - before_stamp) / (sample_stamp - before_stamp)
                yaw = wrap_angle(before_yaw + fraction * wrap_angle(yaw - before_yaw))
                pitch = before_pitch + fraction * (pitch - before_pitch)
                return yaw, pitch
        return None


def base_from_imu(imu_r, imu_t, base_lidar_t, base_lidar_r, imu_lidar_t, imu_lidar_r):
    # Point-LIO extrinsic_R/T mean T_IMU_LIDAR (not T_LIDAR_IMU).
    base_imu_r = base_lidar_r @ imu_lidar_r.T
    base_imu_t = base_lidar_t - base_imu_r @ imu_lidar_t
    world_base_r = imu_r @ base_imu_r.T
    return world_base_r, imu_t - world_base_r @ base_imu_t


def outside_footprint(points_xy, footprint, padding=0.03):
    edges = np.roll(footprint, -1, axis=0)-footprint
    delta = points_xy[:, None, :]-footprint[None, :, :]
    cross = edges[None, :, 0]*delta[:, :, 1]-edges[None, :, 1]*delta[:, :, 0]
    inside = (cross >= -padding*np.linalg.norm(edges, axis=1)).all(axis=1)
    return ~inside


def frontier_goal(cells, resolution, origin_xy, origin_yaw, robot_xy, clearance,
                  start_xy, max_radius, blacklist=(), min_cluster=5):
    """Return a safe reachable free-space goal near a free/unknown boundary.

    Both obstacles and unknown cells are inflated by the circumscribed footprint.
    A four-connected flood fill prohibits crossing walls and diagonal corners.
    """
    cells = np.asarray(cells)
    if cells.ndim != 2 or cells.size > 4_000_000 or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Invalid/oversized occupancy grid')
    rot = rpy_matrix((0., 0., origin_yaw))[:2, :2]
    rc = (np.asarray(robot_xy)-origin_xy) @ rot / resolution
    col, row = np.floor(rc).astype(int)
    height, width = cells.shape
    if not (0 <= row < height and 0 <= col < width):
        return None
    free = (cells >= 0) & (cells <= 20)
    # A false border also protects the map's outer edge.
    distance = ndimage.distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1]*resolution-resolution/2
    safe = free & (distance >= clearance)
    if not safe[row, col]:
        return None
    reachable = np.zeros(cells.shape, bool)
    path_dist = np.full(cells.shape, -1, dtype=np.int32)
    queue = deque([(row, col)])
    reachable[row, col], path_dist[row, col] = True, 0
    while queue:
        y, x = queue.popleft()
        for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            yy, xx = y+dy, x+dx
            if 0 <= yy < height and 0 <= xx < width and safe[yy, xx] and not reachable[yy, xx]:
                reachable[yy, xx] = True
                path_dist[yy, xx] = path_dist[y, x]+1
                queue.append((yy, xx))
    frontier = free & ndimage.binary_dilation(cells < 0)
    labels, count = ndimage.label(frontier)
    # Find the nearest reachable safe cell for every frontier cell.
    _, indices = ndimage.distance_transform_edt(~reachable, return_indices=True)
    best = None
    for label, slices in enumerate(ndimage.find_objects(labels), 1):
        if slices is None:
            continue
        yy, xx = np.where(labels[slices] == label)
        yy, xx = yy+slices[0].start, xx+slices[1].start
        if len(yy) < min_cluster:
            continue
        sy, sx = indices[:, yy, xx]
        separation = np.hypot(sy-yy, sx-xx)*resolution
        choices = np.argsort(separation)
        for i in choices:
            if separation[i] > clearance+0.3:
                break
            y, x = sy[i], sx[i]
            point = np.array([x+0.5, y+0.5])*resolution @ rot.T + origin_xy
            travel = path_dist[y, x]*resolution
            if travel < 0.5 or np.linalg.norm(point-start_xy) > max_radius or any(np.linalg.norm(point-b) < 0.6 for b in blacklist):
                continue
            score = travel - 0.05*min(len(yy), 100)
            if best is None or score < best[0]:
                direction = np.array([xx[i]-x, yy[i]-y]) @ rot.T
                best = (score, point, math.atan2(direction[1], direction[0]))
            break
    return None if best is None else (best[1], best[2])
