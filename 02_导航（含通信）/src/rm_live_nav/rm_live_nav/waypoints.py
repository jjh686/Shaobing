"""Waypoint CSV format compatible with the RM waypoint editor, ROS independent."""
from dataclasses import dataclass
import csv
import math
from pathlib import Path


HEADER = ['id', 'pose_x', 'pose_y', 'pose_z', 'rot_x', 'rot_y', 'rot_z', 'rot_w', 'command']


@dataclass(frozen=True)
class Waypoint:
    id: int
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float


def _quaternion(values):
    norm = math.sqrt(sum(value * value for value in values))
    if not math.isfinite(norm) or norm < 1e-6 or abs(norm - 1.0) > 0.05:
        raise ValueError('Invalid waypoint orientation quaternion')
    return tuple(value / norm for value in values)


def read_waypoints(path):
    """Read id, xyz, xyzw columns from a CSV, skipping its header."""
    waypoints = []
    with open(path, newline='', encoding='utf-8') as stream:
        for line_number, row in enumerate(csv.reader(stream), 1):
            if not row or all(not cell.strip() for cell in row):
                continue
            if row[0].strip().lower() == 'id':
                continue
            if len(row) < 8:
                raise ValueError(
                    f'Invalid waypoint CSV line {line_number}: expected at least 8 columns')
            try:
                identifier = int(row[0].strip())
                values = [float(cell) for cell in row[1:8]]
            except ValueError:
                raise ValueError(
                    f'Invalid waypoint CSV line {line_number}: non-numeric value') from None
            if not all(math.isfinite(value) for value in values):
                raise ValueError(
                    f'Invalid waypoint CSV line {line_number}: non-finite value')
            x, y, z, qx, qy, qz, qw = values
            try:
                qx, qy, qz, qw = _quaternion((qx, qy, qz, qw))
            except ValueError:
                raise ValueError(
                    f'Invalid waypoint CSV line {line_number}: bad quaternion') from None
            waypoints.append(Waypoint(identifier, x, y, z, qx, qy, qz, qw))
    return waypoints


def append_waypoint_csv(path, x, y, z, qx, qy, qz, qw):
    """Append the current robot pose to a CSV, creating its header if needed."""
    values = [x, y, z]
    if not all(math.isfinite(value) for value in values):
        raise ValueError('Waypoint position must be finite')
    qx, qy, qz, qw = _quaternion((qx, qy, qz, qw))
    path = Path(path)
    existing = []
    if path.exists() and path.stat().st_size:
        existing = read_waypoints(path)
    next_id = max((waypoint.id for waypoint in existing), default=-1) + 1
    path.parent.mkdir(parents=True, exist_ok=True)
    new_file = not path.exists() or path.stat().st_size == 0
    with open(path, 'a', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        if new_file:
            writer.writerow(HEADER)
        writer.writerow([next_id, x, y, z, qx, qy, qz, qw, ''])
    return Waypoint(next_id, x, y, z, qx, qy, qz, qw)
