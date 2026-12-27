"""Generate the RMUL 2027 3V3 completeness test Gazebo Fortress world (.sdf),
matching 2D Nav2 occupancy map (.pgm/.yaml), and official S-slalom waypoints.

Strictly follows the official RMUL 2027 Wiki diagram (1970940):
  6 staggered positions, 2 columns spaced 6.0 m horizontally,
  6 rows spaced 1.0 m vertically (total span 6.0 m x 5.0 m):
    Start  : (0.0, 0.0)   (green 0.80 x 0.80 m pad)
    Marker1: (6.0, 1.0)   (solid 0.30 x 0.30 x 0.40 m block, rotated 45 deg)
    Marker2: (0.0, 2.0)   (solid 0.30 x 0.30 x 0.40 m block, rotated 45 deg)
    Marker3: (6.0, 3.0)   (solid 0.30 x 0.30 x 0.40 m block, rotated 45 deg)
    Marker4: (0.0, 4.0)   (solid 0.30 x 0.30 x 0.40 m block, rotated 45 deg)
    Finish : (6.0, 5.0)   (blue  0.80 x 0.80 m pad)

Arena outer frame: x in [-2.5, 8.5] (11.0 m), y in [-1.5, 6.5] (8.0 m).
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from xml.etree import ElementTree

HERE = Path(__file__).resolve().parent
DECISION_ROOT = HERE.parents[1]
TEST_DIR = DECISION_ROOT / "test"
if str(TEST_DIR) not in sys.path:
    sys.path.insert(0, str(TEST_DIR))

from gazebo_world_fixture import (  # noqa: E402
    add_box,
    add_visual_box,
    mobile_base,
)

# Outer arena geometry (11.0 m x 8.0 m)
X_MIN, X_MAX = -2.5, 8.5
Y_MIN, Y_MAX = -1.5, 6.5
WIDTH_M = X_MAX - X_MIN
HEIGHT_M = Y_MAX - Y_MIN
WALL_THICKNESS = 0.10
WALL_HEIGHT = 0.40
RESOLUTION = 0.05

# Official RMUL 2027 6m x 1m staggered positions
START_XY = (0.0, 0.0)
FINISH_XY = (6.0, 5.0)
SLALOM_MARKERS = [
    ("marker_1", (6.0, 1.0)),
    ("marker_2", (0.0, 2.0)),
    ("marker_3", (6.0, 3.0)),
    ("marker_4", (0.0, 4.0)),
]
BLOCK_SIZE = (0.30, 0.30, 0.40)  # 30 cm x 30 cm x 40 cm
BLOCK_YAW = math.pi / 4.0        # 45 deg diamond orientation matching official diagram

# Official dashed S-slalom path (outer side around every marker)
SLALOM_WAYPOINTS = [
    # (x, y, yaw_rad)
    (0.00, 0.00, 0.0),
    (3.00, 0.05, 0.0),
    (6.20, 0.05, 0.3),
    (7.05, 1.00, math.pi / 2),
    (6.15, 1.75, math.pi),
    (3.00, 1.50, math.pi),
    (-0.20, 1.25, math.pi),
    (-1.05, 2.00, math.pi / 2),
    (-0.15, 2.75, 0.0),
    (3.00, 2.50, 0.0),
    (6.20, 2.25, 0.3),
    (7.05, 3.00, math.pi / 2),
    (6.15, 3.75, math.pi),
    (3.00, 3.50, math.pi),
    (-0.20, 3.25, math.pi),
    (-1.05, 4.00, math.pi / 2),
    (-0.15, 4.85, 0.0),
    (6.00, 5.00, 0.0),
]


def add_rotated_box(link, name, pose, size, color) -> None:
    pose6 = (*pose, 0.0, 0.0, 0.0) if len(pose) == 3 else pose
    for tag in ("collision", "visual"):
        part = ElementTree.SubElement(link, tag, name=f"{name}_{tag}")
        ElementTree.SubElement(part, "pose").text = " ".join(f"{v:.6f}" for v in pose6)
        geometry = ElementTree.SubElement(part, "geometry")
        box = ElementTree.SubElement(geometry, "box")
        ElementTree.SubElement(box, "size").text = " ".join(f"{v:.6f}" for v in size)
        if tag == "visual":
            material = ElementTree.SubElement(part, "material")
            ElementTree.SubElement(material, "ambient").text = color
            ElementTree.SubElement(material, "diffuse").text = color


def add_visual_segment(link, name, p1, p2, width=0.03, height=0.004, color="0.95 0.95 0.95 0.85") -> None:
    x1, y1 = p1
    x2, y2 = p2
    dx, dy = x2 - x1, y2 - y1
    length = math.hypot(dx, dy)
    if length < 1e-6:
        return
    cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
    yaw = math.atan2(dy, dx)
    add_visual_box(link, name, (cx, cy, height / 2.0, 0.0, 0.0, yaw), (length, width, height), color)


def build_sdf(world_path: Path) -> None:
    sdf = ElementTree.fromstring("""
      <sdf version="1.8">
        <world name="rmul2027_completeness_test">
          <physics name="fixed_step" type="ignored">
            <max_step_size>0.002</max_step_size>
            <real_time_factor>1.0</real_time_factor>
          </physics>
          <plugin filename="ignition-gazebo-physics-system" name="gz::sim::systems::Physics"/>
          <plugin filename="ignition-gazebo-user-commands-system" name="gz::sim::systems::UserCommands"/>
          <plugin filename="ignition-gazebo-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
          <light name="sun" type="directional">
            <pose>3 2.5 12 0 0 0</pose>
            <diffuse>0.92 0.92 0.92 1</diffuse>
            <specular>0.2 0.2 0.2 1</specular>
            <direction>-0.25 0.20 -0.95</direction>
          </light>
          <model name="completeness_arena">
            <static>true</static>
            <link name="field"/>
          </model>
        </world>
      </sdf>""")

    world = sdf.find("world")
    field = world.find("model[@name='completeness_arena']/link")

    # Floor (top surface at z = 0)
    cx = (X_MIN + X_MAX) / 2.0
    cy = (Y_MIN + Y_MAX) / 2.0
    add_box(field, "floor", (cx, cy, -0.05), (WIDTH_M, HEIGHT_M, 0.10), "0.34 0.36 0.40 1")

    # Perimeter walls (collision + visual)
    half_t = WALL_THICKNESS / 2.0
    wz = WALL_HEIGHT / 2.0
    add_box(field, "wall_north", (cx, Y_MAX + half_t, wz), (WIDTH_M + 2 * WALL_THICKNESS, WALL_THICKNESS, WALL_HEIGHT), "0.56 0.58 0.62 1")
    add_box(field, "wall_south", (cx, Y_MIN - half_t, wz), (WIDTH_M + 2 * WALL_THICKNESS, WALL_THICKNESS, WALL_HEIGHT), "0.56 0.58 0.62 1")
    add_box(field, "wall_west", (X_MIN - half_t, cy, wz), (WALL_THICKNESS, HEIGHT_M, WALL_HEIGHT), "0.56 0.58 0.62 1")
    add_box(field, "wall_east", (X_MAX + half_t, cy, wz), (WALL_THICKNESS, HEIGHT_M, WALL_HEIGHT), "0.56 0.58 0.62 1")

    # Start & Finish rectangular zones (0.80 m x 0.80 m)
    add_visual_box(field, "slalom_start_pad", (*START_XY, 0.003), (0.80, 0.80, 0.006), "0.18 0.78 0.32 0.85")
    add_visual_box(field, "slalom_finish_pad", (*FINISH_XY, 0.003), (0.80, 0.80, 0.006), "0.18 0.52 0.92 0.85")

    # 4 turning markers: 30 cm x 30 cm x 40 cm solid diamond blocks (rotated 45 deg)
    for name, (mx, my) in SLALOM_MARKERS:
        add_rotated_box(
            field,
            name,
            (mx, my, BLOCK_SIZE[2] / 2.0, 0.0, 0.0, BLOCK_YAW),
            BLOCK_SIZE,
            "0.96 0.44 0.10 1",
        )
        # White top border marker for clear visibility from top-down camera
        add_visual_box(
            field,
            f"{name}_top",
            (mx, my, BLOCK_SIZE[2] + 0.003, 0.0, 0.0, BLOCK_YAW),
            (0.22, 0.22, 0.006),
            "0.98 0.98 0.98 1",
        )

    # Spawn shaobing sentry robot at the start pad facing +X
    world.append(mobile_base(START_XY))

    ElementTree.indent(sdf, space="  ")
    ElementTree.ElementTree(sdf).write(world_path, encoding="utf-8", xml_declaration=True)


def build_pgm_and_yaml(pgm_path: Path, yaml_path: Path) -> None:
    width = int(round(WIDTH_M / RESOLUTION))
    height = int(round(HEIGHT_M / RESOLUTION))
    grid = bytearray([254] * (width * height))

    def set_cell(ix: int, iy: int, val: int) -> None:
        if 0 <= ix < width and 0 <= iy < height:
            row = height - 1 - iy
            grid[row * width + ix] = val

    def mark_diamond(cx: float, cy: float, half_side: float) -> None:
        # 45-degree rotated square: |dx| + |dy| <= half_side * sqrt(2)
        lim = half_side * math.sqrt(2.0)
        x0 = max(0, int(math.floor((cx - lim - X_MIN) / RESOLUTION)))
        x1 = min(width - 1, int(math.ceil((cx + lim - X_MIN) / RESOLUTION)))
        y0 = max(0, int(math.floor((cy - lim - Y_MIN) / RESOLUTION)))
        y1 = min(height - 1, int(math.ceil((cy + lim - Y_MIN) / RESOLUTION)))
        for iy in range(y0, y1 + 1):
            wy = Y_MIN + (iy + 0.5) * RESOLUTION
            for ix in range(x0, x1 + 1):
                wx = X_MIN + (ix + 0.5) * RESOLUTION
                if abs(wx - cx) + abs(wy - cy) <= lim:
                    set_cell(ix, iy, 0)

    for ix in range(width):
        set_cell(ix, 0, 0)
        set_cell(ix, height - 1, 0)
    for iy in range(height):
        set_cell(0, iy, 0)
        set_cell(width - 1, iy, 0)

    for _, (mx, my) in SLALOM_MARKERS:
        mark_diamond(mx, my, BLOCK_SIZE[0] / 2.0)

    header = f"P5\n# RMUL 2027 3V3 official 6m x 1m S-slalom (30cm x 30cm diamond blocks)\n{width} {height}\n255\n".encode("ascii")
    pgm_path.write_bytes(header + bytes(grid))

    yaml_text = (
        f"image: {pgm_path.name}\n"
        "mode: trinary\n"
        f"resolution: {RESOLUTION}\n"
        f"origin: [{X_MIN}, {Y_MIN}, 0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n"
    )
    yaml_path.write_text(yaml_text, encoding="utf-8", newline="\n")


def build_waypoints_csv(csv_path: Path) -> None:
    lines = ["id,pose_x,pose_y,pose_z,rot_x,rot_y,rot_z,rot_w,command"]
    for idx, (x, y, yaw) in enumerate(SLALOM_WAYPOINTS):
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)
        lines.append(f"{idx},{x:.3f},{y:.3f},0.0,0.0,0.0,{qz:.6f},{qw:.6f},0")
    csv_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def main() -> None:
    world_path = HERE / "rmul2027_completeness_test.sdf"
    pgm_path = HERE / "rmul2027_completeness_test.pgm"
    yaml_path = HERE / "rmul2027_completeness_test.yaml"
    csv_path = HERE / "slalom_waypoints.csv"

    build_sdf(world_path)
    build_pgm_and_yaml(pgm_path, yaml_path)
    build_waypoints_csv(csv_path)

    print(f"Generated: {world_path}")
    print(f"Generated: {pgm_path}")
    print(f"Generated: {yaml_path}")
    print(f"Generated: {csv_path}")


if __name__ == "__main__":
    main()
