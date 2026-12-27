"""Build the unarmed Gazebo Fortress world used by the navigation-only test."""

from itertools import groupby
from pathlib import Path
import re
from xml.etree import ElementTree

import yaml


def collision_rectangles(blocked, width, height):
    """Merge blocked cells into rectangles on exact grid boundaries."""
    active = {}
    for row in range(height + 1):
        spans = []
        column = 0
        for occupied, cells in groupby(blocked[row * width:(row + 1) * width]):
            end = column + sum(1 for _ in cells)
            if occupied:
                spans.append((column, end))
            column = end
        for first, last in sorted(active.keys() - set(spans)):
            yield first, last, active.pop((first, last)), row
        for span in spans:
            active.setdefault(span, row)


def add_box(link, name, center, size, color):
    for tag in ('collision', 'visual'):
        part = ElementTree.SubElement(link, tag, name=f'{name}_{tag}')
        ElementTree.SubElement(part, 'pose').text = ' '.join(map(str, (*center, 0, 0, 0)))
        geometry = ElementTree.SubElement(part, 'geometry')
        box = ElementTree.SubElement(geometry, 'box')
        ElementTree.SubElement(box, 'size').text = ' '.join(map(str, size))
        if tag == 'visual':
            material = ElementTree.SubElement(part, 'material')
            ElementTree.SubElement(material, 'ambient').text = color
            ElementTree.SubElement(material, 'diffuse').text = color


def add_visual_box(link, name, pose, size, color):
    pose6 = (*pose, 0, 0, 0) if len(pose) == 3 else pose
    part = ElementTree.SubElement(link, 'visual', name=f'{name}_visual')
    ElementTree.SubElement(part, 'pose').text = ' '.join(map(str, pose6))
    geometry = ElementTree.SubElement(part, 'geometry')
    box = ElementTree.SubElement(geometry, 'box')
    ElementTree.SubElement(box, 'size').text = ' '.join(map(str, size))
    material = ElementTree.SubElement(part, 'material')
    ElementTree.SubElement(material, 'ambient').text = color
    ElementTree.SubElement(material, 'diffuse').text = color


def add_visual_cylinder(link, name, pose, radius, length, color):
    part = ElementTree.SubElement(link, 'visual', name=f'{name}_visual')
    ElementTree.SubElement(part, 'pose').text = ' '.join(map(str, pose))
    geometry = ElementTree.SubElement(part, 'geometry')
    cyl = ElementTree.SubElement(geometry, 'cylinder')
    ElementTree.SubElement(cyl, 'radius').text = str(radius)
    ElementTree.SubElement(cyl, 'length').text = str(length)
    material = ElementTree.SubElement(part, 'material')
    ElementTree.SubElement(material, 'ambient').text = color
    ElementTree.SubElement(material, 'diffuse').text = color


def mobile_base(spawn_xy):
    x, y = spawn_xy
    import shutil
    src_mesh = (
        Path('/mnt/c/Users/zbh26/Documents/ChatGPT/robomaster/福大至诚rm算法组/RM_11_13')
        / '06_决策/robot_description/meshes/bb_sentry_visual.stl'
    )
    ascii_mesh = Path.home() / '.cache/rm2027_models/bb_sentry_visual.stl'
    if src_mesh.exists():
        ascii_mesh.parent.mkdir(parents=True, exist_ok=True)
        if not ascii_mesh.exists() or ascii_mesh.stat().st_size != src_mesh.stat().st_size:
            shutil.copy2(src_mesh, ascii_mesh)
    mesh_uri = f'file://{ascii_mesh}'
    wheel_x = 0.174
    wheel_y = 0.192
    wheel_r = 0.06
    wheel_w = 0.04
    model = ElementTree.fromstring(f"""
      <model name="offline_base" canonical_link="chassis">
        <pose>{x} {y} 0.002 0 0 0</pose>
        <link name="chassis">
          <inertial>
            <pose>0 0 0.16 0 0 0</pose>
            <mass>6.0</mass>
            <inertia><ixx>0.12</ixx><iyy>0.12</iyy><izz>0.18</izz></inertia>
          </inertial>
          <visual name="bb_sentry_mesh">
            <pose>0 0 0 0 0 0</pose>
            <geometry>
              <mesh>
                <uri>{mesh_uri}</uri>
                <scale>1 1 1</scale>
              </mesh>
            </geometry>
            <material>
              <ambient>0.24 0.30 0.38 1</ambient>
              <diffuse>0.28 0.36 0.46 1</diffuse>
              <specular>0.35 0.35 0.40 1</specular>
            </material>
          </visual>
        </link>
        <plugin filename="ignition-gazebo-velocity-control-system" name="gz::sim::systems::VelocityControl">
          <topic>/model/offline_base/cmd_vel</topic>
        </plugin>
        <plugin filename="ignition-gazebo-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
          <odom_frame>odom</odom_frame>
          <robot_base_frame>base_footprint</robot_base_frame>
          <odom_topic>/model/offline_base/odometry</odom_topic>
          <odom_publish_frequency>30</odom_publish_frequency>
        </plugin>
      </model>""")
    chassis = model.find("link[@name='chassis']")
    # 圆柱形底盘碰撞体抬离地面 (z_bottom=0.075m)，防止旋转时边角剐蹭高台墙面
    col = ElementTree.SubElement(chassis, 'collision', name='chassis_body_collision')
    ElementTree.SubElement(col, 'pose').text = '0 0 0.195 0 0 0'
    geom = ElementTree.SubElement(col, 'geometry')
    cyl = ElementTree.SubElement(geom, 'cylinder')
    ElementTree.SubElement(cyl, 'radius').text = '0.28'
    ElementTree.SubElement(cyl, 'length').text = '0.24'
    # 四角红方装甲板高亮点缀 (纯视觉辅助在顶视 Gazebo 中快速识别车体朝向)
    add_visual_box(chassis, 'armor_front_glow', (0.23, 0.0, 0.16), (0.018, 0.15, 0.06), '0.95 0.18 0.18 1')
    add_visual_box(chassis, 'armor_rear_glow', (-0.23, 0.0, 0.16), (0.018, 0.15, 0.06), '0.95 0.18 0.18 1')
    add_visual_box(chassis, 'lidar_accent_glow', (-0.036, 0.120, 0.407), (0.065, 0.065, 0.05), '0.12 0.88 0.56 1')
    # 4 个对称实体驱动轮 (前左/后左/前右/后右，匹配 bb哨兵改 四轮包络)
    wheel_specs = (
        ('front_left_wheel', wheel_x, wheel_y),
        ('rear_left_wheel', -wheel_x, wheel_y),
        ('front_right_wheel', wheel_x, -wheel_y),
        ('rear_right_wheel', -wheel_x, -wheel_y),
    )
    for wheel, wx, wy in wheel_specs:
        model.append(ElementTree.fromstring(f"""
          <link name="{wheel}">
            <pose>{wx} {wy} {wheel_r} -1.5707963268 0 0</pose>
            <inertial>
              <mass>0.30</mass>
              <inertia><ixx>0.00030</ixx><iyy>0.00030</iyy><izz>0.00054</izz></inertia>
            </inertial>
            <collision name="contact">
              <geometry><cylinder><radius>{wheel_r}</radius><length>{wheel_w}</length></cylinder></geometry>
              <surface>
                <friction>
                  <ode>
                    <mu>0.02</mu>
                    <mu2>0.02</mu2>
                  </ode>
                </friction>
              </surface>
            </collision>
            <visual name="tire">
              <geometry><cylinder><radius>{wheel_r}</radius><length>{wheel_w}</length></cylinder></geometry>
              <material><diffuse>0.14 0.14 0.16 1</diffuse></material>
            </visual>
          </link>"""))
        model.append(ElementTree.fromstring(f"""
          <joint name="{wheel}_joint" type="revolute">
            <parent>chassis</parent>
            <child>{wheel}</child>
            <axis><xyz>0 0 1</xyz></axis>
          </joint>"""))
    return model


def write_world(map_path: Path, world_path: Path, spawn_xy: tuple[float, float]) -> None:
    """Write a Gazebo world with the same blocked cells as the Nav2 fixture."""
    config = yaml.safe_load(map_path.read_text(encoding='utf-8'))
    image = (map_path.parent / config['image']).read_bytes()
    header = re.match(rb'P5\s+(?:#[^\r\n]*[\r\n]+\s*)*(\d+)\s+(\d+)\s+255(?:\r\n|\s)', image)
    if header is None:
        raise ValueError('Expected an 8-bit binary PGM')
    width, height = (int(value) for value in header.groups())
    pixels = image[header.end():]
    if len(pixels) != width * height:
        raise ValueError('Wrong number of PGM pixels')
    origin_x, origin_y, yaw = config['origin']
    if config['mode'] != 'trinary' or yaw != 0:
        raise ValueError('The fixture requires an axis-aligned trinary map')
    resolution = config['resolution']
    # Unknown cells are also blocked because the test disables Navfn allow_unknown.
    blocked = [(value if config['negate'] else 255 - value) / 255 >= config['free_thresh']
               for value in pixels]

    sdf = ElementTree.fromstring("""
      <sdf version="1.8">
        <world name="offline_3v3">
          <physics name="fixed_step" type="ignored">
            <max_step_size>0.002</max_step_size>
            <real_time_factor>1.0</real_time_factor>
          </physics>
          <plugin filename="ignition-gazebo-physics-system" name="gz::sim::systems::Physics"/>
          <plugin filename="ignition-gazebo-user-commands-system" name="gz::sim::systems::UserCommands"/>
          <plugin filename="ignition-gazebo-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
          <light name="sun" type="directional">
            <pose>0 0 8 0 0 0</pose>
            <diffuse>0.85 0.85 0.85 1</diffuse>
            <direction>-0.3 0.2 -0.9</direction>
          </light>
          <model name="map_geometry">
            <static>true</static>
            <link name="field"/>
          </model>
        </world>
      </sdf>""")
    world = sdf.find('world')
    field = world.find("model[@name='map_geometry']/link")
    field_size = width * resolution, height * resolution
    center = origin_x + field_size[0] / 2, origin_y + field_size[1] / 2
    add_box(field, 'floor', (*center, -0.05), (*field_size, 0.1), '0.65 0.65 0.65 1')
    # 3V3 场地功能区纯视觉高亮 (红蓝补给区 + 中央控制区)
    add_visual_box(field, 'red_supply_zone', (-4.75, 3.0, 0.003, 0, 0, 0), (2.5, 2.0, 0.006), '0.88 0.20 0.20 0.40')
    add_visual_box(field, 'blue_supply_zone', (4.75, -3.0, 0.003, 0, 0, 0), (2.5, 2.0, 0.006), '0.20 0.45 0.92 0.40')
    add_visual_cylinder(field, 'central_zone_vis', (0.0, 0.0, 0.004, 0, 0, 0), 1.15, 0.008, '0.95 0.78 0.18 0.45')
    for index, (left, right, top, bottom) in enumerate(collision_rectangles(blocked, width, height)):
        x = origin_x + (left + right) * resolution / 2
        y = origin_y + (height - (top + bottom) / 2) * resolution
        size = (right - left) * resolution, (bottom - top) * resolution, 0.38
        add_box(field, f'wall_{index}', (x, y, 0.19), size, '0.4 0.34 0.31 1')
    world.append(mobile_base(spawn_xy))
    ElementTree.indent(sdf, space='  ')
    ElementTree.ElementTree(sdf).write(world_path, encoding='utf-8', xml_declaration=True)
