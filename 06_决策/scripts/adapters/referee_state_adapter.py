#!/usr/bin/env python3
"""Normalize official referee data and local navigation evidence into DecisionState."""

from copy import deepcopy
import math
import os
import re
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import UInt8MultiArray

from referee_rx import OwnLife, Receiver, decode, prefer_observed_position, teammate_map_xy
from rm2027_decision.msg import DecisionState, NavigationEvidence, TacticalObjective
from vision_feedback import FRESHNESS_NS, VISION_PORT, VisionReceiver


UART_PATH = re.compile(r'/dev/(?:serial/by-id/[^/]+|tty(?:USB|ACM|S|AMA)[0-9]+|pts/[0-9]+)')
VISION_STATES = {
    'lost': DecisionState.VISION_LOST,
    'detecting': DecisionState.VISION_DETECTING,
    'tracking': DecisionState.VISION_TRACKING,
    'temp_lost': DecisionState.VISION_TEMP_LOST,
    'switching': DecisionState.VISION_SWITCHING,
    'unavailable': DecisionState.VISION_UNKNOWN,
}


def read_only_uart(path):
    import termios
    import tty

    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
    try:
        tty.setraw(fd, termios.TCSANOW)
        settings = termios.tcgetattr(fd)
        settings[2] &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE | termios.HUPCL
                         | getattr(termios, 'CRTSCTS', 0))
        settings[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
        settings[4] = settings[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        termios.tcflush(fd, termios.TCIFLUSH)
        return fd
    except termios.error as exc:
        os.close(fd)
        raise OSError(*exc.args) from exc


class Adapter(Node):
    def __init__(self):
        super().__init__('referee_state_adapter')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.uart = self.declare_parameter('referee_uart', '').value
        self.robot_id = self.declare_parameter('robot_id', 0).value
        vision_enabled = self.declare_parameter('vision_status', True).value
        if self.robot_id not in (0, 7, 107) or not self.map_frame:
            raise ValueError('Invalid robot ID or map frame')
        if self.uart and self.robot_id == 0:
            raise ValueError('Dedicated UART requires confirmed robot_id 7 or 107')
        if self.uart and not UART_PATH.fullmatch(self.uart):
            raise ValueError('Expected an explicit local referee UART device')
        self.receiver = Receiver()
        self.sources = {}
        self.evidence = None
        self.last_ros_time = None
        self.life = OwnLife()
        self.ally_peak_hp = {'heavy': 0, 'infantry': 0}
        self.fd = None
        self.uart_retry_at = 0.0
        self.uart_retry_delay = 1.0
        if not self.uart:
            self.create_subscription(UInt8MultiArray, 'referee_bytes',
                                     lambda msg: self.ingest(msg.data), qos_profile_sensor_data)
        self.create_subscription(NavigationEvidence, 'navigation_evidence',
                                 self.on_evidence, qos_profile_sensor_data)
        self.pub = self.create_publisher(DecisionState, 'state', 1)
        self.vision = None
        self.vision_receiver = None
        if vision_enabled and not self.get_parameter('use_sim_time').value:
            try:
                self.vision_receiver = VisionReceiver(VISION_PORT)
            except OSError as exc:
                self.get_logger().warning(f'Local vision status unavailable on UDP {VISION_PORT}: {exc}')
        self.timer = self.create_timer(0.05, self.tick)

    def reset_referee(self):
        self.receiver.buffer.clear()
        self.sources.clear()
        self.life = OwnLife()
        self.ally_peak_hp = {'heavy': 0, 'infantry': 0}

    def now(self):
        stamp = self.get_clock().now()
        if self.last_ros_time is not None and stamp.nanoseconds < self.last_ros_time:
            self.reset_referee()
            self.evidence = None
            self.vision = None
        self.last_ros_time = stamp.nanoseconds
        return stamp

    @staticmethod
    def stamp_ns(stamp):
        if not 0 <= stamp.nanosec < 1_000_000_000:
            return 0
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def on_evidence(self, evidence):
        now = self.now().nanoseconds
        stamp = self.stamp_ns(evidence.header.stamp)
        if evidence.header.frame_id != self.map_frame or not 0 < stamp <= now:
            return
        if self.evidence and stamp <= self.stamp_ns(self.evidence[0].header.stamp):
            return
        self.evidence = evidence, time.monotonic()

    def ingest(self, chunk):
        if len(chunk) > 4096:
            self.receiver.buffer.clear()
            return
        stamp = self.now()
        now = time.monotonic()
        for command, payload in self.receiver.feed(bytes(chunk)):
            data = decode(command, payload)
            game = self.recent(0x0001, stamp.nanoseconds, 2.0)
            if command == 0x0201:
                robot_id, hp, max_hp, _ = data[:4]
                previous_robot = self.sources.get(0x0201)
                if robot_id not in (7, 107) or (self.robot_id and self.robot_id != robot_id):
                    self.reset_referee()
                    return
                if previous_robot and previous_robot[0][0] != robot_id:
                    self.reset_referee()
                    return
                if not 0 < max_hp or hp > max_hp:
                    self.sources.pop(command, None)
                    self.life = OwnLife()
                    continue
                if game:
                    self.life.game(*game[0][:2])
                    self.life.robot(hp, now)
                else:
                    self.life = OwnLife()
            elif command == 0x0001:
                phase = data[:2]
                previous_phase = game[0][:2] if game else None
                if previous_phase != phase:
                    for expired in (0x0003, 0x0101, 0x0202, 0x0206, 0x0208, 0x0209, 0x020B):
                        self.sources.pop(expired, None)
                    self.ally_peak_hp = {'heavy': 0, 'infantry': 0}
                if previous_phase != phase and (previous_phase, phase) != ((4, 3), (4, 4)):
                    self.sources.pop(0x0201, None)
                    self.life = OwnLife()
                self.life.game(*phase)
            elif command == 0x0209 and game:
                self.life.supply_tag(data, now)
            self.sources[command] = data, stamp.to_msg(), now

    def recent(self, command, now, seconds):
        # 同时检查 ROS 时间和本机单调时间中的数据年龄。
        sample = self.sources.get(command)
        if sample is None:
            return None
        stamp = self.stamp_ns(sample[1])
        if (stamp > 0 and 0 <= time.monotonic() - sample[2] < seconds
                and 0 <= now - stamp < seconds * 1e9):
            return sample
        return None

    def fill_teammates(self, out, now):
        health = self.recent(0x0003, now, 1.2)
        observations = self.active_evidence()
        # 0x020B is 1 Hz; keep a slightly longer window than onboard observations.
        referee_pose = self.recent(0x020B, now, 2.0)
        for index, (name, ally) in enumerate((('heavy', out.heavy), ('infantry', out.infantry))):
            use_four = False
            if health:
                # 3V3 通常只有 3 号步兵；若 3 号为 0 而 4 号有血，则改用 4 号。
                use_four = name == 'infantry' and len(health[0]) > 5 and health[0][1] == 0 and health[0][5] > 0
                if use_four:
                    ally.hp = health[0][5]
                else:
                    ally.hp = health[0][index]
                ally.health_stamp = health[1]
                ally.health_valid = True
                if ally.hp == 0:
                    ally.life_state_valid, ally.weakened = True, False
                else:
                    self.ally_peak_hp[name] = max(self.ally_peak_hp[name], ally.hp)
                    ally.max_hp = self.ally_peak_hp[name]
                    ally.life_state_valid, ally.weakened = True, False
            observed = None
            if observations is not None:
                source = getattr(observations, name)
                if (source.position_valid and self.evidence_is_recent(source.position_stamp, observations, now, 1)
                        and math.isfinite(source.x) and math.isfinite(source.y)):
                    observed = (source.x, source.y, source.position_stamp)
            referee = None
            if referee_pose is not None:
                mapped = teammate_map_xy(referee_pose[0], name, use_four)
                if mapped is not None:
                    referee = (mapped[0], mapped[1], referee_pose[1])
            chosen = prefer_observed_position(observed, referee)
            if chosen is not None:
                ally.x, ally.y = chosen[0], chosen[1]
                ally.position_stamp, ally.position_valid = chosen[2], True
            if observations is None:
                continue
            source = getattr(observations, name)
            # 队友的最大血量和生命状态由本车观测确认。
            life_matches = (ally.hp == 0) == (source.hp == 0) and (ally.hp > 0 or not source.weakened)
            if (health and source.health_valid and source.life_state_valid and source.max_hp > 0
                    and self.evidence_is_recent(source.health_stamp, observations, now, 1)
                    and max(ally.hp, source.hp) <= source.max_hp and life_matches):
                ally.max_hp = source.max_hp
                ally.life_state_valid, ally.health_valid = True, True
                ally.weakened = source.weakened
                if self.stamp_ns(source.health_stamp) < self.stamp_ns(ally.health_stamp):
                    ally.health_stamp = source.health_stamp

    def evidence_is_recent(self, stamp, evidence, now, seconds):
        source_ns = self.stamp_ns(stamp)
        return (0 < source_ns <= self.stamp_ns(evidence.header.stamp)
                and 0 <= now - source_ns < seconds * 1e9)

    def active_evidence(self):
        if self.evidence and 0 <= time.monotonic() - self.evidence[1] < 1.0:
            return self.evidence[0]
        return None

    def fill_evidence(self, out, now):
        # 定位和任务证据保留各自的来源时间。
        evidence = self.active_evidence()
        if evidence is None:
            return
        out.localization_stamp = evidence.localization_stamp
        out.localization_valid = (evidence.localization_valid and
                                  self.evidence_is_recent(out.localization_stamp, evidence, now, 1))
        if (not evidence.objectives_valid or
                not self.evidence_is_recent(evidence.objectives_stamp, evidence, now, 3.5)):
            return
        event = self.recent(0x0101, now, 2.0)
        out.objectives_stamp = evidence.objectives_stamp
        for objective in evidence.objectives:
            if (objective.kind == TacticalObjective.ZONE
                    and objective.id == 'central_zone' and event):
                # 用裁判事件更新中央区的控制归属；其它 ZONE 与无 0x0101 时照常放行。
                objective = deepcopy(objective)
                objective.owner = (1, 2, 3, 0)[event[0][0]]
                objective.maintain_required = (objective.owner == 2)
                if self.stamp_ns(event[1]) < self.stamp_ns(out.objectives_stamp):
                    out.objectives_stamp = event[1]
            out.objectives.append(objective)
        out.objectives_valid = bool(out.objectives)

    def close_uart(self):
        if self.fd is not None:
            fd, self.fd = self.fd, None
            try:
                os.close(fd)
            except OSError as exc:
                self.get_logger().warning(f'Could not close referee UART: {exc}')

    def poll_uart(self):
        now = time.monotonic()
        if self.fd is None:
            if now < self.uart_retry_at:
                return
            try:
                self.fd = read_only_uart(self.uart)
            except OSError as exc:
                self.schedule_uart_retry(now)
                self.get_logger().warning(f'Waiting for referee UART: {exc}')
                return
            self.get_logger().info('Referee UART opened read-only')
        try:
            chunk = os.read(self.fd, 4096)
            if not chunk:
                raise OSError('End of referee UART input')
        except BlockingIOError:
            return
        except OSError as exc:
            self.get_logger().warning(f'Referee UART disconnected: {exc}')
            self.close_uart()
            # 重连后重新收集裁判帧和本车生命状态。
            self.reset_referee()
            self.schedule_uart_retry(now)
            return
        self.uart_retry_delay = 1.0
        self.ingest(chunk)

    def schedule_uart_retry(self, now):
        self.uart_retry_at = now + self.uart_retry_delay
        self.uart_retry_delay = min(5.0, 2 * self.uart_retry_delay)

    def fill_combat(self, out, now, robot):
        # 热量、弹量和受击来自 0x0202 / 0x0208 / 0x0206，热量上限来自 0x0201。
        heat = self.recent(0x0202, now, 0.75)
        ammo = self.recent(0x0208, now, 0.75)
        if robot and heat and ammo and len(robot[0]) > 4:
            out.heat = float(heat[0][1])
            out.heat_limit = float(robot[0][4])
            out.ammunition = ammo[0][0]
            stamps = (robot[1], heat[1], ammo[1])
            out.ammunition_stamp = min(stamps, key=self.stamp_ns)
            out.ammunition_valid = True
        hurt = self.recent(0x0206, now, 1.0)
        if hurt:
            out.hurt_armor_id, out.hurt_reason, out.hurt_sequence = hurt[0][:3]
            out.hurt_stamp = hurt[1]
            out.hurt_valid = True

    def fill_game(self, out, now):
        game = self.recent(0x0001, now, 2.0)
        if game is None:
            return
        (out.game_type, out.game_progress, out.stage_remaining_s), out.game_stamp, _ = game
        out.game_valid = True
        if (out.game_type, out.game_progress) != (4, 4):
            return
        scores = self.recent(0x0003, now, 1.2)
        if scores:
            out.ally_control_degree, out.enemy_control_degree = scores[0][3:5]
            out.control_degree_stamp = scores[1]
            out.control_degree_valid = True
        event = self.recent(0x0101, now, 2.0)
        if event:
            active = event[0][1]
            out.central_ally_active = bool(active & 1)
            out.central_enemy_active = bool(active & 2)
            out.central_activation_stamp = event[1]
            out.central_activation_valid = True

    def fill_vision(self, out, now):
        if self.vision_receiver is None:
            return
        try:
            sample = self.vision_receiver.poll()
        except OSError as exc:
            self.get_logger().warning(f'Local vision status read failed: {exc}')
            self.vision_receiver.close()
            self.vision_receiver = self.vision = None
            return
        wall = time.monotonic_ns()
        if sample is not None:
            # 用帧龄换算 ROS 时间，保留采集时刻。
            captured, state = sample
            stamp = now - (wall - captured)
            self.vision = (VISION_STATES[state], stamp, captured)
        if self.vision is not None:
            status, stamp, captured = self.vision
            if 0 < stamp <= now and 0 <= wall - captured < FRESHNESS_NS:
                out.vision_status = status
                out.vision_stamp = Time(nanoseconds=stamp).to_msg()
            else:
                self.vision = None

    def tick(self):
        # 把视觉、裁判和导航证据汇总为一条决策状态。
        if self.uart:
            self.poll_uart()
        stamp = self.now()
        now = stamp.nanoseconds
        out = DecisionState()
        out.header.stamp, out.header.frame_id = stamp.to_msg(), self.map_frame
        self.fill_vision(out, now)
        self.fill_game(out, now)
        robot = self.recent(0x0201, now, 0.75)
        if robot:
            status, out.robot_stamp, _ = robot
            _, out.hp, out.max_hp, chassis_power = status[:4]
            out.robot_valid = True
            out.life_state_valid = self.life.known
            out.weakened = self.life.weakened
            out.manual_override = not chassis_power and out.hp > 0
            if self.robot_id in (7, 107):
                out.team_color = DecisionState.TEAM_RED if self.robot_id == 7 else DecisionState.TEAM_BLUE
            elif status[0] in (7, 107):
                out.team_color = DecisionState.TEAM_RED if status[0] == 7 else DecisionState.TEAM_BLUE
            if len(status) > 5:
                out.shooter_enabled = bool(status[5]) and out.hp > 0 and out.life_state_valid
        self.fill_combat(out, now, robot)
        self.fill_teammates(out, now)
        self.fill_evidence(out, now)
        self.pub.publish(out)

    def destroy_node(self):
        self.close_uart()
        if self.vision_receiver is not None:
            self.vision_receiver.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = Adapter()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
