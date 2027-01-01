"""SP command/status codec used by the navigation gimbal scan bridge."""
from dataclasses import dataclass
import math
import struct

SP_COMMAND_SIZE = 29
SP_STATUS_SIZE = 43
SP_COMMAND_MODE_IDLE = 0
SP_COMMAND_MODE_CONTROL = 1


def sp_crc(payload):
    """CRC-16/CCITT reversed, init 0xffff, polynomial 0x8408."""
    crc = 0xFFFF
    for byte in payload:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def pack_command(yaw, pitch, mode=SP_COMMAND_MODE_CONTROL,
                 yaw_vel=0.0, yaw_acc=0.0, pitch_vel=0.0, pitch_acc=0.0):
    """Pack a 29-byte SP command; only bounded, finite values are emitted."""
    # Keep the wire order identical to SP_Command in the gimbal firmware:
    # yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc.
    floats = (yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc)
    if mode not in (0, 1, 2) or not all(math.isfinite(float(v)) for v in floats):
        raise ValueError("invalid SP command")
    if abs(yaw) > math.pi + 1e-6 or abs(pitch) > math.pi / 2.0 + 1e-6:
        raise ValueError("SP target angle out of range")
    body = struct.pack("<2sB6f", b"SP", mode, *[float(v) for v in floats])
    return body + struct.pack("<H", sp_crc(body))


def pack_release():
    """Idle command with safe zero targets; does not request control/fire."""
    return pack_command(0.0, 0.0, mode=SP_COMMAND_MODE_IDLE)


@dataclass(frozen=True)
class SpStatus:
    mode: int
    q: tuple
    yaw: float
    yaw_vel: float
    pitch: float
    pitch_vel: float
    bullet_speed: float
    bullet_count: int


class SpStatusParser:
    """Incremental parser for 43-byte status frames arriving on the SP proxy."""

    def __init__(self):
        self.buffer = bytearray()

    def reset(self):
        self.buffer.clear()

    def feed(self, data):
        self.buffer.extend(data)
        result = []
        while True:
            start = self.buffer.find(b"SP")
            if start < 0:
                # Keep a trailing 'S'; the next read may complete the marker.
                if self.buffer.endswith(b"S"):
                    self.buffer[:] = b"S"
                else:
                    self.buffer.clear()
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < SP_STATUS_SIZE:
                break
            frame = bytes(self.buffer[:SP_STATUS_SIZE])
            if sp_crc(frame[:-2]) != struct.unpack_from("<H", frame, -2)[0]:
                del self.buffer[0]
                continue
            try:
                fields = struct.unpack("<2sB9fH", frame[:-2])
            except struct.error:
                del self.buffer[0]
                continue
            values = fields[2:11]
            if not all(math.isfinite(v) for v in values):
                del self.buffer[:SP_STATUS_SIZE]
                continue
            result.append(SpStatus(mode=fields[1], q=tuple(fields[2:6]),
                                   yaw=fields[6], yaw_vel=fields[7],
                                   pitch=fields[8], pitch_vel=fields[9],
                                   bullet_speed=fields[10], bullet_count=fields[11]))
            del self.buffer[:SP_STATUS_SIZE]
        return result


def target_world_yaw(status_yaw, joint_yaw, relative_offset):
    """SP absolute heading for a desired gimbal angle relative to chassis.

    The firmware's SP yaw is an inertial IMU heading.  ``status_yaw`` and the
    calibrated encoder ``joint_yaw`` are fresh, independent measurements, so
    their difference is the chassis heading in the SP world frame.  Adding the
    requested relative offset yields the world target, including when the
    chassis rotates underneath a stabilized gimbal.
    """
    values = (float(status_yaw), float(joint_yaw), float(relative_offset))
    if not all(math.isfinite(v) for v in values):
        raise ValueError("target angles must be finite")
    return float((status_yaw - joint_yaw + relative_offset + math.pi)
                 % (2.0 * math.pi) - math.pi)
