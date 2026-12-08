import sys
import time
import types
import unittest
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

sys.dont_write_bytecode = True

# Offline stubs: Windows host has no rclpy / decision msgs.
adapters = Path(__file__).resolve().parents[1] / 'scripts' / 'adapters'
sys.path.insert(0, str(adapters))


def _install_stubs():
    if 'rclpy' in sys.modules:
        return

    class _Stamp:
        def __init__(self, sec=0, nanosec=0):
            self.sec = int(sec)
            self.nanosec = int(nanosec)

    class _Time:
        def __init__(self, nanoseconds=0):
            self.nanoseconds = int(nanoseconds)

        def to_msg(self):
            sec, nano = divmod(self.nanoseconds, 1_000_000_000)
            return _Stamp(sec, nano)

    class _Clock:
        def now(self):
            return _Time(0)

    class _Logger:
        def info(self, *args, **kwargs):
            pass

        def warning(self, *args, **kwargs):
            pass

    class _Node:
        def __init__(self, name):
            self._name = name

        def declare_parameter(self, name, value):
            return SimpleNamespace(value=value)

        def get_parameter(self, name):
            return SimpleNamespace(value=False)

        def get_logger(self):
            return _Logger()

        def get_clock(self):
            return _Clock()

        def create_subscription(self, *args, **kwargs):
            return None

        def create_publisher(self, *args, **kwargs):
            return None

        def create_timer(self, *args, **kwargs):
            return None

    rclpy = types.ModuleType('rclpy')
    node_mod = types.ModuleType('rclpy.node')
    node_mod.Node = _Node
    time_mod = types.ModuleType('rclpy.time')
    time_mod.Time = _Time
    qos_mod = types.ModuleType('rclpy.qos')
    qos_mod.qos_profile_sensor_data = object()
    rclpy.node = node_mod
    rclpy.time = time_mod
    rclpy.qos = qos_mod
    sys.modules['rclpy'] = rclpy
    sys.modules['rclpy.node'] = node_mod
    sys.modules['rclpy.time'] = time_mod
    sys.modules['rclpy.qos'] = qos_mod

    std_msgs = types.ModuleType('std_msgs')
    std_msgs_msg = types.ModuleType('std_msgs.msg')

    class UInt8MultiArray:
        pass

    std_msgs_msg.UInt8MultiArray = UInt8MultiArray
    std_msgs.msg = std_msgs_msg
    sys.modules['std_msgs'] = std_msgs
    sys.modules['std_msgs.msg'] = std_msgs_msg

    pkg = types.ModuleType('rm2027_decision')
    msg = types.ModuleType('rm2027_decision.msg')

    class TacticalObjective:
        RECOVERY = 0
        ZONE = 1
        DEFENCE = 2
        PATROL = 3

        def __init__(self):
            self.id = ''
            self.kind = 0
            self.owner = 0

    class DecisionState:
        VISION_LOST = 1
        VISION_DETECTING = 2
        VISION_TRACKING = 3
        VISION_TEMP_LOST = 4
        VISION_SWITCHING = 5
        VISION_UNKNOWN = 0

        def __init__(self):
            self.localization_stamp = _Stamp()
            self.localization_valid = False
            self.objectives_stamp = _Stamp()
            self.objectives_valid = False
            self.objectives = []

    class NavigationEvidence:
        def __init__(self):
            self.header = SimpleNamespace(stamp=_Stamp(), frame_id='map')
            self.localization_stamp = _Stamp()
            self.localization_valid = False
            self.objectives_stamp = _Stamp()
            self.objectives_valid = False
            self.objectives = []

    msg.TacticalObjective = TacticalObjective
    msg.DecisionState = DecisionState
    msg.NavigationEvidence = NavigationEvidence
    pkg.msg = msg
    sys.modules['rm2027_decision'] = pkg
    sys.modules['rm2027_decision.msg'] = msg

    # vision_feedback imported by adapter; keep import side-effect free.
    vision = types.ModuleType('vision_feedback')
    vision.FRESHNESS_NS = 500_000_000
    vision.VISION_PORT = 9871

    class VisionReceiver:
        def __init__(self, *args, **kwargs):
            raise OSError('disabled in unit test')

    vision.VisionReceiver = VisionReceiver
    sys.modules['vision_feedback'] = vision


_install_stubs()

from referee_state_adapter import Adapter
from rm2027_decision.msg import DecisionState, NavigationEvidence, TacticalObjective


def make_stamp(ns):
    sec, nano = divmod(int(ns), 1_000_000_000)
    return SimpleNamespace(sec=sec, nanosec=nano)


def make_objective(oid, kind, owner=0):
    obj = TacticalObjective()
    obj.id = oid
    obj.kind = kind
    obj.owner = owner
    return obj


class FillEvidenceTest(unittest.TestCase):
    def setUp(self):
        self.adapter = Adapter.__new__(Adapter)
        self.adapter.evidence = None
        self.adapter.sources = {}
        self.now_ns = 10_000_000_000
        self.mono = time.monotonic()

    def _seed_evidence(self, objectives, age_s=0.1):
        evidence = NavigationEvidence()
        stamp = make_stamp(self.now_ns - int(age_s * 1e9))
        evidence.header.stamp = stamp
        evidence.localization_stamp = stamp
        evidence.localization_valid = True
        evidence.objectives_stamp = stamp
        evidence.objectives_valid = True
        evidence.objectives = objectives
        self.adapter.evidence = evidence, self.mono - age_s

    def _seed_central_event(self, owner_code, age_s=0.2):
        # decode(0x0101) -> (owner_code, active); Adapter maps (1,2,3,0)[owner_code]
        stamp = make_stamp(self.now_ns - int(age_s * 1e9))
        self.adapter.sources[0x0101] = ((owner_code, 1), stamp, self.mono - age_s)

    def test_non_central_zone_enters_state(self):
        highland = make_objective('red_highland', TacticalObjective.ZONE, owner=0)
        recovery = make_objective('red_supply', TacticalObjective.RECOVERY, owner=0)
        self._seed_evidence([highland, recovery])
        out = DecisionState()
        self.adapter.fill_evidence(out, self.now_ns)
        ids = [obj.id for obj in out.objectives]
        self.assertEqual(ids, ['red_highland', 'red_supply'])
        self.assertTrue(out.objectives_valid)
        self.assertEqual(out.objectives[0].owner, 0)

    def test_central_zone_with_0x0101_updates_owner(self):
        central = make_objective('central_zone', TacticalObjective.ZONE, owner=0)
        self._seed_evidence([central])
        self._seed_central_event(1)  # -> owner 2 (ally)
        out = DecisionState()
        self.adapter.fill_evidence(out, self.now_ns)
        self.assertEqual(len(out.objectives), 1)
        self.assertEqual(out.objectives[0].id, 'central_zone')
        self.assertEqual(out.objectives[0].owner, 2)
        # evidence object itself must stay unchanged
        self.assertEqual(central.owner, 0)

    def test_central_zone_without_0x0101_is_kept(self):
        central = make_objective('central_zone', TacticalObjective.ZONE, owner=1)
        self._seed_evidence([central])
        out = DecisionState()
        self.adapter.fill_evidence(out, self.now_ns)
        self.assertEqual(len(out.objectives), 1)
        self.assertEqual(out.objectives[0].id, 'central_zone')
        self.assertEqual(out.objectives[0].owner, 1)


if __name__ == '__main__':
    unittest.main()
