import sys
import unittest
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts' / 'adapters'))

from match_bag_recorder import decide_recording_action


class MatchBagRecorderTest(unittest.TestCase):
    def test_starts_on_countdown_or_running(self):
        self.assertEqual(decide_recording_action(False, True, 0), 'noop')
        self.assertEqual(decide_recording_action(False, True, 1), 'noop')
        self.assertEqual(decide_recording_action(False, True, 2), 'noop')
        self.assertEqual(decide_recording_action(False, True, 3), 'start')
        self.assertEqual(decide_recording_action(False, True, 4), 'start')

    def test_stops_on_settling_or_reset(self):
        self.assertEqual(decide_recording_action(True, True, 3), 'noop')
        self.assertEqual(decide_recording_action(True, True, 4), 'noop')
        self.assertEqual(decide_recording_action(True, True, 5), 'stop')
        self.assertEqual(decide_recording_action(True, True, 0), 'stop')

    def test_invalid_game_state_never_stops_recording(self):
        self.assertEqual(decide_recording_action(False, False, 3), 'noop')
        self.assertEqual(decide_recording_action(True, False, 5), 'noop')
        self.assertEqual(decide_recording_action(True, False, 0), 'noop')


if __name__ == '__main__':
    unittest.main()
