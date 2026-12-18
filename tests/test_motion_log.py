import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from offline_preview.control import ControllerFrame
from pico_vr.motion_log import MotionLogger
from pico_vr.preview import load_pico_config

DT = 0.02


def frame(x):
    return ControllerFrame(stamp_ns=1, received_at_s=0.0, position=[x, 1, 0], quaternion_xyzw=[0, 0, 0, 1],
                           grip=1.0, tracking_valid=True, connected=True)


SNAPSHOT = {'state': 'FOLLOWING', 'reason': 'ok', 'q_deg': [0.0]*7, 'target_m': [0, 0, 0], 'flange_m': [0, 0, 0],
            'input': {'headset_yaw_deg': 0.0}, 'hardware_commands_sent': 3}


class MotionLogTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.settings = load_pico_config()['motion_log']
        self.logger = self.make_logger(self.settings)
        self.t, self.x, self.q = 0.0, 0.0, np.zeros(7)
        self.window = self.settings['window_s']

    def make_logger(self, settings):
        return MotionLogger(Path(self.tmp.name)/'motion', settings)

    def run_for(self, seconds, hand_speed=0.0, joint_speed_deg=0.0):
        for _ in range(round(seconds/DT)):
            self.t += DT
            self.x += hand_speed*DT
            self.q = self.q+np.deg2rad(joint_speed_deg)*DT
            self.logger.record(self.t, frame(self.x), SNAPSHOT, self.q, False)

    def segments(self):
        paths = sorted((Path(self.tmp.name)/'motion').glob('segment-*.jsonl')) if (Path(self.tmp.name)/'motion').exists() else []
        return [[json.loads(line) for line in path.read_text().splitlines()] for path in paths]

    def test_no_file_without_motion_or_with_jitter(self):
        self.run_for(5)
        self.run_for(5, hand_speed=0.005)          # 5 mm/s over 0.1 s is 0.5 mm, below the 5 mm threshold
        self.assertEqual(self.segments(), [])

    def test_hand_motion_starts_a_segment_of_the_configured_window(self):
        self.run_for(1)
        self.run_for(0.5, hand_speed=0.2)
        self.run_for(self.window*2)                 # stays still afterwards; the window must still close on time
        (segment,) = self.segments()
        header, rows = segment[0], segment[1:]
        self.assertEqual(header['trigger'], 'hand')
        self.assertAlmostEqual(rows[-1]['t'], self.window, delta=DT)
        self.assertGreater(len(rows), self.window/DT-2)
        for key in ('hand_position', 'hand_quaternion_xyzw', 'grip', 'q_command_deg', 'q_feedback_deg', 'lead_deg'):
            self.assertIn(key, rows[0])

    def test_arm_motion_alone_triggers(self):
        self.run_for(1)
        self.run_for(0.5, joint_speed_deg=10)
        self.run_for(self.window+1)
        self.assertEqual(self.segments()[0][0]['trigger'], 'arm')

    def test_shipped_config_logs_continuous_motion_back_to_back(self):
        self.assertEqual(self.settings['idle_s'], 0.0)
        self.run_for(1)
        self.run_for(self.window*2.5, hand_speed=0.1)   # one long movement: no gap in the record
        self.logger.close()
        self.assertEqual(len(self.segments()), 3)    # two full windows, and the half window left when the run ends

    def test_continuous_motion_is_one_segment_and_next_needs_a_pause(self):
        self.logger = self.make_logger({**self.settings, 'idle_s': 1.0})
        self.run_for(1)
        self.run_for(self.window*2.5, hand_speed=0.1)   # keeps moving through and past the first window
        self.assertEqual(len(self.segments()), 1)
        self.run_for(3)                             # stop for longer than idle_s: re-armed
        self.run_for(1, hand_speed=0.2)
        self.run_for(self.window+1)
        self.assertEqual(len(self.segments()), 2)

    def test_quick_restart_before_idle_does_not_open_new_segment(self):
        self.logger = self.make_logger({**self.settings, 'idle_s': 1.0})
        self.run_for(1)
        self.run_for(self.window*2, hand_speed=0.1)
        self.run_for(0.5)                           # shorter than idle_s
        self.run_for(1, hand_speed=0.2)
        self.assertEqual(len(self.segments()), 1)

    def test_close_flushes_partial_segment(self):
        self.run_for(1)
        self.run_for(3, hand_speed=0.2)
        self.logger.close()
        (segment,) = self.segments()
        self.assertGreater(len(segment), 50)


if __name__ == '__main__':
    unittest.main()
