"""joint_move: ramp maths and a full main() run against a fake arm on a fake clock (no hardware)."""
from contextlib import redirect_stdout
from copy import deepcopy
import io
import json
from pathlib import Path
import signal
import sys
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from marvin_arm import joint_move
from marvin_arm.model import MarvinModel
from marvin_arm.robot import MarvinRobot
from marvin_arm.sdk import load_profile


class FakeClock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakeArm:
    """Backend whose joints follow every command at once, or ignore them (follow=False)."""
    def __init__(self, q, follow=True):
        self.q, self.follow, self.calls, self.sent = np.asarray(q, dtype=float), follow, [], []
        profile = load_profile()
        self.info = {'type': 1017, 'dof': 7, 'controller_version': 100343024, 'arm': 'B',
                     'sdk_version': 100343014, 'state': 0, 'error': 0}
        self.controller = {key: deepcopy(profile[key]) for key in
                           ('dh_alpha_a_d_theta', 'flange_alpha_a_d_theta', 'joint_limits_deg')}

    def connect(self): self.calls.append('connect')
    def identity(self): return self.info
    def controller_model(self): return self.controller
    def read_joints(self): return self.q.tolist()
    def start_servo(self, period, hold, mode='impedance'): self.calls.append('start_servo'); self.mode = mode
    def motion_error(self): return None
    def stop_servo(self): self.calls.append('stop_servo')
    def disconnect(self): self.calls.append('disconnect')

    def send_joints(self, q):
        self.sent.append(list(q))
        if self.follow:
            self.q = np.asarray(q, dtype=float)


class RampTests(unittest.TestCase):
    def test_fraction_is_smooth_and_bounded(self):
        self.assertEqual(joint_move.ramp_fraction(-1, 3), 0)
        self.assertEqual(joint_move.ramp_fraction(0, 3), 0)
        self.assertAlmostEqual(joint_move.ramp_fraction(1.5, 3), .5)
        self.assertEqual(joint_move.ramp_fraction(3, 3), 1)
        self.assertEqual(joint_move.ramp_fraction(9, 3), 1)
        values = [joint_move.ramp_fraction(t, 3) for t in np.arange(0, 3, .01)]
        self.assertTrue(np.all(np.diff(values) >= 0))

    def test_peak_speed_of_the_ramp_matches_the_limit_ramp(self):
        delta = np.deg2rad(20)
        ramp = joint_move.limit_ramp_s(delta, .5)
        times = np.arange(0, ramp, .001)
        speed = np.diff([delta*joint_move.ramp_fraction(t, ramp) for t in times])/.001
        self.assertAlmostEqual(float(speed.max()), .5, delta=.005)


class RunTests(unittest.TestCase):
    def run_main(self, arm, *argv):
        clock, out = FakeClock(), io.StringIO()
        model = MarvinModel()
        fake_time = SimpleNamespace(monotonic=clock, sleep=clock.sleep)
        previous = signal.getsignal(signal.SIGTERM)
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(joint_move, 'ROOT', Path(tmp)), \
                patch.object(joint_move, 'time', fake_time), \
                patch.object(joint_move, 'announce_enable'), \
                patch.object(joint_move, 'MarvinModel', return_value=model), \
                patch.object(joint_move, 'MarvinRobot', lambda m: MarvinRobot(m, arm, clock)), \
                patch.object(sys, 'argv', ['joint_move', *argv]), redirect_stdout(out):
            try:
                joint_move.main()
            finally:
                signal.signal(signal.SIGTERM, previous)
            logs = sorted(Path(tmp).glob('artifacts/marvin/move-*.json'))
            log = json.loads(logs[-1].read_text(encoding='utf-8')) if logs else None
        return out.getvalue(), log

    def test_moves_one_joint_by_the_angle_and_stops_there(self):
        arm = FakeArm(np.zeros(7))
        output, log = self.run_main(arm, '--joint', '1', '--delta-deg', '20', '--hold-s', '1')
        self.assertEqual(arm.calls[-2:], ['stop_servo', 'disconnect'])
        last = np.rad2deg(arm.sent[-1])
        self.assertAlmostEqual(last[0], 20, places=6)
        np.testing.assert_allclose(last[1:], 0, atol=1e-9)
        self.assertAlmostEqual(np.rad2deg(arm.q[0]), 20, places=6)
        self.assertAlmostEqual(log['final_deg'][0], 20, places=3)
        self.assertIn('最终读数', output)
        # never faster than the per-joint speed limit, and only joint 1 ever moves
        steps = np.abs(np.diff(np.array(arm.sent), axis=0))
        self.assertLessEqual(steps[:, 0].max(), .5*.04+1e-9)
        self.assertEqual(steps[:, 1:].max(), 0)

    def run_main_spy(self, arm, *argv):
        """Like run_main but with the real MarvinModel, recording which models were built."""
        models, clock, out = [], FakeClock(), io.StringIO()
        real = MarvinModel

        def build(profile=None):
            models.append(real(profile))
            return models[-1]
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(joint_move, 'ROOT', Path(tmp)), \
                patch.object(joint_move, 'time', SimpleNamespace(monotonic=clock, sleep=clock.sleep)), \
                patch.object(joint_move, 'announce_enable'), \
                patch.object(joint_move, 'MarvinModel', build), \
                patch.object(joint_move, 'MarvinRobot', lambda m: MarvinRobot(m, arm, clock)), \
                patch.object(sys, 'argv', ['joint_move', *argv]), redirect_stdout(out):
            joint_move.main()
        return out.getvalue(), models

    def test_the_left_arm_option_moves_arm_a_with_the_left_model(self):
        profile = load_profile()
        arm = FakeArm(np.deg2rad(profile['left_home_deg']))
        arm.info['arm'] = 'A'
        output, models = self.run_main_spy(arm, '--arm', 'A', '--joint', '7', '--delta-deg', '5', '--hold-s', '1')
        self.assertEqual(models[0].profile['arm'], 'A')
        self.assertEqual(models[0].up_sign, -1)
        last = np.rad2deg(arm.sent[-1])
        self.assertAlmostEqual(last[6], profile['left_home_deg'][6]+5, places=6)
        np.testing.assert_allclose(last[:6], profile['left_home_deg'][:6], atol=1e-9)
        self.assertIn('左臂 A关节移动', output)
        self.assertEqual(arm.calls[-2:], ['stop_servo', 'disconnect'])

    def test_the_right_arm_is_still_the_default(self):
        arm = FakeArm(np.zeros(7))
        output, models = self.run_main_spy(arm, '--joint', '1', '--delta-deg', '5', '--hold-s', '1')
        self.assertEqual(models[0].profile['arm'], 'B')
        self.assertIn('右臂 B关节移动', output)

    def test_negative_delta_goes_the_other_way(self):
        arm = FakeArm(np.deg2rad([20, 0, 0, 0, 0, 0, 0]))
        self.run_main(arm, '--joint', '1', '--delta-deg', '-20', '--hold-s', '1')
        self.assertAlmostEqual(np.rad2deg(arm.q[0]), 0, places=6)

    def test_arm_that_does_not_follow_is_stopped_and_released(self):
        arm = FakeArm(np.zeros(7), follow=False)
        output, log = self.run_main(arm, '--joint', '1', '--delta-deg', '20', '--hold-s', '1')
        self.assertIn('落后指令', output)
        self.assertEqual(arm.calls[-2:], ['stop_servo', 'disconnect'])
        self.assertLess(max(abs(c[0]) for _, c in log['commands']), 20)

    def test_target_beyond_soft_limit_never_enables(self):
        arm = FakeArm(np.deg2rad([160, 0, 0, 0, 0, 0, 0]))
        output, _ = self.run_main(arm, '--joint', '1', '--delta-deg', '20')
        self.assertIn('超出软限位', output)
        self.assertNotIn('start_servo', arm.calls)
        self.assertEqual(arm.sent, [])

    def test_arm_already_enabled_is_refused_before_asking(self):
        arm = FakeArm(np.zeros(7))
        arm.info['state'] = 1
        ask = []
        with patch.object(joint_move, 'announce_enable', side_effect=lambda *a: ask.append(a)):
            clock, out = FakeClock(), io.StringIO()
            with patch.object(joint_move, 'time', SimpleNamespace(monotonic=clock, sleep=clock.sleep)), \
                    patch.object(joint_move, 'MarvinRobot', lambda m: MarvinRobot(m, arm, clock)), \
                    patch.object(sys, 'argv', ['joint_move', '--joint', '1', '--delta-deg', '20']), \
                    redirect_stdout(out):
                previous = signal.getsignal(signal.SIGTERM)
                try:
                    joint_move.main()
                finally:
                    signal.signal(signal.SIGTERM, previous)
        self.assertEqual(ask, [])
        self.assertNotIn('start_servo', arm.calls)
        self.assertNotIn('stop_servo', arm.calls)
        self.assertEqual(arm.sent, [])
        self.assertIn('位置跟随', out.getvalue())
        self.assertIn('没有切换机械臂状态', out.getvalue())
        self.assertNotIn('下伺服（抱闸）并断开', out.getvalue())

    def test_absolute_target_moves_all_joints_together_and_stops_there(self):
        arm = FakeArm(np.zeros(7))
        output, log = self.run_main(arm, '--to', '[90, 90, -90.0, -90, 0.0,0, 0.0]', '--hold-s', '1')
        goal = [90, 90, -90, -90, 0, 0, 0]
        np.testing.assert_allclose(np.rad2deg(arm.sent[-1]), goal, atol=1e-6)
        np.testing.assert_allclose(log['final_deg'], goal, atol=1e-3)
        self.assertEqual(arm.calls[-2:], ['stop_servo', 'disconnect'])
        self.assertIn('最大偏差', output)
        sent = np.array(arm.sent)
        steps = np.abs(np.diff(sent, axis=0))
        self.assertLessEqual(steps.max(), .5*.04+1e-9)
        # one straight line in joint space: every command is start + s*(goal-start) with s rising
        fractions = sent[:, 0]/np.deg2rad(90)
        np.testing.assert_allclose(sent, np.outer(fractions, np.deg2rad(goal)), atol=1e-9)
        self.assertTrue(np.all(np.diff(fractions) >= -1e-12))
        self.assertGreaterEqual(log['ramp_s'], 2*joint_move.limit_ramp_s(np.deg2rad(90), .5)-1e-9)

    def test_absolute_target_accepts_separate_words(self):
        arm = FakeArm(np.zeros(7))
        self.run_main(arm, '--to', '10', '0', '0', '-10', '0', '0', '0', '--hold-s', '.5')
        np.testing.assert_allclose(np.rad2deg(arm.q), [10, 0, 0, -10, 0, 0, 0], atol=1e-6)

    def test_absolute_target_outside_limits_or_too_far_never_enables(self):
        for start, goal, message in (([0]*7, '0,0,0,70,0,0,0', '软限位'),
                                     ([0]*7, '130,0,0,0,0,0,0', '分两次'),
                                     ([0]*7, '0,0,0,0,0,0,0', '已经在目标')):
            with self.subTest(goal=goal):
                arm = FakeArm(np.deg2rad(start))
                output, _ = self.run_main(arm, '--to', goal)
                self.assertIn(message, output)
                self.assertNotIn('start_servo', arm.calls)
                self.assertEqual(arm.sent, [])

    def test_ramp_too_fast_for_the_speed_limit_never_enables(self):
        arm = FakeArm(np.zeros(7))
        output, _ = self.run_main(arm, '--joint', '1', '--delta-deg', '20', '--ramp-s', '1')
        self.assertIn('--ramp-s 至少', output)
        self.assertNotIn('start_servo', arm.calls)

    def test_argument_limits(self):
        # all rejected by argparse before anything connects
        for argv in (['--joint', '1', '--delta-deg', '31'], ['--joint', '1', '--delta-deg', '0'],
                     ['--joint', '8', '--delta-deg', '5'], ['--joint', '1'],
                     ['--joint', '1', '--delta-deg', '20', '--hold-s', '30'],
                     ['--to', '1,2,3'], ['--to', '0,0,0,0,0,0,nan'], ['--to', '0,0,0,0,0,0,0', '--delta-deg', '5'],
                     ['--to', '0,0,0,0,0,0,0', '--joint', '1'], ['--delta-deg', '5'],
                     ['--joint', '1', '--delta-deg', '5', '--ramp-s', '0']):
            with self.subTest(argv=argv), patch.object(sys, 'argv', ['joint_move', *argv]), \
                    redirect_stdout(io.StringIO()), patch('sys.stderr', io.StringIO()):
                with patch.object(joint_move, 'MarvinRobot', side_effect=AssertionError('must not connect')), \
                        self.assertRaises(SystemExit):
                    joint_move.main()


if __name__ == '__main__':
    unittest.main()
