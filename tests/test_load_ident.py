"""load_ident: the trajectory file, the guarded PVT run on a fake controller, and the offline identification (no hardware)."""
import hashlib
import io
import json
from pathlib import Path
from contextlib import redirect_stdout
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from marvin_arm import load_ident
from marvin_arm.load_ident import (POINT_RATE_HZ, check_tool_dynamics, collect, envelope, identify, latest_run,
                                   load_trajectory, slowed, write_trajectory)
from marvin_arm.model import MarvinModel
from marvin_arm.robot import MarvinBackend
from marvin_arm.sdk import load_profile, sdk_paths
from tests.test_marvin import TORQUE_MAX, FakeClock, FakeRobot, FakeSdk

VENDOR = sdk_paths(load_profile())[0].parent/load_ident.TRAJECTORY


class PvtRobot(FakeRobot):
    """FakeRobot plus the PVT upload/run, data collection and stop calls; the right arm follows the uploaded file in state 2.

    Faults: ignore_run (the run never starts), playback (faster or slower than planned), stuck_joint/stuck_after (a joint
    stops following), torque_after (J5 torque at 90 % of its rating), error_after (E-stop), interrupt_after (Ctrl+C).
    """

    def __init__(self, sdk, clock, ignore_run=False, playback=1.0, stuck_joint=None, stuck_after=None, torque_after=None,
                 error_after=None, interrupt_after=None, start_delay=0.2, run_state=None, load_s=0.0):
        super().__init__(sdk)
        self.clock, self.ignore_run, self.playback, self.start_delay = clock, ignore_run, playback, start_delay
        self.run_state, self.load_s = run_state, load_s     # run_state: None = honest, 'stale' = stays 2, 'never' = stays 0
        self.stuck_joint, self.stuck_after, self.torque_after = stuck_joint, stuck_after, torque_after
        self.error_after, self.interrupt_after = error_after, interrupt_after
        self.calls, self.uploaded, self.run_since, self.run_id = [], {}, None, None
        self.previous, self.stuck_value = None, None

    def send_pvt_file(self, arm, path, pvt_id):
        self.calls.append(('upload', arm, pvt_id))
        self.uploaded[pvt_id] = load_trajectory(path)[0]
        return True

    def collect_data(self, columns, ids, rows):
        self.calls.append(('gather', columns, list(ids), rows))
        return True

    def stop_collect_data(self):
        self.calls.append(('stop_gather',))
        return True

    def stop_running(self, arm):
        self.calls.append(('stop_running', arm))
        self.run_since = None
        return True

    def save_collected_data_to_path(self, path):
        self.calls.append(('save', path))
        rows = [f'gather data {load_ident.GATHER_COLUMNS}']
        for k in range(2000):
            rows.append(f'N {k}$T {k*0.001:.3f}$'+'$'.join(f'c{j} {0.1*j+k*1e-4:.4f}' for j in range(load_ident.GATHER_COLUMNS))+'$')
        Path(path).write_text('\n'.join(rows)+'\n')
        return True

    def send_cmd(self):
        for name, arm, *args in self.batch:
            if name == 'set_pvt_id' and not self.ignore_run:
                self.run_since, self.run_id = self.clock()+self.start_delay, args[0]
        return super().send_cmd()

    def subscribe(self, dcss):
        now, running = self.clock(), False
        elapsed = None if self.run_since is None else now-self.run_since
        if self.interrupt_after is not None and elapsed is not None and elapsed > self.interrupt_after:
            self.interrupt_after = None
            raise KeyboardInterrupt
        if self.error_after is not None and elapsed is not None and elapsed > self.error_after:
            self.sdk.states[1].update(cur_state=100, err_code=13)
        loading = elapsed is not None and 0 <= elapsed < self.load_s          # reported as running, the arm not moving yet
        if self.sdk.states[1]['cur_state'] == 2 and elapsed is not None and elapsed >= self.load_s:
            path = self.uploaded[self.run_id]
            index = int((elapsed-self.load_s)*self.playback*POINT_RATE_HZ)
            running = index < len(path)
            q = np.array(path[min(index, len(path)-1)])
            if self.stuck_joint is not None and elapsed > self.stuck_after:
                if self.stuck_value is None:
                    self.stuck_value = self.sdk.joints[1][self.stuck_joint]
                q[self.stuck_joint] = self.stuck_value
            self.sdk.joints[1] = q.tolist()
        data = super().subscribe(dcss)
        q = np.array(self.sdk.joints[1])
        velocity = np.zeros(7) if self.previous is None or now <= self.previous[0] else (q-self.previous[1])/(now-self.previous[0])
        self.previous = (now, q)
        data['outputs'][1]['fb_joint_vel'] = velocity.tolist()
        if self.torque_after is not None and elapsed is not None and elapsed > self.torque_after:
            torque = list(self.sdk.torque)
            torque[4] = 0.9*TORQUE_MAX[4]
            data['outputs'][1]['fb_joint_sToq'] = torque
        reported = 2 if running or loading else 0
        if self.run_state == 'stale' and self.run_since is not None and elapsed >= 0:
            reported = 2
        elif self.run_state == 'never':
            reported = 0
        data['inputs'][1]['pvt_run_state'] = reported
        return data


class TrajectoryFileTests(unittest.TestCase):
    def test_the_vendor_file_parses_and_stays_inside_the_soft_limits(self):
        joints, tags = load_trajectory(VENDOR)
        self.assertEqual(joints.shape, (9571, 7))
        info = envelope(MarvinModel(), joints, 0.24)
        self.assertTrue(info['inside_soft_limits'])
        self.assertAlmostEqual(info['duration_s'], 9571/500, places=6)
        np.testing.assert_allclose(info['peak_speed_deg_s'][:2], 0)              # J1, J2 never move: the arm stays out sideways
        self.assertLessEqual(max(info['peak_speed_deg_s']), 150.1)               # under the robot.ini VelMax of 180 deg/s at 500 Hz
        self.assertAlmostEqual(info['lowest_height_m'], -0.67, delta=0.02)      # the 24 cm hand reaches 67 cm below the shoulder
        self.assertAlmostEqual(info['tip_max_m'][2], 1.11, delta=0.02)
        np.testing.assert_allclose(joints[0], [0, 0, -90, -10, 0, 0, 0])
        self.assertLessEqual({10000.0, 3333.0, -6666.0}, set(np.unique(tags)))          # the marker column the identification reads

    def test_a_slowed_copy_keeps_the_path_and_scales_the_peaks(self):
        joints, tags = load_trajectory(VENDOR)
        slow, slow_tags = slowed(joints, tags, 0.25)
        self.assertAlmostEqual(len(slow), (len(joints)-1)*4+1, delta=1)
        np.testing.assert_allclose(slow[0], joints[0], atol=1e-9)
        np.testing.assert_allclose(slow[-1], joints[-1], atol=1e-6)
        model = MarvinModel()
        fast, gentle = envelope(model, joints, stride=len(joints)), envelope(model, slow, stride=len(slow))
        np.testing.assert_allclose(gentle['peak_speed_deg_s'], 0.25*np.array(fast['peak_speed_deg_s']), atol=2.0)
        self.assertLess(max(gentle['peak_accel_deg_s2']), 0.1*max(fast['peak_accel_deg_s2']))
        self.assertEqual(set(np.unique(slow_tags)), set(np.unique(tags)))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory, 'slow.fmv')
            write_trajectory(path, slow, slow_tags)
            raw = path.read_bytes()
            self.assertNotIn(b'\r', raw)                                         # the controller refuses CRLF files
            self.assertTrue(raw.startswith(f'PoinType=9@{len(slow)}\n'.encode()))
            again, again_tags = load_trajectory(path)
        np.testing.assert_allclose(again, slow, atol=1e-6)
        np.testing.assert_array_equal(again_tags, slow_tags)

    def test_the_left_arm_uses_its_own_trajectory_model_and_up_direction(self):
        trajectory, joints, _ = load_ident.prepare(1.0, arm='A')
        self.assertEqual(trajectory.name, 'LoadIdenTraj_MarvinCCS_Left.fmv')
        left = envelope(load_ident.arm_model('A'), joints, 0.24)
        right = envelope(load_ident.arm_model('B'), load_ident.prepare(1.0)[1], 0.24)
        self.assertTrue(left['inside_soft_limits'])
        # The left trajectory is the right one mirrored: the hand drops as far below the shoulder on both arms.
        self.assertAlmostEqual(left['lowest_height_m'], right['lowest_height_m'], delta=0.01)
        self.assertLess(left['lowest_height_m'], -0.6)

    def test_full_speed_is_the_vendor_file_unchanged(self):
        joints, tags = load_trajectory(VENDOR)
        same, same_tags = slowed(joints, tags, 1.0)
        np.testing.assert_array_equal(same, joints)
        np.testing.assert_array_equal(same_tags, tags)


class CollectTests(unittest.TestCase):
    def setUp(self):
        self.profile = load_profile()
        self.joints, self.tags = load_trajectory(VENDOR)
        self.sdk = FakeSdk(self.profile, self.joints[0].tolist())
        self.clock = FakeClock()
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.out = Path(self.directory.name, 'run')
        self.printed = []

    def robot(self, **faults):
        robot = PvtRobot(self.sdk, self.clock, **faults)
        self.sdk.Marvin_Robot = lambda: robot

        def sleep(seconds):
            self.clock.now += seconds
        backend = MarvinBackend(self.profile, self.sdk, clock=self.clock, sleep=sleep)
        backend.connect()
        return robot, backend

    def run_collect(self, label='load', **faults):
        robot, backend = self.robot(**faults)
        return robot, collect(backend, self.joints, self.tags, label, self.out, emit=self.printed.append)

    def sent(self):
        return [item for entry in self.sdk.log if entry[0] == 'send' for item in entry[1]]

    def test_a_full_run_collects_the_data_and_ends_in_servo_off(self):
        robot, result = self.run_collect()
        names = [call[0] for call in robot.calls]
        self.assertEqual(names[:2], ['upload', 'gather'])
        self.assertEqual(robot.calls[0], ('upload', 'B', load_ident.PVT_ID))
        self.assertEqual(robot.calls[1][1:], (15, [*range(100, 107), *range(150, 157), 166]+[0]*20, load_ident.GATHER_ROWS))
        self.assertLess(names.index('stop_gather'), names.index('save'))
        states = [item[2] for item in self.sent() if item[0] == 'set_state']
        self.assertEqual(states, [2, 0])                                          # PVT, then servo off (brakes)
        sent = self.sent()
        tool = [item for item in sent if item[0] == 'set_tool']
        self.assertEqual(len(tool), 1)
        np.testing.assert_allclose(tool[0][3], [1.15, -10, 20, 100, 0, 0, 0, 0, 0, 0])   # the configured hand, before the PVT switch
        self.assertLess(sent.index(tool[0]), sent.index(('set_state', 'B', 2)))
        self.assertEqual(np.load(self.out/'monitor.npy').shape[1], 23)
        self.assertIn(('set_pvt_id', 'B', load_ident.PVT_ID), self.sent())
        self.assertEqual(self.sdk.commanded_arms(), {'B'})
        self.assertEqual(self.sdk.states[1]['cur_state'], 0)
        csv = (self.out/'LoadData.csv').read_text().splitlines()
        self.assertEqual(len(csv), 2000)
        self.assertEqual({len(row.split(',')) for row in csv}, {15})
        meta = json.loads((self.out/'meta.json').read_text())
        self.assertTrue(meta['finished'])
        self.assertLess(meta['peak_tracking_deg'], 0.5)
        self.assertLess(result['end_error_deg'], 0.1)
        self.assertEqual(load_trajectory(self.out/'trajectory.fmv')[0].shape, self.joints.shape)

    def test_the_no_load_run_writes_the_no_load_file(self):
        self.run_collect('noload')
        self.assertTrue((self.out/'NoLoadData.csv').is_file())
        self.assertFalse((self.out/'LoadData.csv').exists())

    def test_the_run_is_refused_away_from_the_first_point(self):
        self.sdk.joints[1][3] += 2.0 + load_ident.START_TOLERANCE_DEG
        with self.assertRaises(RuntimeError) as raised:
            self.run_collect()
        self.assertIn('joint_move --to "0, 0, -90, -10, 0, 0, 0"', str(raised.exception))
        self.assertEqual(self.sent(), [])

    def test_the_run_is_refused_unless_servo_off_without_errors(self):
        self.sdk.states[1]['cur_state'] = 3
        with self.assertRaises(RuntimeError):
            self.run_collect()
        self.sdk.states[1]['cur_state'] = 0
        self.sdk.ints['SERVO1ERR4'] = 0x7112
        with self.assertRaises(RuntimeError) as raised:
            self.run_collect()
        self.assertIn('0x7112', str(raised.exception))
        self.assertEqual(self.sent(), [])

    def assert_stopped(self, robot):
        self.assertIn(('stop_running', 'B'), robot.calls)
        self.assertEqual([item[2] for item in self.sent() if item[0] == 'set_state'][-1], 0)
        self.assertEqual(self.sdk.states[1]['cur_state'] if self.sdk.states[1]['cur_state'] != 100 else 0, 0)
        self.assertIn(('stop_gather',), robot.calls)
        self.assertFalse((self.out/'LoadData.csv').exists())
        self.assertFalse(json.loads((self.out/'meta.json').read_text())['finished'])

    def failing_run(self, text, **faults):
        robot, backend = self.robot(**faults)
        with self.assertRaises(RuntimeError) as raised:
            collect(backend, self.joints, self.tags, 'load', self.out, emit=self.printed.append)
        self.assertIn(text, str(raised.exception))
        self.assert_stopped(robot)

    def test_a_joint_that_stops_following_stops_the_arm(self):
        self.failing_run('偏离计划轨迹', stuck_joint=4, stuck_after=7.0)

    def test_a_faster_playback_than_planned_stops_the_arm_by_its_speed(self):
        with patch.object(load_ident, 'TRACK_LIMIT_DEG', 1e9):                  # only the speed guard may fire here
            self.failing_run('速度', playback=2.0)

    def test_a_faster_playback_than_planned_also_leaves_the_planned_path(self):
        self.failing_run('偏离计划轨迹', playback=2.0)

    def test_a_torque_over_the_limit_stops_the_arm(self):
        self.failing_run('传感器扭矩', torque_after=4.0)

    def test_a_controller_error_stops_the_run(self):
        self.failing_run('运行中状态 100', error_after=3.0)

    def test_a_trajectory_that_never_starts_is_given_up(self):
        self.failing_run('PVT 没有开始运行', ignore_run=True)

    def test_ctrl_c_stops_the_arm_before_the_interrupt_is_raised(self):
        robot, backend = self.robot(interrupt_after=3.0)
        with self.assertRaises(KeyboardInterrupt):
            collect(backend, self.joints, self.tags, 'load', self.out, emit=self.printed.append)
        self.assert_stopped(robot)

    def test_a_controller_that_reports_running_while_it_loads_does_not_shift_the_time_base(self):
        # pvt_run_state=2 for 2 s before the arm moves: a start taken from that report would put the tracking check 2 s off
        # and stop the arm in the first fast part of the trajectory.
        robot, result = self.run_collect(load_s=2.0)
        self.assertLess(result['peak_tracking_deg'], 0.5)

    def test_the_run_ends_at_the_last_point_whatever_pvt_run_state_says(self):
        for mode in ('stale', 'never'):
            with self.subTest(mode=mode):
                self.sdk.joints[1] = self.joints[0].tolist()
                self.sdk.states[1]['cur_state'] = 0
                robot, result = self.run_collect(run_state=mode)
                self.assertLess(result['end_error_deg'], 0.1)
                self.assertTrue(json.loads((self.out/'meta.json').read_text())['finished'])

    def test_invalid_rated_torques_refuse_the_run(self):
        self.sdk.floats['R.A1.L3.BASIC.TorqueMax'] = 0.0
        with self.assertRaises(RuntimeError) as raised:
            self.run_collect()
        self.assertIn('额定扭矩无效', str(raised.exception))
        self.assertEqual(self.sent(), [])

    def test_a_slow_look_runs_the_slowed_copy(self):
        slow, slow_tags = slowed(self.joints, self.tags, 0.5)
        robot, backend = self.robot()
        result = collect(backend, slow, slow_tags, 'load', self.out, speed=0.5, emit=self.printed.append)
        self.assertEqual(len(robot.uploaded[load_ident.PVT_ID]), len(slow))
        self.assertEqual(result['speed'], 0.5)
        self.assertAlmostEqual(result['duration_s'], 2*len(self.joints)/POINT_RATE_HZ, delta=0.01)


class MainTests(CollectTests):
    """The command line entry (the argument handling, the output directory, the messages), on the same fake controller."""

    def run_main(self, *argv, **faults):
        robot = PvtRobot(self.sdk, self.clock, **faults)
        self.sdk.Marvin_Robot = lambda: robot

        def sleep(seconds):
            self.clock.now += seconds
        real = MarvinBackend
        with patch.object(load_ident, 'RUNS_DIR', Path(self.directory.name, 'runs')), \
                patch.object(load_ident, 'load_sdk', lambda profile: self.sdk), \
                patch.object(load_ident, 'MarvinBackend', lambda profile, sdk, **kw: real(profile, sdk, clock=self.clock, sleep=sleep, **kw)), \
                patch.object(load_ident.time, 'sleep', sleep), \
                redirect_stdout(io.StringIO()) as printed:
            try:
                load_ident.main(list(argv))
            finally:
                self.output = printed.getvalue()
        return robot

    def test_a_slow_look_writes_a_directory_marked_with_its_speed(self):
        self.run_main('collect', '--label', 'load', '--speed', '0.5', '--wait-s', '0')
        runs = sorted(Path(self.directory.name, 'runs').iterdir())
        self.assertEqual(len(runs), 1)
        self.assertTrue(runs[0].name.endswith('-load-s0.5'), runs[0].name)
        self.assertEqual(json.loads((runs[0]/'meta.json').read_text())['speed'], 0.5)
        self.assertIn('慢放 0.5', self.output)
        self.assertIsNone(latest_run('load', runs_dir=Path(self.directory.name, 'runs')))   # a slow look is never used for identification

    def test_a_full_speed_run_is_found_by_identify(self):
        self.run_main('collect', '--label', 'noload', '--wait-s', '0')
        runs = Path(self.directory.name, 'runs')
        self.assertTrue(latest_run('noload', runs_dir=runs).name.endswith('-noload'))
        self.assertIn('完成：2000 行数据', self.output)

    def test_a_stopped_run_says_so_and_exits_with_an_error(self):
        with self.assertRaises(SystemExit) as raised:
            self.run_main('collect', '--label', 'load', '--wait-s', '0', stuck_joint=4, stuck_after=7.0)
        self.assertEqual(raised.exception.code, 1)
        self.assertIn('手臂已停止并下伺服', self.output)
        self.assertEqual(self.sdk.states[1]['cur_state'], 0)


class StubKine:
    def __init__(self, result):
        self.result, self.calls = result, []

    def identify_tool_dyn(self, robot_type, ipath):
        self.calls.append((robot_type, ipath))
        self.seen = sorted(path.name for path in Path(ipath).iterdir())
        return self.result


class IdentifyTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        for name in ('LoadData.csv', 'NoLoadData.csv'):
            (self.root/name).write_text('1,2,3\n')
        self.cfg = sdk_paths(load_profile())[0].parent/load_ident.LOAD_DATA_DIR/'CfgFile/LoadIdenCfg_Marvin_CCS.txt'
        self.cfg_hash = hashlib.sha256(self.cfg.read_bytes()).hexdigest()

    def test_identify_works_on_a_scratch_copy_and_checks_the_result(self):
        kine = StubKine([1.2, 0.0, 0.0, 0.144, 0.012, 0.0, 0.0, 0.012, 0.0, 0.004])
        report = identify(self.root/'LoadData.csv', self.root/'NoLoadData.csv', self.root/'out', 0.24, kine=kine)
        self.assertEqual(kine.calls[0][0], 1)                                   # CCS
        self.assertTrue(kine.calls[0][1].endswith('/'))
        self.assertEqual(kine.seen, ['CfgFile', 'LoadData.csv', 'NoLoadData.csv'])
        self.assertEqual(report['warnings'], [])
        self.assertEqual(json.loads((self.root/'out/result.json').read_text())['dynamics_m_mcp3_i6'][0], 1.2)
        self.assertEqual(hashlib.sha256(self.cfg.read_bytes()).hexdigest(), self.cfg_hash)

    def test_an_error_from_the_sdk_is_an_error(self):
        with self.assertRaises(RuntimeError) as raised:
            identify(self.root/'LoadData.csv', self.root/'NoLoadData.csv', self.root/'out', kine=StubKine('ret=4, 采集时间不够'))
        self.assertIn('ret=4', str(raised.exception))

    def test_a_missing_run_is_reported(self):
        with self.assertRaises(FileNotFoundError):
            identify(self.root/'LoadData.csv', self.root/'missing.csv', self.root/'out', kine=StubKine([1]*10))

    def test_implausible_results_are_flagged(self):
        good = [1.2, 0.0, 0.0, 0.144, 0.012, 0.0, 0.0, 0.012, 0.0, 0.004]
        self.assertEqual(check_tool_dynamics(good, 0.24), [])
        self.assertIn('不是正数', check_tool_dynamics([-0.5]+good[1:], 0.24)[0])
        self.assertIn('6 kg', check_tool_dynamics([8.0]+good[1:], 0.24)[0])
        self.assertIn('质心离法兰', ' '.join(check_tool_dynamics([1.2, 0, 0, 144.0]+good[4:], 0.24)))   # mcp given in kg*mm
        self.assertIn('正定', ' '.join(check_tool_dynamics(good[:4]+[0.01, 0, 0, -0.01, 0, 0.004], 0.24)))

    def test_latest_run_takes_the_newest_finished_full_speed_run(self):
        runs = self.root/'runs'
        for name, meta, csv in (('20261105T010000Z-load', {'finished': True, 'label': 'load', 'speed': 1.0}, True),
                                ('20261105T020000Z-load-s0.25', {'finished': True, 'label': 'load', 'speed': 0.25}, True),
                                ('20261105T030000Z-load', {'finished': False, 'label': 'load', 'speed': 1.0}, False),
                                ('20261105T040000Z-noload', {'finished': True, 'label': 'noload', 'speed': 1.0}, True)):
            (runs/name).mkdir(parents=True)
            (runs/name/'meta.json').write_text(json.dumps(meta))
            if csv:
                (runs/name/('LoadData.csv' if meta['label'] == 'load' else 'NoLoadData.csv')).write_text('1\n')
        self.assertEqual(latest_run('load', runs_dir=runs).name, '20261105T010000Z-load')
        self.assertEqual(latest_run('noload', runs_dir=runs).name, '20261105T040000Z-noload')


if __name__ == '__main__':
    unittest.main()
