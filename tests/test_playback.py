"""Replay of a recorded teleoperation (marvin_arm/playback.py): offline planning, and the run on a fake controller."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from marvin_arm import playback
from marvin_arm.companion import companion_profile
from marvin_arm.gripper import GripperBank
from marvin_arm.model import MarvinModel
from marvin_arm.robot import MarvinBackend, MarvinRobot
from marvin_arm.sdk import load_profile
from tests.test_marvin import FakeSdk, FakeSdkCase

PERIOD = .01
RIGHT_HOME = [90, 90, -90, -90, 0, 0, 0]
LEFT_HOME = [90, -90, -90, -90, 0, 0, 0]


def smooth(t, start, length):
    u = min(max((t-start)/length, 0.0), 1.0)
    return u*u*(3-2*u)


def write_trace(path, seconds=3.0, right=(20, 0, 0, 0, 0, 0, 0), left=(0, 0, 0, 15, 0, 0, 0), move_s=2.0, lead_s=.5,
                tail_s=1.0, hardware=True, grips=((1.0, 'B', 'close'), (2.2, 'B', 'open')), t0=1000.0, drop_left_rows=0):
    """A drive trace: READY for lead_s, FOLLOWING while the arms move (smoothstep over move_s), READY for tail_s."""
    rows, applied = [], {'A': 'open', 'B': 'open'}
    grips = sorted(grips)
    for k in range(int((lead_s+move_s+tail_s)/PERIOD)+1):
        t = k*PERIOD
        for when, arm, action in grips:
            if t >= lead_s+when-1e-9:
                applied[arm] = action
        fraction = smooth(t, lead_s, move_s)
        q_right = (np.array(RIGHT_HOME, dtype=float)+fraction*np.array(right)).round(6).tolist()
        q_left = (np.array(LEFT_HOME, dtype=float)+fraction*np.array(left)).round(6).tolist()
        following = lead_s <= t < lead_s+move_s
        state = 'FOLLOWING' if following else 'READY'
        row = {'time_s': t0+t, 'state': state, 'q_deg': q_right, 'feedback_q_deg': q_right,
               'hardware_commands_sent': k if hardware else 0,
               'grippers': {arm: {'applied': applied[arm]} for arm in 'AB'}}
        if k >= drop_left_rows:
            row['left_arm'] = {'state': state, 'q_deg': q_left, 'feedback_q_deg': q_left}
        rows.append(row)
    Path(path).write_text('\n'.join(json.dumps(row) for row in rows)+'\n', encoding='utf-8')
    return path


def models():
    profile = load_profile()
    return {'B': MarvinModel(profile), 'A': MarvinModel(companion_profile(profile))}


def plan_of(path, speed=1.0, arms='auto', **kwargs):
    trace = playback.load_trace(path)
    return playback.build_plan(trace, playback.pick_segment(trace, arms=arms, **kwargs), models(), PERIOD, speed)


class PlanTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.dir = Path(self.directory.name)

    def test_the_segment_runs_from_the_first_follow_to_the_last_movement_for_the_arms_that_moved(self):
        path = write_trace(self.dir/'drive-1.jsonl')
        trace = playback.load_trace(path)
        segment = playback.pick_segment(trace)
        self.assertEqual(segment.arms, ('A', 'B'))
        start = trace.t[segment.i0]-trace.t[0]
        self.assertAlmostEqual(start, .5, delta=.011)                    # the first FOLLOWING row
        plan = plan_of(path)
        self.assertAlmostEqual(plan.duration, 2.2, delta=.03)            # up to the gripper press after the last movement
        still = plan_of(write_trace(self.dir/'drive-2.jsonl', grips=((1.0, 'B', 'close'),)))
        self.assertAlmostEqual(still.duration, 2.0, delta=.03)           # no press after it: ends at the last row that moved
        np.testing.assert_allclose(np.rad2deg(plan.grid['B'][0]), RIGHT_HOME, atol=.01)
        np.testing.assert_allclose(np.rad2deg(plan.grid['B'][-1]), np.array(RIGHT_HOME)+[20, 0, 0, 0, 0, 0, 0], atol=.01)
        np.testing.assert_allclose(np.rad2deg(plan.grid['A'][-1]), np.array(LEFT_HOME)+[0, 0, 0, 15, 0, 0, 0], atol=.01)
        self.assertEqual(plan.speed, 1.0)
        self.assertEqual(plan.notes, [])

    def test_an_arm_that_did_not_move_is_left_alone_unless_asked(self):
        path = write_trace(self.dir/'drive-1.jsonl', left=(0,)*7)
        self.assertEqual(plan_of(path).arms, ('B',))
        self.assertEqual(plan_of(path, arms='both').arms, ('A', 'B'))
        self.assertEqual(plan_of(path, arms='left').arms, ('A',))
        still = write_trace(self.dir/'drive-2.jsonl', left=(0,)*7, right=(0,)*7)
        with self.assertRaisesRegex(playback.PlaybackError, '都没有动过'):
            plan_of(still)

    def test_a_trace_without_the_left_arm_replays_the_right_one_only(self):
        path = write_trace(self.dir/'drive-1.jsonl', drop_left_rows=10**9)
        self.assertEqual(plan_of(path).arms, ('B',))
        with self.assertRaisesRegex(playback.PlaybackError, '没有左臂 A的数据'):
            plan_of(path, arms='left')

    def test_the_left_arm_missing_from_the_first_rows_starts_where_its_data_starts(self):
        path = write_trace(self.dir/'drive-1.jsonl', drop_left_rows=3, lead_s=0.0)
        trace = playback.load_trace(path)
        segment = playback.pick_segment(trace)
        self.assertEqual(segment.arms, ('A', 'B'))
        self.assertGreaterEqual(segment.i0, 3)
        self.assertTrue(np.all(np.isfinite(trace.q['A'][segment.i0:segment.i1+1])))

    def test_a_path_outside_the_soft_limits_is_refused_with_the_joint_and_time(self):
        path = write_trace(self.dir/'drive-1.jsonl', right=(90, 0, 0, 0, 0, 0, 0), move_s=4.0)    # J1 90 -> 180 (limit 167)
        with self.assertRaisesRegex(playback.PlaybackError, r'右臂 B的路径在 .* s 处超出软限位：J1'):
            plan_of(path)

    def test_a_recording_faster_than_the_joint_limit_is_slowed_just_enough_and_says_so(self):
        path = write_trace(self.dir/'drive-1.jsonl', right=(60, 0, 0, 0, 0, 0, 0), move_s=2.5)     # peak ~0.63 rad/s
        self.assertEqual(plan_of(path).speed, 1.0)
        fast = write_trace(self.dir/'drive-2.jsonl', right=(60, 0, 0, 0, 0, 0, 0), move_s=1.5)     # peak ~1.05 rad/s
        plan = plan_of(fast)
        limit = MarvinModel().config['max_joint_speed_rad_s']
        self.assertLess(plan.speed, 1.0)
        self.assertLessEqual(plan.peak_rad_s*plan.speed, limit)
        self.assertAlmostEqual(plan.peak_rad_s*plan.speed, playback.SPEED_MARGIN*limit, places=6)
        self.assertTrue(plan.notes and '自动降到' in plan.notes[0])
        self.assertAlmostEqual(plan_of(path, speed=.5).speed, .5)                                  # slower is always fine

    def test_an_absurdly_fast_recording_is_refused_not_slowed_to_a_crawl(self):
        path = write_trace(self.dir/'drive-1.jsonl', right=(0, 0, 0, 0, 100, 0, 0), move_s=.4)
        with self.assertRaisesRegex(playback.PlaybackError, '数据不对劲'):
            plan_of(path)

    def test_speed_must_be_in_range(self):
        path = write_trace(self.dir/'drive-1.jsonl')
        for bad in (0, .05, 3, float('nan')):
            with self.subTest(speed=bad), self.assertRaises(playback.PlaybackError):
                plan_of(path, speed=bad)

    def test_gripper_presses_become_timed_events_and_the_state_at_the_start_is_kept(self):
        path = write_trace(self.dir/'drive-1.jsonl')
        plan = plan_of(path)
        self.assertEqual([(arm, action) for _, arm, action in plan.events], [('B', 'close'), ('B', 'open')])
        self.assertAlmostEqual(plan.events[0][0], 1.0, delta=.02)
        self.assertAlmostEqual(plan.events[1][0], 2.2, delta=.02)
        self.assertEqual(plan.initial, {'A': 'open', 'B': 'open'})
        # A gripper closed before the path starts is closed at the start of the replay.
        held = write_trace(self.dir/'drive-2.jsonl', grips=((-.4, 'A', 'close'),))
        plan = plan_of(held)
        self.assertEqual(plan.initial['A'], 'close')
        self.assertEqual(plan.events, [])

    def test_the_measured_joints_of_the_original_run_are_kept_for_the_comparison(self):
        plan = plan_of(write_trace(self.dir/'drive-1.jsonl'))
        np.testing.assert_allclose(plan.measured['B'], plan.grid['B'], atol=1e-6)

    def test_from_and_to_choose_the_segment_by_trace_time(self):
        path = write_trace(self.dir/'drive-1.jsonl')
        plan = plan_of(path, from_s=1.0, to_s=2.0)
        self.assertAlmostEqual(plan.duration, 1.0, delta=.02)
        self.assertAlmostEqual(plan.window[0], 1.0, delta=.02)
        np.testing.assert_allclose(plan.grid['B'][0], plan.grid['B'][0])
        self.assertGreater(float(np.rad2deg(plan.grid['B'][0][0])-RIGHT_HOME[0]), 1.0)     # not at home: it is mid-move

    def test_load_trace_drops_rows_whose_clock_does_not_advance(self):
        path = write_trace(self.dir/'drive-1.jsonl')
        lines = path.read_text().splitlines()
        path.write_text('\n'.join(lines[:50]+[lines[49]]+lines[50:])+'\n')                # a repeated row
        trace = playback.load_trace(path)
        self.assertTrue(np.all(np.diff(trace.t) > 0))
        self.assertEqual(len(trace.t), len(lines))

    def test_latest_is_the_newest_run_in_which_the_arms_really_followed(self):
        real = write_trace(self.dir/'drive-20261218T080000.1Z-a.jsonl')
        write_trace(self.dir/'drive-20261218T090000.1Z-b.jsonl', hardware=False)           # an offline preview
        (self.dir/'drive-20261218T100000.1Z-c.jsonl').write_text('')                        # a start that failed at once
        self.assertEqual(playback.find_latest(self.dir).path.name, real.name)
        self.assertEqual(playback.find_latest(self.dir).path, real)
        for path in self.dir.glob('drive-*'):
            path.unlink()
        with self.assertRaisesRegex(playback.PlaybackError, '没有找到'):
            playback.find_latest(self.dir)

    def test_describe_names_what_will_move_and_what_will_not(self):
        text = playback.describe(plan_of(write_trace(self.dir/'drive-1.jsonl', left=(0,)*7)), models())
        self.assertIn('右臂 B：起点', text)
        self.assertIn('左臂 A：这一段里没有动，不使能、不发指令', text)
        self.assertIn('右夹爪（右臂 B）：2 次开合', text)

    def test_the_cli_only_plans_without_enable_motion_and_never_connects(self):
        path = write_trace(self.dir/'drive-1.jsonl')
        with patch.object(playback, 'open_robots', side_effect=AssertionError('connected')), \
                patch.object(playback, 'execute', side_effect=AssertionError('executed')), redirect_stdout(io.StringIO()) as out:
            self.assertEqual(playback.main(['--trace', str(path)]), 0)
        self.assertIn('离线计划', out.getvalue())
        with redirect_stdout(io.StringIO()) as out:
            self.assertEqual(playback.main(['--trace', str(self.dir/'missing.jsonl')]), 1)
        self.assertIn('不能回放', out.getvalue())

    def test_the_way_to_the_first_pose_may_not_cross_the_mounting_plane(self):
        model = MarvinModel()
        goal = np.deg2rad(RIGHT_HOME)
        self.assertIsNone(playback.approach_problem(model, np.deg2rad([80, 80, -80, -80, 10, 0, 0]), goal, '右臂 B'))
        # From this pose (found by searching; travel < 120 deg) the straight joint path runs through the mounting plane.
        problem = playback.approach_problem(model, np.deg2rad([161, 117, -166, -73, -15, 17, 25]), goal, '右臂 B')
        self.assertIn('离安装面', problem)
        far = playback.approach_problem(model, np.deg2rad([-60, 0, 0, 0, 0, 0, 0]), np.deg2rad([90, 90, -90, -90, 0, 0, 0]), '右臂 B')
        self.assertIn('joint_move', far)


class FakeBank:
    """Stands in for GripperBank in the replay: records what was asked and when (in control steps)."""
    instances = []

    def __init__(self, settings, arms):
        self.arms, self.log, self.live = arms, [], False
        self.player = None
        FakeBank.instances.append(self)

    def connect(self): self.log.append(('connect',))
    def home(self, emit=print): self.log.append(('home', self.armed_at_home()))
    def start(self): self.log.append(('start',))
    def command(self, arm, action): self.log.append(('command', arm, action, len(self.player.phase_log) if self.player else None))
    def close(self): self.log.append(('close',)); return ['夹爪已关']
    def armed_at_home(self): return self.sdk_probe() if getattr(self, 'sdk_probe', None) else None


class PlayerCase(FakeSdkCase):
    """Both arms of a fake controller whose measured joints follow what they are commanded (no lag)."""

    def setUp(self):
        super().setUp()
        self.sdk.joints[0] = list(LEFT_HOME)
        self.sdk.tracking = True
        self.models = {'B': self.model, 'A': MarvinModel(companion_profile(self.profile))}
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.dir = Path(self.directory.name)
        self.emitted = []

    def open(self, profile=None, arms=('A', 'B'), models=None):
        """What playback.open_robots does, on the fake controller and its fake clock."""
        backend = self.backend()
        owner = MarvinRobot(self.models['B'], backend, self.clock)
        robots, q0 = {}, {'B': owner.connect()}
        if 'B' in arms:
            robots['B'] = owner
        if 'A' in arms:
            robots['A'] = MarvinRobot(self.models['A'], backend.companion('A'), self.clock)
            q0['A'] = robots['A'].connect()
        return robots, owner, q0

    def plan(self, **kwargs):
        path = write_trace(self.dir/'drive-1.jsonl', **{k: v for k, v in kwargs.items() if k not in ('speed', 'arms')})
        trace = playback.load_trace(path)
        segment = playback.pick_segment(trace, arms=kwargs.get('arms', 'auto'))
        return playback.build_plan(trace, segment, self.models, PERIOD, kwargs.get('speed', 1.0))

    def player(self, plan, arms=None, grippers=None):
        robots, owner, q0 = self.open(arms=plan.arms)
        player = playback.Player(plan, robots, grippers, self.clock, self.sleep, emit=self.emitted.append)
        self.closer = lambda: playback.close_all(robots, owner, emit=lambda *_: None)
        self.addCleanup(lambda: None)
        return player, q0

    def sent_states(self):
        """The set_state commands in the order they were sent: [(arm, state)]."""
        return [(arm, args[0]) for entry in self.sdk.log if entry[0] == 'send' for name, arm, *args in entry[1] if name == 'set_state']


class PlayerTests(PlayerCase):
    def test_both_arms_repeat_the_recorded_path_and_end_on_its_last_pose(self):
        plan = self.plan()
        player, q0 = self.player(plan)
        player.check_start(q0)
        result = player.run(q0)
        self.closer()
        self.assertTrue(result['completed'])
        self.assertEqual(self.sdk.commanded_arms(), {'A', 'B'})
        phases = [phase for phase, _, _ in player.phase_log]
        self.assertEqual([p for i, p in enumerate(phases) if i == 0 or p != phases[i-1]], ['settle', 'play', 'finish'])   # already at the start
        # the commands of the play phase are the recorded ones at the recorded time
        series = player.series()
        for arm in plan.arms:
            commands = np.array(series[arm]['command_deg'])
            play = [i for i, (phase, _, _) in enumerate(player.phase_log) if phase == 'play']
            for i in play[::25]:
                s = player.phase_log[i][2]
                expected = np.rad2deg([np.interp(s/PERIOD, np.arange(len(plan.grid[arm])), plan.grid[arm][:, j]) for j in range(7)])
                np.testing.assert_allclose(commands[i], expected, atol=2e-3)
            np.testing.assert_allclose(commands[-1], np.rad2deg(plan.grid[arm][-1]), atol=2e-3)
        np.testing.assert_allclose(self.sdk.joints[1], np.array(RIGHT_HOME)+[20, 0, 0, 0, 0, 0, 0], atol=.01)
        np.testing.assert_allclose(self.sdk.joints[0], np.array(LEFT_HOME)+[0, 0, 0, 15, 0, 0, 0], atol=.01)
        self.assertEqual(len(play), round(plan.play_seconds/PERIOD), msg='one control step per period of the path')
        for arm in plan.arms:                                                    # as alike as the control period allows
            self.assertLess(result['arms'][arm]['vs_original_max_deg'], 1.0)

    def test_every_step_is_published_in_the_teleop_state_format_with_the_phase(self):
        """The GUI's replay recording: it starts at 'settle' and stops at 'finish', and reads the same arms/cmd/meas fields."""
        class Spy:
            def __init__(self): self.sent = []
            def publish_arms(self, seq, arms, grippers, time_s=None, phase=None): self.sent.append((seq, arms, grippers, phase))
        from data_collect import features
        plan = self.plan()
        player, q0 = self.player(plan)
        player.publisher = Spy()
        player.check_start(q0)
        player.run(q0)
        self.closer()
        sent = player.publisher.sent
        self.assertEqual(len(sent), len(player.phase_log))
        phases = [phase for _, _, _, phase in sent]
        self.assertEqual([p for i, p in enumerate(phases) if i == 0 or p != phases[i-1]], ['settle', 'play', 'finish'])
        message = {'arms': sent[len(sent)//2][1], 'grippers': None}
        state, action, flags = features.vectors(message)                    # the recorder accepts it as it is
        self.assertEqual((state.shape, action.shape), ((16,), (16,)))
        self.assertFalse(flags['state_from_command'])
        np.testing.assert_allclose(action[8:15], sent[len(sent)//2][1]['B']['cmd_deg'])

    def test_position_mode_is_used_when_asked(self):
        plan = self.plan()
        robots, owner, q0 = self.open(arms=plan.arms)
        player = playback.Player(plan, robots, None, self.clock, self.sleep, emit=self.emitted.append, mode='position')
        player.check_start(q0)
        player.run(q0)
        playback.close_all(robots, owner, emit=lambda *_: None)
        self.assertEqual([state for _, state in self.sent_states() if state != 0], [1, 1])

    def test_from_time_and_to_time_are_the_trace_rows_own_clock(self):
        path = write_trace(self.dir/'drive-1.jsonl')
        trace = playback.load_trace(path)
        t0 = float(trace.t[0])
        with redirect_stdout(io.StringIO()) as out:
            code = playback.main(['--trace', str(path), '--arms', 'both', '--from-time', str(t0+1.0), '--to-time', str(t0+2.0)])
        self.assertEqual(code, 0, out.getvalue())
        self.assertIn('1.0', out.getvalue())

    def test_it_goes_to_the_first_pose_first_with_a_gentle_ramp_and_waits_there(self):
        self.sdk.joints[1] = list(np.array(RIGHT_HOME)+[0, 0, 0, 0, 0, 0, 0]+np.array([30, 0, 0, 0, 0, 0, 0]))
        plan = self.plan(left=(0,)*7)
        self.assertEqual(plan.arms, ('B',))
        player, q0 = self.player(plan)
        player.check_start(q0)
        ramp = player.ramp_seconds(q0)
        self.assertAlmostEqual(ramp, 2*1.5*np.deg2rad(30)/.5, places=6)              # joint_move's rule: 2 x the 0.5 rad/s ramp
        result = player.run(q0)
        self.closer()
        self.assertTrue(result['completed'])
        phases = [phase for phase, _, _ in player.phase_log]
        self.assertEqual([p for i, p in enumerate(phases) if i == 0 or p != phases[i-1]], ['approach', 'settle', 'play', 'finish'])
        commands = np.array(player.series()['B']['command_deg'])
        approach = [i for i, p in enumerate(phases) if p == 'approach']
        self.assertAlmostEqual(len(approach)*PERIOD, ramp, delta=.05)
        self.assertLess(np.max(np.abs(np.diff(commands, axis=0)))/PERIOD, np.rad2deg(.5)+1e-6)    # never faster than 0.5 rad/s
        self.assertEqual(self.sdk.commanded_arms(), {'B'})                           # the left arm did not move: untouched

    def test_an_arm_that_does_not_follow_stops_both_and_the_left_arm_is_stopped_first(self):
        self.sdk.tracking = False
        plan = self.plan(right=(60, 0, 0, 0, 0, 0, 0), move_s=3.0)
        player, q0 = self.player(plan)
        player.check_start(q0)
        with self.assertRaisesRegex(RuntimeError, r'落后指令'):
            player.run(q0)
        self.closer()
        states = self.sent_states()
        self.assertEqual(states[-2:], [('A', 0), ('B', 0)])                          # held and servo off, left first
        self.assertEqual([s for s in states if s[1] == 3], [('A', 3), ('B', 3)])      # enabled left first too

    def test_a_path_that_cannot_be_reached_from_here_stops_before_anything_is_enabled(self):
        self.sdk.joints[1] = [-60.0, 0, 0, 0, 0, 0, 0]
        plan = self.plan(left=(0,)*7)
        player, q0 = self.player(plan)
        with self.assertRaisesRegex(playback.PlaybackError, 'joint_move'):
            player.check_start(q0)
        self.closer()
        self.assertEqual(self.sent_states(), [])
        self.assertEqual(self.sdk.commanded_arms(), set())

    def test_an_arm_that_is_not_servo_off_is_refused(self):
        self.sdk.states[1]['cur_state'] = 3
        plan = self.plan(left=(0,)*7)
        player, q0 = self.player(plan)
        with self.assertRaisesRegex(playback.PlaybackError, '右臂 B.*不能回放'):
            player.check_start(q0)
        self.closer()

    def test_never_gets_there_in_time_stops_without_playing(self):
        # The arm sits 5 degrees off the first pose and cannot close it: the path never starts.
        plan = self.plan(left=(0,)*7)
        player, q0 = self.player(plan)
        player.check_start(q0)
        original = self.sdk.apply

        def stubborn(name, arm, args):
            if name == 'set_joint_cmd_pose' and arm == 'B' and self.sdk.states[1]['cur_state'] == 3:     # not the enable hold
                args = ([value+(5.0 if i == 0 else 0.0) for i, value in enumerate(args[0])],)
            original(name, arm, args)
        self.sdk.apply = stubborn
        with self.assertRaisesRegex(playback.PlaybackError, '没有到路径起点'):
            player.run(q0)
        self.closer()
        self.assertNotIn('play', [phase for phase, _, _ in player.phase_log])

    def test_gripper_presses_are_made_at_the_recorded_times(self):
        plan = self.plan(left=(0,)*7)
        bank = FakeBank({}, ('B',))
        player, q0 = self.player(plan, grippers=bank)
        bank.player = player
        player.check_start(q0)
        player.run(q0)
        self.closer()
        commands = [entry for entry in bank.log if entry[0] == 'command']
        self.assertEqual([(a, c) for _, a, c, _ in commands], [('B', 'close'), ('B', 'open')])
        first_play = next(i for i, (phase, _, _) in enumerate(player.phase_log) if phase == 'play')
        for (_, _, _, step), (when, _, _) in zip(commands, plan.events):
            self.assertAlmostEqual((step-first_play)*PERIOD*plan.speed, when, delta=.03)

    def test_a_slower_replay_takes_proportionally_longer_with_the_same_path(self):
        plan = self.plan(left=(0,)*7, speed=.5)
        player, q0 = self.player(plan)
        player.check_start(q0)
        result = player.run(q0)
        self.closer()
        self.assertTrue(result['completed'])
        plays = sum(1 for phase, _, _ in player.phase_log if phase == 'play')
        self.assertAlmostEqual(plays*PERIOD, 2*plan.duration, delta=.05)
        np.testing.assert_allclose(self.sdk.joints[1], np.array(RIGHT_HOME)+[20, 0, 0, 0, 0, 0, 0], atol=.01)

    def test_a_stall_slips_the_path_instead_of_jumping(self):
        # One control step arrives 0.1 s late. The path advances by at most max_limit_dt_s (0.04 s) for it, so the
        # arm does not jump (MarvinRobot.send would raise on a jump) and the replay simply lags by the rest.
        plan = self.plan(left=(0,)*7)
        player, q0 = self.player(plan)
        player.check_start(q0)
        hiccups = []

        def sleep(seconds):
            late = .1 if len(player.phase_log) == 100 and not hiccups else 0
            hiccups.extend([1] if late else [])
            self.clock.now += seconds+late
        player.sleep = sleep
        result = player.run(q0)
        self.closer()
        self.assertTrue(result['completed'])
        self.assertEqual(len(hiccups), 1)
        plays = [(now, s) for phase, now, s in player.phase_log if phase == 'play']
        self.assertAlmostEqual(plays[-1][1], plan.duration, delta=.02)                         # the whole path was played
        self.assertAlmostEqual((plays[-1][0]-plays[0][0])-plan.play_seconds, .1-.03, delta=.03)    # late by the stall, minus 0.04 s played


class ExecuteTests(PlayerCase):
    def run_execute(self, plan, **kwargs):
        calls = []

        def fake_open(profile, arms, models):
            robots, owner, q0 = self.open(arms=arms)
            calls.append(arms)
            return robots, owner, q0
        with redirect_stdout(io.StringIO()) as out:
            code = playback.execute(plan, self.profile, self.models, clock=self.clock, sleep=self.sleep,
                                    directory=self.dir, open_robots=fake_open, **kwargs)
        return code, out.getvalue(), calls

    def test_a_full_run_replays_reports_and_writes_the_record(self):
        plan = self.plan()
        code, out, _ = self.run_execute(plan, no_gripper=True)
        self.assertEqual(code, 0, out)
        self.assertIn('回放完成', out)
        self.assertIn('与当时实测的关节相比', out)
        self.assertIn('最大跟随误差', out)
        record = json.loads(next(self.dir.glob('playback-*.json')).read_text())
        self.assertEqual(record['stopped'], None)
        self.assertTrue(record['result']['completed'])
        self.assertEqual(set(record['series']), {'A', 'B'})
        self.assertEqual(self.sent_states()[-2:], [('A', 0), ('B', 0)])              # left first on the way out
        self.assertIn('不回放夹爪', out)                                              # the press in the path is skipped, and said so

    def test_a_refused_start_enables_nothing_and_exits_nonzero(self):
        self.sdk.states[1]['cur_state'] = 3
        code, out, _ = self.run_execute(self.plan(), no_gripper=True)
        self.assertEqual(code, 1)
        self.assertIn('不能回放', out)
        self.assertNotIn(('B', 3), self.sent_states())
        self.assertFalse(list(self.dir.glob('playback-*.json')))

    def test_a_run_that_stops_midway_exits_nonzero_keeps_the_record_and_stops_the_arms(self):
        self.sdk.tracking = False
        code, out, _ = self.run_execute(self.plan(right=(60, 0, 0, 0, 0, 0, 0), move_s=3.0), no_gripper=True)
        self.assertEqual(code, 1)
        self.assertIn('回放没有完成', out)
        self.assertEqual(self.sent_states()[-2:], [('A', 0), ('B', 0)])
        record = json.loads(next(self.dir.glob('playback-*.json')).read_text())
        self.assertFalse(record['result']['completed'])
        self.assertIn('落后指令', record['stopped'])

    def test_the_grippers_are_homed_before_any_arm_is_enabled_then_pressed_and_closed_last(self):
        FakeBank.instances.clear()
        probe = lambda: ('B', 3) in self.sent_states()
        original_home = FakeBank.home
        FakeBank.home = lambda bank, emit=print: bank.log.append(('home', probe()))
        try:
            plan = self.plan(left=(0,)*7)
            code, out, _ = self.run_execute(plan, bank_class=lambda settings, arms: self._bank(settings, arms))
        finally:
            FakeBank.home = original_home
        bank = FakeBank.instances[-1]
        self.assertEqual(code, 0, out)
        self.assertEqual(bank.arms, ('B',))                                          # only the gripper that is pressed
        self.assertEqual([entry[0] for entry in bank.log if entry[0] != 'command'], ['connect', 'home', 'start', 'close'])
        self.assertEqual(('home', False), next(e for e in bank.log if e[0] == 'home'))   # homed with the arm still servo off
        self.assertEqual(len([e for e in bank.log if e[0] == 'command']), 2)

    def _bank(self, settings, arms):
        bank = FakeBank(settings, arms)
        self.bank_player = bank
        original_run = playback.Player.run

        def run(player, q0):
            bank.player = player
            return original_run(player, q0)
        patcher = patch.object(playback.Player, 'run', run)
        patcher.start()
        self.addCleanup(patcher.stop)
        return bank

    def test_a_gripper_port_that_cannot_be_opened_stops_the_start_with_nothing_enabled(self):
        class Broken(FakeBank):
            def connect(self):
                raise RuntimeError('打不开夹爪串口')
        code, out, _ = self.run_execute(self.plan(left=(0,)*7), bank_class=Broken)
        self.assertEqual(code, 1)
        self.assertIn('打不开夹爪串口', out)
        self.assertEqual(self.sent_states(), [])


class GripperCommandTests(unittest.TestCase):
    def test_command_sets_the_state_and_queues_it_only_when_live(self):
        bank = GripperBank(load_profile()['gripper'], ('B', 'A'))
        self.assertTrue(bank.command('B', 'close'))
        self.assertTrue(bank.closed['B'])
        self.assertTrue(bank.commands.empty())                    # not live: preview, nothing is sent
        bank.live = True
        self.assertTrue(bank.command('B', 'open'))
        self.assertFalse(bank.closed['B'])
        self.assertEqual(bank.commands.get_nowait(), ('B', 'open'))
        self.assertFalse(bank.command('X', 'open'))
        self.assertFalse(bank.command('B', 'squeeze'))
        self.assertTrue(bank.commands.empty())


if __name__ == '__main__':
    unittest.main()
