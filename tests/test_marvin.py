"""Marvin port checks on the shipped DH model; a fake SDK stands in for the controller. No PICO or robot is opened."""
from contextlib import redirect_stdout
from copy import deepcopy
import io
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from offline_preview.control import ControllerFrame
from offline_preview.model import Pose
from pico_vr.preview import fake_inputs
from marvin_arm import drive
from marvin_arm.companion import CompanionArm, companion_profile
from marvin_arm.gripper import GripperBank
from marvin_arm.left_arm import LeftChannel, left_profile, open_left_channel
from marvin_arm.trace_report import left_lines
from pico_vr.xr_source import PicoSource, open_second_source
from marvin_arm.control import ArmSession
from marvin_arm.model import MarvinModel, ModelNotProvided
from marvin_arm.robot import MarvinBackend, MarvinRobot, close_shielded, compare_with_controller, validate_identity
from marvin_arm.sdk import SdkNotProvided, load_profile, load_sdk
from marvin_arm.settings import load_pico_settings, load_settings, validate_settings

HEAD = [0, 1.6, 0, 0, 0, 0, 1]
STEP_S = .02
# Rated torques (N*m) of arm B as read from the controller on 2026-11-05.
TORQUE_MAX = [108., 108., 35., 35., 18., 18., 18.]


def test_profile(**changes):
    profile = load_profile()
    profile.update(changes)
    return profile


def frame(index, home=False, grip=0.0, position=(0, 1.2, -.3)):
    return ControllerFrame(index+1, index*STEP_S, list(position), [0, 0, 0, 1], grip,
                           connected=True, tracking_valid=True, home_button=home)


class ModelTests(unittest.TestCase):
    def setUp(self):
        self.model = MarvinModel()

    def test_seven_joints_with_the_controller_limits(self):
        self.assertEqual(self.model.dof, 7)
        np.testing.assert_allclose(np.rad2deg(self.model.upper), [167, 117, 167, 57, 167, 57, 87])
        self.assertTrue(self.model.valid_q(self.model.home))
        self.assertFalse(self.model.valid_q(np.zeros(6)))

    def test_zero_pose_is_the_arm_stretched_along_base_z(self):
        # 174.5 + 287 + 314 + 95 mm: what the SDK libKine also reports at q = 0.
        np.testing.assert_allclose(self.model.fk(np.zeros(7)).position, [0, 0, .8705], atol=1e-9)

    def test_fk_matches_the_sdk_libkine(self):
        from marvin_arm.inspect import libkine_check
        result = libkine_check(self.model)
        self.assertLess(result['max_position_m'], 1e-6)
        self.assertLess(result['max_rotation_rad'], 1e-4)

    def test_jacobian_matches_finite_differences(self):
        q, step = self.model.home+0.1, 1e-6
        jacobian = self.model.geometric_jacobian(self.model.chain(q))
        numeric = np.array([(self.model.fk(q+step*e).position-self.model.fk(q-step*e).position)/(2*step)
                            for e in np.eye(7)]).T
        np.testing.assert_allclose(jacobian[:3], numeric, atol=1e-7)
        rotations = []
        for e in np.eye(7):
            delta = Rotation.from_matrix(self.model.fk(q+step*e).rotation @ self.model.fk(q-step*e).rotation.T)
            rotations.append(delta.as_rotvec()/(2*step))
        np.testing.assert_allclose(jacobian[3:], np.array(rotations).T, atol=1e-6)

    def test_ik_reaches_nearby_poses(self):
        start = self.model.fk(self.model.home)
        target = Pose(start.position+[0.05, -0.03, 0.04],
                      Rotation.from_rotvec([0.1, 0, 0.1]).as_matrix() @ start.rotation)
        result = self.model.ik(target, self.model.home, posture=self.model.home, posture_gain=0.01)
        self.assertTrue(result.success)
        self.assertLess(result.position_error_m, 1e-4)

    def test_home_is_the_photographed_pose(self):
        # Upper arm hanging down, elbow bent about 90 deg, forearm forward, tool axis forward (right-arm base:
        # X forward, Y up, Z out to the right).
        transforms = self.model.chain(self.model.home)
        shoulder, elbow, wrist = (transforms[i][:3, 3] for i in (2, 4, 6))
        upper, fore = elbow-shoulder, wrist-elbow
        self.assertGreater(-upper[1]/np.linalg.norm(upper), .99)
        self.assertGreater(fore[0]/np.linalg.norm(fore), .99)
        self.assertGreater(transforms[-1][0, 2], .99)
        jacobian = self.model.geometric_jacobian(transforms)
        singular = np.linalg.svd(jacobian, compute_uv=False)
        self.assertLess(singular[0]/singular[-1], 15)

    def test_missing_model_or_home_is_reported_before_any_device(self):
        with self.assertRaises(ModelNotProvided):
            MarvinModel(test_profile(dh_alpha_a_d_theta=None))
        with self.assertRaises(ModelNotProvided):
            MarvinModel(test_profile(home_deg=None))

    def test_read_only_tools_may_run_before_home_is_chosen(self):
        model = MarvinModel(test_profile(home_deg=None), require_home=False)
        self.assertIsNone(model.home)
        self.assertIsNone(model.reach)

    def test_home_and_dof_must_match_the_dh_table(self):
        with self.assertRaises(ValueError):
            MarvinModel(test_profile(home_deg=[0]*6))
        with self.assertRaises(ValueError):
            MarvinModel(test_profile(dof=6))


class ReachTests(unittest.TestCase):
    """Ported from the ROKAE AR5 reach-limit tests: the Marvin CCS is also shoulder-elbow-wrist."""

    def setUp(self):
        self.model = MarvinModel()
        self.pico = {**load_pico_settings(self.model.profile), 'position_filter_alpha': 1, 'orientation_filter_alpha': 1}

    def radius(self, pose):
        shoulder, offset, _ = self.model.reach
        return float(np.linalg.norm(pose.position-pose.rotation @ offset-shoulder))

    def target_at(self, ratio):
        shoulder, offset, farthest = self.model.reach
        pose = self.model.fk(self.model.home)
        wrist = pose.position-pose.rotation @ offset
        wrist = shoulder+(wrist-shoulder)/np.linalg.norm(wrist-shoulder)*ratio*farthest
        return Pose(wrist+pose.rotation @ offset, pose.rotation.copy())

    def test_farthest_reach_is_the_straight_elbow(self):
        _, offset, farthest = self.model.reach
        np.testing.assert_allclose(np.linalg.norm(offset), .095, atol=1e-9)
        self.assertAlmostEqual(farthest, np.hypot(.287+.314, .018), delta=2e-3)
        best = 0.0
        for j4 in np.deg2rad(np.linspace(-140, 55, 391)):
            q = self.model.home.copy()
            q[3] = j4
            best = max(best, self.radius(self.model.fk(q)))
        self.assertAlmostEqual(best, farthest, delta=2e-5)

    def test_wrist_distance_depends_on_j4_alone(self):
        rng = np.random.default_rng(3)
        for _ in range(20):
            q = rng.uniform(self.model.lower, self.model.upper)
            other = rng.uniform(self.model.lower, self.model.upper)
            other[3] = q[3]
            self.assertAlmostEqual(self.radius(self.model.fk(q)), self.radius(self.model.fk(other)), delta=1e-9)

    def test_beyond_the_knee_the_radius_is_compressed_and_never_passes_max_ratio(self):
        session = ArmSession(self.model, self.pico)
        inner = session.controller.inner
        inner.config['reach_limit'] = dict(start_ratio=.93, max_ratio=.96, slack_m=None, wall_smoothing=None)
        session.step(frame(0), HEAD, 0)
        session.step(frame(1, grip=1), HEAD, STEP_S)
        self.assertIsNotNone(inner.anchor_reach)
        for ratio in (.5, .8, .929):
            target = self.target_at(ratio)
            np.testing.assert_allclose(inner.limit_reach(target).position, target.position, atol=1e-12)
        previous = 0.0
        for ratio in (.94, .96, 1.0, 1.1, 2.0):
            limited = self.radius(inner.limit_reach(self.target_at(ratio)))/self.model.reach[2]
            self.assertLess(limited, min(ratio, .96+1e-9))
            self.assertGreater(limited, previous)
            previous = limited


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.model = MarvinModel()
        self.pico = load_pico_settings(self.model.profile)

    def test_simulated_inputs_follow_within_joint_speed(self):
        session = ArmSession(self.model, self.pico)
        states, previous, last = set(), session.q.copy(), None
        for now, item, headset in fake_inputs('normal'):
            q, snapshot = session.step(item, headset, now)
            states.add(snapshot['state'])
            if last is not None:
                budget = self.model.config['max_joint_speed_rad_s']*min(now-last, self.model.config['max_limit_dt_s'])
                self.assertLessEqual(np.max(np.abs(q-previous)), budget+1e-8)
            previous, last = q.copy(), now
            self.assertEqual(len(snapshot['q_deg']), 7)
        self.assertIn('FOLLOWING', states)
        self.assertGreater(np.max(np.abs(session.q-self.model.home)), 1e-3)

    def test_workspace_box_is_off_and_still_latches_when_configured(self):
        # Switched off on 2026-11-04 at the user's request (as on the JAKA project); the mechanism stays tested.
        self.assertIsNone(self.model.config['workspace_half_width_m'])
        model = MarvinModel()
        model.config['workspace_half_width_m'] = [0.15, 0.15, 0.15]
        model.config['max_translation_speed_m_s'] = 5.0
        model.config['max_joint_speed_rad_s'] = 50.0
        session = ArmSession(model, {**self.pico, 'position_filter_alpha': 1})
        session.step(frame(0), HEAD, 0)
        states = []
        for index in range(1, 80):
            hand = (0, 1.2, -.3-min(index, 40)*.01)          # forward, 0.4 m in total
            _, snapshot = session.step(frame(index, grip=1, position=hand), HEAD, index*STEP_S)
            states.append(snapshot['state'])
        self.assertIn('LATCHED', states)
        start = model.fk(model.home).position
        self.assertLessEqual(np.max(np.abs(model.fk(session.q).position-start)), .15+1e-6)

    def test_a_long_home_finishes_although_it_outlasts_home_timeout_s(self):
        start = self.model.home.copy()
        start[4] = self.model.upper[4]          # J5 167 deg away: a long, slow home path
        session = ArmSession(self.model, self.pico, start)
        session.step(frame(0, home=True), HEAD, 0.0)
        self.assertGreater(session.path.duration, self.model.config['home_timeout_s'])
        index = 0
        while session.mode != 'FOLLOW' and index < 5000:
            index += 1
            session.step(frame(index), HEAD, index*STEP_S)
        np.testing.assert_allclose(session.q, self.model.home, atol=1e-9)

    def test_lagging_feedback_stops_the_session(self):
        session = ArmSession(self.model, self.pico)
        lagging = self.model.home.copy()
        lagging[2] += self.model.config['max_tracking_error_rad']+0.01
        with self.assertRaises(RuntimeError):
            session.step(frame(0), HEAD, 0.0, lagging)

    def test_steady_impedance_offset_after_home_is_corrected(self):
        # Joint impedance under gravity can settle a few degrees off the command (ported ROKAE test).
        session = ArmSession(self.model, self.pico, self.model.home+np.deg2rad([0, 0, 10, 0, 0, 0, 0]))
        offset = np.deg2rad([0, 3, 0, 0, 0, 0, 0])
        offset_on = False
        for index in range(3000):
            now = index*.01
            reading = session.q+(offset if offset_on else 0)
            item = ControllerFrame(index+1, now, [0, 1.2, -.3], [0, 0, 0, 1], 0.0, connected=True,
                                   tracking_valid=True, home_button=index == 0)
            session.step(item, HEAD, now, reading, now)
            offset_on = offset_on or session.mode == 'HOME_SETTLE'
            if session.mode == 'FOLLOW' and index > 0:
                break
        self.assertEqual(session.mode, 'FOLLOW')
        self.assertEqual(session.home_corrections, 1)
        np.testing.assert_allclose(session.q+offset, self.model.home, atol=1e-6)

    def test_home_button_returns_to_home_and_needs_release(self):
        session = ArmSession(self.model, self.pico, self.model.home+np.deg2rad([10, -5, 5, 5, 5, 5, 5]))
        index = 0
        session.step(frame(index, home=True), HEAD, 0.0)
        self.assertEqual(session.mode, 'HOMING')
        while session.mode != 'FOLLOW' and index < 2000:
            index += 1
            _, snapshot = session.step(frame(index, grip=1.0), HEAD, index*STEP_S)
        np.testing.assert_allclose(session.q, self.model.home, atol=1e-9)
        self.assertEqual(snapshot['state'], 'WAIT_RELEASE')


class FakeBackend:
    def __init__(self, q, identity=None, controller=None):
        self.q, self.calls, self.sent = np.asarray(q, dtype=float), [], []
        profile = load_profile()
        self.info = identity or {'type': 1017, 'dof': 7, 'controller_version': 100343024, 'arm': 'B',
                                 'sdk_version': 100343014, 'state': 0, 'error': 0}
        self.controller = controller or {key: deepcopy(profile[key]) for key in
                                         ('dh_alpha_a_d_theta', 'flange_alpha_a_d_theta', 'joint_limits_deg')}
        self.error, self.fail = None, set()

    def _call(self, name):
        self.calls.append(name)
        if name in self.fail:
            raise RuntimeError(f'{name} failed')

    def connect(self): self._call('connect')
    def identity(self): self._call('identity'); return self.info
    def controller_model(self): self._call('controller_model'); return self.controller
    def torque_limits(self): return list(TORQUE_MAX)
    def read_joints(self): return self.q.tolist()
    def start_servo(self, period, hold, mode='impedance'): self._call('start_servo'); self.hold = list(hold); self.mode = mode
    def send_joints(self, q): self.sent.append(list(q))
    def motion_error(self): return self.error
    def stop_servo(self): self._call('stop_servo')
    def disconnect(self): self._call('disconnect')


class FakeClock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.model = MarvinModel()
        self.backend, self.clock = FakeBackend(self.model.home), FakeClock()
        self.robot = MarvinRobot(self.model, self.backend, self.clock)

    def test_connect_is_read_only_and_enable_holds_where_the_arm_is(self):
        self.robot.connect()
        self.assertEqual(self.backend.calls, ['connect', 'identity'])
        self.robot.enable(0.01)
        self.assertEqual(self.backend.calls[-2:], ['controller_model', 'start_servo'])
        np.testing.assert_allclose(self.backend.hold, self.model.home)
        np.testing.assert_allclose(self.backend.sent[-1], self.model.home)

    def test_wrong_type_or_old_controller_rejected_and_disconnected_without_servo(self):
        for change in ({'type': 1007}, {'dof': 6}, {'controller_version': 100341000}):
            backend = FakeBackend(self.model.home, identity={**self.backend.info, **change})
            robot = MarvinRobot(self.model, backend, self.clock)
            with self.assertRaises(RuntimeError):
                robot.connect()
            self.assertNotIn('start_servo', backend.calls)
            self.assertEqual(backend.calls[-1], 'disconnect')

    def test_a_different_dh_on_the_controller_blocks_enable(self):
        controller = FakeBackend(self.model.home).controller
        controller['dh_alpha_a_d_theta'][2][2] = 290.0          # 3 mm longer upper arm
        backend = FakeBackend(self.model.home, controller=controller)
        robot = MarvinRobot(self.model, backend, self.clock)
        robot.connect()
        with self.assertRaises(RuntimeError):
            robot.enable(0.01)
        self.assertNotIn('start_servo', backend.calls)
        self.assertFalse(compare_with_controller(self.model, controller)['passed'])

    def test_speed_budget_and_feedback_timeout_block_sending(self):
        self.robot.connect()
        self.robot.enable(0.01)
        sent = len(self.backend.sent)
        self.clock.now += 0.01
        self.robot.feedback()
        too_far = self.model.home.copy()
        too_far[0] += self.model.config['max_joint_speed_rad_s']*0.01*2
        with self.assertRaises(ValueError):
            self.robot.send(too_far, limit_dt=0.01, step_started_at=self.clock.now)
        self.clock.now += self.model.config['feedback_timeout_s']+0.01
        with self.assertRaises(RuntimeError):
            self.robot.send(self.model.home, limit_dt=0.01, step_started_at=self.clock.now)
        self.assertEqual(len(self.backend.sent), sent)

    def test_controller_error_and_wrong_joint_count_are_faults(self):
        self.robot.connect()
        self.robot.enable(0.01)
        self.backend.error = '急停'
        with self.assertRaises(RuntimeError):
            self.robot.feedback()
        self.backend.error, self.backend.q = None, np.zeros(6)
        with self.assertRaises(RuntimeError):
            self.robot.feedback()

    def test_cleanup_continues_after_a_failure(self):
        self.robot.connect()
        self.robot.enable(0.01)
        self.backend.fail.add('stop_servo')
        errors = self.robot.close()
        self.assertEqual(len(errors), 1)
        self.assertEqual(self.backend.calls[-2:], ['stop_servo', 'disconnect'])

    def test_unconfigured_or_altered_sdk_is_rejected_before_loading(self):
        with self.assertRaises(SdkNotProvided):
            load_sdk({'sdk': {'directory': None, 'module': None, 'library': None}})
        with tempfile.TemporaryDirectory() as directory:
            Path(directory, 'fx_robot.py').write_text('raise SystemExit("must not be imported")\n')
            Path(directory, 'libMarvinSDK.so').write_bytes(b'not the vendor build')
            with self.assertRaises(RuntimeError):
                load_sdk({'sdk': {'directory': directory, 'module': 'fx_robot.py', 'library': 'libMarvinSDK.so',
                                  'module_sha256': '0'*64, 'library_sha256': '0'*64}})

    def test_shipped_sdk_loads_with_matching_hashes(self):
        module = load_sdk()
        self.assertTrue(hasattr(module, 'Marvin_Robot'))
        self.assertTrue(hasattr(module, 'DCSS'))

    def test_identity_check_names_every_problem(self):
        info = {'type': 1007, 'dof': 7, 'controller_version': 100338000}
        with self.assertRaises(RuntimeError) as raised:
            validate_identity(info, load_profile())
        self.assertIn('机型', str(raised.exception))
        self.assertIn('低于', str(raised.exception))


class CFunction:
    """A plain callable that accepts the restype/argtypes attributes ctypes functions have."""

    def __init__(self, function):
        self.function, self.restype, self.argtypes = function, None, None

    def __call__(self, *args):
        return self.function(*args)


class FakeRobot:
    """Stands in for fx_robot.Marvin_Robot: a controller that applies send_cmd batches to two arms."""

    def __init__(self, sdk):
        self.sdk, self.batch, self.robot = sdk, None, self
        # ctypes functions: MarvinBackend sets restype on them before calling.
        self.OnGetIntPara = CFunction(self._int)
        self.OnGetFloatPara = CFunction(self._float)
        self.OnSetIntPara = CFunction(self._set_int)

    def _name(self, raw):
        return bytes(raw).split(b'\0')[0].decode()

    def _int(self, name, out):
        out._obj.value = self.sdk.ints[self._name(name)]
        return 0

    def _set_int(self, name, value):
        name = self._name(name)
        self.sdk.log.append(('param', name, value))
        if not self.sdk.ignore_param_writes:
            self.sdk.ints[name] = value
        return self.sdk.param_result

    def _float(self, name, out):
        out._obj.value = self.sdk.floats[self._name(name)]
        return 0

    def connect(self, ip):
        self.sdk.log.append(('connect', ip))
        return self.sdk.link_ok

    def subscribe(self, dcss):
        self.sdk.serial += 1
        if self.sdk.tracking:
            for index in range(2):
                if self.sdk.states[index]['cur_state'] in (1, 3):
                    self.sdk.joints[index] = list(self.sdk.inputs[index]['joint_cmd_pos'])
        if self.sdk.after_subscribe:
            self.sdk.after_subscribe(self.sdk)
        return {'states': [dict(state) for state in self.sdk.states],
                'outputs': [{'frame_serial': self.sdk.serial if not self.sdk.frozen else 7,
                             'fb_joint_pos': list(arm), 'fb_joint_cmd': list(cmd['joint_cmd_pos']),
                             'fb_joint_vel': [0.0]*7, 'fb_joint_sToq': list(self.sdk.torque), 'low_speed_flag': b'\x01'}
                            for arm, cmd in zip(self.sdk.joints, self.sdk.inputs)],
                'inputs': [dict(arm) for arm in self.sdk.inputs]}

    def clear_set(self):
        # The real SDK refuses clear_set until its 1 kHz thread has sent the previous batch.
        if self.sdk.queued > 0:
            self.sdk.queued -= 1
            return False
        self.batch = []
        return True

    def send_cmd(self):
        self.sdk.log.append(('send', self.batch))
        self.sdk.queued = self.sdk.queue_polls
        for name, arm, *args in self.batch:
            self.sdk.apply(name, arm, args)
        self.batch = None
        return True

    def SDK_version(self):
        return 100343014

    def release_robot(self):
        self.sdk.log.append(('release',))
        return True

    def __getattr__(self, name):
        if name.startswith('set_'):
            def setter(arm, *args):
                self.batch.append((name, arm, *args))
                return True
            return setter
        raise AttributeError(name)


class FakeSdk:
    """The fx_robot module seen by MarvinBackend, with a controller model the tests can inspect."""

    def __init__(self, profile, joints_deg):
        self.log, self.serial, self.frozen, self.link_ok, self.after_subscribe = [], 0, False, True, None
        # clear_set calls refused after each send_cmd: 2 is about what back-to-back batches meet.
        self.queued, self.queue_polls = 0, 2
        self.torque = [0.5]*7
        self.ignore_param_writes, self.param_result, self.ignore_tool = False, 0, False
        self.tracking = False   # True: an enabled arm's measured joints equal its command (no lag)
        self.states = [{'cur_state': 0, 'cmd_state': 0, 'err_code': 0} for _ in range(2)]
        self.joints = [[0.0]*7, list(joints_deg)]
        self.inputs = [{'joint_cmd_pos': [0.0]*7, 'joint_vel_ratio': 0, 'joint_acc_ratio': 0, 'tool_dyn': [0.0]*10, 'tool_kine': [0.0]*6,
                        'joint_k': [0.0]*7, 'joint_d': [0.0]*7, 'imp_type': 0, 'frame_miss_cnt': 0, 'max_frame_miss_cnt': 0,
                        'sys_cyc_miss_cnt': 0, 'max_sys_cyc_miss_cnt': 0, 'in_frame_serial': 0} for _ in range(2)]
        self.ints = {'VERSION': 100343024, 'BRAK0': 0, 'BRAK1': 0, **{f'SERVO{a}ERR{j}': 0 for a in range(2) for j in range(7)}}
        self.floats = {}
        for index in range(2):
            self.ints[f'R.A{index}.BASIC.Type'], self.ints[f'R.A{index}.BASIC.Dof'] = 1017, 7
            for link, row in enumerate(profile['dh_alpha_a_d_theta']):
                for key, value in zip(('Alpha', 'A', 'D', 'Theta'), row):
                    self.floats[f'R.A{index}.L{link}.DH.{key}'] = value
            for key, value in zip(('Alpha', 'A', 'D', 'Theta'), profile['flange_alpha_a_d_theta']):
                self.floats[f'R.A{index}.FLANGE.{key}'] = value
            for link, (low, high) in enumerate(profile['joint_limits_deg']):
                self.floats[f'R.A{index}.L{link}.BASIC.LimitNeg'] = low
                self.floats[f'R.A{index}.L{link}.BASIC.LimitPos'] = high
                self.floats[f'R.A{index}.L{link}.BASIC.TorqueMax'] = TORQUE_MAX[link]
        self.reject_state = None
        self.DCSS = lambda: object()
        self.Marvin_Robot = lambda: FakeRobot(self)

    def apply(self, name, arm, args):
        index = 'AB'.index(arm)
        inputs = self.inputs[index]
        if name == 'set_joint_cmd_pose':
            inputs['joint_cmd_pos'] = list(np.float32(args[0]))
        elif name == 'set_vel_acc':
            inputs['joint_vel_ratio'], inputs['joint_acc_ratio'] = args
        elif name == 'set_joint_kd_params':
            inputs['joint_k'], inputs['joint_d'] = list(np.float32(args[0])), list(np.float32(args[1]))
        elif name == 'set_impedance_type':
            inputs['imp_type'] = args[0]
        elif name == 'set_tool':
            if not self.ignore_tool:
                inputs['tool_kine'], inputs['tool_dyn'] = list(np.float32(args[0])), list(np.float32(args[1]))
        elif name == 'set_state':
            if self.reject_state == args[0]:
                self.states[index].update(cur_state=100, err_code=4 if args[0] == 1 else 6)    # ARM_ERR_RequestPosition / RequestTorque
            else:
                self.states[index]['cur_state'] = args[0]

    def commanded_arms(self):
        return {arm for entry in self.log if entry[0] == 'send' for _, arm, *_ in entry[1]}


class FakeSdkCase(unittest.TestCase):
    """Fixture only (no tests of its own): a fake SDK, a clock that sleep() advances, and a backend/robot on them."""

    def setUp(self):
        self.profile = load_profile()
        self.model = MarvinModel(self.profile)
        self.q_deg = np.rad2deg(self.model.home).tolist()
        self.sdk = FakeSdk(self.profile, self.q_deg)
        self.clock = FakeClock()

        def sleep(seconds):
            self.clock.now += seconds
        self.sleep = sleep

    def backend(self):
        return MarvinBackend(self.profile, self.sdk, clock=self.clock, sleep=self.sleep)

    def robot(self):
        return MarvinRobot(self.model, self.backend(), self.clock)


class BackendTests(FakeSdkCase):

    def test_connect_waits_for_frames_and_reads_only(self):
        backend = self.backend()
        backend.connect()
        info = backend.identity()
        self.assertEqual((info['type'], info['dof'], info['controller_version'], info['arm']), (1017, 7, 100343024, 'B'))
        self.assertEqual([entry[0] for entry in self.sdk.log], ['connect'])
        np.testing.assert_allclose(np.rad2deg(backend.read_joints()), self.q_deg, atol=1e-9)

    def test_frozen_frames_are_a_lost_connection(self):
        self.sdk.frozen = True
        with self.assertRaises(RuntimeError):
            self.backend().connect()

    def test_busy_port_is_reported(self):
        self.sdk.link_ok = False
        with self.assertRaises(RuntimeError) as raised:
            self.backend().connect()
        self.assertIn('4730', str(raised.exception))

    def test_enable_writes_a_hold_before_entering_joint_impedance(self):
        robot = self.robot()
        robot.connect()
        robot.enable(0.01)
        sends = [entry[1] for entry in self.sdk.log if entry[0] == 'send']
        first, second = sends[0], sends[1]
        self.assertEqual([item[0] for item in first], ['set_vel_acc', 'set_joint_kd_params', 'set_joint_cmd_pose', 'set_tool'])
        np.testing.assert_allclose(first[2][2], self.q_deg)
        self.assertEqual(first[1][2], self.profile['servo']['joint_stiffness_nm_per_deg'])
        self.assertEqual([item[0] for item in second], ['set_state', 'set_impedance_type'])
        self.assertEqual((second[0][2], second[1][2]), (3, 1))
        self.assertEqual(self.sdk.states[1]['cur_state'], 3)
        self.assertEqual(self.sdk.commanded_arms(), {'B'})
        self.assertEqual(self.sdk.states[0]['cur_state'], 0)

    def test_enable_refused_in_emergency_stop_or_error(self):
        self.sdk.states[1].update(cur_state=100, err_code=13)
        robot = self.robot()
        robot.connect()
        with self.assertRaises(RuntimeError) as raised:
            robot.enable(0.01)
        self.assertIn('急停', str(raised.exception))
        # Refused before the first command: nothing was sent at all, and close() only releases.
        self.assertEqual([entry for entry in self.sdk.log if entry[0] == 'send'], [])
        self.assertEqual(robot.close(), [])
        self.assertEqual([entry for entry in self.sdk.log if entry[0] == 'send'], [])
        self.assertEqual(self.sdk.log[-1], ('release',))

    def test_a_refused_enable_does_not_claim_a_servo_off(self):
        from marvin_arm.robot import exit_text
        self.sdk.states[1]['cur_state'] = 3
        robot = self.robot()
        robot.connect()
        with self.assertRaises(RuntimeError):
            robot.enable(0.01)
        self.assertEqual(robot.close(), [])
        self.assertIn('没有切换机械臂状态', exit_text(robot))
        self.assertEqual([entry for entry in self.sdk.log if entry[0] == 'send'], [])
        self.assertEqual(self.sdk.states[1]['cur_state'], 3)

    def test_enable_refused_with_a_servo_error(self):
        self.sdk.ints['SERVO1ERR3'] = 0x7305
        robot = self.robot()
        robot.connect()
        with self.assertRaises(RuntimeError) as raised:
            robot.enable(0.01)
        self.assertIn('0x7305', str(raised.exception))

    def test_a_rejected_switch_is_reported_and_the_arm_set_to_servo_off(self):
        self.sdk.reject_state = 3
        robot = self.robot()
        robot.connect()
        with self.assertRaises(RuntimeError) as raised:
            robot.enable(0.01)
        self.assertIn('请求进扭矩失败', str(raised.exception))
        errors = robot.close()
        last = [entry[1] for entry in self.sdk.log if entry[0] == 'send'][-1]
        self.assertEqual(last, [('set_state', 'B', 0)])
        self.assertEqual(self.sdk.log[-1], ('release',))
        self.assertEqual(errors, [])

    def test_commands_are_degrees_for_arm_b_only(self):
        robot = self.robot()
        robot.connect()
        robot.enable(0.01)
        target = self.model.home.copy()
        target[6] += 0.001
        self.clock.now += 0.01
        robot.feedback()
        robot.send(target, limit_dt=0.01, step_started_at=self.clock.now)
        last = [entry[1] for entry in self.sdk.log if entry[0] == 'send'][-1]
        self.assertEqual(last[0][:2], ('set_joint_cmd_pose', 'B'))
        np.testing.assert_allclose(last[0][2], np.rad2deg(target))
        self.assertEqual(self.sdk.commanded_arms(), {'B'})

    def test_stop_holds_at_the_measured_joints_then_switches_servo_off(self):
        robot = self.robot()
        robot.connect()
        robot.enable(0.01)
        self.sdk.joints[1][6] += 0.4          # the arm sags slightly in impedance
        errors = close_shielded(robot)
        sends = [entry[1] for entry in self.sdk.log if entry[0] == 'send']
        self.assertEqual(sends[-2][0][0], 'set_joint_cmd_pose')
        np.testing.assert_allclose(sends[-2][0][2], self.sdk.joints[1])
        self.assertEqual(sends[-1], [('set_state', 'B', 0)])
        self.assertEqual(self.sdk.states[1]['cur_state'], 0)
        self.assertEqual(self.sdk.log[-1], ('release',))
        self.assertEqual(errors, [])

    def test_feedback_keeps_what_the_controller_reported_for_the_trace(self):
        robot = self.robot()
        robot.connect()
        robot.enable(0.01)
        self.clock.now += 0.01
        robot.feedback()
        sample = robot.last_sample
        self.assertEqual((sample['state'], sample['error']), (3, 0))
        np.testing.assert_allclose(sample['received_cmd_deg'], self.q_deg, atol=1e-3)
        self.assertEqual(sample['frame_miss_cnt'], 0)
        self.assertEqual(sample['sensor_torque_nm'], [0.5]*7)
        self.assertTrue(sample['low_speed'])

    def test_estop_during_teleoperation_is_a_fault(self):
        robot = self.robot()
        robot.connect()
        robot.enable(0.01)
        self.sdk.states[1].update(cur_state=100, err_code=13)
        with self.assertRaises(RuntimeError) as raised:
            robot.feedback()
        self.assertIn('急停', str(raised.exception))

    def test_interrupt_while_holding_still_switches_servo_off_and_releases(self):
        robot = self.robot()
        robot.connect()
        robot.enable(0.01)
        original = self.sdk.apply

        def interrupted(name, arm, args):
            if name == 'set_joint_cmd_pose':
                raise KeyboardInterrupt
            original(name, arm, args)
        self.sdk.apply = interrupted
        with self.assertRaises(KeyboardInterrupt):
            robot.close()
        self.assertEqual(self.sdk.states[1]['cur_state'], 0)
        self.assertEqual(self.sdk.log[-1], ('release',))


class ServoOffTests(FakeSdkCase):
    """python -m marvin_arm.servo_off: hold at the measured joints, then state 0, for arm B only."""

    def test_an_arm_in_impedance_is_held_then_switched_servo_off(self):
        from marvin_arm.servo_off import servo_off
        self.sdk.states[1]['cur_state'] = 3
        self.sdk.joints[1][6] += 0.3
        printed = []
        state, error = servo_off(self.backend(), printed.append)
        self.assertEqual((state, error), (0, 0))
        sends = [entry[1] for entry in self.sdk.log if entry[0] == 'send']
        self.assertEqual(sends[0][0][0], 'set_joint_cmd_pose')
        np.testing.assert_allclose(sends[0][0][2], self.sdk.joints[1])
        self.assertEqual(sends[1], [('set_state', 'B', 0)])
        self.assertEqual(self.sdk.commanded_arms(), {'B'})
        self.assertEqual(self.sdk.log[-1], ('release',))
        self.assertIn('下伺服后：右臂 B状态 0', printed[-1])

    def test_a_controller_that_never_sends_the_batch_is_reported(self):
        from marvin_arm.servo_off import servo_off
        self.sdk.states[1]['cur_state'] = 3
        self.sdk.queue_polls = 10**6
        with self.assertRaises(RuntimeError) as raised:
            servo_off(self.backend(), lambda text: None)
        self.assertIn('没有发出', str(raised.exception))
        self.assertEqual(self.sdk.log[-1], ('release',))

    def test_an_arm_already_servo_off_gets_no_command(self):
        from marvin_arm.servo_off import servo_off
        printed = []
        servo_off(self.backend(), printed.append)
        self.assertEqual([entry for entry in self.sdk.log if entry[0] == 'send'], [])
        self.assertIn('没有发送指令', printed[-1])


class PositionModeTests(FakeSdkCase):
    """enable(mode='position'): state 1, the stiff mode for a heavy load: the same hold, tool and checks, no impedance gains."""

    def enabled_robot(self):
        robot = self.robot()
        robot.connect()
        robot.enable(0.01, mode='position')
        return robot

    def sends(self):
        return [entry[1] for entry in self.sdk.log if entry[0] == 'send']

    def step(self, robot):
        self.clock.now += 0.01
        return robot.feedback()

    def test_the_hold_and_tool_are_written_then_state_1_without_the_impedance_gains(self):
        robot = self.enabled_robot()
        first, second = self.sends()[:2]
        self.assertEqual([item[0] for item in first], ['set_vel_acc', 'set_joint_cmd_pose', 'set_tool'])
        np.testing.assert_allclose(first[1][2], self.q_deg)
        self.assertEqual([(item[0], item[2]) for item in second], [('set_state', 1)])
        self.assertEqual(self.sdk.states[1]['cur_state'], 1)
        self.assertEqual(self.sdk.inputs[1]['imp_type'], 0)
        self.assertEqual(self.sdk.inputs[1]['joint_k'], [0.0]*7)          # the gains were never written
        self.assertEqual(self.sdk.commanded_arms(), {'B'})
        self.assertEqual(self.sdk.states[0]['cur_state'], 0)
        self.assertEqual(robot.mode, 'position')

    def test_the_configured_tool_goes_to_the_controller_with_the_hold(self):
        self.profile['tool']['B'] = {'mass_kg': 4.15, 'com_mm': [-30.0, 6.0, 118.0]}      # the hand and a 3 kg dumbbell
        self.enabled_robot()
        np.testing.assert_allclose(self.sdk.inputs[1]['tool_dyn'], [4.15, -30.0, 6.0, 118.0, 0, 0, 0, 0, 0, 0], atol=1e-5)

    def test_a_tool_the_controller_did_not_take_refuses_position_mode_too(self):
        self.sdk.ignore_tool = True
        self.profile['tool']['B'] = {'mass_kg': 4.15, 'com_mm': [-30.0, 6.0, 118.0]}
        robot = self.robot()
        robot.connect()
        with self.assertRaises(RuntimeError):
            robot.enable(0.01, mode='position')
        self.assertEqual(self.sdk.states[1]['cur_state'], 0)
        self.assertEqual([(item[0], item[2]) for batch in self.sends() for item in batch if item[0] == 'set_state'], [])

    def refused(self, text):
        robot = self.robot()
        robot.connect()
        with self.assertRaises(RuntimeError) as raised:
            robot.enable(0.01, mode='position')
        self.assertIn(text, str(raised.exception))
        self.assertEqual([item for batch in self.sends() for item in batch if item[0] == 'set_state'], [])
        self.assertEqual(robot.close(), [])

    def test_refused_in_emergency_stop(self):
        self.sdk.states[1].update(cur_state=100, err_code=13)
        self.refused('急停')

    def test_refused_with_a_servo_error(self):
        self.sdk.ints['SERVO1ERR3'] = 0x7305
        self.refused('0x7305')

    def test_refused_when_the_arm_is_already_enabled(self):
        self.sdk.states[1]['cur_state'] = 3
        self.refused('不进入位置模式')

    def test_a_rejected_switch_is_reported_and_the_arm_set_to_servo_off(self):
        self.sdk.reject_state = 1
        robot = self.robot()
        robot.connect()
        with self.assertRaises(RuntimeError) as raised:
            robot.enable(0.01, mode='position')
        self.assertIn('请求进位置失败', str(raised.exception))
        self.assertEqual(robot.close(), [])
        self.assertEqual(self.sends()[-1], [('set_state', 'B', 0)])

    def test_leaving_position_mode_while_running_is_a_fault(self):
        robot = self.enabled_robot()
        self.step(robot)
        self.sdk.states[1]['cur_state'] = 3
        with self.assertRaises(RuntimeError) as raised:
            self.step(robot)
        self.assertIn('位置模式过程中', str(raised.exception))

    def test_commands_stream_as_degrees_and_stop_holds_then_brakes(self):
        robot = self.enabled_robot()
        target = self.model.home.copy()
        target[6] += 0.001
        self.step(robot)
        robot.send(target, limit_dt=0.01, step_started_at=self.clock.now)
        np.testing.assert_allclose(self.sends()[-1][0][2], np.rad2deg(target))
        self.sdk.joints[1][6] += 0.4
        self.assertEqual(close_shielded(robot), [])
        sends = self.sends()
        np.testing.assert_allclose(sends[-2][0][2], self.sdk.joints[1])
        self.assertEqual(sends[-1], [('set_state', 'B', 0)])
        self.assertEqual(self.sdk.states[1]['cur_state'], 0)

    def test_the_torque_guard_applies_in_position_mode(self):
        robot = self.enabled_robot()
        self.sdk.torque = [0.5, 0.5, 0.5, 26.0, 0.5, 0.5, 0.5]            # J4: 26 > 0.7 x 35 = 24.5
        with self.assertRaises(RuntimeError) as raised:
            for _ in range(5):
                self.step(robot)
        self.assertIn('J4', str(raised.exception))

    def test_an_unknown_mode_is_refused_before_anything_is_sent(self):
        robot = self.robot()
        robot.connect()
        with self.assertRaises(ValueError):
            robot.enable(0.01, mode='torque')
        self.assertEqual(self.sends(), [])

    def test_the_announcement_names_the_mode(self):
        out = io.StringIO()
        info = {'controller_version': 100343024, 'state': 0, 'error': 0}
        with redirect_stdout(out):
            drive.announce_enable(self.model, info, self.model.home, mode='position')
            drive.announce_enable(self.model, info, self.model.home)
        position, impedance = out.getvalue().split('已连接')[1:]
        self.assertIn('位置模式', position)
        self.assertNotIn('刚度', position)
        self.assertIn('关节阻抗', impedance)

class ServoOffLeftArmTests(FakeSdkCase):
    """servo_off --arm A / both: the left arm is held and servoed off on its own, and only commanded when it needs it."""

    def test_the_left_arm_in_impedance_is_held_then_switched_servo_off(self):
        from marvin_arm.companion import companion_profile
        from marvin_arm.servo_off import servo_off
        self.sdk.states[0]['cur_state'] = 3
        backend = MarvinBackend(companion_profile(self.profile), self.sdk, clock=self.clock, sleep=self.sleep)
        printed = []
        state, error = servo_off(backend, printed.append)
        self.assertEqual((state, error), (0, 0))
        self.assertEqual(self.sdk.commanded_arms(), {'A'})
        self.assertEqual([entry[1] for entry in self.sdk.log if entry[0] == 'send'][-1], [('set_state', 'A', 0)])
        self.assertIn('左臂 A', printed[0])


class TorqueGuardTests(FakeSdkCase):
    """teleop.max_torque_fraction: stop when a joint carries most of its rated torque for a moment."""

    def enabled_robot(self):
        robot = self.robot()
        robot.connect()
        robot.enable(0.01)
        return robot

    def feed(self, robot, count):
        for _ in range(count):
            self.clock.now += 0.01
            robot.feedback()

    def test_ratings_come_from_the_controller_when_enabling(self):
        robot = self.enabled_robot()
        np.testing.assert_allclose(robot.torque_limits, TORQUE_MAX)

    def test_gravity_sized_loads_never_trip_it(self):
        robot = self.enabled_robot()
        self.sdk.torque = [31.9, 18.7, 11.4, 12.4, 0.5, 0.7, 0.6]      # peaks of the 2026-11-04 run
        self.feed(robot, 50)

    def test_a_sustained_load_over_the_fraction_stops_the_run(self):
        robot = self.enabled_robot()
        self.sdk.torque = [0.5, 0.5, 0.5, 0.5, 13.0, 0.5, 0.5]           # J5: 13 > 0.7 x 18 = 12.6
        with self.assertRaises(RuntimeError) as raised:
            self.feed(robot, 5)
        self.assertIn('J5', str(raised.exception))
        self.assertIn('18', str(raised.exception))

    def test_a_single_spike_is_ignored_and_the_count_restarts(self):
        robot = self.enabled_robot()
        for _ in range(4):
            self.sdk.torque = [0.5, 0.5, 0.5, 0.5, 13.0, 0.5, 0.5]
            self.feed(robot, 2)
            self.sdk.torque = [0.5]*7
            self.feed(robot, 1)

    def test_invalid_ratings_refuse_to_enable(self):
        backend = self.backend()
        backend.torque_limits = lambda: [108., 108., 0.0, 35., 18., 18., 18.]
        robot = MarvinRobot(self.model, backend, self.clock)
        robot.connect()
        with self.assertRaises(RuntimeError):
            robot.enable(0.01)
        self.assertEqual([entry for entry in self.sdk.log if entry[0] == 'send'], [])

    def test_the_guard_can_be_switched_off(self):
        self.model.config['max_torque_fraction'] = None
        robot = self.enabled_robot()
        self.sdk.torque = [100.0]*7
        self.feed(robot, 5)


class SoftLimitTests(FakeSdkCase):
    """2026-11-05: J1 reached 167 deg (soft limit) and its feedback read 166.97 -> 167.38; the run ended with
    'Feedback is not 7 finite joints within configured soft limits' and the tools could not reconnect."""

    PAST_J1 = [167.38, 39.63, -89.79, -80.91, -28.25, 13.49, 7.43]      # the pose it was left in

    def test_soft_limits_bound_commands_feedback_uses_the_controller_limits(self):
        model = self.model
        past = np.deg2rad(self.PAST_J1)
        self.assertFalse(model.valid_q(past))                      # past the 167 deg soft limit ...
        self.assertTrue(model.valid_feedback(past))                # ... but a legitimate reading
        self.assertTrue(model.valid_command(past))                 # and a hold there may be sent (0.38 deg past)
        way_past = np.deg2rad([169.5, 39.63, -89.79, -80.91, -28.25, 13.49, 7.43])
        self.assertTrue(model.valid_feedback(way_past))            # 169.5 is still inside 170
        self.assertFalse(model.valid_command(way_past))            # but 2.5 deg past the soft limit is not a command
        self.assertFalse(model.valid_feedback(np.deg2rad([171, 0, 0, 0, 0, 0, 0])))   # outside the controller's limit
        self.assertFalse(model.valid_feedback(np.full(7, np.nan)))
        self.assertEqual([item[0] for item in model.outside_soft_limits(past)], [1])

    def test_feedback_past_a_soft_limit_is_not_a_fault_and_the_arm_can_reconnect(self):
        self.sdk.joints[1] = list(self.PAST_J1)
        robot = self.robot()
        q = robot.connect()
        np.testing.assert_allclose(np.rad2deg(q), self.PAST_J1, atol=1e-3)
        robot.enable(0.01)                                          # the hold at the measured pose is accepted
        first_batch = [entry[1] for entry in self.sdk.log if entry[0] == 'send'][0]
        np.testing.assert_allclose(first_batch[2][2], self.sdk.joints[1])      # set_joint_cmd_pose B, measured angles
        robot.feedback()                                            # and later readings past the limit do not stop it
        self.sdk.joints[1][0] = 168.2
        self.clock.now += 0.01
        robot.feedback()

    def test_the_session_plans_from_the_limit_and_keeps_following(self):
        pico = load_pico_settings(self.model.profile)
        session = ArmSession(self.model, pico, np.deg2rad(self.PAST_J1))
        self.assertAlmostEqual(np.rad2deg(session.q[0]), 167.0, places=6)
        feedback = np.deg2rad(self.PAST_J1)
        for index in range(3):
            session.step(frame(index), HEAD, index*STEP_S, feedback)             # no 'Invalid robot feedback'
        with self.assertRaises(ValueError):                                        # a start 2 deg past is refused
            ArmSession(self.model, pico, np.deg2rad([169.0, 39.63, -89.79, -80.91, -28.25, 13.49, 7.43]))

    def test_holding_at_a_limit_names_the_joint(self):
        # The hand keeps asking for more: the arm holds at J1's soft limit, says so, and resumes when the hand returns.
        pico = {**load_pico_settings(self.model.profile), 'position_filter_alpha': 1}
        start = np.deg2rad([160.0, 39.63, -89.79, -80.91, -28.25, 13.49, 7.43])
        session = ArmSession(self.model, pico, start)
        session.model.config['max_translation_speed_m_s'] = 5.0
        session.model.config['max_joint_speed_rad_s'] = 50.0
        session.step(frame(0), HEAD, 0.0)
        reasons, q_history = [], []
        for index in range(1, 150):
            hand = (0.0, 1.2, -.3-min(index, 100)*.004)             # ask for 0.4 m more, forward
            q, snapshot = session.step(frame(index, grip=1.0, position=hand), HEAD, index*STEP_S)
            reasons.append(snapshot['reason'])
            q_history.append(q[0])
            self.assertTrue(self.model.valid_q(q))
        stuck = [reason for reason in reasons if '软限位' in reason]
        if stuck:                                                    # reached it: the message names J1 and the way out
            self.assertTrue(any('J1' in reason and '手往回收' in reason for reason in stuck))
        self.assertLessEqual(max(q_history), self.model.upper[0]+1e-9)


class HomePathTests(unittest.TestCase):
    """teleop.home_path_max_dip_m: refuse a straight-line home that swings the hand below both end points."""

    def setUp(self):
        self.model = MarvinModel()
        self.pico = load_pico_settings(self.model.profile)

    def press(self, session):
        _, snapshot = session.step(frame(0, home=True), HEAD, 0.0)
        return snapshot

    def test_the_shipped_config_has_the_table_check_off_and_the_plane_check_on(self):
        self.assertIsNone(self.model.config['home_path_max_dip_m'])        # no table on site (user, 2026-11-05)
        self.assertEqual(self.model.config['home_path_min_outward_m'], 0.05)
        session = ArmSession(self.model, self.pico, np.zeros(7))
        self.assertGreater(session.home_dip_m(), .15)                      # the swing is still there ...
        self.assertIsNone(self.press(session)['home_refused'])             # ... and no longer refused
        self.assertEqual(session.mode, 'HOMING')

    def test_a_path_through_the_mounting_plane_is_refused(self):
        start = np.deg2rad([95, -113, 20, -89, 68, 25, 10])                # closest approach 32 cm behind the plane
        session = ArmSession(self.model, self.pico, start)
        snapshot = self.press(session)
        self.assertEqual(session.mode, 'FOLLOW')
        self.assertIn('离安装面只有', snapshot['home_refused'])
        self.assertIn('机身', snapshot['home_refused'])

    def test_home_from_the_stretched_zero_pose_is_refused_with_a_reason(self):
        self.model.config['home_path_max_dip_m'] = 0.05                     # the check is off in the shipped config
        session = ArmSession(self.model, self.pico, np.zeros(7))
        self.assertGreater(session.home_dip_m(), .15)                  # measured 17 cm on 2026-11-04
        snapshot = self.press(session)
        self.assertEqual(session.mode, 'FOLLOW')
        np.testing.assert_allclose(session.q, np.zeros(7))
        self.assertIn('回位被拒绝', snapshot['home_refused'])
        self.assertIn('joint_move', snapshot['home_refused'])

    def test_home_from_near_the_start_pose_is_allowed(self):
        for offset in ([10, -5, 5, 5, 5, 5, 5], [0, 25, 0, -20, 0, 0, 0], [-30, 0, 0, 0, 0, 0, 0]):
            with self.subTest(offset=offset):
                session = ArmSession(self.model, self.pico, self.model.home+np.deg2rad(offset))
                self.assertLess(session.home_dip_m(), .05)
                snapshot = self.press(session)
                self.assertEqual(session.mode, 'HOMING')
                self.assertIsNone(snapshot['home_refused'])

    def test_refusal_is_reported_once_per_press_and_the_check_can_be_off(self):
        self.model.config['home_path_max_dip_m'] = 0.05
        session = ArmSession(self.model, self.pico, np.zeros(7))
        self.press(session)
        _, snapshot = session.step(frame(1), HEAD, STEP_S)
        self.assertIsNone(snapshot['home_refused'])
        self.model.config['home_path_max_dip_m'] = None
        session = ArmSession(self.model, self.pico, np.zeros(7))
        self.assertIsNone(self.press(session)['home_refused'])
        self.assertEqual(session.mode, 'HOMING')


class CompanionTests(FakeSdkCase):
    """The left arm A, on the right arm's connection: homed at start-up only when it is away from home."""

    def make(self, offset_deg=(0,)*7, start_deg=None, tracking=True):
        left_home = np.array(self.profile['left_home_deg'], dtype=float)
        self.sdk.joints[0] = list(left_home+np.array(offset_deg)) if start_deg is None else list(start_deg)
        self.sdk.tracking = tracking
        owner = self.backend()
        owner.connect()
        robot = MarvinRobot(MarvinModel(companion_profile(self.profile)), owner.companion('A'), self.clock)
        return owner, CompanionArm(robot, 0.01, robot.connect())

    def run_until_done(self, arm, limit=800):
        for _ in range(limit):
            self.clock.now += 0.01
            arm.step(self.clock.now)
            if arm.state == 'DONE':
                return True
        return False

    def sends(self):
        return [entry[1] for entry in self.sdk.log if entry[0] == 'send']

    def test_the_left_arm_can_be_enabled_in_position_mode(self):
        _, arm = self.make(offset_deg=(30, 0, 0, 0, 0, 0, 0))
        arm.mode = 'position'
        arm.start(self.clock.now)
        states = [(item[1], item[2]) for batch in self.sends() for item in batch if item[0] == 'set_state']
        self.assertEqual(states, [('A', 1)])
        self.assertEqual(arm.robot.mode, 'position')
        self.assertFalse(any(item[0] == 'set_impedance_type' for batch in self.sends() for item in batch))

    def test_the_left_arm_is_enabled_in_impedance_by_default(self):
        _, arm = self.make(offset_deg=(30, 0, 0, 0, 0, 0, 0))
        arm.start(self.clock.now)
        states = [(item[1], item[2]) for batch in self.sends() for item in batch if item[0] == 'set_state']
        self.assertEqual(states, [('A', 3)])

    def test_profile_is_the_left_arm_with_its_own_home_and_a_downward_base(self):
        profile = companion_profile(self.profile)
        self.assertEqual((profile['arm'], profile['base_up_sign']), ('A', -1))
        left, right = MarvinModel(profile), MarvinModel()
        np.testing.assert_allclose(np.rad2deg(left.home), [90, -90, -90, -90, 0, 0, 0])
        # Mirror image of the right home: same flange, with the downward base Y flipped.
        np.testing.assert_allclose(left.fk(left.home).position, right.fk(right.home).position*[1, -1, 1], atol=1e-9)

    def test_path_checks_use_each_arms_own_geometry_not_the_mirror_of_the_other(self):
        # From the stretched zero pose the straight joint path home dips 17 cm on the right arm but only 3 mm on the
        # left: the mirror rule holds for the end pose, not for the interpolation (J1 rolls the other way round).
        right, left = MarvinModel(), MarvinModel(companion_profile(self.profile))
        self.assertGreater(right.path_extremes(np.zeros(7), right.home)[0], .15)
        self.assertLess(left.path_extremes(np.zeros(7), left.home)[0], .05)

    def test_an_arm_already_at_home_is_neither_enabled_nor_commanded(self):
        owner, arm = self.make(offset_deg=[0.4, -0.3, 0, 0, 0, 0, 0.2])
        self.assertFalse(arm.needed)
        for _ in range(20):
            self.clock.now += 0.01
            arm.step(self.clock.now)
        self.assertEqual(self.sends(), [])
        self.assertEqual(self.sdk.states[0]['cur_state'], 0)
        self.assertIn('本来就在起始姿态附近', arm.exit_text())

    def test_an_arm_away_from_home_is_homed_then_held_and_servoed_off(self):
        owner, arm = self.make(offset_deg=[5, -4, 0, 3, 0, 0, 0])
        self.assertTrue(arm.needed)
        self.assertIsNone(arm.problem())
        arm.start(self.clock.now)
        self.assertEqual(self.sdk.states[0]['cur_state'], 3)
        self.assertTrue(self.run_until_done(arm))
        np.testing.assert_allclose(self.sdk.joints[0], self.profile['left_home_deg'], atol=0.1)
        self.assertEqual(self.sdk.states[0]['cur_state'], 0)
        batches = self.sends()
        self.assertEqual(batches[-1], [('set_state', 'A', 0)])
        self.assertEqual(batches[-2][0][0], 'set_joint_cmd_pose')          # held where it stood, then servo off
        self.assertEqual(self.sdk.commanded_arms(), {'A'})                  # the right arm was never touched
        self.assertIn('已回到起始姿态并下伺服', arm.exit_text())
        arm.step(self.clock.now+.01)                                        # done: further steps send nothing
        self.assertEqual(len(self.sends()), len(batches))

    def test_unsafe_paths_and_faulty_arms_are_refused_before_anything_is_enabled(self):
        for start, text in (([116, -70, -29, 47, 109, -11, -22], '会比起点和终点都低'),
                            ([-88, -105, 26, -75, -68, -5, 11], '离安装面只有')):
            with self.subTest(start=start):
                owner, arm = self.make(start_deg=start)
                arm.model.config['home_path_max_dip_m'] = 0.05             # off in the shipped config (no table)
                self.assertIn('左臂 A', arm.problem())
                self.assertIn(text, arm.problem())
                self.assertEqual(self.sends(), [])
        self.sdk.states[0].update(cur_state=100, err_code=13)
        owner, arm = self.make(offset_deg=[10, 0, 0, 0, 0, 0, 0])
        self.assertIn('急停', arm.problem())

    def test_the_true_joint_mirror_of_the_two_arms_is_a_sign_flip_of_j1_j3_j5_j7(self):
        # 2026-11-05: the 'J1 -> 180-J1, J2 -> -J2' rule written earlier is only right at poses like home.
        right, left = MarvinModel(), MarvinModel(companion_profile(self.profile))
        mirror = np.diag([1., -1., 1.])               # a right-base point (x, y, z) is the left-base point (x, -y, z)
        rng = np.random.default_rng(1)
        worst_true = worst_old = 0.0
        for _ in range(60):
            q = rng.uniform(-60, 60, 7)
            true = q*np.array([-1, 1, -1, 1, -1, 1, -1.])
            old = np.r_[180-q[0], -q[1], q[2:]]
            reference = [mirror @ t[:3, 3] for t in right.chain(np.deg2rad(q))[1:]]
            worst_true = max(worst_true, max(np.linalg.norm(a-t[:3, 3]) for a, t in zip(reference, left.chain(np.deg2rad(true))[1:])))
            worst_old = max(worst_old, max(np.linalg.norm(a-t[:3, 3]) for a, t in zip(reference, left.chain(np.deg2rad(old))[1:])))
        self.assertLess(worst_true, 1e-9)
        self.assertGreater(worst_old, 0.1)
        # left_home_deg is the shoulder twin (J1+180, -J2, J3+180) of the true mirror of the right home: the same pose.
        twin = lambda q: np.r_[q[0]+180, -q[1], q[2]+180, q[3:]]
        home = np.rad2deg(right.home)
        mirrored = home*np.array([-1, 1, -1, 1, -1, 1, -1.])
        wrapped = (twin(mirrored)+180) % 360-180
        np.testing.assert_allclose(wrapped, self.profile['left_home_deg'], atol=1e-9)
        np.testing.assert_allclose(left.fk(deg := np.deg2rad(self.profile['left_home_deg'])).position,
                                   mirror @ right.fk(right.home).position, atol=1e-9)

    def test_the_stretched_zero_pose_is_allowed_on_the_left_arm(self):
        owner, arm = self.make(start_deg=[0]*7)
        self.assertIsNone(arm.problem())

    def test_a_stuck_arm_stops_with_the_tracking_error_and_can_be_servoed_off(self):
        owner, arm = self.make(offset_deg=[10, 0, 0, 0, 0, 0, 0], tracking=False)
        arm.start(self.clock.now)
        with self.assertRaises(RuntimeError) as raised:
            self.run_until_done(arm)
        self.assertIn('左臂 A实际关节落后指令', str(raised.exception))
        self.assertEqual(arm.robot.close(), [])
        self.assertEqual(self.sdk.states[0]['cur_state'], 0)
        self.assertIn('回位中途停止', arm.exit_text())

    def test_a_controller_fault_on_the_left_arm_is_raised(self):
        owner, arm = self.make(offset_deg=[10, 0, 0, 0, 0, 0, 0])
        arm.start(self.clock.now)
        for _ in range(5):
            self.clock.now += 0.01
            arm.step(self.clock.now)
        self.sdk.states[0].update(cur_state=100, err_code=13)
        with self.assertRaises(RuntimeError) as raised:
            self.clock.now += 0.01
            arm.step(self.clock.now)
        self.assertIn('急停', str(raised.exception))

    def test_the_connection_is_released_once_by_the_arm_that_opened_it(self):
        owner, arm = self.make(offset_deg=[5, 0, 0, 0, 0, 0, 0])
        arm.start(self.clock.now)
        self.assertTrue(self.run_until_done(arm))
        arm.robot.close()
        self.assertNotIn(('release',), self.sdk.log)
        owner.disconnect()
        self.assertEqual(self.sdk.log.count(('release',)), 1)


class BrakeTests(FakeSdkCase):
    """python -m marvin_arm.brake: force the brakes open (BRAKx=2) and shut again (BRAKx=1)."""

    def setUp(self):
        super().setUp()
        from marvin_arm import brake
        self.brake, self.said = brake, []

    def backend_for(self, arm='B'):
        backend = MarvinBackend(self.profile, self.sdk, clock=self.clock, sleep=self.sleep, arm=arm)
        backend.connect()
        return backend

    def writes(self):
        return [entry[1:] for entry in self.sdk.log if entry[0] == 'param']

    def session(self, backend=None, sleep=None, **options):
        return self.brake.release_session(backend or self.backend_for(), emit=self.said.append, clock=self.clock,
                                          sleep=sleep or self.sleep, **options)

    def interrupt_after(self, calls):
        counter = {'n': 0}

        def sleep(seconds):
            counter['n'] += 1
            if counter['n'] > calls:
                raise KeyboardInterrupt
            self.clock.now += seconds
        return sleep

    def test_release_opens_the_brakes_then_always_shuts_them_on_ctrl_c(self):
        self.session(sleep=self.interrupt_after(5+8), wait_s=5)           # 5 countdown sleeps, then a few readout cycles
        self.assertEqual(self.writes(), [('BRAK1', 2), ('BRAK1', 1)])
        self.assertEqual(self.sdk.ints['BRAK1'], 1)
        self.assertEqual([entry for entry in self.sdk.log if entry[0] == 'send'], [])      # no state change, no command
        text = '\n'.join(self.said)
        self.assertIn('扶住手臂', text)
        self.assertIn('166 混合控制模式', text)
        self.assertIn('已强制松闸', text)
        self.assertIn('已强制抱闸', text)

    def test_the_left_arm_uses_its_own_brake_parameter(self):
        self.session(self.backend_for('A'), sleep=self.interrupt_after(3), wait_s=0)
        self.assertEqual(self.writes(), [('BRAK0', 2), ('BRAK0', 1)])

    def test_ctrl_c_during_the_countdown_sends_nothing(self):
        opened = self.session(sleep=self.interrupt_after(2), wait_s=5)
        self.assertFalse(opened)
        self.assertEqual(self.writes(), [])
        self.assertIn('已取消', '\n'.join(self.said))

    def test_release_is_refused_for_an_enabled_arm_or_one_with_an_error_and_nothing_is_written(self):
        for state, error in ((3, 0), (100, 13), (100, 6), (4, 0)):
            with self.subTest(state=state, error=error):
                self.sdk.states[1].update(cur_state=state, err_code=error)
                with self.assertRaises(RuntimeError) as raised:
                    self.session(wait_s=0)
                self.assertIn('不能强制松闸', str(raised.exception))
        self.assertEqual(self.writes(), [])

    def test_the_session_ends_by_shutting_the_brakes_after_the_time_limit(self):
        self.session(seconds=2.0, wait_s=0)
        self.assertEqual(self.writes(), [('BRAK1', 2), ('BRAK1', 1)])

    def test_a_lost_connection_ends_the_session_with_a_hold_attempt(self):
        backend = self.backend_for()
        calls = {'n': 0}
        original = backend._fresh

        def flaky():
            calls['n'] += 1
            if calls['n'] > 2:
                raise RuntimeError('控制器数据帧 1.000 s 未更新，判定通信中断')
            return original()
        backend._fresh = flaky
        self.session(backend, wait_s=0)
        self.assertEqual(self.writes(), [('BRAK1', 2), ('BRAK1', 1)])
        self.assertIn('连续读不到', '\n'.join(self.said))

    def test_a_failed_hold_is_reported_loudly(self):
        backend = self.backend_for()
        original = backend.set_parameter

        def failing(name, value):
            if value == 1:
                raise RuntimeError('设置控制器参数 BRAK1 失败（返回 -1）')
            return original(name, value)
        backend.set_parameter = failing
        self.session(backend, seconds=1.0, wait_s=0)
        text = '\n'.join(self.said)
        self.assertIn('抱闸失败', text)
        self.assertIn('立刻扶住手臂', text)

    def test_a_readback_that_does_not_match_is_a_warning_not_a_stop(self):
        self.sdk.ignore_param_writes = True
        self.session(seconds=1.0, wait_s=0)
        self.assertEqual(self.writes(), [('BRAK1', 2), ('BRAK1', 1)])      # still releases, still holds
        self.assertIn('读回 0', '\n'.join(self.said))

    def test_the_readout_marks_joints_near_the_controller_limit(self):
        self.sdk.joints[1] = [168.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.session(sleep=self.interrupt_after(2), wait_s=0)
        self.assertTrue(any('J1   168.0°!' in line for line in self.said))

    def test_hold_forces_the_brakes_in_state_0_or_error_and_refuses_an_enabled_arm(self):
        self.brake.hold_now(self.backend_for(), self.said.append, self.clock, self.sleep)
        self.assertEqual(self.writes(), [('BRAK1', 1)])
        self.sdk.states[1].update(cur_state=100, err_code=13)
        self.brake.hold_now(self.backend_for(), self.said.append, self.clock, self.sleep)
        self.assertEqual(self.writes(), [('BRAK1', 1), ('BRAK1', 1)])
        self.sdk.states[1].update(cur_state=3, err_code=0)
        with self.assertRaises(RuntimeError) as raised:
            self.brake.hold_now(self.backend_for(), self.said.append, self.clock, self.sleep)
        self.assertIn('servo_off', str(raised.exception))
        self.assertEqual(len(self.writes()), 2)

    def test_a_negative_controller_return_is_an_error(self):
        self.sdk.param_result = -1
        with self.assertRaises(RuntimeError):
            self.brake.hold_now(self.backend_for(), self.said.append, self.clock, self.sleep)




class SettingsTests(unittest.TestCase):
    def test_shipped_yaml_loads(self):
        settings = load_settings()
        self.assertEqual(len(settings['robot_pose']['home_deg']), 7)
        self.assertEqual(settings['teleop']['rate_hz'], 100)
        self.assertEqual(settings['teleop']['reach_limit']['start_ratio'], .96)   # arm may straighten (user, 2026-12-18)
        self.assertEqual(settings['teleop']['translation_scale'], 1.2)              # 1:1.2 (user, 2026-12-18)
        self.assertTrue(settings['runtime']['auto_home'])          # every start homes the arms (user request, 2026-11-05)
        self.assertTrue(settings['runtime']['auto_home_left_arm'])
        self.assertEqual(settings['robot_pose']['left_home_deg'], [90, -90, -90, -90, 0, 0, 0])

    def test_rate_is_limited_to_200_hz(self):
        settings = deepcopy(load_settings())
        for rate in (250, 10):
            settings['teleop']['rate_hz'] = rate
            with self.assertRaises(ValueError):
                validate_settings(settings)

    def test_impedance_gains_are_bounded(self):
        settings = deepcopy(load_settings())
        settings['servo']['joint_stiffness_nm_per_deg'] = [12]*7      # M6-CCS maximum is 10
        with self.assertRaises(ValueError):
            validate_settings(settings)
        settings = deepcopy(load_settings())
        settings['servo']['joint_damping'] = [0.3]*6
        with self.assertRaises(ValueError):
            validate_settings(settings)

    def test_controller_speed_cap_must_leave_room_for_the_host_limit(self):
        settings = deepcopy(load_settings())
        settings['servo']['velocity_ratio_percent'] = 10              # 18 deg/s < 1.2 x 0.5 rad/s
        with self.assertRaises(ValueError):
            validate_settings(settings)

    def test_home_correction_cannot_exceed_the_tracking_stop(self):
        settings = deepcopy(load_settings())
        settings['teleop']['home_offset_correction_max_deg'] = 20.0
        with self.assertRaises(ValueError):
            validate_settings(settings)
        settings['teleop']['max_tracking_error_rad'] = None
        validate_settings(settings)

    def test_feedback_must_be_read_well_within_its_timeout(self):
        settings = deepcopy(load_settings())
        settings['servo']['feedback_every_n_steps'] = 20             # 0.2 s between reads > 0.3 s / 2
        with self.assertRaises(ValueError):
            validate_settings(settings)

    def test_safety_settings_are_validated(self):
        settings = load_settings()
        self.assertEqual(settings['teleop']['max_tracking_error_rad'], 0.12)
        self.assertEqual(settings['teleop']['max_torque_fraction'], 0.7)
        self.assertIsNone(settings['teleop']['home_path_max_dip_m'])        # no table on site (2026-11-05)
        for key, bad in (('max_torque_fraction', 1.5), ('max_torque_fraction', 0), ('home_path_max_dip_m', -1)):
            changed = deepcopy(settings)
            changed['teleop'][key] = bad
            with self.assertRaises(ValueError, msg=(key, bad)):
                validate_settings(changed)
        for key in ('max_torque_fraction', 'home_path_max_dip_m'):
            changed = deepcopy(settings)
            changed['teleop'][key] = None
            validate_settings(changed)

    def test_left_arm_auto_home_needs_a_complete_left_home(self):
        settings = deepcopy(load_settings())
        settings['robot_pose']['left_home_deg'] = None
        with self.assertRaises(ValueError):
            validate_settings(settings)
        settings['robot_pose']['left_home_deg'] = [0]*6
        with self.assertRaises(ValueError):
            validate_settings(settings)
        settings['runtime']['auto_home_left_arm'] = False
        settings['robot_pose']['left_home_deg'] = None
        validate_settings(settings)

    def test_unknown_servo_keys_rejected(self):
        settings = deepcopy(load_settings())
        settings['servo']['joint_lpf_cutoff_hz'] = 3.0
        with self.assertRaises(ValueError):
            validate_settings(settings)


class TraceReportTests(unittest.TestCase):
    def rows(self, stamps, echo_delay_steps=3):
        rows = []
        for index, stamp in enumerate(stamps):
            sent = [index*.05, 0, 0, 0, 0, 0, 0]
            echoed = [max(index-echo_delay_steps, 0)*.05, 0, 0, 0, 0, 0, 0]
            rows.append({'time_s': index*.01, 'state': 'READY', 'reason': '', 'q_deg': sent,
                         'pico': {'stamp_ns': stamp, 'age_s': 0.0, 'connected': True, 'tracking_valid': True},
                         'controller': {'received_cmd_deg': echoed, 'sensor_torque_nm': [1.0, -2.5, 0, 0, 0, 0, 0],
                                        'frame_miss_cnt': 0, 'max_frame_miss_cnt': 2, 'max_sys_cyc_miss_cnt': 0}})
        return rows

    def test_pico_stalls_are_counted(self):
        from marvin_arm.trace_report import pico_text
        stamps = [1]*300+list(range(2, 102))+[101]*40+list(range(102, 202))     # 3 s start-up wait, one 0.41 s pause
        rows = self.rows(stamps)
        for row in rows:
            row['state'] = 'FOLLOWING'
        text = pico_text(rows)
        self.assertIn('跟随期间停顿 ≥250 ms 共 1 次', text)
        self.assertIn('最长 410 ms', text)
        self.assertIn('启动时等头显数据', text)

    def test_controller_command_delay_and_torque(self):
        from marvin_arm.trace_report import controller_text
        text = controller_text(self.rows(range(1, 201), echo_delay_steps=3))
        self.assertIn('约 30 ms', text)
        self.assertIn('[1.0, 2.5', text)
        self.assertIn('运行中最大 2', text)


class ReplayTests(unittest.TestCase):
    def test_trace_becomes_a_seven_joint_page(self):
        from marvin_arm import replay
        model = MarvinModel()
        session = ArmSession(model, load_pico_settings(model.profile))
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory, 'drive-test.jsonl')
            with trace.open('w') as stream:
                for now, item, headset in fake_inputs('normal'):
                    _, snapshot = session.step(item, headset, now)
                    stream.write(json.dumps({'time_s': now, **snapshot})+'\n')
            out, count = replay.build(trace, Path(directory, 'replay.html'), model)
            page = out.read_text(encoding='utf-8')
        self.assertGreater(count, 10)
        self.assertIn('<th>J7</th>', page)
        self.assertIn('Marvin', page)
        self.assertNotIn('__TRACE_DATA__', page)
        self.assertNotIn('NERO', page)


class CountingBackend(FakeBackend):
    def __init__(self, q):
        super().__init__(q)
        self.status_checks = 0

    def motion_error(self):
        self.status_checks += 1
        return super().motion_error()


class ScriptedController:
    """A PICO source whose frames are functions of the time since it was created (real clock, fresh stamp each poll)."""

    def __init__(self, grip=lambda t: 0.0, position=lambda t: (0.0, 1.2, -.3), home=lambda t: False, tracked=True,
                 gripper=lambda t: False):
        self.t0, self.grip, self.position, self.home, self.tracked = time.monotonic(), grip, position, home, tracked
        self.gripper = gripper
        self.polls = 0

    def poll(self):
        now = time.monotonic()
        t = now-self.t0
        self.polls += 1
        frame = ControllerFrame(stamp_ns=1_000_000_000+int(t*1e9), received_at_s=now, position=list(self.position(t)),
                                quaternion_xyzw=[0, 0, 0, 1], grip=self.grip(t), trigger=0.0,
                                tracking_valid=self.tracked, connected=True, home_button=self.home(t),
                                gripper_button=self.gripper(t))
        return frame, [0, 1.6, 0, 0, 0, 0, 1]

    def close(self):
        pass


class IdleSource:
    """A PICO source that never delivers a frame: the arm just holds, as with the headset off."""

    def poll(self):
        return None, None

    def close(self):
        pass


class CtrlCSource(IdleSource):
    def __init__(self, polls):
        self.polls = polls

    def poll(self):
        self.polls -= 1
        if self.polls < 0:
            raise KeyboardInterrupt
        return super().poll()


class TrackingBackend(CountingBackend):
    """A fake right arm whose measured joints follow what it was commanded (the plain fake never moves)."""

    def send_joints(self, q):
        super().send_joints(q)
        self.q = np.asarray(q, dtype=float)


class FakeGripper:
    """Stands in for lzgripper.Gripper: logs (arm, call) and whether any arm was enabled yet when it homed."""

    def __init__(self, arm, address, log, harness, fault=0, home_ok=True, grip_error=None):
        self.arm, self.address, self.log, self.harness = arm, address, log, harness
        self.fault, self.home_ok_result, self.grip_error = fault, home_ok, grip_error
        self.travel_deg, self.total, self.home_ok, self.measured_travel_deg = 180, 90.0, None, None

    def status(self):
        return SimpleNamespace(fault=self.fault, fault_text='过压', total_deg=self.total, iq_A=0.1, temp_C=30)

    def position(self, total_deg):
        return total_deg

    def home(self):
        backend = getattr(self.harness, 'current_backend', None)
        self.log.append((self.arm, 'home', backend is not None and 'start_servo' in backend.calls))
        self.home_ok, self.measured_travel_deg, self.total = self.home_ok_result, 190 if self.home_ok_result else 120, 180.0

    def grip(self, wait=True):
        if self.grip_error:
            raise self.grip_error
        self.log.append((self.arm, 'grip'))
        self.total = 0.0

    def open(self, wait=True):
        self.log.append((self.arm, 'open'))
        self.total = 180.0

    def free(self):
        self.log.append((self.arm, 'free'))


class FakeGripperBus:
    def __init__(self, log):
        self.log = log

    def close(self):
        self.log.append('bus.close')


class DriveHarness(unittest.TestCase):
    """Helpers only (no tests): the drive with a fake right-arm backend and a stand-in for the left arm."""

    def left_arm(self, offset_deg=(0,)*7, **sdk_options):
        """The left arm of a fake controller, as drive.open_companion would hand it over; real clocks."""
        profile = load_profile()
        sdk = FakeSdk(profile, np.rad2deg(MarvinModel().home).tolist())
        sdk.joints[0] = list(np.array(profile['left_home_deg'], dtype=float)+np.array(offset_deg))
        sdk.tracking = True
        for name, value in sdk_options.items():
            setattr(sdk, name, value)
        owner = MarvinBackend(profile, sdk)
        owner.connect()
        robot = MarvinRobot(MarvinModel(companion_profile(profile)), owner.companion('A'))
        self.left_sdk = sdk
        return CompanionArm(robot, 0.01, robot.connect())

    teleop_left = False        # the tests below this class's helpers drive the left arm as home-only (the old mode)
    gripper_faults = {}        # per test: FakeGripper options (fault, home_ok, grip_error)
    auto_home = None           # per test: override runtime.auto_home of the right arm (None = the shipped setting)

    def gripper_bank(self, settings, arms):
        """drive.GripperBank with fake grippers on a fake bus (the real one would open /dev/ttyUSB0)."""
        self.gripper_log = []
        self.bank = GripperBank(settings, arms, bus=FakeGripperBus(self.gripper_log), poll_s=0.05,
                                make_gripper=lambda lz, arm, address: FakeGripper(arm, address, self.gripper_log, self,
                                                                                  **self.gripper_faults))
        return self.bank

    def run_drive(self, seconds='0.5', source=None, left=None, left_source=None, backend_class=CountingBackend, extra=()):
        model = MarvinModel()
        model.profile['runtime']['teleop_left_arm'] = self.teleop_left
        if self.auto_home is not None:
            model.profile['runtime']['auto_home'] = self.auto_home
        backend = backend_class(model.home)
        self.current_backend, self.bank, self.gripper_log = backend, None, []
        duration = [] if seconds is None else ['--seconds', seconds]
        left = left or (None if self.teleop_left else self.left_arm())
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(drive, 'MarvinModel', lambda: model), \
                patch.object(drive, 'MarvinRobot', lambda m: MarvinRobot(m, backend)), \
                patch.object(drive, 'open_companion', lambda robot, profile, period, **kw: left), \
                patch.object(drive, 'open_second_source', lambda first, side, timeout: left_source or IdleSource()), \
                patch.object(drive, 'open_left_channel', lambda robot, profile, period, src, **kw: left), \
                patch.object(drive, 'open_pico_source', lambda side, timeout: source or IdleSource()), \
                patch.object(drive, 'remember_log_directory'), \
                patch.object(drive, 'GripperBank', self.gripper_bank), \
                patch('builtins.input', side_effect=AssertionError('no prompt')), \
                patch.object(sys, 'argv', ['drive', '--source', 'pico', '--enable-motion', *duration,
                                           '--out', f'{directory}/trace.jsonl', '--log-dir', directory, *extra]), \
                redirect_stdout(io.StringIO()) as printed:
            try:
                drive.main()
            finally:
                path = Path(directory, 'trace.jsonl')
                self.rows = [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []
                self.printed = printed.getvalue()
        return model, backend, self.rows, self.printed



class LoopTests(DriveHarness):
    def test_enable_motion_enables_without_a_prompt(self):
        # The ENABLE prompt was removed on 2026-11-04; input() would raise in this test.
        _, backend, rows, printed = self.run_drive()
        self.assertIn('start_servo', backend.calls)
        self.assertIn('即将进入关节阻抗', printed)
        self.assertNotIn('输入 ENABLE', printed)

    def test_servo_mode_position_enables_in_position_mode_and_says_so(self):
        _, backend, rows, printed = self.run_drive(extra=('--servo-mode', 'position'))
        self.assertEqual(backend.mode, 'position')
        self.assertIn('即将进入位置模式', printed)
        self.assertNotIn('即将进入关节阻抗', printed)

    def test_the_default_servo_mode_is_impedance(self):
        _, backend, rows, printed = self.run_drive()
        self.assertEqual(backend.mode, 'impedance')

    def test_without_seconds_it_runs_until_ctrl_c(self):
        self.assertIsNone(load_settings()['runtime']['default_run_seconds'])
        _, backend, rows, printed = self.run_drive(seconds=None, source=CtrlCSource(polls=300))
        self.assertEqual(len(rows), 300)
        self.assertIn('收到停止指令', printed)
        self.assertEqual(backend.calls[-2:], ['stop_servo', 'disconnect'])

    def test_every_cycle_sends_and_reads(self):
        _, backend, rows, _ = self.run_drive()
        loops = len(backend.sent)-1                       # enable() sends one hold command before the loop
        self.assertGreater(loops, 20)
        self.assertEqual(len(rows), loops)
        self.assertEqual(backend.status_checks-1, loops)
        self.assertTrue(all(row['feedback_fresh'] for row in rows))

    def test_the_arm_holds_still_without_input_and_stops_cleanly(self):
        model, backend, rows, printed = self.run_drive()
        for command in backend.sent:
            np.testing.assert_allclose(command, model.home, atol=1e-9)
        self.assertEqual(backend.calls[-2:], ['stop_servo', 'disconnect'])
        self.assertIn('原地保持、下伺服（抱闸）并断开', printed)
        self.assertIn('Grip 跟随段：0 段', printed)


class LeftArmStartTests(DriveHarness):
    """Every start homes both arms: the right through ArmSession, the left through CompanionArm."""

    def test_a_left_arm_at_home_is_not_touched_at_all(self):
        _, backend, rows, printed = self.run_drive()
        self.assertEqual([entry for entry in self.left_sdk.log if entry[0] == 'send'], [])
        self.assertIn('已在起始姿态附近，不使能、不发指令', printed)
        self.assertIn('本来就在起始姿态附近', printed)
        self.assertEqual(rows[-1]['left_arm']['state'], 'IDLE')

    def test_a_left_arm_away_from_home_is_homed_while_the_right_arm_runs_and_then_servoed_off(self):
        left = self.left_arm(offset_deg=[2, -1.5, 0, 1, 0, 0, 0])
        _, backend, rows, printed = self.run_drive(seconds='2.5', left=left)
        states = [row['left_arm']['state'] for row in rows if row.get('left_arm')]
        self.assertIn('HOMING', states)
        self.assertEqual(states[-1], 'DONE')
        np.testing.assert_allclose(self.left_sdk.joints[0], load_profile()['left_home_deg'], atol=0.2)
        self.assertEqual(self.left_sdk.states[0]['cur_state'], 0)
        self.assertEqual(self.left_sdk.commanded_arms(), {'A'})
        self.assertIn('已回到起始姿态并下伺服', printed)
        self.assertIn('使能后自动回位', printed)                       # the right arm's own start-up home
        self.assertEqual(backend.calls[-2:], ['stop_servo', 'disconnect'])

    def test_the_left_arm_is_enabled_before_the_right_one(self):
        left = self.left_arm(offset_deg=[2, 0, 0, 0, 0, 0, 0])
        order = []
        original = left.start
        left.start = lambda now: (order.append('left'), original(now))[1]
        _, backend, _, _ = self.run_drive(seconds='0.3', left=left)
        self.assertEqual(order, ['left'])
        self.assertIn('start_servo', backend.calls)

    def test_an_unsafe_left_path_refuses_the_whole_start_before_either_arm_is_enabled(self):
        left = self.left_arm(offset_deg=[0]*7)
        left.q0 = np.deg2rad([116, -70, -29, 47, 109, -11, -22])        # as read at connect: dips 38 cm on the way home
        left.model.config['home_path_max_dip_m'] = 0.05                 # the table check is off in the shipped config
        with self.assertRaises(RuntimeError) as raised:
            self.run_drive(left=left)
        self.assertIn('左臂 A', str(raised.exception))
        self.assertIn('会比起点和终点都低', str(raised.exception))
        self.assertEqual([entry for entry in self.left_sdk.log if entry[0] == 'send'], [])

    def test_a_fault_on_the_left_arm_stops_both_arms(self):
        def estop_after_a_while(sdk):
            if sdk.serial > 150:
                sdk.states[0].update(cur_state=100, err_code=13)
        left = self.left_arm(offset_deg=[10, 0, 0, 0, 0, 0, 0], after_subscribe=estop_after_a_while)
        with self.assertRaises(RuntimeError) as raised:
            _, backend, _, _ = self.run_drive(seconds='3', left=left)
        self.assertIn('急停', str(raised.exception))
        # The cleanup held the left arm and sent it to servo off (a real E-stop stays latched; the request is what counts),
        # then closed the teleoperated arm, which owns the connection.
        sends = [entry[1] for entry in self.left_sdk.log if entry[0] == 'send']
        self.assertEqual(sends[-1], [('set_state', 'A', 0)])
        self.assertEqual(sends[-2][0][:2], ('set_joint_cmd_pose', 'A'))
        self.assertIn('回位中途停止', self.printed)


class LeftTeleopTests(unittest.TestCase):
    """The left arm A teleoperated by the left controller: model, direction matrix, mirror of the right arm."""

    def setUp(self):
        self.profile = load_profile()
        self.right = MarvinModel(self.profile)
        self.left = MarvinModel(left_profile(self.profile))
        self.mirror = np.diag([1., -1., 1.])        # a right-base point (x, y, z) is the left-base point (x, -y, z)

    def sessions(self, **filters):
        right = ArmSession(self.right, {**load_pico_settings(self.right.profile), **filters})
        lp = left_profile(self.profile)
        left = ArmSession(self.left, {**load_pico_settings(lp), **filters})
        return right, left

    def test_the_left_profile_is_arm_a_with_its_own_matrix_home_and_controller(self):
        profile = left_profile(self.profile)
        self.assertEqual((profile['arm'], profile['base_up_sign'], profile['pico']['side']), ('A', -1, 'left'))
        self.assertEqual(profile['controller_to_robot'], [[0, 0, -1], [0, -1, 0], [-1, 0, 0]])
        np.testing.assert_allclose(np.rad2deg(self.left.home), [90, -90, -90, -90, 0, 0, 0])
        self.assertEqual(self.profile['pico']['side'], 'right')               # the right arm still uses the right controller
        self.assertEqual(load_pico_settings(profile)['side'], 'left')

    def test_the_left_matrix_is_the_right_one_turned_with_the_base(self):
        right = np.array(self.profile['controller_to_robot'], dtype=float)
        left = np.array(self.profile['left_controller_to_robot'], dtype=float)
        np.testing.assert_allclose(left, np.diag([1., -1., -1.]) @ right)       # left base = right base turned 180 deg about X
        pico_forward, pico_right, pico_up = [0, 0, -1.], [1., 0, 0], [0, 1., 0]
        np.testing.assert_allclose(left @ pico_forward, [1, 0, 0])               # forward -> +X
        np.testing.assert_allclose(left @ pico_right, [0, 0, -1])                # right   -> -Z (Z is the left arm's outward axis)
        np.testing.assert_allclose(left @ pico_up, [0, -1, 0])                   # up      -> -Y (Y points down)

    def test_a_mirrored_hand_makes_the_left_flange_the_mirror_of_the_right_flange(self):
        right, left = self.sessions(position_filter_alpha=1, orientation_filter_alpha=1)
        rotation_of = lambda angle: Rotation.from_euler('xyz', [0, angle, 0]).as_quat().tolist()
        mirror_q = lambda q: (np.diag([-1, 1, 1.]) @ Rotation.from_quat(q).as_matrix() @ np.diag([-1, 1, 1.]))
        origin = np.array([.2, 1.2, -.3])
        worst = 0.0
        for index in range(0, 160):
            now = index*STEP_S
            t = max(index-1, 0)/100
            offset = np.array([.08*np.sin(2*t), .10*t, -.12*t])                  # right, up and forward, smoothly
            spin = 0.0 if index < 2 else .4*t
            quat = rotation_of(spin)
            mirrored_quat = Rotation.from_matrix(mirror_q(quat)).as_quat().tolist()
            grip = 0.0 if index == 0 else 1.0
            r = ControllerFrame(index+1, now, (origin+offset).tolist(), quat, grip, connected=True, tracking_valid=True)
            l = ControllerFrame(index+1, now, (origin+offset*[-1, 1, 1]).tolist(), mirrored_quat, grip, connected=True, tracking_valid=True)
            _, rs = right.step(r, HEAD, now)
            _, ls = left.step(l, HEAD, now)
            self.assertEqual((rs['state'], ls['state']), ('READY', 'READY') if index == 0 else ('FOLLOWING', 'FOLLOWING'),
                             (index, rs['reason'], ls['reason']))
            if index >= 2:
                worst = max(worst, float(np.linalg.norm(self.mirror @ np.array(rs['target_m'])-np.array(ls['target_m']))))
        self.assertLess(worst, 1e-9)                      # the Cartesian targets are exact mirrors at every step
        # the commanded flanges agree to the IK tolerance; the joint numbers differ (the left home is the shoulder twin)
        np.testing.assert_allclose(self.mirror @ right.model.fk(right.q).position, left.model.fk(left.q).position, atol=3e-3)
        self.assertGreater(np.max(np.abs(right.q-left.q)), 0.5)

    def test_each_hand_direction_moves_the_left_flange_the_expected_way_in_the_left_base(self):
        # forward -> +X, right -> -Z, up -> -Y of the LEFT base; a 2 mm hand step is exactly translation_scale x 2 mm of target.
        for name, step, expected in (('forward', [0, 0, -.002], [.002, 0, 0]), ('back', [0, 0, .002], [-.002, 0, 0]),
                                     ('right', [.002, 0, 0], [0, 0, -.002]), ('left', [-.002, 0, 0], [0, 0, .002]),
                                     ('up', [0, .002, 0], [0, -.002, 0]), ('down', [0, -.002, 0], [0, .002, 0])):
            with self.subTest(direction=name):
                _, left = self.sessions(position_filter_alpha=1, orientation_filter_alpha=1)
                origin = np.array([.2, 1.2, -.3])
                left.step(ControllerFrame(1, 0.0, origin.tolist(), [0, 0, 0, 1], 0.0, connected=True, tracking_valid=True), HEAD, 0.0)
                _, anchor = left.step(ControllerFrame(2, STEP_S, origin.tolist(), [0, 0, 0, 1], 1.0, connected=True, tracking_valid=True), HEAD, STEP_S)
                _, moved = left.step(ControllerFrame(3, 2*STEP_S, (origin+step).tolist(), [0, 0, 0, 1], 1.0, connected=True, tracking_valid=True), HEAD, 2*STEP_S)
                scale = left.controller.inner.config['translation_scale']
                np.testing.assert_allclose(np.asarray(moved['target_m'])-anchor['target_m'], scale*np.asarray(expected), atol=1e-12)

    def test_the_left_home_is_the_mirror_pose_of_the_right_home(self):
        np.testing.assert_allclose(self.left.fk(self.left.home).position, self.mirror @ self.right.fk(self.right.home).position, atol=1e-9)

    def test_the_twin_home_keeps_the_left_arm_far_from_the_shoulder_limit_where_the_right_arm_meets_it(self):
        # 2026-11-05: the logged right-hand motion that drove J1 to 167 deg on the right arm, mirrored onto the left hand:
        # the true-mirror home would meet the same limit, the shoulder twin used as the left home stays 70+ deg away.
        # Here: 'up and out' for the right hand is 'up and out' for the left; compare the J1 margin along a sweep.
        def worst_margin(model, matrix_side):
            pico = {**load_pico_settings(left_profile(self.profile)), 'position_filter_alpha': 1, 'orientation_filter_alpha': 1}
            session = ArmSession(model, pico)
            origin, closest = np.array([.2, 1.2, -.3]), np.inf
            session.step(ControllerFrame(1, 0.0, origin.tolist(), [0, 0, 0, 1], 0.0, connected=True, tracking_valid=True), HEAD, 0.0)
            for index in range(1, 400):
                reach = min(index/300, 1.0)
                hand = origin+np.array([-.30*reach, .35*reach, -.10*reach])       # left hand: out to the left, up, a little forward
                session.model.config['max_translation_speed_m_s'] = 5.0
                session.model.config['max_joint_speed_rad_s'] = 50.0
                q, _ = session.step(ControllerFrame(index+1, index*STEP_S, hand.tolist(), [0, 0, 0, 1], 1.0, connected=True, tracking_valid=True), HEAD, index*STEP_S)
                closest = min(closest, float(np.rad2deg(min(q[0]-model.lower[0], model.upper[0]-q[0]))))
            return closest
        twin = worst_margin(self.left, 'twin')
        profile = left_profile(self.profile)
        profile['home_deg'] = [-90, 90, 90, -90, 0, 0, 0]
        mirror_home = worst_margin(MarvinModel(profile), 'mirror')
        self.assertGreater(twin, mirror_home+30)

    def test_a_left_controller_that_is_not_tracked_leaves_the_left_arm_holding(self):
        _, left = self.sessions()
        held = left.q.copy()
        for index in range(40):
            item = ControllerFrame(index+1, index*STEP_S, [0, 1.2, -.3], [0, 0, 0, 1], 1.0, connected=True, tracking_valid=False)
            q, snapshot = left.step(item, HEAD, index*STEP_S)
        np.testing.assert_allclose(q, held)
        self.assertEqual(snapshot['state'], 'LATCHED')

    def test_the_second_pico_source_reads_the_other_controller_on_the_same_sdk(self):
        calls = []
        sdk = SimpleNamespace(**{name: (lambda *a, _n=name: calls.append(_n) or (1 if 'stamp' in _n else [0, 0, 0, 0, 0, 0, 1]))
                                 for name in ('get_time_stamp_ns', 'get_headset_pose', 'get_right_controller_pose', 'get_right_grip',
                                              'get_right_trigger', 'get_left_controller_pose', 'get_left_grip', 'get_left_trigger')},
                             get_B_button=lambda: True, get_Y_button=lambda: False,
                             close=lambda: calls.append('sdk.close'))
        first = PicoSource(sdk, 'right')
        first.close = sdk.close
        second = open_second_source(first, 'left')
        self.assertIs(second.sdk, first.sdk)
        self.assertEqual((first.side, second.side), ('right', 'left'))
        second.close()
        self.assertNotIn('sdk.close', calls)                       # only the first source closes the SDK
        self.assertTrue(first._home_button())                      # B on the right controller
        self.assertFalse(second._home_button())                    # Y on the left controller
        with self.assertRaises(ValueError):
            open_second_source(first, 'right')

    def test_settings_validate_the_left_matrix_and_the_switch(self):
        settings = load_settings()
        self.assertTrue(settings['runtime']['teleop_left_arm'])
        for bad in ([[1, 0, 0], [0, 1, 0], [0, 0, -1]],            # a reflection, determinant -1
                    [[1, 1, 0], [0, 1, 0], [0, 0, 1]],             # not orthogonal
                    [[1, 0], [0, 1]]):
            changed = deepcopy(settings)
            changed['robot_pose']['left_controller_to_robot'] = bad
            with self.assertRaises(ValueError, msg=bad):
                validate_settings(changed)
        changed = deepcopy(settings)
        changed['runtime']['teleop_left_arm'] = 'yes'
        with self.assertRaises(ValueError):
            validate_settings(changed)


class LeftTeleopLoopTests(DriveHarness):
    """The whole drive with both arms teleoperated: the right through the fake robot backend, the left through a
    LeftChannel on a fake SDK, each with its own scripted PICO controller."""
    teleop_left = True

    def channel(self, source, offset_deg=(0,)*7, auto_home=False, **sdk_options):
        profile = load_profile()
        profile['runtime']['auto_home_left_arm'] = auto_home
        sdk = FakeSdk(profile, np.rad2deg(MarvinModel().home).tolist())
        sdk.joints[0] = list(np.array(profile['left_home_deg'], dtype=float)+np.array(offset_deg))
        sdk.tracking = True
        for name, value in sdk_options.items():
            setattr(sdk, name, value)
        self.left_sdk = sdk
        owner = MarvinBackend(profile, sdk)
        owner.connect()
        return open_left_channel(SimpleNamespace(backend=owner), profile, 0.01, source)

    def run_both(self, left, seconds='1.5', source=None, left_source=None, **kwargs):
        # open_left_channel is patched by run_drive to hand over `left`
        return self.run_drive(seconds=seconds, source=source, left=left, left_source=left_source, **kwargs)

    def flange_left(self):
        model = MarvinModel(left_profile(load_profile()))
        return model.fk(np.deg2rad(self.left_sdk.joints[0])).position

    def test_the_left_controller_moves_only_the_left_arm(self):
        forward = lambda t: (0.0, 1.2, -.3-min(max(t-.3, 0), .8)*.1)             # 8 cm forward in 0.8 s
        left_source = ScriptedController(grip=lambda t: 1.0 if t > .3 else 0.0, position=forward)
        left = self.channel(left_source)
        start = self.flange_left().copy()
        model, backend, rows, printed = self.run_both(left, seconds='1.8', left_source=left_source)
        moved = self.flange_left()-start
        self.assertGreater(moved[0], .04)                                        # forward = +X of the left base
        self.assertLess(np.max(np.abs(moved[1:])), 6e-3)
        self.assertEqual(self.left_sdk.commanded_arms(), {'A'})
        for command in backend.sent:                                             # the right arm only held its pose
            np.testing.assert_allclose(command, model.home, atol=1e-9)
        left_rows = [row['left_arm'] for row in rows if row.get('left_arm')]
        self.assertIn('FOLLOWING', {row['state'] for row in left_rows})
        self.assertTrue(all(row['pico'] for row in left_rows if row['pico'] is not None))
        self.assertIn('左臂 A', printed)
        self.assertIn('由左手柄遥操', printed)
        self.assertIn('左臂 A 也会同时使能', printed)
        self.assertEqual(backend.calls[-2:], ['stop_servo', 'disconnect'])

    def test_the_reason_a_run_stopped_is_the_last_row_of_the_trace(self):
        # 2026-11-05: the stop reason (left J7 tracking error) reached the terminal but never the trace file,
        # so a run could only be explained from the terminal paste.
        def estop_after_a_while(sdk):
            if sdk.serial > 150:
                sdk.states[0].update(cur_state=100, err_code=13)
        left = self.channel(ScriptedController(), after_subscribe=estop_after_a_while)
        with self.assertRaises(RuntimeError):
            self.run_both(left, seconds='3')
        self.assertGreater(len(self.rows), 5)
        self.assertEqual(self.rows[-1]['state'], 'ERROR')
        self.assertIn('急停', self.rows[-1]['reason'])
        self.assertTrue(all(row['state'] != 'ERROR' for row in self.rows[:-1]))

    def test_a_slow_right_arm_enable_does_not_trip_the_left_arms_send_watchdog(self):
        # 2026-11-05, first real two-arm run: the left arm is enabled first, the right arm's enable (parameter
        # reads, hold read-back, state switch) took longer than max_step_interval_s, and the first left step
        # raised "Command loop stalled". Fake backends enable instantly, so the delay is made explicit here.
        class SlowEnable(CountingBackend):
            def start_servo(self, *args, **kwargs):
                time.sleep(0.45)
                return super().start_servo(*args, **kwargs)
        self.assertLess(MarvinModel().config['max_step_interval_s'], 0.45)
        left = self.channel(ScriptedController())
        model, backend, rows, printed = self.run_both(left, seconds='0.5', backend_class=SlowEnable)
        self.assertGreater(len([row for row in rows if row.get('left_arm')]), 20)
        self.assertEqual(left.robot.commands_sent, 1+len(rows))                # enable hold + one per cycle
        self.assertNotIn('Command loop stalled', printed)

    def test_the_watchdog_can_only_be_rearmed_right_after_enabling(self):
        left = self.channel(ScriptedController())
        with self.assertRaises(RuntimeError):
            left.robot.rearm()                                                 # not enabled yet
        left.start(time.monotonic())
        left.robot.rearm()                                                     # only the enable hold was sent
        left.step()
        with self.assertRaises(RuntimeError):
            left.robot.rearm()                                                 # a loop command went out: refuse
        left.robot.close()

    def test_a_real_stall_in_the_loop_still_stops_the_left_arm(self):
        left = self.channel(ScriptedController())
        left.start(time.monotonic())
        left.robot.rearm()
        left.step()
        time.sleep(0.35)
        with self.assertRaisesRegex(RuntimeError, 'Command loop stalled|Control loop interval is invalid'):   # either layer stops it
            left.step()
        left.robot.close()

    def test_the_right_controller_still_moves_only_the_right_arm_and_the_left_arm_holds(self):
        right_source = ScriptedController(grip=lambda t: 1.0 if t > .3 else 0.0,
                                          position=lambda t: (0.0, 1.2, -.3-min(max(t-.3, 0), .8)*.1))
        left = self.channel(ScriptedController())
        held = list(self.left_sdk.joints[0])
        model, backend, rows, _ = self.run_both(left, seconds='1.8', source=right_source, backend_class=TrackingBackend)
        self.assertGreater(np.max(np.abs(np.array(backend.sent[-1])-model.home)), .02)       # the right arm moved
        np.testing.assert_allclose(self.left_sdk.joints[0], held, atol=0.2)                  # the left arm stayed
        states = {row['left_arm']['state'] for row in rows if row.get('left_arm')}
        self.assertTrue(states <= {'READY', 'LATCHED', 'WAIT_RELEASE'}, states)

    def test_the_left_controller_y_button_homes_the_left_arm(self):
        pressed = lambda t: .3 < t < .5
        left_source = ScriptedController(home=pressed)
        left = self.channel(left_source, offset_deg=[8, 0, 0, 0, 0, 0, 0])
        self.run_both(left, seconds='4.0', left_source=left_source)
        np.testing.assert_allclose(self.left_sdk.joints[0], load_profile()['left_home_deg'], atol=0.6)

    def test_with_auto_home_both_arms_go_home_at_start(self):
        left = self.channel(ScriptedController(), offset_deg=[6, -4, 0, 3, 0, 0, 0], auto_home=True)
        _, backend, rows, printed = self.run_both(left, seconds='3.5')
        np.testing.assert_allclose(self.left_sdk.joints[0], load_profile()['left_home_deg'], atol=0.6)
        self.assertIn('使能后自动回起始姿态', printed)
        states = [row['left_arm']['state'] for row in rows if row.get('left_arm')]
        self.assertIn('HOMING', states)

    def test_a_faulty_left_arm_refuses_the_start_before_the_right_arm_is_enabled(self):
        left = self.channel(ScriptedController(), offset_deg=[0]*7)
        self.left_sdk.states[0].update(cur_state=100, err_code=13)
        left.robot.info['state'], left.robot.info['error'] = 100, 13
        with self.assertRaises(RuntimeError) as raised:
            self.run_both(left)
        self.assertIn('急停', str(raised.exception))
        self.assertIn('左臂 A', str(raised.exception))
        self.assertEqual([entry for entry in self.left_sdk.log if entry[0] == 'send'], [])

    def test_a_fault_on_the_left_arm_stops_both_arms(self):
        def estop_after_a_while(sdk):
            if sdk.serial > 120:
                sdk.states[0].update(cur_state=100, err_code=13)
        left = self.channel(ScriptedController(), after_subscribe=estop_after_a_while)
        with self.assertRaises(RuntimeError) as raised:
            _, backend, _, _ = self.run_both(left, seconds='3')
        self.assertIn('急停', str(raised.exception))
        sends = [entry[1] for entry in self.left_sdk.log if entry[0] == 'send']
        self.assertEqual(sends[-1], [('set_state', 'A', 0)])
        self.assertEqual(sends[-2][0][:2], ('set_joint_cmd_pose', 'A'))
        self.assertIn('已原地保持、下伺服', self.printed)

    def test_the_left_arm_is_closed_before_the_right_arm_releases_the_connection(self):
        # The right arm's backend owns the connection: if it disconnected first, the left arm's hold and servo off
        # (sent through the same connection) could no longer be delivered.
        left = self.channel(ScriptedController())
        events = []
        close_left = left.robot.close
        left.robot.close = lambda: (events.append('left closed'), close_left())[1]

        class Recording(CountingBackend):
            def stop_servo(self):
                events.append('right stop_servo')
                super().stop_servo()

            def disconnect(self):
                events.append('right disconnect (releases the connection)')
                super().disconnect()
        self.run_both(left, seconds='0.6', backend_class=Recording)
        self.assertEqual(events, ['left closed', 'right stop_servo', 'right disconnect (releases the connection)'])
        self.assertEqual([entry[1] for entry in self.left_sdk.log if entry[0] == 'send'][-1], [('set_state', 'A', 0)])

    def test_a_fault_on_the_right_arm_stops_the_left_arm_too(self):
        left = self.channel(ScriptedController())

        class RightFault(CountingBackend):
            def motion_error(self):
                super().motion_error()
                return '急停' if self.status_checks > 40 else None
        model = MarvinModel()
        model.profile['runtime']['teleop_left_arm'] = True
        backend = RightFault(model.home)
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(drive, 'MarvinModel', lambda: model), \
                patch.object(drive, 'MarvinRobot', lambda m: MarvinRobot(m, backend)), \
                patch.object(drive, 'open_left_channel', lambda robot, profile, period, src, **kw: left), \
                patch.object(drive, 'open_second_source', lambda first, side, timeout: ScriptedController()), \
                patch.object(drive, 'open_pico_source', lambda side, timeout: IdleSource()), \
                patch.object(drive, 'remember_log_directory'), \
                patch.object(drive, 'GripperBank', self.gripper_bank), \
                patch.object(sys, 'argv', ['drive', '--source', 'pico', '--enable-motion', '--seconds', '3',
                                           '--out', f'{directory}/trace.jsonl', '--log-dir', directory]), \
                redirect_stdout(io.StringIO()):
            with self.assertRaises(RuntimeError) as raised:
                drive.main()
        self.assertIn('急停', str(raised.exception))
        sends = [entry[1] for entry in self.left_sdk.log if entry[0] == 'send']
        self.assertEqual(sends[-1], [('set_state', 'A', 0)])                       # the left arm was held and servoed off
        self.assertEqual(backend.calls[-2:], ['stop_servo', 'disconnect'])         # then the right one, which owns the connection

    def test_the_trace_and_the_report_carry_the_left_arm(self):
        left_source = ScriptedController(grip=lambda t: 1.0 if t > .3 else 0.0,
                                         position=lambda t: (0.0, 1.2, -.3-min(max(t-.3, 0), .6)*.1))
        left = self.channel(left_source)
        _, _, rows, printed = self.run_both(left, seconds='1.5', left_source=left_source)
        row = next(row['left_arm'] for row in rows if row['left_arm']['state'] == 'FOLLOWING')
        for key in ('q_deg', 'flange_m', 'target_m', 'feedback_q_deg', 'pico', 'controller', 'diagnostics', 'limits'):
            self.assertIn(key, row)
        self.assertEqual(set(row['pico']), {'stamp_ns', 'age_s', 'connected', 'tracking_valid', 'home_button', 'gripper_button'})
        self.assertIn('received_cmd_deg', row['controller'])
        lines = '\n'.join(left_lines(rows))
        self.assertIn('左臂 A（左手柄遥操）', lines)
        self.assertIn('Grip 跟随段：1 段', lines)
        self.assertIn('PICO 数据', lines)
        self.assertIn('左臂 A（左手柄遥操）', printed)                               # drive prints it with the run report

    def test_offline_preview_runs_the_left_arm_as_a_model_only(self):
        left_source = ScriptedController(grip=lambda t: 1.0 if t > .3 else 0.0,
                                         position=lambda t: (0.0, 1.2, -.3-min(max(t-.3, 0), .6)*.1))
        model = MarvinModel()
        model.profile['runtime']['teleop_left_arm'] = True
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(drive, 'MarvinModel', lambda: model), \
                patch.object(drive, 'MarvinRobot', side_effect=AssertionError('no robot in offline preview')), \
                patch.object(drive, 'open_second_source', lambda first, side, timeout: left_source), \
                patch.object(drive, 'open_pico_source', lambda side, timeout: IdleSource()), \
                patch.object(drive, 'remember_log_directory'), \
                patch.object(sys, 'argv', ['drive', '--source', 'pico', '--seconds', '1.5',
                                           '--out', f'{directory}/trace.jsonl', '--log-dir', directory]), \
                redirect_stdout(io.StringIO()) as printed:
            drive.main()
            rows = [json.loads(line) for line in Path(directory, 'trace.jsonl').read_text().splitlines()]
        states = {row['left_arm']['state'] for row in rows if row.get('left_arm')}
        self.assertIn('FOLLOWING', states)
        self.assertIn('离线预览：左臂只在模型里跟随左手柄', printed.getvalue())
        self.assertTrue(all(row['left_arm']['commands_sent'] == 0 for row in rows if row.get('left_arm', {}).get('commands_sent') is not None))


class GripperLoopTests(DriveHarness):
    """Right A / left X toggle that arm's gripper; B / Y home. Grippers home before any arm is enabled."""
    teleop_left = True

    def channel(self, source):
        return LeftTeleopLoopTests.channel(self, source)

    def wait_for(self, predicate, timeout=2.0):
        deadline = time.monotonic()+timeout
        while not predicate() and time.monotonic() < deadline:
            time.sleep(.01)

    def test_a_toggles_the_right_gripper_x_the_left_one_and_grippers_home_before_any_arm_is_enabled(self):
        right = ScriptedController(gripper=lambda t: .2 < t < .3 or .6 < t < .7 or 1.0 < t < 1.1)   # three presses
        left_source = ScriptedController(gripper=lambda t: .4 < t < .5)                              # one press
        left = self.channel(left_source)
        _, backend, rows, printed = self.run_drive(seconds='1.5', source=right, left=left, left_source=left_source)
        homes = [entry for entry in self.gripper_log if entry[1:2] == ('home',)]
        self.assertEqual(homes, [('B', 'home', False), ('A', 'home', False)])       # both homed, no arm enabled yet
        actions = [entry for entry in self.gripper_log if isinstance(entry, tuple) and entry[1] in ('grip', 'open')]
        self.assertEqual([a for a in actions if a[0] == 'B'], [('B', 'grip'), ('B', 'open'), ('B', 'grip')])
        self.assertEqual([a for a in actions if a[0] == 'A'], [('A', 'grip')])
        # At exit: both closed, so neither is released; the port is closed.
        self.assertNotIn(('B', 'free'), self.gripper_log)
        self.assertNotIn(('A', 'free'), self.gripper_log)
        self.assertEqual(self.gripper_log[-1], 'bus.close')
        self.assertIn('右夹爪（右臂 B）：仍在夹持', printed)
        self.assertEqual(rows[-1]['grippers']['B']['closed'], True)
        self.assertNotIn('ERROR', [row['state'] for row in rows])

    def test_the_gripper_button_does_not_home_the_arm_and_b_does(self):
        self.auto_home = False
        right = ScriptedController(gripper=lambda t: .2 < t < .4)
        left_source = ScriptedController()
        left = self.channel(left_source)
        _, backend, rows, _ = self.run_drive(seconds='1.0', source=right, left=left, left_source=left_source)
        self.assertTrue({'HOMING', 'HOME_SETTLE'}.isdisjoint({row['state'] for row in rows}))
        right = ScriptedController(home=lambda t: .2 < t < .4)
        left_source = ScriptedController()
        left = self.channel(left_source)
        _, backend, rows, _ = self.run_drive(seconds='1.0', source=right, left=left, left_source=left_source)
        self.assertFalse({'HOMING', 'HOME_SETTLE'}.isdisjoint({row['state'] for row in rows}))
        self.assertEqual([e for e in self.gripper_log if isinstance(e, tuple) and e[1] in ('grip', 'open')], [])

    def test_an_open_gripper_is_released_at_exit(self):
        right = ScriptedController(gripper=lambda t: .2 < t < .3 or .5 < t < .6)            # close, then open
        left_source = ScriptedController()
        left = self.channel(left_source)
        _, _, _, printed = self.run_drive(seconds='1.0', source=right, left=left, left_source=left_source)
        self.assertIn(('B', 'free'), self.gripper_log)
        self.assertIn(('A', 'free'), self.gripper_log)                                    # never closed
        self.assertIn('右夹爪（右臂 B）：张开，已释放电机', printed)

    def test_a_gripper_fault_at_start_enables_nothing(self):
        self.gripper_faults = {'fault': 0x4}
        left_source = ScriptedController()
        left = self.channel(left_source)
        with self.assertRaisesRegex(RuntimeError, '报故障'):
            self.run_drive(seconds='0.5', source=ScriptedController(), left=left, left_source=left_source)
        self.assertNotIn('start_servo', self.current_backend.calls)
        self.assertNotIn('home', [e[1] for e in self.gripper_log if isinstance(e, tuple)])

    def test_a_short_homing_travel_enables_nothing(self):
        self.gripper_faults = {'home_ok': False}
        left_source = ScriptedController()
        left = self.channel(left_source)
        with self.assertRaisesRegex(RuntimeError, '行程只有'):
            self.run_drive(seconds='0.5', source=ScriptedController(), left=left, left_source=left_source)
        self.assertNotIn('start_servo', self.current_backend.calls)

    def test_a_gripper_error_while_running_is_reported_and_the_arms_keep_going(self):
        self.gripper_faults = {'grip_error': OSError('串口断开')}
        right = ScriptedController(gripper=lambda t: .2 < t < .3)
        left_source = ScriptedController()
        left = self.channel(left_source)
        _, backend, rows, printed = self.run_drive(seconds='1.0', source=right, left=left, left_source=left_source)
        self.assertIn('闭合（夹持）失败', printed)
        self.assertIn('手臂继续运行', printed)
        self.assertNotIn('ERROR', [row['state'] for row in rows])
        self.assertGreater(len(rows), 50)

    def test_no_gripper_flag_and_preview_send_nothing(self):
        left_source = ScriptedController()
        left = self.channel(left_source)
        self.run_drive(seconds='0.5', source=ScriptedController(gripper=lambda t: .2 < t < .3), left=left,
                       left_source=left_source, extra=['--no-gripper'])
        self.assertIsNone(self.bank)


class GripperBankTests(unittest.TestCase):
    def bank(self, arms=('B', 'A')):
        self.log = []
        settings = load_profile()['gripper']
        return GripperBank(settings, arms, bus=FakeGripperBus(self.log),
                           make_gripper=lambda lz, arm, address: FakeGripper(arm, address, self.log, None))

    def test_addresses_are_left_2_right_1(self):   # swapped 2026-12-19: the wiring is the other way round
        bank = self.bank()
        bank.connect()
        self.assertEqual({arm: g.address for arm, g in bank.grippers.items()}, {'A': 2, 'B': 1})

    def test_a_button_held_at_start_or_held_down_is_one_press_at_most(self):
        bank = self.bank(('B',))
        self.assertIsNone(bank.button('B', True))           # already down at the first reading: not a press
        self.assertIsNone(bank.button('B', True))
        self.assertIsNone(bank.button('B', False))
        self.assertEqual(bank.button('B', True), 'close')
        self.assertIsNone(bank.button('B', True))
        self.assertIsNone(bank.button('B', None))           # no frame: keeps the state, no press
        self.assertIsNone(bank.button('B', True))
        self.assertIsNone(bank.button('B', False))
        self.assertEqual(bank.button('B', True), 'open')
        self.assertIsNone(bank.button('A', True))           # not a teleoperated arm here

    def test_each_gripper_can_have_its_own_fixture_values(self):
        settings = load_profile()['gripper']
        settings['per_arm'] = {'A': None, 'B': {'travel_deg': 230, 'grip_current_a': 0.9}}
        bank = GripperBank(settings, ('B', 'A'))
        right, left = bank.values('B'), bank.values('A')
        self.assertEqual((right['travel_deg'], right['grip_current_a'], right['speed_rpm']), (230, 0.9, settings['speed_rpm']))
        self.assertEqual((left['travel_deg'], left['grip_current_a']), (settings['travel_deg'], settings['grip_current_a']))
        built = {}
        lz = SimpleNamespace(Gripper=lambda bus, address, **kw: built.setdefault(address, kw) and SimpleNamespace(**kw))
        bank._gripper(lz, 'B', 2)
        bank._gripper(lz, 'A', 1)
        self.assertEqual((built[2]['travel_deg'], built[2]['grip_current']), (230, 0.9))
        self.assertEqual(built[1]['travel_deg'], settings['travel_deg'])

    def test_the_grippers_move_with_an_acceleration_ramp(self):
        # Without one, opening from closed tripped the driver's fault bit at half travel on 10/10 tries (2026-12-18)
        # and the stuck fault made every later button press do nothing.
        settings = load_profile()['gripper']
        self.assertEqual(settings['acc_rpm_s'], 1500)
        built = {}
        lz = SimpleNamespace(Gripper=lambda bus, address, **kw: built.setdefault(address, kw) and SimpleNamespace(**kw))
        GripperBank(settings, ('B', 'A'))._gripper(lz, 'B', 2)
        self.assertEqual(built[2]['acc_rpm_s'], 1500)
        for bad in (0, -5, 'fast', 1e9):
            broken = load_settings()
            broken['gripper']['acc_rpm_s'] = bad
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate_settings(broken)
        ok = load_settings()
        ok['gripper']['acc_rpm_s'] = None
        validate_settings(ok)

    def test_validation_rejects_a_bad_per_arm_override(self):
        for bad in ({'travel_deg': -5}, {'colour': 1}, 'wide'):
            settings = load_settings()
            settings['gripper']['per_arm']['B'] = bad
            with self.assertRaises(ValueError):
                validate_settings(settings)

    def test_validation_rejects_a_shared_address(self):
        settings = load_settings()
        settings['gripper']['address'] = {'A': 1, 'B': 1}
        with self.assertRaisesRegex(ValueError, 'different addresses'):
            validate_settings(settings)


class DriverTests(unittest.TestCase):
    def test_simulation_entrypoint_runs_without_hardware(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(drive, 'MarvinRobot', side_effect=AssertionError('no robot in simulation')), \
                patch.object(drive, 'remember_log_directory'), \
                patch.object(sys, 'argv', ['drive', '--out', f'{directory}/trace.jsonl', '--log-dir', directory]), \
                redirect_stdout(io.StringIO()) as printed:
            drive.main()
            lines = Path(directory, 'trace.jsonl').read_text().splitlines()
        self.assertGreater(len(lines), 10)
        self.assertIn('Grip 跟随段：1 段', printed.getvalue())
        self.assertIn('离线模式：Marvin', printed.getvalue())


if __name__ == '__main__':
    unittest.main()


class ToolTests(FakeSdkCase):
    """The tool on the flange (the right arm's hand since 2026-11-05) goes to the controller before impedance, checked on read-back."""

    def enabled_sends(self, robot):
        robot.connect()
        robot.enable(0.01)
        return [entry[1] for entry in self.sdk.log if entry[0] == 'send']

    def test_the_right_arm_sends_its_configured_tool_with_the_impedance_parameters(self):
        tool = self.profile['tool']['B']
        sends = self.enabled_sends(self.robot())
        first = sends[0]
        self.assertEqual(first[-1][:2], ('set_tool', 'B'))
        self.assertEqual(first[-1][2], [0.0]*6)                                        # the TCP offset stays zero
        np.testing.assert_allclose(first[-1][3], [tool['mass_kg'], *tool['com_mm'], 0, 0, 0, 0, 0, 0])
        np.testing.assert_allclose(self.sdk.inputs[1]['tool_dyn'], [1.15, -10, 20, 100, 0, 0, 0, 0, 0, 0], atol=1e-6)
        self.assertEqual(sends[1][0][:3], ('set_state', 'B', 3))                        # the switch comes after the tool

    def test_the_left_arm_sends_its_own_tool(self):
        model = MarvinModel(companion_profile(self.profile))
        self.sdk.joints[0] = np.rad2deg(model.home).tolist()
        backend = MarvinBackend(model.profile, self.sdk, clock=self.clock, sleep=self.sleep)
        sends = self.enabled_sends(MarvinRobot(model, backend, self.clock))
        tool = self.profile['tool']['A']
        self.assertEqual(sends[0][-1][:2], ('set_tool', 'A'))
        np.testing.assert_allclose(sends[0][-1][3], [tool['mass_kg'], *tool['com_mm'], 0, 0, 0, 0, 0, 0])
        self.assertEqual(self.sdk.commanded_arms(), {'A'})

    def test_an_arm_without_a_tool_sends_zeros(self):
        self.profile['tool']['A'] = None
        model = MarvinModel(companion_profile(self.profile))
        self.sdk.joints[0] = np.rad2deg(model.home).tolist()
        backend = MarvinBackend(model.profile, self.sdk, clock=self.clock, sleep=self.sleep)
        self.assertIsNone(backend.tool)
        sends = self.enabled_sends(MarvinRobot(model, backend, self.clock))
        self.assertEqual(sends[0][-1], ('set_tool', 'A', [0.0]*6, [0.0]*10))

    def test_a_tool_the_controller_did_not_take_refuses_impedance(self):
        self.sdk.ignore_tool = True
        robot = self.robot()
        robot.connect()
        with self.assertRaises(RuntimeError) as raised:
            robot.enable(0.01)
        self.assertIn('工具参数', str(raised.exception))
        self.assertNotIn(('set_state', 'B', 3), [item for batch in (e[1] for e in self.sdk.log if e[0] == 'send') for item in batch])
        self.assertEqual(self.sdk.states[1]['cur_state'], 0)

    def test_tool_settings_are_checked(self):
        for change, text in ((lambda t: t['B'].update(mass_kg=8.0), 'mass_kg'),
                             (lambda t: t['B'].update(com_mm=[0, 0, 600]), 'com_mm'),
                             (lambda t: t['B'].update(com_mm=[0, 400, 400]), '500 mm'),
                             (lambda t: t['B'].pop('com_mm'), 'tool.B'),
                             (lambda t: t.pop('A'), 'tool')):
            settings = load_settings()
            change(settings['tool'])
            with self.assertRaises(ValueError) as raised:
                validate_settings(settings)
            self.assertIn(text, str(raised.exception))
        settings = load_settings()
        settings['tool']['B'] = None
        validate_settings(settings)                                                    # nothing mounted is valid
