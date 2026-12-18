import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from offline_preview.control import ControllerFrame
from offline_preview.model import IKResult, NeroModel, load_config
from pico_vr.controller import PicoPreviewController
from pico_vr.frame_mapper import PoseFilter, headset_yaw_rotation
from pico_vr.preview import fake_inputs, load_reference_preview_config as load_pico_config, load_robot_config, run
from pico_vr.xr_source import PicoSource


def head(yaw_deg=0.0, pitch_deg=0.0):
    quat = Rotation.from_euler('yx', [yaw_deg, pitch_deg], degrees=True).as_quat()
    return [0, 1.6, 0, *quat]


def frame(t, position, grip, stamp=None, quat=(0, 0, 0, 1)):
    return ControllerFrame(stamp_ns=stamp or 1_000_000_000+round(t*1e9), received_at_s=t, position=list(position),
                           quaternion_xyzw=list(quat), grip=grip, tracking_valid=True, connected=True)


class MapperTests(unittest.TestCase):
    def test_yaw_rotation_follows_gaze_and_ignores_pitch(self):
        matrix, yaw = headset_yaw_rotation(head())
        np.testing.assert_allclose(matrix, np.eye(3), atol=1e-12)
        matrix, yaw = headset_yaw_rotation(head(90, 30))
        self.assertAlmostEqual(yaw, np.pi/2)
        np.testing.assert_allclose(matrix @ [0, 0, -1], [-1, 0, 0], atol=1e-12)

    def test_yaw_undefined_when_looking_straight_down_or_invalid(self):
        self.assertIsNone(headset_yaw_rotation(head(0, -89)))
        self.assertIsNone(headset_yaw_rotation([0, 1.6, 0, 0, 0, 0, 0]))
        self.assertIsNone(headset_yaw_rotation([0, 1.6, 0, np.nan, 0, 0, 1]))

    def test_filter(self):
        passthrough = PoseFilter(1, 1)
        passthrough.update(np.zeros(3), [0, 0, 0, 1])
        np.testing.assert_allclose(passthrough.update(np.array([1., 0, 0]), [0, 0, 0, 1])[0], [1, 0, 0])
        half = PoseFilter(.5, .5)
        half.update(np.zeros(3), [0, 0, 0, 1])
        position, quat = half.update(np.array([1., 0, 0]), Rotation.from_euler('z', 40, degrees=True).as_quat())
        np.testing.assert_allclose(position, [.5, 0, 0])
        self.assertAlmostEqual(Rotation.from_quat(quat).magnitude(), np.deg2rad(20))
        with self.assertRaises(ValueError):
            PoseFilter(0, 1)


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.pico = {**load_pico_config(), 'position_filter_alpha': 1, 'orientation_filter_alpha': 1}
        self.model = NeroModel(self.config)

    def run_push(self, yaw_deg, forward_world, head_after=None):
        """Release, grip, then push the hand 3 cm along the given world direction; return target delta."""
        controller = PicoPreviewController(self.model, self.config, self.pico)
        for i in range(3):
            controller.step(frame(i*.02, [0, 1, 0], 0), head(yaw_deg), i*.02)
        start = controller.step(frame(.06, [0, 1, 0], 1), head(yaw_deg), .06)
        self.assertEqual(start['state'], 'FOLLOWING')
        origin = np.array(start['target_m'])
        for i in range(1, 7):
            t = .06+i*.02
            moved = np.array([0, 1, 0])+np.array(forward_world)*.005*i
            snap = controller.step(frame(t, moved, 1), head(head_after if head_after is not None else yaw_deg), t)
        self.assertEqual(snap['state'], 'FOLLOWING', snap['reason'])
        return np.array(snap['target_m'])-origin

    def test_forward_is_where_the_operator_faced_at_grip(self):
        straight = self.run_push(0, [0, 0, -1])
        turned = self.run_push(90, [-1, 0, 0])      # facing world -X: forward is now -X
        np.testing.assert_allclose(turned, straight, atol=1e-9)
        self.assertLess(straight[0], 0)              # operator faces the arm: hand forward -> robot -X

    def test_reference_stays_locked_after_grip(self):
        locked = self.run_push(0, [0, 0, -1], head_after=60)
        np.testing.assert_allclose(locked, self.run_push(0, [0, 0, -1]), atol=1e-9)

    def test_invalid_headset_blocks_following_until_valid(self):
        controller = PicoPreviewController(self.model, self.config, self.pico)
        for i in range(3):
            controller.step(frame(i*.02, [0, 1, 0], 0), head(), i*.02)
        bad = controller.step(frame(.06, [0, 1, 0], 1), None, .06)
        self.assertEqual(bad['state'], 'READY')
        self.assertIn('头显', bad['reason'])
        good = controller.step(frame(.08, [0, 1, 0], 1), head(), .08)
        self.assertEqual(good['state'], 'FOLLOWING')
        self.assertEqual(good['reference_yaw_deg'], 0.0)

    def test_headset_loss_after_grip_does_not_stop_following(self):
        controller = PicoPreviewController(self.model, self.config, self.pico)
        for i in range(3):
            controller.step(frame(i*.02, [0, 1, 0], 0), head(), i*.02)
        controller.step(frame(.06, [0, 1, 0], 1), head(), .06)
        self.assertEqual(controller.step(frame(.08, [0, 1.005, 0], 1), None, .08)['state'], 'FOLLOWING')

    def test_invalid_pose_reaches_inner_safety_fault(self):
        controller = PicoPreviewController(self.model, self.config, self.pico)
        for i in range(3):
            controller.step(frame(i*.02, [0, 1, 0], 0), head(), i*.02)
        snap = controller.step(frame(.06, [0, 1, 0], 1, quat=(0, 0, 0, 0)), head(), .06)
        self.assertEqual(snap['state'], 'LATCHED')

    def test_trace_input_and_widened_timeout(self):
        self.assertEqual(self.pico['stale_timeout_s'], 0.4)
        controller = PicoPreviewController(self.model, self.config, self.pico)
        controller.step(frame(0, [0, 1, 0], 0), head(), 0)
        snap = controller.step(frame(.02, [0.1, 1, 0], .5, stamp=2_000_000_000), head(30), .02)
        self.assertEqual(snap['input']['raw_position'], [0.1, 1, 0])
        self.assertEqual(snap['input']['grip'], .5)
        self.assertAlmostEqual(snap['input']['headset_yaw_deg'], 30)
        # a 0.3 s pause (below 0.4, above the shared 0.15) must not latch
        for i in range(1, 15):          # loop keeps running at 50 Hz while the stamp stays frozen for 0.28 s
            pause = controller.step(frame(.02, [0.1, 1, 0], 0, stamp=2_000_000_000), head(), .02+i*.02)
            self.assertNotEqual(pause['state'], 'LATCHED', i)
        self.assertEqual(self.config['stale_timeout_s'], 0.15)

    def test_software_speed_caps_can_be_removed(self):
        def first_step(unlimited, **extra):
            pico = {k: v for k, v in self.pico.items() if k != 'speed_limits'}
            pico['scales'] = {'translation_scale': 0.5, 'rotation_scale': 0.5}     # independent of the tuned config
            controller = PicoPreviewController(self.model, self.config,
                                               {**pico, 'unlimited_software_speed': unlimited, **extra})
            for i in range(3):
                controller.step(frame(i*.02, [0, 1, 0], 0), head(), i*.02)
            controller.step(frame(.06, [0, 1, 0], 1), head(), .06)
            snap = controller.step(frame(.08, [0, 1.06, 0], 1), head(), .08)    # 6 cm in one 20 ms step
            return np.linalg.norm(np.array(snap['flange_m'])-self.model.fk(self.model.home).position)
        self.assertLessEqual(first_step(False), self.config['max_translation_speed_m_s']*.02+1e-9)
        self.assertGreater(first_step(True), 10*self.config['max_translation_speed_m_s']*.02)
        raised = first_step(False, speed_limits={
            'max_translation_speed_m_s': 0.12, 'max_rotation_speed_rad_s': 1.0, 'max_joint_speed_rad_s': 1.0})
        self.assertGreater(raised, 2*self.config['max_translation_speed_m_s']*.02)
        self.assertLessEqual(raised, 0.12*.02+1e-9)
        self.assertEqual(self.config['max_translation_speed_m_s'], 0.04)    # shared config untouched

    def test_a_stalled_step_is_tolerated_and_its_jump_stays_within_two_periods(self):
        def stalled(pico):
            controller = PicoPreviewController(self.model, self.config, pico)
            for i in range(3):
                controller.step(frame(i*.02, [0, 1, 0], 0), head(), i*.02)
            controller.step(frame(.06, [0, 1, 0], 1), head(), .06)
            snap = controller.step(frame(.21, [0, 1.08, 0], 1), head(), .21)        # 0.15 s after the previous step
            return snap, np.linalg.norm(np.array(snap['flange_m'])-self.model.fk(self.model.home).position)
        self.assertEqual(self.pico['max_step_interval_s'], 0.3)
        snap, moved = stalled(self.pico)
        self.assertEqual(snap['state'], 'FOLLOWING', snap['reason'])
        self.assertLessEqual(moved, self.pico['speed_limits']['max_translation_speed_m_s']*self.pico['max_limit_dt_s']+1e-9)
        self.assertEqual(stalled({k: v for k, v in self.pico.items() if k != 'max_step_interval_s'})[0]['state'], 'LATCHED')

    def test_snapshot_reports_how_long_the_ik_took(self):
        controller = PicoPreviewController(self.model, self.config, self.pico)
        for i in range(3):
            controller.step(frame(i*.02, [0, 1, 0], 0), head(), i*.02)
        controller.step(frame(.06, [0, 1, 0], 1), head(), .06)
        snap = controller.step(frame(.08, [0, 1.004, 0], 1), head(), .08)
        self.assertLessEqual({'ms', 'evaluations', 'success', 'compromised'}, set(snap['ik']))
        self.assertGreaterEqual(snap['ik']['position_error_m'], 0)
        self.assertGreaterEqual(snap['ik']['rotation_error_rad'], 0)
        self.assertGreater(snap['ik']['evaluations'], 0)

    def test_operator_facing_the_arm_gets_mirrored_horizontal_axes(self):
        def moved(pico, position):
            controller = PicoPreviewController(self.model, self.config, pico)
            for i in range(3):
                controller.step(frame(i*.02, [0, 1, 0], 0), head(), i*.02)
            controller.step(frame(.06, [0, 1, 0], 1), head(), .06)
            snap = controller.step(frame(.08, position, 1), head(), .08)
            return np.array(snap['flange_m'])-self.model.fk(self.model.home).position
        pico = {k: v for k, v in self.pico.items() if k != 'controller_to_robot'}
        for sign in (1, -1):
            right = moved(self.pico, [sign*.004, 1, 0])
            self.assertEqual(np.sign(right[1]), sign)        # hand right -> robot +Y (the arm's left, facing the operator)
            forward = moved(self.pico, [0, 1, -sign*.004])
            self.assertEqual(np.sign(forward[0]), -sign)     # hand forward (toward the arm) -> robot -X, away from the operator
            self.assertEqual(np.sign(moved(pico, [sign*.004, 1, 0])[1]), -sign)    # shared config keeps the old mapping
        up = moved(self.pico, [0, 1.004, 0])
        self.assertGreater(up[2], 0)                         # vertical unchanged

    def test_pico_start_pose_replaces_the_shared_one_only_in_its_own_copy(self):
        config = load_robot_config(self.pico)
        self.assertEqual(self.pico['home_deg'], [0, 20, 0, 80, 0, 0, -18])
        model = NeroModel(config)
        np.testing.assert_allclose(model.home, np.deg2rad(self.pico['home_deg']))
        self.assertTrue(model.valid_q(model.home))
        shoulder = model.chain(model.home)[1][:3, 3]            # the full-reach distance (0.599 m) is measured from here
        self.assertLess(np.linalg.norm(model.fk(model.home).position-shoulder), 0.8*0.599)    # room to move in every direction
        self.assertNotEqual(self.config['simulation_home_deg'], self.pico['home_deg'])      # shared file keeps the demo's pose
        shared = load_robot_config({k: v for k, v in self.pico.items() if k != 'home_deg'})
        self.assertEqual(shared['simulation_home_deg'], self.config['simulation_home_deg'])

    def test_ik_failure_holds_the_last_pose_when_configured_and_latches_otherwise(self):
        def failed_step(pico):
            controller = PicoPreviewController(self.model, self.config, pico)
            for i in range(3):
                controller.step(frame(i*.02, [0, 1, 0], 0), head(), i*.02)
            controller.step(frame(.06, [0, 1, 0], 1), head(), .06)
            q = controller.inner.q.copy()
            with patch.object(self.model, 'ik', return_value=IKResult(False, q+.2, 1., 1.)):
                failed = controller.step(frame(.08, [0, 1.004, 0], 1), head(), .08)
            return controller, q, failed
        self.assertTrue(self.pico['hold_on_ik_failure'])
        controller, q, failed = failed_step(self.pico)
        self.assertEqual(failed['state'], 'FOLLOWING')
        self.assertIn('保持上一姿态', failed['reason'])
        np.testing.assert_array_equal(controller.inner.q, q)
        later = controller.step(frame(.10, [0, 1.008, 0], 1), head(), .10)      # the next frame solves again and moves on
        self.assertEqual((later['state'], later['reason']), ('FOLLOWING', '离线跟随中'))
        self.assertFalse(np.array_equal(controller.inner.q, q))
        controller, q, failed = failed_step({**self.pico, 'hold_on_ik_failure': False})
        self.assertEqual(failed['state'], 'LATCHED')
        self.assertIn('逆解', failed['reason'])
        self.assertNotIn('hold_on_ik_failure', load_config())                           # the shared config never holds on failure

    def test_fake_scenarios_never_send_hardware_commands(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name in ('normal', 'jump', 'stale', 'head_only'):
                result = run(fake_inputs(name), Path(tmp)/f'{name}.jsonl')
                self.assertEqual(result['final']['hardware_commands_sent'], 0)
            normal = run(fake_inputs('normal'), Path(tmp)/'normal.jsonl')
            self.assertIn('FOLLOWING', normal['states'])
            self.assertEqual(len((Path(tmp)/'normal.jsonl').read_text().splitlines()), 301)
            json.loads((Path(tmp)/'normal.jsonl').read_text().splitlines()[0])


class FakeSdk:
    def __init__(self):
        self.stamp, self.pose = 1000, [0.1, 1.2, -0.3, 0, 0, 0, 1]

    def get_time_stamp_ns(self): return self.stamp
    def get_right_controller_pose(self): return self.pose
    def get_right_grip(self): return 1.0
    def get_right_trigger(self): return .25
    def get_headset_pose(self): return head()


class SourceTests(unittest.TestCase):
    def setUp(self):
        self.sdk, self.now = FakeSdk(), [0.0]
        self.source = PicoSource(self.sdk, 'right', clock=lambda: self.now[0])

    def test_first_reading_is_only_a_baseline(self):
        self.assertFalse(self.source.poll()[0].connected)
        self.now[0], self.sdk.stamp = .02, 2000
        frame_, headset = self.source.poll()
        self.assertTrue(frame_.connected and frame_.tracking_valid)
        self.assertEqual((frame_.trigger, frame_.stamp_ns, len(headset)), (.25, 2000, 7))

    def test_stalled_stamp_goes_stale_and_rollback_disconnects(self):
        self.source.poll()
        self.now[0], self.sdk.stamp = .02, 2000
        self.source.poll()
        self.now[0] = .5                            # stamp unchanged for 0.48 s
        stalled = self.source.poll()[0]
        self.assertFalse(stalled.connected)
        self.assertEqual(stalled.received_at_s, .02)
        self.sdk.stamp = 1500
        self.assertFalse(self.source.poll()[0].connected)

    def test_all_zero_pose_is_untracked(self):
        self.sdk.pose = [0]*7
        self.assertFalse(self.source.poll()[0].tracking_valid)

    def test_home_is_b_or_y_and_the_gripper_is_a_or_x_and_neither_is_required(self):
        sdk = FakeSdk()
        sdk.get_A_button, sdk.get_B_button = lambda: False, lambda: True
        sdk.get_X_button, sdk.get_Y_button = lambda: True, lambda: False
        sdk.get_left_controller_pose, sdk.get_left_grip, sdk.get_left_trigger = sdk.get_right_controller_pose, sdk.get_right_grip, sdk.get_right_trigger
        right, left = PicoSource(sdk, 'right').poll()[0], PicoSource(sdk, 'left').poll()[0]
        self.assertEqual((right.home_button, right.gripper_button), (True, False))     # B homes, A is the gripper
        self.assertEqual((left.home_button, left.gripper_button), (False, True))       # Y homes, X is the gripper
        plain = self.source.poll()[0]                                                  # an SDK without button calls: not pressed
        self.assertEqual((plain.home_button, plain.gripper_button), (False, False))
        def broken(): raise OSError('boom')
        sdk.get_A_button = sdk.get_B_button = broken
        frame = PicoSource(sdk, 'right').poll()[0]
        self.assertEqual((frame.home_button, frame.gripper_button), (False, False))
        with self.assertRaises(OSError):                                               # strict applies to the home button only
            PicoSource(sdk, 'right', strict_home_button=True).poll()

    def test_rejects_sdk_without_timestamps(self):
        class NoStamp: pass
        with self.assertRaises(RuntimeError):
            PicoSource(NoStamp())


if __name__ == '__main__':
    unittest.main()
