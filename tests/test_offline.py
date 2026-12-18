import copy
import importlib.util
import json
from pathlib import Path
import socket
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from offline_preview import model as model_module
from offline_preview.control import ControllerFrame, OfflineController, mapped_pose
from offline_preview.demo import replay, run
from offline_preview.model import IKResult, NeroModel, Pose, load_config, right_jacobian_inverse
from offline_preview.scenarios import records


class ModelTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.model = NeroModel(self.config)

    def test_forward_kinematics_matches_official_sdk(self):
        if importlib.util.find_spec('pyAgxArm') is None:
            self.skipTest('Optional legacy NERO SDK is not installed')
        from pyAgxArm.utiles.mdh_kinematics import fk_from_mdh, get_mdh
        rng = np.random.default_rng(73)
        for q in [np.zeros(7), self.model.home, *rng.uniform(self.model.lower,self.model.upper,(20,7))]:
            expected = fk_from_mdh(list(get_mdh('nero')), q.tolist())
            pose = self.model.fk(q)
            np.testing.assert_allclose(pose.position, expected[:3], atol=1e-12)
            np.testing.assert_allclose(pose.rotation, Rotation.from_euler('xyz',expected[3:]).as_matrix(),atol=1e-12)

    def test_inverse_kinematics_reaches_nearby_poses(self):
        rng = np.random.default_rng(71)
        for _ in range(8):
            q = self.model.home+rng.uniform(-.12,.12,7)
            solved = self.model.ik(self.model.fk(q),self.model.home)
            self.assertTrue(solved.success)
            self.assertLess(solved.position_error_m,.0005)
            self.assertLess(solved.rotation_error_rad,.008)

    def test_ik_jacobian_matches_finite_differences(self):
        captured = {}

        def spy(residual, seed, **kwargs):
            captured['residual'], captured['jacobian'] = residual, kwargs['jac']
            return least_squares(residual, seed, **kwargs)
        rng = np.random.default_rng(79)
        for trial in range(20):
            q = rng.uniform(self.model.lower, self.model.upper)
            actual = self.model.fk(q)
            if trial % 2:       # a target just off the pose, and an arbitrary one with a large rotation error
                target = Pose(actual.position+rng.normal(0, .01, 3),
                              Rotation.from_rotvec(rng.normal(0, .05, 3)).as_matrix() @ actual.rotation)
            else:
                target = self.model.fk(rng.uniform(self.model.lower, self.model.upper))
            with patch.object(model_module, 'least_squares', spy):
                self.model.ik(target, q)
            x = np.clip(q+rng.normal(0, .05, 7), self.model.lower, self.model.upper)
            numeric = np.column_stack([(captured['residual'](x+d)-captured['residual'](x-d))/2e-7 for d in 1e-7*np.eye(7)])
            np.testing.assert_allclose(captured['jacobian'](x), numeric, atol=1e-6)

    def test_posture_term_pulls_the_redundant_motion_toward_home_without_moving_the_flange(self):
        rng = np.random.default_rng(5)
        for _ in range(10):
            seed = np.clip(self.model.home+rng.normal(0, .3, 7), self.model.lower, self.model.upper)
            target = self.model.fk(seed)
            plain = self.model.ik(target, seed)
            pulled = self.model.ik(target, seed, posture=self.model.home, posture_gain=.1)
            self.assertTrue(pulled.success)
            self.assertLess(np.linalg.norm(pulled.q-self.model.home), np.linalg.norm(plain.q-self.model.home))
            self.assertLess(pulled.position_error_m, .0005)
            self.assertLess(pulled.rotation_error_rad, .008)

    def test_compromise_slides_along_the_reach_boundary_instead_of_failing(self):
        seed = np.zeros(7)                                  # arm stretched straight up: nothing further up is reachable
        actual = self.model.fk(seed)
        target = Pose(actual.position+[.02, 0, .02], actual.rotation)
        self.assertFalse(self.model.ik(target, seed).success)
        compromise = {'rotation_weight': .5, 'max_rotation_error_rad': .1}
        result = self.model.ik(target, seed, compromise=compromise)
        self.assertTrue(result.success and result.compromised)
        self.assertTrue(self.model.valid_q(result.q))
        hold_error = np.linalg.norm(target.position-actual.position)
        self.assertLess(result.position_error_m, .85*hold_error)      # moved sideways along the boundary
        self.assertLessEqual(result.rotation_error_rad, .1)
        with_tight_limit = self.model.ik(target, seed, compromise={**compromise, 'max_rotation_error_rad': 1e-6})
        self.assertFalse(with_tight_limit.success)

    def test_compromise_is_not_used_when_the_exact_solve_works(self):
        q = self.model.home
        result = self.model.ik(self.model.fk(q), q, compromise={'rotation_weight': .5, 'max_rotation_error_rad': .1})
        self.assertTrue(result.success)
        self.assertFalse(result.compromised)

    def test_right_jacobian_inverse_is_the_derivative_of_the_rotation_log(self):
        rng = np.random.default_rng(83)
        for angle in (1e-6, 1e-3, .5, 2., 3.):        # the small-angle branch, a general angle, and one near pi
            phi = rng.normal(size=3)
            phi *= angle/np.linalg.norm(phi)
            base = Rotation.from_rotvec(phi)
            numeric = np.column_stack([((base*Rotation.from_rotvec(d)).as_rotvec()-(base*Rotation.from_rotvec(-d)).as_rotvec())/2e-7
                                       for d in 1e-7*np.eye(3)])
            np.testing.assert_allclose(right_jacobian_inverse(phi), numeric, atol=1e-6)

    def test_unreachable_target_rejected(self):
        target = self.model.fk(self.model.home)
        target.position = np.array([3.,3.,3.])
        self.assertFalse(self.model.ik(target,self.model.home).success)

    def test_real_snapshot_not_silently_clipped(self):
        q = np.deg2rad([-2.305,-100.697,-.876,125.841,1.668,.636,97.369])
        self.assertFalse(self.model.valid_q(q))
        with self.assertRaises(ValueError):
            self.model.ik(self.model.fk(self.model.home),q)

    def test_mapping_axes_scale_and_rotation(self):
        identity = Pose(np.zeros(3),np.eye(3))
        basis = np.array(self.config['controller_to_robot'])
        for delta,expected in [([0,0,-.1],[.05,0,0]),([.1,0,0],[0,-.05,0]),([0,.1,0],[0,0,.05])]:
            result = mapped_pose(Pose(np.array(delta),np.eye(3)),identity,identity,basis,.5,.5)
            np.testing.assert_allclose(result.position,expected,atol=1e-12)
        result = mapped_pose(Pose(np.zeros(3),Rotation.from_euler('y',30,degrees=True).as_matrix()),identity,identity,basis,.5,.5)
        np.testing.assert_allclose(result.rotation,Rotation.from_euler('z',15,degrees=True).as_matrix(),atol=1e-12)

    def test_reflection_basis_rejected(self):
        config = copy.deepcopy(self.config)
        config['controller_to_robot'] = np.diag([1,1,-1]).tolist()
        with self.assertRaises(ValueError):
            OfflineController(self.model,config)


class StateTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.model = NeroModel(self.config)
        self.controller = OfflineController(self.model,self.config)
        self.time = 0.0
        self.stamp = 1_000_000_000

    def step(self, **fields):
        self.time += .02
        self.stamp += 20_000_000
        values = dict(stamp_ns=self.stamp,received_at_s=self.time,position=[0,0,0],
                      quaternion_xyzw=[0,0,0,1],grip=1.,tracking_valid=True,connected=True)
        values.update(fields)
        return self.controller.step(ControllerFrame(**values),self.time)

    def arm_simulation(self):
        self.step(grip=0)
        self.step(grip=1)

    def test_start_held_waits_for_release(self):
        for _ in range(5):
            self.assertEqual(self.step()['state'],'WAIT_RELEASE')
        self.assertEqual(self.step(grip=0)['state'],'READY')
        self.assertEqual(self.step()['state'],'FOLLOWING')

    def test_release_freezes_and_reclutch_rebases(self):
        self.arm_simulation()
        self.step(position=[0,0,-.01])
        before = self.controller.q.copy()
        self.step(grip=0,position=[0,0,-.01])
        self.step(grip=0,position=[.5,0,0])
        self.step(position=[.5,0,0])
        np.testing.assert_array_equal(self.controller.q,before)
        self.step(position=[.5,0,-.001])
        self.assertEqual(self.controller.state,'FOLLOWING')

    def test_tracking_recovery_requires_release(self):
        self.arm_simulation()
        before = self.controller.q.copy()
        self.assertEqual(self.step(tracking_valid=False)['state'],'LATCHED')
        for _ in range(5):
            self.assertEqual(self.step()['state'],'LATCHED')
        np.testing.assert_array_equal(before,self.controller.q)
        self.step(grip=0)
        self.assertEqual(self.step()['state'],'FOLLOWING')

    def test_duplicate_frame_does_not_hide_latched_fault_reason(self):
        self.arm_simulation()
        failed = self.step(tracking_valid=False)
        duplicate = ControllerFrame(self.stamp, self.time, [0,0,0], [0,0,0,1], 1,
                                    connected=True, tracking_valid=True)
        result = self.controller.step(duplicate, self.time+.02)
        self.assertEqual(result['state'], 'LATCHED')
        self.assertEqual(result['reason'], failed['reason'])

    def test_disconnect_freezes_gripper_as_well(self):
        self.arm_simulation()
        self.step(trigger=.8)
        result = self.step(connected=False,trigger=0)
        self.assertEqual(result['state'],'LATCHED')
        self.assertIsNone(result['gripper_preview'])

    def test_timestamp_freeze_not_hidden_by_new_receipt_time(self):
        self.arm_simulation()
        stamp = self.stamp
        before = self.controller.q.copy()
        for _ in range(10):
            self.step(stamp_ns=stamp,position=[0,0,-.03])
        self.assertEqual(self.controller.state,'LATCHED')
        np.testing.assert_array_equal(self.controller.q,before)

    def test_stale_release_cannot_rearm(self):
        self.arm_simulation()
        self.step(tracking_valid=False)
        old_stamp = self.controller.last_stamp
        result = self.step(grip=0,stamp_ns=old_stamp)
        self.assertEqual(result['state'],'LATCHED')

    def test_no_frames_timeout(self):
        self.arm_simulation()
        for _ in range(10):
            self.time += .02
            self.controller.step(None,self.time)
        self.assertEqual(self.controller.state,'LATCHED')

    def test_backward_source_clock_requires_release(self):
        self.arm_simulation()
        self.assertEqual(self.step(stamp_ns=1)['state'],'LATCHED')
        self.assertEqual(self.step(stamp_ns=2)['state'],'LATCHED')
        self.assertEqual(self.step(stamp_ns=3,grip=0)['state'],'READY')

    def test_processing_pause_and_clock_reversal(self):
        self.arm_simulation()
        q = self.controller.q.copy()
        self.time += .5
        self.assertEqual(self.step()['state'],'LATCHED')
        self.time -= .1
        self.assertEqual(self.step()['state'],'LATCHED')
        np.testing.assert_array_equal(self.controller.q,q)

    def test_invalid_values_rejected(self):
        for fields in [dict(position=[float('nan'),0,0]),dict(quaternion_xyzw=[0,0,0,0]),
                       dict(quaternion_xyzw=[0,0,0,2]),dict(grip=float('inf')),
                       dict(stamp_ns=0),dict(stamp_ns=True),dict(tracking_valid='yes'),
                       dict(received_at_s=1000),dict(received_at_s=-1000),dict(trigger=-.1)]:
            with self.subTest(fields=fields):
                self.controller = OfflineController(self.model,self.config)
                self.assertEqual(self.step(**fields)['state'],'LATCHED')

    def test_missing_validity_not_assumed_valid(self):
        frame = ControllerFrame(1,0,[0,0,0],[0,0,0,1],0)
        self.assertEqual(self.controller.step(frame,0)['state'],'LATCHED')

    def test_quaternion_sign_flip_is_same_orientation(self):
        self.arm_simulation()
        q = self.controller.q.copy()
        result = self.step(quaternion_xyzw=[0,0,0,-1])
        self.assertEqual(result['state'],'FOLLOWING')
        np.testing.assert_allclose(self.controller.q,q,atol=1e-12)

    def test_pose_jump_freezes(self):
        self.arm_simulation()
        q = self.controller.q.copy()
        self.assertEqual(self.step(position=[.4,0,0])['state'],'LATCHED')
        np.testing.assert_array_equal(self.controller.q,q)

    def test_workspace_exit_latches_without_clipping(self):
        self.arm_simulation()
        for i in range(1,101):
            result = self.step(position=[0,0,-.003*i])
            if result['state']=='LATCHED':
                break
        self.assertIn('预览范围',result['reason'])

    def test_inverse_kinematics_failure_freezes(self):
        self.arm_simulation()
        q = self.controller.q.copy()
        with patch.object(self.model,'ik',return_value=IKResult(False,q+.2,1.,1.)):
            self.assertEqual(self.step(position=[0,0,-.01])['state'],'LATCHED')
        np.testing.assert_array_equal(self.controller.q,q)

    def test_grip_hysteresis(self):
        self.step(grip=0)
        self.assertEqual(self.step(grip=.5)['state'],'READY')
        self.assertEqual(self.step(grip=.7)['state'],'FOLLOWING')
        self.assertEqual(self.step(grip=.5)['state'],'FOLLOWING')
        self.assertEqual(self.step(grip=.3)['state'],'READY')


class ReplayTests(unittest.TestCase):
    def test_normal_replay_limits_and_movement(self):
        config = load_config()
        trace = replay(records('normal'),config)
        self.assertNotIn('LATCHED',{r['state'] for r in trace})
        self.assertGreater(np.linalg.norm(np.array(trace[-1]['flange_m'])-trace[0]['flange_m']),.02)
        model = NeroModel(config)
        for previous,current in zip(trace,trace[1:]):
            dt = current['time_s']-previous['time_s']
            q = np.deg2rad(current['q_deg'])
            self.assertTrue(model.valid_q(q))
            self.assertLessEqual(np.max(np.abs(q-np.deg2rad(previous['q_deg'])))/dt,config['max_joint_speed_rad_s']+1e-7)
            self.assertLessEqual(np.linalg.norm(np.array(current['flange_m'])-previous['flange_m'])/dt,config['max_translation_speed_m_s']+1e-7)
            rotation = Rotation.from_quat(current['flange_quat_xyzw'])*Rotation.from_quat(previous['flange_quat_xyzw']).inv()
            self.assertLessEqual(rotation.magnitude()/dt,config['max_rotation_speed_rad_s']+1e-7)
            if current['state'] in ('READY','LATCHED','WAIT_RELEASE'):
                np.testing.assert_array_equal(current['q_deg'],previous['q_deg'])

    def test_headset_movement_never_moves_arm(self):
        trace = replay(records('head_only'),load_config())
        for row in trace:
            np.testing.assert_allclose(row['q_deg'],trace[0]['q_deg'],atol=1e-10)

    def test_demo_works_with_all_sockets_prohibited(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(socket,'socket',side_effect=AssertionError('No sockets permitted')):
            output = run(load_config(),only='head_only',output=directory)
            self.assertTrue((output/'index.html').exists())
            summary = json.loads((output/'summary.json').read_text())
            self.assertEqual(summary['hardware_commands_sent'],0)


if __name__=='__main__':
    unittest.main()
