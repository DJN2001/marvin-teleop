"""Hand direction -> right-arm base direction through the real Marvin/PICO pipeline (no SDK, no device).

Ported from the ROKAE AR5 direction-calibration test, whose matrix [[0,0,-1],[0,1,0],[1,0,0]] is the
one Marvin uses: PICO right -> +Z, up -> +Y, forward -> +X in the right-arm base frame (Tianji slides:
right arm base X forward, Y up, Z out to the right). The expected directions below are conventions,
not values derived from the configured matrix. Whether those base axes really point that way on the
real arm is checked with a slow jog at the first live move; this only proves the mapping code.
Also follows 10 cm in each direction from the home pose to show the IK has room there.
"""
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from offline_preview.control import ControllerFrame
from marvin_arm.control import ArmSession
from marvin_arm.model import MarvinModel
from marvin_arm.settings import load_pico_settings


class DirectionTests(unittest.TestCase):
    def start(self, yaw_deg, hand_rotation=None, period=.02, **overrides):
        model = MarvinModel()
        model.config.update(overrides)
        pico = {**load_pico_settings(model.profile), 'position_filter_alpha': 1, 'orientation_filter_alpha': 1}
        session = ArmSession(model, pico)
        heading = Rotation.from_euler('y', yaw_deg, degrees=True)
        hand_rotation = heading if hand_rotation is None else hand_rotation
        origin = np.array([.2, 1.2, -.3])

        def step(index, *, delta=(0, 0, 0), rotation=None, head_after=None):
            now = index*period
            frame = ControllerFrame(
                stamp_ns=1_000_000_000+round(now*1e9), received_at_s=now,
                position=(origin+heading.apply(delta)).tolist(),
                quaternion_xyzw=(hand_rotation if rotation is None else rotation).as_quat().tolist(),
                grip=0 if index == 0 else 1, connected=True, tracking_valid=True)
            headset = heading if head_after is None else Rotation.from_euler('y', head_after, degrees=True)
            q, state = session.step(frame, [0, 1.6, 0, *headset.as_quat()], now)
            return q, state

        step(0)
        _, anchor = step(1)
        return session, step, anchor

    def test_the_matrix_is_the_one_proven_on_the_ar5(self):
        self.assertEqual(MarvinModel().config['controller_to_robot'], [[0, 0, -1], [0, 1, 0], [1, 0, 0]])

    def test_right_left_up_down_forward_back_follow_the_expected_base_axes(self):
        # A 2 mm hand step is exactly translation_scale x 2 mm of target (filter off; scale 1.2 since 2026-12-18).
        cases = (('right', [.002, 0, 0], [0, 0, .002]), ('left', [-.002, 0, 0], [0, 0, -.002]),
                 ('up', [0, .002, 0], [0, .002, 0]), ('down', [0, -.002, 0], [0, -.002, 0]),
                 ('forward', [0, 0, -.002], [.002, 0, 0]), ('back', [0, 0, .002], [-.002, 0, 0]))
        for yaw in (0, 37, -90, 179):
            for name, hand_step, expected in cases:
                with self.subTest(yaw=yaw, direction=name):
                    session, step, anchor = self.start(yaw)
                    scale = session.controller.inner.config['translation_scale']
                    # Turning the head after gripping must not change the locked axes.
                    _, moved = step(2, delta=hand_step, head_after=yaw+53)
                    self.assertEqual(moved['state'], 'FOLLOWING', moved['reason'])
                    np.testing.assert_allclose(np.asarray(moved['target_m'])-anchor['target_m'],
                                               scale*np.asarray(expected), atol=1e-12)

    def test_wrist_rotation_uses_the_same_axes(self):
        for yaw in (0, 37):
            heading = Rotation.from_euler('y', yaw, degrees=True)
            for axis, expected in (([.01, 0, 0], [0, 0, .01]), ([0, .01, 0], [0, .01, 0]), ([0, 0, .01], [-.01, 0, 0])):
                with self.subTest(yaw=yaw, axis=axis):
                    session, step, _ = self.start(yaw)
                    anchor = session.controller.inner.target.rotation.copy()
                    step(2, rotation=heading*Rotation.from_rotvec(axis))
                    delta = session.controller.inner.target.rotation @ anchor.T
                    np.testing.assert_allclose(Rotation.from_matrix(delta).as_rotvec(), expected, atol=1e-12)

    def test_gripping_with_a_rotated_hand_does_not_add_a_fixed_rotation(self):
        hand = Rotation.from_euler('xyz', [25, -40, 65], degrees=True)
        session, step, _ = self.start(37, hand_rotation=hand)
        pose = session.model.fk(session.model.home)
        q, stationary = step(2, head_after=100)
        np.testing.assert_allclose(q, session.model.home, atol=1e-12)
        np.testing.assert_allclose(stationary['target_m'], pose.position, atol=1e-12)

    def test_ten_centimetres_each_way_from_home_is_reachable_within_the_box_and_limits(self):
        # 10 cm of hand in 2.5 s (0.04 m/s, well below the cap), then hold: no IK failure, no latch.
        # The flange moves translation_scale x 10 cm (12 cm at 1.2).
        for name, hand_step, axis, sign in (('right', [1, 0, 0], 2, 1), ('left', [-1, 0, 0], 2, -1),
                                            ('up', [0, 1, 0], 1, 1), ('down', [0, -1, 0], 1, -1),
                                            ('forward', [0, 0, -1], 0, 1), ('back', [0, 0, 1], 0, -1)):
            with self.subTest(direction=name):
                session, step, _ = self.start(0, period=.01)
                model, start = session.model, session.model.fk(session.model.home).position
                states, previous, worst_speed = set(), session.q.copy(), 0.0
                for index in range(2, 352):
                    reach = min((index-2)/250, 1.0)*.10
                    q, state = step(index, delta=np.asarray(hand_step)*reach)
                    states.add(state['state'])
                    self.assertTrue(model.valid_q(q))
                    worst_speed = max(worst_speed, float(np.max(np.abs(q-previous)))/.01)
                    previous = q.copy()
                self.assertEqual(states, {'FOLLOWING'}, (name, states, state['reason']))
                moved = model.fk(session.q).position-start
                self.assertAlmostEqual(moved[axis], sign*.10*session.controller.inner.config['translation_scale'], delta=2e-3)
                other = np.delete(moved, axis)
                self.assertLess(np.max(np.abs(other)), 5e-3)
                self.assertLessEqual(worst_speed, model.config['max_joint_speed_rad_s']+1e-6)


if __name__ == '__main__':
    unittest.main()
