"""Elbow (J4) guard and elbow-down null space (teleop.elbow_guard), and the 1:1.2 mapping; offline, no SDK."""
from copy import deepcopy
import sys
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from offline_preview.control import ControllerFrame
from offline_preview.model import Pose
from marvin_arm.control import ArmSession
from marvin_arm.left_arm import left_profile
from marvin_arm.model import MarvinModel
from marvin_arm.sdk import load_profile
from marvin_arm.settings import load_pico_settings, load_settings, validate_settings

HEAD = [0, 1.6, 0, 0, 0, 0, 1]
DT = .01


def models(guard='config'):
    """Right and left arm models; guard=None switches teleop.elbow_guard off."""
    result = []
    for profile in (load_profile(), left_profile(load_profile())):
        profile = deepcopy(profile)
        if guard is None:
            profile['teleop']['elbow_guard'] = None
        result.append(MarvinModel(profile))
    return result


def elbow_off_down(model, q):
    """(degrees the elbow is swung away from hanging straight down, |vertical part| of the shoulder-wrist line).

    Hanging down: the elbow's offset from the shoulder-wrist line points along the arm's down direction projected
    onto the plane across that line. With the line itself near vertical there is no such direction (second value ~1).
    """
    chain, shoulder = model.chain(q), model.reach[0]
    wrist, elbow = chain[6][:3, 3], chain[4][:3, 3]
    axis = (wrist-shoulder)/np.linalg.norm(wrist-shoulder)
    offset = elbow-shoulder-axis*np.dot(elbow-shoulder, axis)
    down = np.array([0, -model.up_sign, 0.0])
    down -= axis*np.dot(down, axis)
    cosine = np.dot(offset, down)/np.linalg.norm(offset)/np.linalg.norm(down)
    return float(np.rad2deg(np.arccos(np.clip(cosine, -1, 1)))), float(abs(axis[1]))


def straight_pose(model, seed):
    """A random arm pose with the elbow exactly straight (J4 at the farthest reach)."""
    rng = np.random.default_rng(seed)
    q = model.home.copy()
    q[[0, 1, 2, 4, 5, 6]] += np.deg2rad(rng.uniform(-40, 40, 6))
    q = np.clip(q, model.lower, model.upper)
    q[3] = model.elbow[1]+np.deg2rad(rng.normal(0, .3))
    return q, rng


def pull_back(model, q, rng, steps=60, hold=0):
    """Pull the flange 2 mm per solve toward the shoulder from q, then keep solving the last target `hold` times."""
    shoulder, offset, _ = model.reach
    pose = model.fk(q)
    wrist = pose.position-pose.rotation @ offset
    axis = (wrist-shoulder)/np.linalg.norm(wrist-shoulder)
    elbows = []
    for k in range(steps+hold):
        if k < steps:
            target = Pose(pose.position-axis*.002*(k+1),
                          Rotation.from_rotvec(rng.normal(0, .002, 3)).as_matrix() @ pose.rotation)
        result = model.ik(target, q, posture=model.home, posture_gain=model.config['posture_gain'],
                          compromise=model.config.get('ik_compromise'))
        if result.success:
            q = result.q
        elbows.append(q[3])
    return q, np.array(elbows)


class ElbowGeometryTests(unittest.TestCase):
    def test_both_arms_are_straight_at_j4_minus_6_6_and_home_bends_below_it(self):
        for model in models():
            joint, straight, side = model.elbow
            self.assertEqual(joint, 3)
            self.assertAlmostEqual(np.rad2deg(straight), -6.9, delta=.1)
            self.assertEqual(side, -1.0)

    def test_the_bound_keeps_j4_on_the_bent_side_and_never_excludes_the_seed(self):
        model = models()[0]
        margin = np.deg2rad(model.config['elbow_guard']['straight_margin_deg'])
        lower, upper = model.ik_bounds(model.home)
        self.assertAlmostEqual(upper[3], model.elbow[1]-margin)
        np.testing.assert_allclose(np.delete(upper, 3), np.delete(model.upper, 3))
        np.testing.assert_allclose(lower, model.lower)
        flipped = model.home.copy()
        flipped[3] = np.deg2rad(30)                          # put there some other way: the solve may only come back
        self.assertAlmostEqual(model.ik_bounds(flipped)[1][3], flipped[3])
        off = models(guard=None)[0]
        np.testing.assert_allclose(off.ik_bounds(model.home)[1], off.upper)


class RetractFromStraightTests(unittest.TestCase):
    def test_pulling_back_from_a_straight_elbow_never_folds_j4_the_wrong_way(self):
        for model in models():
            for seed in range(12):
                q, rng = straight_pose(model, seed)
                q, elbows = pull_back(model, q, rng)
                with self.subTest(arm=model.profile.get('arm'), seed=seed):
                    self.assertLess(np.max(elbows[5:]), model.elbow[1])       # a couple of steps to leave straight
                    self.assertLess(np.rad2deg(q[3]), -60)                    # 12 cm pulled back: clearly bent the normal way

    def test_without_the_guard_the_same_pull_back_folds_j4_the_wrong_way(self):
        # The case the guard exists for (offline 2026-12-18: 56 of 100 such pull-backs folded, J4 ran to its +57 deg limit).
        folded = 0
        for model in models(guard=None):
            for seed in range(20):
                q, rng = straight_pose(model, seed)
                folded += pull_back(model, q, rng)[0][3] > model.elbow[1]
        self.assertGreaterEqual(folded, 10)                  # 22 of these 40

    def test_after_pulling_back_and_holding_3_s_the_elbow_hangs_down_unless_the_arm_points_straight_down(self):
        # With the shoulder-wrist line near vertical (|y| > 0.8) "down" is along the line: nothing to lower there.
        swung = []
        for model in models():
            for seed in range(20):
                q, rng = straight_pose(model, seed)
                angle, vertical = elbow_off_down(model, pull_back(model, q, rng, hold=300)[0])
                if vertical < .8:
                    swung.append(angle)
        self.assertGreater(len(swung), 8)
        self.assertLess(float(np.median(swung)), 10, swung)                  # offline 2026-12-18: median 3 deg
        self.assertLess(sum(angle > 20 for angle in swung), len(swung)/2, swung)   # about a quarter: near vertical / at a limit


class ElbowDownTests(unittest.TestCase):
    def test_home_is_already_the_lowest_elbow_so_nothing_moves_there(self):
        for model in models():
            result = model.ik(model.fk(model.home), model.home)
            np.testing.assert_allclose(result.q, model.home, atol=1e-9)

    def test_a_swung_elbow_comes_down_without_moving_the_flange(self):
        guarded, plain = models()[0], models(guard=None)[0]
        target = plain.fk(plain.home)
        q = plain.home.copy()
        for _ in range(60):                                  # swing the elbow out: turn J3, the IK keeps the flange
            q = plain.ik(target, np.clip(q+np.deg2rad([0, 0, 1.5, 0, 0, 0, 0]), plain.lower, plain.upper)).q
        before, fastest = elbow_off_down(guarded, q)[0], 0.0
        for _ in range(400):
            result = guarded.ik(target, q)
            self.assertTrue(result.success)
            fastest = max(fastest, float(np.max(np.abs(result.q-q))))
            q = result.q
        self.assertGreater(before, 20)                       # it was swung out
        self.assertLess(elbow_off_down(guarded, q)[0], 1)    # hangs straight down again
        # the elbow-down step is capped; the IK solve itself (posture pull, residual) adds a few hundredths of a degree
        self.assertLessEqual(fastest, guarded.ELBOW_DOWN_MAX_STEP_RAD+np.deg2rad(.05))
        errors = guarded.pose_errors(q, target)
        self.assertLessEqual(errors[0], guarded.config['ik_position_tolerance_m'])
        self.assertLessEqual(errors[1], guarded.config['ik_rotation_tolerance_rad'])


class SessionTests(unittest.TestCase):
    def test_pushing_to_the_wall_and_back_keeps_the_elbow_bent_the_normal_way(self):
        # Full teleop chain at 1:1.2: hand 0.4 m/s forward until the arm is at the reach wall, then back.
        for profile in (load_profile(), left_profile(load_profile())):
            model = MarvinModel(deepcopy(profile))
            session = ArmSession(model, {**load_pico_settings(profile), 'position_filter_alpha': 1,
                                         'orientation_filter_alpha': 1})
            origin = np.array([.2, 1.2, -.3])
            session.step(ControllerFrame(1, 0.0, origin.tolist(), [0, 0, 0, 1], 0.0, connected=True,
                                         tracking_valid=True), HEAD, 0.0)
            hand, j4, ratio = origin.copy(), [], 0.0
            for index in range(1, 600):
                hand = hand+np.array([0, 0, -.4 if index < 300 else .1])*DT
                q, state = session.step(ControllerFrame(index+1, index*DT, hand.tolist(), [0, 0, 0, 1], 1.0,
                                                        connected=True, tracking_valid=True), HEAD, index*DT)
                self.assertEqual(state['state'], 'FOLLOWING', state['reason'])
                j4.append(q[3])
                if state['reach']:
                    ratio = max(ratio, state['reach']['target_ratio'])
            with self.subTest(arm=profile.get('arm')):
                self.assertGreater(ratio, .99)                                  # it did get (nearly) straight
                self.assertLess(max(j4), model.elbow[1])                        # never past straight
                self.assertLess(np.rad2deg(j4[-1]), -40)                        # and bends back the normal way


class SettingsTests(unittest.TestCase):
    def test_the_mapping_is_one_to_one_point_two_and_rotation_stays_one_to_one(self):
        teleop = load_settings()['teleop']
        self.assertEqual((teleop['translation_scale'], teleop['rotation_scale']), (1.2, 1.0))

    def test_elbow_guard_keys_are_checked(self):
        settings = load_settings()
        for bad in ({'straight_margin_deg': 2.0}, {'straight_margin_deg': -1, 'elbow_down_gain': .1},
                    {'straight_margin_deg': 2.0, 'elbow_down_gain': 5}, {'straight_margin_deg': 2.0, 'elbow_down_gain': .1, 'x': 1}):
            broken = deepcopy(settings)
            broken['teleop']['elbow_guard'] = bad
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate_settings(broken)
        settings['teleop']['elbow_guard'] = None
        validate_settings(settings)


if __name__ == '__main__':
    unittest.main()
