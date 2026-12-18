"""Marvin M6S CCS-696 arm kinematics from the controller's modified-DH table; reuse the existing numerical IK."""
import numpy as np
from scipy.optimize import minimize_scalar

from offline_preview.model import NeroModel
from .sdk import load_profile


class ModelNotProvided(RuntimeError):
    """config/marvin.json has no DH table or marvin_speed.yaml has no home yet."""


def mdh_link(d, a, alpha, theta):
    """Craig modified DH: Rx(alpha) Tx(a) Rz(theta) Tz(d); metres and radians."""
    ca, sa, ct, st = np.cos(alpha), np.sin(alpha), np.cos(theta), np.sin(theta)
    return np.array([[ct, -st, 0, a], [ca*st, ca*ct, -sa, -sa*d], [sa*st, sa*ct, ca, ca*d], [0, 0, 0, 1]])


class MarvinModel(NeroModel):
    # The inherited limits check and IK call our chain/Jacobian. The DH table is the controller's
    # own (R.A1.L*.DH, read 2026-11-04), not a URDF: it matched the SDK libKine exactly.
    def __init__(self, profile=None, require_home=True):
        # require_home=False is only for read-only tools (diagnose/inspect) that run before
        # home_deg is chosen; such a model has home=None and must not plan motion.
        self.profile = profile or load_profile()
        self.config = {**self.profile['teleop'],
                       'controller_to_robot': self.profile['controller_to_robot'],
                       'ik_solver': self.profile.get('ik_solver', {}),
                       'output_step_check': self.profile.get('output_step_check', {})}
        compromise = self.config.get('ik_compromise')
        if compromise is not None and not compromise.get('enabled', True):
            self.config['ik_compromise'] = None
        table = self.profile.get('dh_alpha_a_d_theta')
        if not table:
            raise ModelNotProvided('Marvin 模型尚未接入：请填写 config/marvin.json 的 dh_alpha_a_d_theta')
        rows = np.asarray(table, dtype=float)
        limits = np.deg2rad(np.asarray(self.profile['joint_limits_deg'], dtype=float))
        flange = np.asarray(self.profile['flange_alpha_a_d_theta'], dtype=float)
        self.dof = len(rows)
        if (rows.shape != (self.dof, 4) or limits.shape != (self.dof, 2) or flange.shape != (4,)
                or self.dof != self.profile['dof']):
            raise ValueError(f'config/marvin.json: {len(rows)} DH rows, {len(limits)} limits, dof {self.profile["dof"]}')
        # NeroModel order: d (m), a (m), alpha (rad), theta offset (rad).
        self.mdh = np.column_stack([rows[:, 2]/1000, rows[:, 1]/1000, np.deg2rad(rows[:, 0]), np.deg2rad(rows[:, 3])])
        self.flange = mdh_link(flange[2]/1000, flange[1]/1000, np.deg2rad(flange[0]), np.deg2rad(flange[3]))
        self.joint_names = [f'J{i+1}' for i in range(self.dof)]
        # +1: base +Y is up (right arm as mounted); -1: base +Y is down (left arm, Tianji IMU slides).
        self.up_sign = float(self.profile.get('base_up_sign', 1))
        margin = np.deg2rad(self.config['soft_margin_deg'])
        self.lower, self.upper = limits[:, 0]+margin, limits[:, 1]-margin
        # The controller's own limits. The soft limits above bound what the host commands; a joint can
        # overshoot them a little under impedance (167.38 deg against 167 on 2026-11-05), which is not a fault.
        self.hard_lower, self.hard_upper = limits[:, 0], limits[:, 1]
        if self.profile.get('home_deg') is None:
            if not require_home:
                self.home = self.reach = None
                return
            raise ModelNotProvided('Marvin 起始关节角尚未设置：填写 config/marvin_speed.yaml 的 robot_pose.home_deg')
        self.home = np.deg2rad(np.asarray(self.profile['home_deg'], dtype=float))
        if not self.valid_q(self.home):
            raise ValueError(f'Home must contain {self.dof} finite angles within soft limits')
        self.update_reach()

    def update_reach(self):
        """Cache (shoulder point, wrist centre in the flange frame, farthest shoulder-to-wrist distance).

        Ported from the ROKAE AR5 model (via the JAKA generalisation): for a shoulder-elbow-wrist arm the
        distance depends on the elbow joint alone and peaks with the elbow straight. On the Marvin CCS the
        J5/J6/J7 axes meet in one point (DH frames 5-7 share an origin), and J1-J3 turn about lines through
        the shoulder, so the distance depends on J4 only. Frames and elbow come from config/marvin.json
        reach_geometry; null leaves self.reach None, which turns teleop.reach_limit off.
        """
        geometry = self.profile.get('reach_geometry')
        self.elbow = None
        if geometry is None:
            self.reach = None
            return
        transforms = self.chain(self.home)
        shoulder_frame, wrist_frame, elbow = (geometry['shoulder_frame'], geometry['wrist_frame'],
                                              geometry['elbow_joint'])
        shoulder, flange = transforms[shoulder_frame][:3, 3].copy(), transforms[-1]
        # The wrist centre is rigidly fixed in the flange frame whatever the wrist angles.
        offset = flange[:3, :3].T @ (flange[:3, 3]-transforms[wrist_frame][:3, 3])

        def distance(angle):
            q = self.home.copy()
            q[elbow] = angle
            return np.linalg.norm(self.chain(q)[wrist_frame][:3, 3]-shoulder)
        best = minimize_scalar(lambda angle: -distance(angle), bounds=(self.lower[elbow], self.upper[elbow]),
                               method='bounded', options={'xatol': 1e-7})
        self.reach = (shoulder, offset, float(distance(best.x)))
        # (elbow joint index, straight-elbow angle, side the home bends to: -1 below the straight angle, +1 above).
        # On the CCS the elbow is straight at J4 = -6.6 deg (the 18 mm offsets) and home bends to -90.
        straight = float(best.x)
        self.elbow = (elbow, straight, -1.0 if self.home[elbow] < straight else 1.0)

    def ik_bounds(self, seed):
        """Soft limits, with the elbow kept on the bent side of straight (teleop.elbow_guard).

        At the straight elbow the reach has its maximum, so the elbow joint has no first-order effect on
        the radial distance. Pulling the hand back from there, the local IK picked a side by chance and
        often folded J4 the wrong way (offline: 66 of 80 retractions ran J4 to +57 deg, its soft limit).
        The bound stays straight_margin_deg short of straight on the side home bends to. A seed already
        past it (the arm was put there some other way) bounds the solve at the seed: it can only come back.
        """
        guard = self.config.get('elbow_guard')
        if not guard or guard.get('straight_margin_deg') is None or getattr(self, 'elbow', None) is None:
            return self.lower, self.upper
        joint, straight, side = self.elbow
        edge = straight+side*np.deg2rad(guard['straight_margin_deg'])
        lower, upper = self.lower.copy(), self.upper.copy()
        if side < 0:
            upper[joint] = max(min(upper[joint], edge), seed[joint])
        else:
            lower[joint] = min(max(lower[joint], edge), seed[joint])
        return lower, upper

    ELBOW_DOWN_MAX_STEP_RAD = np.deg2rad(0.2)   # largest joint change of one elbow-down step (20 deg/s at 100 Hz)

    def ik(self, target, seed, posture=None, posture_gain=0.0, compromise=None, rotation_reference=None):
        """The inherited IK, then one small null-space step that lowers the elbow (teleop.elbow_guard.elbow_down_gain).

        A 7-axis arm can swing its elbow about the shoulder-wrist line without moving the flange. Straight, that
        swing is undefined, so after pulling back the elbow could come out pointing up. A person's elbow hangs
        down: each solve moves the elbow along the arm's own down direction inside the null space of the flange
        Jacobian. Home is already the lowest elbow for its flange pose (the step is zero there). The step shrinks
        to nothing as the arm straightens (the elbow sits on the line) and is kept only if the flange pose still
        passes the exact IK tolerances; compromised solves are left as they are.
        """
        result = super().ik(target, seed, posture, posture_gain, compromise, rotation_reference)
        gain = (self.config.get('elbow_guard') or {}).get('elbow_down_gain')
        if not gain or not result.success or result.compromised or getattr(self, 'elbow', None) is None:
            return result
        joint = self.elbow[0]
        transforms = self.chain(result.q)
        jacobian = self.geometric_jacobian(transforms)
        down, elbow = np.array([0.0, -self.up_sign, 0.0]), transforms[joint+1][:3, 3]
        gradient = np.zeros(self.dof)
        for i in range(joint):
            axis, origin = transforms[i+1][:3, 2], transforms[i+1][:3, 3]
            gradient[i] = down @ np.cross(axis, elbow-origin)
        pinv = np.linalg.pinv(jacobian, rcond=self.config.get('ik_solver', {}).get('posture_pinv_rcond', 1e-3))
        step = gain*(np.eye(self.dof)-pinv @ jacobian) @ gradient
        largest = np.max(np.abs(step))
        if largest < 1e-9:
            return result
        step *= min(1.0, self.ELBOW_DOWN_MAX_STEP_RAD/largest)
        lower, upper = self.ik_bounds(np.asarray(seed, dtype=float))
        candidate = np.clip(result.q+step, lower, upper)
        position_error, rotation_error = self.pose_errors(candidate, target)
        if (self.valid_q(candidate) and position_error <= self.config['ik_position_tolerance_m']
                and rotation_error <= self.config['ik_rotation_tolerance_rad']):
            result.q, result.position_error_m, result.rotation_error_rad = candidate, position_error, rotation_error
        return result

    def path_extremes(self, start, goal, samples=41):
        """Along the straight joint-space path start -> goal: (dip, closest).

        dip: how far below both end points any link origin goes (0 if never lower than the lower end),
        measured along the real up direction of this arm. closest: the smallest outward Z (m) of any link
        origin, i.e. the closest approach to the arm's mounting plane (negative = behind it, where the body
        and the other arm are). Link origins only, no link volumes.
        """
        start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
        heights, outward = [], []
        for fraction in np.linspace(0.0, 1.0, samples):
            frames = self.chain(start+fraction*(goal-start))[1:]
            heights.append(min(self.up_sign*frame[1, 3] for frame in frames))
            outward.append(min(frame[2, 3] for frame in frames))
        return max(0.0, min(heights[0], heights[-1])-min(heights)), float(min(outward))

    OVERSHOOT_RAD = np.deg2rad(1.0)   # how far past a soft limit a hold or a ramp start may sit

    def valid_feedback(self, q):
        """Measured joints: finite and inside the controller's own limits (not the stricter soft limits)."""
        q = np.asarray(q)
        return bool(q.shape == self.hard_lower.shape and np.all(np.isfinite(q))
                    and np.all(q >= self.hard_lower) and np.all(q <= self.hard_upper))

    def valid_command(self, q):
        """A command the driver may send: inside the soft limits, or within OVERSHOOT_RAD of them.

        The planner (IK) never leaves the soft limits; the tolerance exists so that a hold at the measured
        joints, or the first point of a ramp, can be sent when the arm was left a little past a soft limit.
        It stays at least soft_margin_deg - 1 deg short of the controller's limits.
        """
        q = np.asarray(q)
        return bool(q.shape == self.lower.shape and np.all(np.isfinite(q))
                    and np.all(q >= self.lower-self.OVERSHOOT_RAD) and np.all(q <= self.upper+self.OVERSHOOT_RAD))

    def outside_soft_limits(self, q):
        """[(joint number, angle deg, nearest soft limit deg)] for joints past their soft limits."""
        q = np.asarray(q, dtype=float)
        return [(i+1, float(np.rad2deg(q[i])), float(np.rad2deg(np.clip(q[i], self.lower[i], self.upper[i]))))
                for i in range(self.dof) if not self.lower[i] <= q[i] <= self.upper[i]]

    def check_q(self, q):
        q = np.asarray(q, dtype=float)
        if q.shape != (self.dof,) or not np.all(np.isfinite(q)):
            raise ValueError(f'Expected exactly {self.dof} finite joint angles in radians')
        return q

    def chain(self, q):
        """Base, the seven joint frames, then the flange: dof+2 transforms."""
        q = self.check_q(q)
        transform, transforms = np.eye(4), [np.eye(4)]
        for angle, (d, a, alpha, offset) in zip(q, self.mdh):
            transform = transform @ mdh_link(d, a, alpha, angle+offset)
            transforms.append(transform.copy())
        transforms.append(transform @ self.flange)
        return transforms

    def geometric_jacobian(self, transforms):
        """6 x dof [linear; angular] at the flange; joint i turns about z of DH frame i."""
        frames = transforms[1:self.dof+1]
        axes = np.array([t[:3, 2] for t in frames]).T
        origins = np.array([t[:3, 3] for t in frames]).T
        return np.vstack([np.cross(axes, transforms[-1][:3, 3:4]-origins, axis=0), axes])
