# 【文件作用】NERO 运动学模型（NeroModel）：按 MDH 参数做正运动学，用数值方法做逆运动学。
# 含关节软限位检查和逆解解析雅可比。不连接任何硬件。
"""Nominal NERO flange kinematics. No SDK driver or transport is constructed."""
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]


def load_config(path=None):
    config = json.loads(Path(path or ROOT / 'config/reference_nero.json').read_text())
    if config['mode'] != 'offline_only':
        raise ValueError('This program supports offline_only mode exclusively')
    return config


def right_jacobian_inverse(phi):
    """d Log(Exp(phi) Exp(e)) / de at e = 0, for a rotation vector phi (angle <= pi)."""
    theta = np.linalg.norm(phi)
    skew = np.array([[0, -phi[2], phi[1]], [phi[2], 0, -phi[0]], [-phi[1], phi[0], 0]])
    if theta < 1e-4:
        coefficient = 1/12
    else:
        coefficient = 1/theta**2-(1+np.cos(theta))/(2*theta*max(np.sin(theta), 1e-12))
    return np.eye(3)+0.5*skew+coefficient*skew @ skew


@dataclass
class Pose:
    position: np.ndarray
    rotation: np.ndarray

    def copy(self):
        return Pose(self.position.copy(), self.rotation.copy())


@dataclass
class IKResult:
    success: bool
    q: np.ndarray
    position_error_m: float
    rotation_error_rad: float
    compromised: bool = False
    evaluations: int = 0                 # residual evaluations over all solves, for timing diagnosis


class NeroModel:
    def __init__(self, config):
        self.config = config
        self.mdh = np.asarray(config['mdh'], dtype=float)
        limits = np.deg2rad(np.asarray(config['joint_limits_deg'], dtype=float))
        margin = np.deg2rad(config['soft_margin_deg'])
        self.lower, self.upper = limits[:, 0] + margin, limits[:, 1] - margin
        self.home = np.deg2rad(config['simulation_home_deg'])
        if self.mdh.shape != (7, 4) or limits.shape != (7, 2):
            raise ValueError('NERO requires seven MDH rows and seven joint limits')
        if not self.valid_q(self.home):
            raise ValueError('Simulation start is outside configured soft limits')

    def valid_q(self, q):
        q = np.asarray(q)
        # Joint count comes from the limits, so subclasses with other arms reuse this check and the IK.
        return (q.shape == self.lower.shape and np.all(np.isfinite(q))
                and np.all(q >= self.lower) and np.all(q <= self.upper))

    def chain(self, q):
        q = np.asarray(q, dtype=float)
        if q.shape != (7,) or not np.all(np.isfinite(q)):
            raise ValueError('Expected seven finite joint angles in radians')
        transform = np.eye(4)
        transforms = [transform.copy()]
        for angle, (d, a, alpha, offset) in zip(q, self.mdh):
            ca, sa = np.cos(alpha), np.sin(alpha)
            ct, st = np.cos(angle + offset), np.sin(angle + offset)
            link = np.array([[ct,-st,0,a], [ca*st,ca*ct,-sa,-sa*d],
                             [sa*st,sa*ct,ca,ca*d], [0,0,0,1]])
            transform = transform @ link
            transforms.append(transform.copy())
        return transforms

    def fk(self, q):
        transform = self.chain(q)[-1]
        return Pose(transform[:3, 3].copy(), transform[:3, :3].copy())

    def geometric_jacobian(self, transforms):
        """6x7 Jacobian [linear; angular] at the end of the chain: joint i turns about z of frame i through its origin."""
        axes = np.array([t[:3, 2] for t in transforms[1:]]).T
        origins = np.array([t[:3, 3] for t in transforms[1:]]).T
        return np.vstack([np.cross(axes, transforms[-1][:3, 3:4]-origins, axis=0), axes])

    def ik_bounds(self, seed):
        """Joint bounds for one IK solve from `seed`: the soft limits. Subclasses may narrow them around the seed."""
        return self.lower, self.upper

    def pose_errors(self, q, target):
        pose = self.fk(q)
        return (float(np.linalg.norm(pose.position-target.position)),
                float(Rotation.from_matrix(target.rotation @ pose.rotation.T).magnitude()))

    def ik(self, target, seed, posture=None, posture_gain=0.0, compromise=None, rotation_reference=None):
        """Damped least squares around `seed`, within the soft joint limits.

        posture/posture_gain: after solving, try a small null-space move toward `posture` to reduce elbow drift.
        This finite step must pass the same pose acceptance checks as the solved candidate.
        compromise: {'rotation_weight', 'max_rotation_error_rad'}. After an exact solve fails, try one weighted
        compromise with position no worse than holding `seed` (or within position tolerance).
        Arm settings use a lower orientation weight for this retry, allowing bounded orientation error in favor
        of position tracking. A rejected compromise keeps the prior command; boundary sliding is not guaranteed.
        Its orientation error is measured against `rotation_reference` (default: the target itself), so a caller that
        feeds step targets passes the final goal here and the orientation cannot drift further from it, frame by frame.
        """
        seed = np.asarray(seed, dtype=float)
        if not self.valid_q(seed):
            raise ValueError('IK seed outside soft limits; no silent clipping')
        if (not np.all(np.isfinite(target.position))
                or not np.all(np.isfinite(target.rotation))):
            raise ValueError('IK target must be finite')
        tolerance = self.config['ik_position_tolerance_m'], self.config['ik_rotation_tolerance_rad']
        solver = self.config.get('ik_solver', {})
        regularization = solver.get('seed_regularization_weight', 0.0001)
        dof = seed.size
        lower, upper = self.ik_bounds(seed)

        def solve(rotation_weight):
            cache = {}

            def evaluate(q):
                # least_squares asks for the residual and then the Jacobian at the same q: one forward pass serves both.
                key = q.tobytes()
                if cache.get('key') != key:
                    transforms = self.chain(q)
                    angular = Rotation.from_matrix(target.rotation @ transforms[-1][:3, :3].T).as_rotvec()
                    cache.update(key=key, transforms=transforms, angular=angular)
                return cache['transforms'], cache['angular']

            def residual(q):
                transforms, angular = evaluate(q)
                return np.r_[transforms[-1][:3, 3]-target.position, rotation_weight*angular, regularization*(q-seed)]

            def jacobian(q):
                # The rotation rows differentiate Log(R_target R^T): d/dq = -J_r^{-1}(angular error) @ (joint axes).
                transforms, angular = evaluate(q)
                geometric = self.geometric_jacobian(transforms)
                jac = np.zeros((6+dof, dof))
                jac[:3] = geometric[:3]
                jac[3:6] = -rotation_weight*right_jacobian_inverse(angular) @ geometric[3:]
                jac[6:] = regularization*np.eye(dof)
                return jac

            return least_squares(residual, seed, jac=jacobian, bounds=(lower, upper),
                                 max_nfev=solver.get('max_nfev', 45), ftol=solver.get('ftol', 1e-8),
                                 xtol=solver.get('xtol', 1e-8), gtol=solver.get('gtol', 1e-8))

        result = solve(solver.get('exact_rotation_weight', 0.15))
        evaluations = result.nfev
        position_error, rotation_error = self.pose_errors(result.x, target)
        success = (result.success and self.valid_q(result.x)
                   and position_error <= tolerance[0] and rotation_error <= tolerance[1])
        compromised = False
        if not success and compromise and compromise.get('enabled', True):
            fallback = solve(compromise['rotation_weight'])
            evaluations += fallback.nfev
            fb_position, fb_rotation = self.pose_errors(fallback.x, target)
            hold_error = self.pose_errors(seed, target)[0]
            reference = target.rotation if rotation_reference is None else rotation_reference
            drift = Rotation.from_matrix(reference @ self.fk(fallback.x).rotation.T).magnitude()
            if (self.valid_q(fallback.x) and fb_position <= max(hold_error, tolerance[0])
                    and drift <= compromise['max_rotation_error_rad']):
                result, position_error, rotation_error = fallback, fb_position, fb_rotation
                success = compromised = True
        q = result.x
        if success and posture is not None and posture_gain > 0:
            jacobian = self.geometric_jacobian(self.chain(q))
            null_step = (np.eye(dof)-np.linalg.pinv(jacobian, rcond=solver.get('posture_pinv_rcond', 1e-3)) @ jacobian) @ (np.asarray(posture)-q)
            candidate = np.clip(q+posture_gain*null_step, lower, upper)
            errors = self.pose_errors(candidate, target)
            # A finite null-space step can change the flange pose. In particular, accepting a
            # compromise must not let the later elbow correction bypass its position or total
            # orientation bound. If the correction fails, keep the already accepted IK result.
            if compromised:
                drift = Rotation.from_matrix(reference @ self.fk(candidate).rotation.T).magnitude()
                acceptable = (errors[0] <= max(hold_error, tolerance[0])
                              and drift <= compromise['max_rotation_error_rad'])
            else:
                acceptable = errors[0] <= tolerance[0] and errors[1] <= tolerance[1]
            if self.valid_q(candidate) and acceptable:
                q, position_error, rotation_error = candidate, *errors
        return IKResult(bool(success), q, position_error, rotation_error, compromised, evaluations)
