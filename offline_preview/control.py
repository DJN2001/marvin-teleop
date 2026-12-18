# 【文件作用】离线控制核心（OfflineController）：手柄位姿 -> 机械臂目标 -> 关节角。
# 包含状态机（READY / FOLLOWING / LATCHED / WAIT_RELEASE）、位姿映射、平移与旋转速度限幅、
# 调用逆解、关节速度限幅和输出步长检查。不涉及网络、CAN 或 PICO。
"""Pure offline mapping/state machine. No network, CAN or PICO imports."""
from dataclasses import dataclass
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .model import Pose

HANDOVER_DECAY = 0.5   # per fresh frame: a stall projection is handed back within ~4 frames


@dataclass
class ControllerFrame:
    stamp_ns: int
    received_at_s: float
    position: list
    quaternion_xyzw: list
    grip: float
    trigger: float = 0.0
    tracking_valid: bool = False
    connected: bool = False
    home_button: bool = False        # PICO B (right) / Y (left): return to the start pose; ignored by the controller
    velocity: list = None            # hand velocity m/s in the position frame, from the PICO front end; None if unknown
    gripper_button: bool = False     # PICO A (right) / X (left): toggle that arm's gripper; ignored by the controller


def mapped_pose(hand, hand_anchor, robot_anchor, basis, translation_scale, rotation_scale):
    position = robot_anchor.position + translation_scale*(basis @ (hand.position-hand_anchor.position))
    delta = basis @ (hand.rotation @ hand_anchor.rotation.T) @ basis.T
    scaled = Rotation.from_rotvec(Rotation.from_matrix(delta).as_rotvec()*rotation_scale).as_matrix()
    return Pose(position, scaled @ robot_anchor.rotation)


class OfflineController:
    def __init__(self, model, config):
        self.model, self.config = model, config
        self.q = model.home.copy()
        self.last_ik = None
        self.limits = []
        self.pose = model.fk(self.q)
        self.target = self.pose.copy()
        self.basis = np.asarray(config['controller_to_robot'], dtype=float)
        if (self.basis.shape != (3,3) or not np.allclose(self.basis.T @ self.basis, np.eye(3))
                or not np.isclose(np.linalg.det(self.basis), 1)):
            raise ValueError('Controller basis must be a proper right-handed rotation')
        half_width = config.get('workspace_half_width_m')
        self.workspace_min = self.workspace_max = None
        if half_width is not None:
            half_width = np.asarray(half_width, dtype=float)
            if half_width.shape != (3,) or not np.all(np.isfinite(half_width)) or np.any(half_width <= 0):
                raise ValueError('Workspace half width must be three positive finite values or null')
            self.workspace_min = self.pose.position-half_width
            self.workspace_max = self.pose.position+half_width
        self.state, self.reason = 'WAIT_RELEASE', '启动后先松开握持键'
        self.last_step = self.last_stamp = self.last_new = None
        self.last_hand = self.hand_anchor = self.robot_anchor = None
        self.gripper_preview = None
        # Reach radius at Grip press; the last fresh target before reach_limit; an active stall projection
        # (base position, velocity, start time); and the decaying offset that hands the projection back.
        self.anchor_reach = self.last_mapped = self.projection = self.wall_radius = None
        self.handover = np.zeros(3)
        self.last_reach = None

    def wrist_reach(self, pose):
        """Shoulder-to-wrist-centre distance of a flange pose, or None for models without reach geometry."""
        geometry = getattr(self.model, 'reach', None)
        if geometry is None:
            return None
        shoulder, offset, _ = geometry
        return float(np.linalg.norm(pose.position-pose.rotation @ offset-shoulder))

    def reach_bounds(self):
        """(shoulder, wrist offset, farthest, knee, limit) for reach_limit, or None when it is off."""
        settings = self.config.get('reach_limit')
        if not settings or getattr(self.model, 'reach', None) is None or self.anchor_reach is None:
            return None
        shoulder, offset, farthest = self.model.reach
        limit = max(settings['max_ratio']*farthest, self.anchor_reach)
        knee = min(max(settings['start_ratio']*farthest, self.anchor_reach), limit)
        return shoulder, offset, farthest, knee, limit

    def clutch_reach(self, target):
        """Forget hand travel beyond the reach limit, so pulling back moves the arm back at once.

        The mapping is relative to the Grip anchor. Without this, a hand pushed 10 cm past the limit
        had to come back the same 10 cm before the arm moved at all. Travel beyond limit+slack_m is
        removed by shifting the hand anchor along the shoulder-to-wrist direction; the slack still
        keeps small radial wobble at the wall from reaching the arm.
        """
        bounds, settings = self.reach_bounds(), self.config.get('reach_limit') or {}
        slack = settings.get('slack_m')
        radius = self.wrist_reach(target)
        if bounds is None or slack is None or radius is None or self.hand_anchor is None:
            return target
        shoulder, offset, _, _, limit = bounds
        if radius <= limit+slack:
            return target
        wrist = target.position-target.rotation @ offset
        excess = (wrist-shoulder)*(1-(limit+slack)/radius)
        anchor = self.hand_anchor.position+self.basis.T @ excess/self.config['translation_scale']
        self.hand_anchor = Pose(anchor, self.hand_anchor.rotation)
        return Pose(target.position-excess, target.rotation)

    def limit_reach(self, target):
        """Softly keep the target wrist centre inside the arm's reach (teleop.reach_limit).

        Near full extension the elbow is almost singular: a few mm of radial hand motion needs a large J4
        turn, so J4 bangs between its speed limits and a target beyond reach makes IK fail and hold.
        Below start_ratio of the farthest reach nothing changes. Beyond it the radius is compressed by a
        tanh knee (slope 1 at the knee) that approaches max_ratio, and a first-order lag on the radius
        that deepens toward the wall (wall_smoothing) damps the remaining in-out wobble there. The knee
        never lies inside the radius at Grip press, so gripping cannot move the arm.
        """
        bounds = self.reach_bounds()
        radius = self.wrist_reach(target)
        if bounds is None or radius is None:
            return target
        shoulder, offset, farthest, knee, limit = bounds
        self.last_reach = {'hand_ratio': radius/farthest, 'target_ratio': radius/farthest}
        if radius <= knee and (self.wall_radius is None or self.wall_radius <= knee):
            self.wall_radius = None
            return target
        band = limit-knee
        limited = knee+band*np.tanh((radius-knee)/band) if band > 1e-9 and radius > knee else min(radius, limit)
        smoothing = self.config['reach_limit'].get('wall_smoothing') or 0.0
        if smoothing and self.wall_radius is not None and band > 1e-9:
            depth = min(1.0, max(0.0, (max(limited, self.wall_radius)-knee)/band))
            keep = smoothing*depth
            limited = keep*self.wall_radius+(1-keep)*limited
        self.wall_radius = limited
        self.last_reach['target_ratio'] = limited/farthest
        if abs(radius-limited) > 1e-4:
            self.limits.append('reach_limit')
        if abs(radius-limited) < 1e-12:
            return target
        wrist = target.position-target.rotation @ offset
        wrist = shoulder+(wrist-shoulder)*(limited/radius)
        return Pose(wrist+target.rotation @ offset, target.rotation.copy())

    def extrapolated_target(self, now, frame):
        """During a repeated PICO stamp, project the last fresh target along the hand velocity.

        PICO deliveries sometimes stop for ~0.1 s every 0.2 s. Holding the last target there makes the
        arm stop and then catch up, a visible stop-go. The front end supplies frame.velocity, fitted to
        raw device-stamped samples (the smoothed pose lags a catch-up after each gap). Constant-velocity
        projection for at most teleop.stall_extrapolation_s bridges the gap. None when disabled or when
        no velocity is known (e.g. right after Grip press).

        A loop faster than PICO repeats a stamp in ordinary following, not only in a stall; projecting
        there pushed the target past the hand whenever it stopped. teleop.stall_extrapolation_min_gap_s
        (missing or null = 0, the original behavior) starts the projection only once the stamp has been
        unchanged that long; until then the caller keeps closing the gap to the last fresh target.
        """
        horizon = self.config.get('stall_extrapolation_s')
        if self.last_new is not None and now-self.last_new < (self.config.get('stall_extrapolation_min_gap_s') or 0.0):
            return None
        if self.projection is None:
            velocity = getattr(frame, 'velocity', None)
            if not horizon or velocity is None or self.last_mapped is None or self.last_new is None:
                return None
            velocity = self.config['translation_scale']*(self.basis @ np.asarray(velocity, dtype=float))
            if velocity.shape != (3,) or not np.all(np.isfinite(velocity)):
                return None
            speed, cap = np.linalg.norm(velocity), self.config['max_translation_speed_m_s']
            if speed > cap:
                velocity *= cap/speed
            self.projection = (self.last_mapped.position.copy(), velocity, self.last_new)
        base, velocity, start = self.projection
        return Pose(base+velocity*min(now-start, horizon), self.last_mapped.rotation.copy())

    def hand_back(self, target, now):
        """Continue from the stall projection into the fresh target without a step.

        The smoothed fresh pose rarely lands exactly on the projection. Jumping to it would reverse the
        arm for a step after an overshoot or lurch after an undershoot, so the difference is carried as
        an offset that halves on every fresh frame.
        """
        if self.projection is not None:
            base, velocity, start = self.projection
            projected = base+velocity*min(now-start, self.config['stall_extrapolation_s'])
            self.handover = projected-target.position
            self.projection = None
        if not np.any(self.handover):
            return target
        target = Pose(target.position+self.handover, target.rotation)
        self.handover = self.handover*HANDOVER_DECAY if np.linalg.norm(self.handover) > 1e-5 else np.zeros(3)
        return target

    def within_workspace(self, position):
        return (self.workspace_min is None or
                (np.all(position >= self.workspace_min) and np.all(position <= self.workspace_max)))

    def _fault(self, reason):
        self.state, self.reason = 'LATCHED', reason
        self.hand_anchor = self.robot_anchor = self.last_hand = None
        self.anchor_reach = self.last_mapped = self.projection = self.wall_radius = None
        self.handover = np.zeros(3)
        self.target = self.pose.copy()
        self.gripper_preview = None

    def snapshot(self):
        return {
            'state': self.state, 'reason': self.reason,
            'q_deg': np.rad2deg(self.q).tolist(),
            'flange_m': self.pose.position.tolist(), 'target_m': self.target.position.tolist(),
            'flange_quat_xyzw': Rotation.from_matrix(self.pose.rotation).as_quat().tolist(),
            'links_m': [t[:3,3].tolist() for t in self.model.chain(self.q)],
            'gripper_preview': self.gripper_preview, 'hardware_commands_sent': 0,
            'ik': self.last_ik, 'limits': list(self.limits), 'reach': self.last_reach,
        }

    def step(self, frame, now):
        if not np.isfinite(now):
            self._fault('本地时钟无效')
            return self.snapshot()
        self.last_ik = self.last_reach = None
        self.limits = []
        dt = 1/self.config.get('rate_hz', 50) if self.last_step is None else now-self.last_step
        self.last_step = now
        if dt <= 0 or dt > self.config['max_step_interval_s']:
            self._fault('处理间隔异常，需要重新握持')
            return self.snapshot()
        # A late step may not turn into a large jump: the per-step speed budget uses at most max_limit_dt_s (if set).
        limit_dt = min(dt, self.config.get('max_limit_dt_s', dt))
        if frame is None:
            if self.last_new is None or now-self.last_new > self.config['stale_timeout_s']:
                self._fault('输入超时，需要松开后重新握持')
            elif self.state != 'LATCHED':
                self.reason = '等待新数据，保持模拟姿态'
            return self.snapshot()
        try:
            position = np.asarray(frame.position, dtype=float)
            quaternion = np.asarray(frame.quaternion_xyzw, dtype=float)
            if (position.shape != (3,) or quaternion.shape != (4,)
                    or not np.all(np.isfinite(position)) or not np.all(np.isfinite(quaternion))
                    or not np.isfinite(frame.grip) or not 0 <= frame.grip <= 1
                    or not np.isfinite(frame.trigger) or not 0 <= frame.trigger <= 1
                    or not isinstance(frame.stamp_ns, int) or frame.stamp_ns <= 0
                    or isinstance(frame.stamp_ns, bool)
                    or not isinstance(frame.tracking_valid, bool) or not isinstance(frame.connected, bool)
                    or not np.isfinite(frame.received_at_s)
                    or not 0.95 <= np.linalg.norm(quaternion) <= 1.05):
                raise ValueError('invalid frame')
            hand = Pose(position.copy(), Rotation.from_quat(quaternion).as_matrix())
        except (ValueError, TypeError, AttributeError):
            self._fault('输入包含无效数值或四元数')
            return self.snapshot()
        age = now-frame.received_at_s
        if not frame.connected or not frame.tracking_valid:
            self._fault('连接或手柄追踪无效')
            return self.snapshot()
        if age < -1e-6 or age > self.config['stale_timeout_s']:
            self._fault('接收数据已过期或本地时间不一致')
            return self.snapshot()
        if self.last_stamp is not None and frame.stamp_ns < self.last_stamp:
            self.last_stamp, self.last_new = frame.stamp_ns, now
            self._fault('设备时间戳回退，需要重新握持')
            return self.snapshot()
        if frame.stamp_ns == self.last_stamp:
            if self.last_new is None or now-self.last_new > self.config['stale_timeout_s']:
                self._fault('设备时间戳停止更新')
            elif self.state == 'FOLLOWING' and self.hand_anchor is not None:
                # A repeated stamp carries no new hand pose or Grip. Project the last fresh target
                # along the recent hand velocity (bounded), or else keep closing the remaining gap
                # under the same limits instead of stopping; stale_timeout_s still bounds this window.
                projected = self.extrapolated_target(now, frame)
                if projected is not None:
                    projected = self.limit_reach(projected)
                    if self.within_workspace(projected.position):
                        self.target = projected
                        return self._advance(projected, frame, limit_dt, '重复数据，按手速外推')
                return self._advance(self.target, frame, limit_dt, '重复数据，继续接近上一目标')
            elif self.state != 'LATCHED':
                self.reason = '重复数据，保持模拟姿态'
            return self.snapshot()
        self.last_stamp, self.last_new = frame.stamp_ns, now
        if frame.grip <= self.config['grip_off']:
            self.state, self.reason = 'READY', '握持键已松开，模拟姿态保持'
            self.hand_anchor = self.robot_anchor = None
            self.anchor_reach = self.last_mapped = self.projection = self.wall_radius = None
            self.handover = np.zeros(3)
            self.target = self.pose.copy()
            self.last_hand = hand
            self.gripper_preview = None
            return self.snapshot()
        if self.state in ('WAIT_RELEASE','LATCHED'):
            return self.snapshot()
        if self.state == 'READY':
            if frame.grip >= self.config['grip_on']:
                self.hand_anchor, self.robot_anchor = hand.copy(), self.pose.copy()
                self.anchor_reach, self.last_mapped = self.wrist_reach(self.pose), None
                self.projection, self.handover, self.wall_radius = None, np.zeros(3), None
                self.last_hand = hand.copy()
                self.target = self.pose.copy()
                self.state, self.reason = 'FOLLOWING', '建立新参考，按住握持键跟随'
            return self.snapshot()
        if self.last_hand is not None:
            jump = np.linalg.norm(hand.position-self.last_hand.position)
            turn = Rotation.from_matrix(hand.rotation @ self.last_hand.rotation.T).magnitude()
            if jump > self.config['max_controller_jump_m'] or turn > self.config['max_controller_jump_rad']:
                self._fault('手柄位姿突跳，需要重新握持')
                return self.snapshot()
        self.last_hand = hand.copy()
        target = mapped_pose(hand, self.hand_anchor, self.robot_anchor, self.basis,
                             self.config['translation_scale'], self.config['rotation_scale'])
        target = self.clutch_reach(self.hand_back(target, now))
        self.last_mapped = target.copy()
        target = self.limit_reach(target)
        if not self.within_workspace(target.position):
            self._fault('目标超出离线预览范围')
            return self.snapshot()
        self.target = target.copy()
        return self._advance(target, frame, limit_dt, '离线跟随中')

    def _advance(self, target, frame, limit_dt, reason):
        """One speed-limited IK step from the current command toward a range-checked target."""
        displacement = target.position-self.pose.position
        distance = np.linalg.norm(displacement)
        max_distance = self.config['max_translation_speed_m_s']*limit_dt
        if distance > max_distance:
            self.limits.append('translation_speed')
            displacement *= max_distance/distance
        rotation_vector = Rotation.from_matrix(target.rotation @ self.pose.rotation.T).as_rotvec()
        angle = np.linalg.norm(rotation_vector)
        max_angle = self.config['max_rotation_speed_rad_s']*limit_dt
        if angle > max_angle:
            self.limits.append('rotation_speed')
            rotation_vector *= max_angle/angle
        limited_target = Pose(self.pose.position+displacement,
                              Rotation.from_rotvec(rotation_vector).as_matrix() @ self.pose.rotation)
        gain = self.config.get('posture_gain', 0.0)
        started = time.perf_counter()
        result = self.model.ik(limited_target, self.q, posture=self.model.home if gain else None, posture_gain=gain,
                               compromise=self.config.get('ik_compromise'), rotation_reference=target.rotation)
        self.last_ik = {'ms': round((time.perf_counter()-started)*1e3, 3), 'evaluations': int(result.evaluations),
                        'success': bool(result.success), 'compromised': bool(result.compromised),
                        'position_error_m': float(result.position_error_m),
                        'rotation_error_rad': float(result.rotation_error_rad)}
        if not result.success:
            if self.config.get('hold_on_ik_failure'):
                # A local solve can fail without proving the target globally unreachable.
                # Keep the last accepted command and retry the latest input next frame.
                self.reason = '逆解未通过验收，保持上一姿态'
                return self.snapshot()
            self._fault('逆解未通过精度或关节限位检查')
            return self.snapshot()
        delta = result.q-self.q
        max_delta = np.max(np.abs(delta))
        joint_step = self.config['max_joint_speed_rad_s']*limit_dt
        if max_delta > joint_step:
            self.limits.append('joint_speed')
            delta *= joint_step/max_delta
        # Joint-space interpolation can change Cartesian speed; verify actual FK.
        output_check = self.config.get('output_step_check', {})
        shrink = output_check.get('shrink_factor', 0.5)
        for _ in range(output_check.get('max_attempts', 16)):
            candidate = self.q+delta
            pose = self.model.fk(candidate)
            actual_distance = np.linalg.norm(pose.position-self.pose.position)
            actual_angle = Rotation.from_matrix(pose.rotation @ self.pose.rotation.T).magnitude()
            inside = self.model.valid_q(candidate) and self.within_workspace(pose.position)
            ratio = min(1.0, max_distance/actual_distance if actual_distance > max_distance+1e-10 else 1.0,
                        max_angle/actual_angle if actual_angle > max_angle+1e-10 else 1.0)
            if inside and ratio == 1.0:
                self.q, self.pose = candidate, pose
                self.reason = reason
                self.gripper_preview = float(1-frame.trigger)
                return self.snapshot()
            if 'fk_step_check' not in self.limits:
                self.limits.append('fk_step_check')
            # A speed-limited step usually overshoots only by the IK residual (~1e-7 m). Halving it
            # then ran the arm at half the configured speed. Scale such a near miss just inside the
            # limit (1e-4 covers FK curvature over a rescale); keep shrink_factor for limit/workspace
            # failures and for candidates so large that a proportional rescale would be milder.
            delta *= max(shrink, ratio*(1-1e-4)) if inside else shrink
        self._fault('输出步长检查未通过')
        return self.snapshot()
