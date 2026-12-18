# 【文件作用】PICO 控制器封装（PicoPreviewController）。
# 对手柄位姿做滤波，并换算到以头显朝向为参考的坐标系，再交给 offline_preview 的 OfflineController 做映射、逆解和安全检查。
# PICO 专用的覆盖项（缩放、速度上限、方向映射、逆解失败保持等）在这里套用，不改动共享配置。
"""PICO front end for the offline controller: filter, then express the pose in a headset-yaw frame.

The yaw is sampled from the headset on the frame where Grip engages and kept until release, so
'forward' means the direction the operator faced at grab time (same idea as VR_Roake headset_fixed,
but yaw only). OfflineController keeps all safety checks, the mapping and IK; this class only
rewrites the controller pose it is given.
"""
from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from offline_preview.control import OfflineController

from .frame_mapper import PoseFilter, headset_yaw_rotation, valid_pose

VELOCITY_WINDOW_S = 0.1
GLITCH_MIN_JUMP_M = 0.05   # a tracking jump must also be this large, so tiny-interval noise cannot trigger


class PicoPreviewController:
    def __init__(self, model, config, pico_config):
        # The PICO stream pauses for up to ~0.3 s; widen only this path's timeout, not the shared config.
        config = {**config, 'stale_timeout_s': pico_config['stale_timeout_s']}
        config.update(pico_config.get('speed_limits', {}))
        config.update(pico_config.get('scales', {}))
        if 'workspace_half_width_m' in pico_config:
            config['workspace_half_width_m'] = pico_config['workspace_half_width_m']
        if 'controller_to_robot' in pico_config:
            config['controller_to_robot'] = pico_config['controller_to_robot']
        config['hold_on_ik_failure'] = pico_config.get('hold_on_ik_failure', config.get('hold_on_ik_failure', False))
        for key in ('max_step_interval_s', 'max_limit_dt_s'):
            if key in pico_config:
                config[key] = pico_config[key]
        ik = pico_config.get('ik', {})
        config['posture_gain'] = ik.get('posture_gain', config.get('posture_gain', 0.0))
        if 'compromise' in ik:
            config['ik_compromise'] = ik['compromise'] if ik['compromise'].get('enabled') else None
        if pico_config.get('unlimited_software_speed'):
            # Software speed caps off by request; workspace box, jump checks, IK tolerance and joint limits stay.
            config.update(max_translation_speed_m_s=float('inf'), max_rotation_speed_rad_s=float('inf'),
                          max_joint_speed_rad_s=float('inf'))
        self.inner = OfflineController(model, config)
        self.filter = PoseFilter(pico_config['position_filter_alpha'], pico_config['orientation_filter_alpha'])
        self.min_horizontal = pico_config['headset_min_horizontal']
        self.grip_on = config['grip_on']
        self.reference = None            # (matrix, yaw_rad) locked while following
        self.last_stamp = self.cached = None
        self.samples, self.cached_velocity = [], None
        self.max_speed = config.get('max_controller_speed_m_s')
        self.glitch = self.last_received = None
        self.note = None

    def _is_glitch(self, stamp_s, received_s, position):
        """Speed (m/s) of an impossible jump from the previous raw sample, else None.

        PICO tracking sometimes relocates the controller by tens of centimetres within one sample,
        typically with the arm stretched far from the headset. The smoothed pose halves such a jump, so
        the old 0.12 m check on it fired one step late, after the arm had already lurched toward it.
        """
        if not self.max_speed or not self.samples or self.last_received is None:
            return None
        previous_s, previous = self.samples[-1]
        dt = stamp_s-previous_s
        if dt < 1e-3:
            # Distinct PICO samples are ~11 ms apart; a smaller device-time step means the stamps are not
            # usable as time, so fall back to the local receive time.
            dt = received_s-self.last_received
        jump = float(np.linalg.norm(np.asarray(position, dtype=float)-previous))
        if dt <= 0 or jump < GLITCH_MIN_JUMP_M or jump/dt <= self.max_speed:
            return None
        return jump/dt

    def _velocity(self, stamp_s, position):
        """Least-squares hand velocity (m/s, PICO world frame) over the last ~0.1 s of device-stamped samples.

        Fitted on raw samples at their own device times, so it is unaffected by the EMA lag and by gaps
        in delivery. None until three samples spanning at least 40 ms are available.
        """
        self.samples.append((stamp_s, np.asarray(position, dtype=float).copy()))
        self.samples = [item for item in self.samples if stamp_s-item[0] <= VELOCITY_WINDOW_S+1e-9]
        if len(self.samples) < 3:
            return None
        t = np.array([item[0] for item in self.samples])
        t -= t.mean()
        if t.max()-t.min() < 0.04:
            return None
        p = np.array([item[1] for item in self.samples])
        return (t @ (p-p.mean(axis=0)))/(t @ t)

    def _prepare(self, frame, headset_pose):
        self.note = None
        try:
            parsed = valid_pose([*frame.position, *frame.quaternion_xyzw])
            if parsed is None or (self.last_stamp is not None and frame.stamp_ns < self.last_stamp):
                self.filter.reset()
                self.last_stamp = self.cached = None
                self.samples, self.cached_velocity = [], None
                return frame                       # the inner controller rejects it with its own reason
            if frame.stamp_ns != self.last_stamp or self.cached is None:
                self.glitch = self._is_glitch(frame.stamp_ns*1e-9, frame.received_at_s, parsed[0])
                self.last_received = frame.received_at_s
                if self.glitch is not None:
                    # Never blend a jump into the smoothed pose: following latches below; otherwise the
                    # smoothing restarts at the new sample, so a later Grip press anchors on real data.
                    self.filter.reset()
                    self.samples, self.cached_velocity = [], None
                self.cached = self.filter.update(*parsed)
                self.last_stamp = frame.stamp_ns
                self.cached_velocity = self._velocity(frame.stamp_ns*1e-9, parsed[0])
            position, quaternion = self.cached
            grip = frame.grip
            if self.reference is None:
                candidate = headset_yaw_rotation(headset_pose, self.min_horizontal)
                if self.inner.state == 'READY' and frame.grip >= self.grip_on:
                    if candidate is None:
                        grip, self.note = 0.0, '头显朝向无效，未开始跟随'   # withhold Grip: no anchor without a reference
                    else:
                        self.reference = candidate
                rotation = (candidate or self.reference or (np.eye(3), 0.0))[0]
            else:
                rotation = self.reference[0]
            velocity = None if self.cached_velocity is None else (rotation.T @ self.cached_velocity).tolist()
            return replace(frame, position=(rotation.T @ position).tolist(), grip=grip, velocity=velocity,
                           quaternion_xyzw=Rotation.from_matrix(rotation.T @ Rotation.from_quat(quaternion).as_matrix()).as_quat().tolist())
        except (TypeError, ValueError, AttributeError):
            return frame

    def step(self, frame, headset_pose, now):
        self.glitch = None
        prepared = frame if frame is None else self._prepare(frame, headset_pose)
        if self.glitch is not None and self.inner.state == 'FOLLOWING':
            self.inner._fault(f'手柄追踪跳变（{self.glitch:.1f} m/s），需要重新握持')
        snapshot = self.inner.step(prepared, now)
        if snapshot['state'] != 'FOLLOWING':
            self.reference = None
        if snapshot['state'] == 'LATCHED':
            self.filter.reset()
            self.last_stamp = self.cached = None
            self.samples, self.cached_velocity = [], None
        if self.note and snapshot['state'] == 'READY':
            snapshot['reason'] = self.note
        snapshot['reference_yaw_deg'] = None if self.reference is None else float(np.rad2deg(self.reference[1]))
        yaw = headset_yaw_rotation(headset_pose, self.min_horizontal) if headset_pose is not None else None
        snapshot['hand_reference_position'] = None if prepared is None else list(prepared.position)
        snapshot['hand_anchor_position'] = None if self.inner.hand_anchor is None else self.inner.hand_anchor.position.tolist()
        snapshot['robot_anchor_m'] = None if self.inner.robot_anchor is None else self.inner.robot_anchor.position.tolist()
        snapshot['input'] = None if frame is None else {
            'raw_position': list(frame.position), 'grip': frame.grip, 'trigger': frame.trigger,
            'headset_yaw_deg': None if yaw is None else float(np.rad2deg(yaw[1]))}
        return snapshot
