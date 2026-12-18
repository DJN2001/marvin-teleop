"""Pure PICO/Marvin-arm state machine, including edge-triggered return to home."""
import numpy as np
from scipy.spatial.transform import Rotation

from pico_vr.controller import PicoPreviewController
from pico_vr.frame_mapper import valid_pose


class InputGate:
    def __init__(self, timeout):
        self.timeout = timeout
        self.last_stamp = self.last_new = None
        self.home_button_down = False

    def check(self, frame, now):
        # The home button (B right, Y left) is independent of pose tracking, as in the original driver. A button
        # already pressed on the first frame also requests the specified home.
        press = False
        button = getattr(frame, 'home_button', None)
        if isinstance(button, bool):
            press = button and not self.home_button_down
            self.home_button_down = button
        try:
            valid = (frame.connected is True and frame.tracking_valid is True
                     and isinstance(frame.stamp_ns, int) and not isinstance(frame.stamp_ns, bool)
                     and frame.stamp_ns > 0 and isinstance(frame.home_button, bool)
                     and valid_pose([*frame.position, *frame.quaternion_xyzw]) is not None
                     and np.isfinite(frame.grip) and 0 <= frame.grip <= 1
                     and np.isfinite(frame.trigger) and 0 <= frame.trigger <= 1
                     and 0 <= now-frame.received_at_s <= self.timeout)
            if not valid:
                raise ValueError('invalid input')
            if self.last_stamp is not None and frame.stamp_ns < self.last_stamp:
                self.last_stamp, self.last_new = frame.stamp_ns, None
                raise ValueError('timestamp rollback')
            new = frame.stamp_ns != self.last_stamp
            if new:
                self.last_stamp, self.last_new = frame.stamp_ns, now
            if self.last_new is None or now-self.last_new > self.timeout:
                raise ValueError('frozen input')
        except (TypeError, ValueError, AttributeError):
            return False, press
        return True, press


class HomePath:
    def __init__(self, start, target, speed, acceleration=None, minimum_duration=0.0):
        if not np.isfinite(speed) or speed <= 0:
            raise ValueError('Home speed must be finite and positive')
        if acceleration is not None and (not np.isfinite(acceleration) or acceleration <= 0):
            raise ValueError('Home acceleration must be finite and positive, or null')
        if not np.isfinite(minimum_duration) or minimum_duration < 0:
            raise ValueError('Home minimum duration must be finite and nonnegative')
        self.start, self.delta = start.copy(), target-start
        distance = float(np.max(np.abs(self.delta)))
        # Max derivatives of 10u^3-15u^4+6u^5 are 1.875 and 10/sqrt(3).
        self.duration = max(minimum_duration, 1.875*distance/speed)
        if acceleration is not None:
            self.duration = max(self.duration, np.sqrt((10/np.sqrt(3))*distance/acceleration))
        self.elapsed = 0.0

    def step(self, dt):
        self.elapsed = min(self.duration, self.elapsed+dt)
        if self.duration == 0:
            return self.start+self.delta
        u = self.elapsed/self.duration
        return self.start+self.delta*(10*u**3-15*u**4+6*u**5)


MAX_HOME_CORRECTIONS = 3
SETTLE_WINDOW_S = 0.3   # measured joints must be still this long before a residual counts as steady
SETTLE_STILL_DEG = 0.05


class ArmSession:
    def __init__(self, model, pico_config, initial_q=None):
        self.model, self.config, self.pico_config = model, model.config, pico_config
        self.q = np.asarray(initial_q if initial_q is not None else model.home, dtype=float).copy()
        if not model.valid_command(self.q):
            raise ValueError('Invalid initial feedback')
        # Left a hair past a soft limit (the arm overshoots under impedance): plan from the limit itself.
        self.q = np.clip(self.q, model.lower, model.upper)
        rate = float(pico_config['rate_hz'])
        if not np.isfinite(rate) or rate <= 0:
            raise ValueError('PICO control rate must be finite and positive')
        self.period = 1/rate
        self.gate = InputGate(self.config['stale_timeout_s'])
        self.last_time = self.home_started = self.home_deadline = self.path = None
        self.mode, self.home_count = 'FOLLOW', 0
        self.home_refused = None
        self.home_corrections, self.settle_feedback = 0, []
        self.reset_controller()

    def reset_controller(self):
        self.controller = PicoPreviewController(self.model, self.config, self.pico_config)
        self.sync_controller()

    def sync_controller(self):
        inner = self.controller.inner
        inner.q = self.q.copy()
        inner.pose = self.model.fk(self.q)

    def home_path(self, target):
        return HomePath(
            self.q, target,
            self.config['max_joint_speed_rad_s']*self.config.get('home_speed_ratio', 40/70),
            self.config.get('home_max_joint_acceleration_rad_s2'),
            self.config.get('home_minimum_duration_s', 0.0))

    def home_dip_m(self):
        """How far below both end points the straight joint-space path to home takes any link origin."""
        return self.model.path_extremes(self.q, self.model.home)[0]

    def home_path_problem(self, start=None, arm_name='机械臂'):
        """Why the straight path from `start` (default: the last command) to home is not safe, else None.

        Every joint is interpolated in a straight line, so from a far pose (e.g. the stretched zero pose) the
        hand swings down well below where it ends, and a link may pass through the mounting plane where the
        body and the other arm are. Limits: teleop.home_path_max_dip_m and teleop.home_path_min_outward_m.
        """
        dip_limit, outward_limit = self.config.get('home_path_max_dip_m'), self.config.get('home_path_min_outward_m')
        if dip_limit is None and outward_limit is None:
            return None
        dip, closest = self.model.path_extremes(self.q if start is None else start, self.model.home)
        way = '请先用 python -m marvin_arm.joint_move --to 分两步走到起始姿态附近'
        if dip_limit is not None and dip > dip_limit:
            return (f'回位被拒绝：{arm_name}直线回位途中会比起点和终点都低 {dip*100:.0f} cm（上限 {dip_limit*100:.0f} cm），'
                    f'可能撞到桌面；{way}')
        if outward_limit is not None and closest < outward_limit:
            return (f'回位被拒绝：{arm_name}直线回位途中有连杆离安装面只有 {closest*100:.0f} cm（下限 {outward_limit*100:.0f} cm），'
                    f'可能碰到机身或另一条手臂；{way}')
        return None

    def start_home(self, now):
        """Begin home from the last command; startup and A use the same path.

        Returns False without moving when home_path_problem() finds the straight path unsafe;
        home_refused then holds the text for the operator (drive prints it).
        """
        if self.mode != 'FOLLOW':
            return False
        problem = self.home_path_problem()
        if problem:
            self.home_refused = problem
            return False
        self.path = self.home_path(self.model.home)
        self.mode, self.home_started, self.home_deadline = 'HOMING', now, None
        self.extend_home_deadline(now)
        self.home_count += 1
        self.home_corrections = 0
        return True

    def extend_home_deadline(self, now):
        """Allow the planned path plus teleop.home_timeout_s to reach home.

        A fixed total timeout stopped long but valid homes part way: at the slow home speed a joint far
        from home (J6 up to 546 deg away within its soft limits) needs up to 120 s. A stalled arm is still
        stopped early by the tracking-error check, since the command keeps moving away from it.
        """
        deadline = now+self.path.duration+self.config.get('home_timeout_s', 20.0)
        self.home_deadline = deadline if self.home_deadline is None else max(self.home_deadline, deadline)

    def home_correction(self, now, feedback, feedback_at=None):
        """A corrective home target once the measured joints have come to rest off home, else None.

        With ServoJ kp=0 the arm keeps any motion it failed to execute as a constant joint offset, so after
        the home path the measured joints can sit several degrees from home forever. Shifting the command
        by the measured residual moves them onto home along the same smooth path. Only for a steady
        residual up to teleop.home_offset_correction_max_deg, within soft limits, at most a few times.
        feedback_at is when the reading was taken; a reading reused by the driver is counted once.
        """
        limit = self.config.get('home_offset_correction_max_deg')
        taken = now if feedback_at is None else feedback_at
        if not self.settle_feedback or taken > self.settle_feedback[-1][0]:
            self.settle_feedback.append((taken, np.asarray(feedback, dtype=float).copy()))
        # Keep one sample at least SETTLE_WINDOW_S old as the window start, so a full window is found at
        # any loop rate. Trimming to samples newer than the window never spanned it at 10 ms steps.
        while len(self.settle_feedback) > 1 and now-self.settle_feedback[1][0] >= SETTLE_WINDOW_S-1e-9:
            self.settle_feedback.pop(0)
        if limit is None or self.home_corrections >= MAX_HOME_CORRECTIONS:
            return None
        if now-self.settle_feedback[0][0] < SETTLE_WINDOW_S-1e-9:
            return None
        recent = np.array([item[1] for item in self.settle_feedback])
        if np.max(np.ptp(recent, axis=0)) > np.deg2rad(SETTLE_STILL_DEG):
            return None
        residual = recent[-1]-self.model.home
        target = self.q-residual
        if np.max(np.abs(residual)) > np.deg2rad(limit) or not self.model.valid_q(target):
            return None
        return target

    def step(self, frame, headset, now, feedback=None, feedback_at=None):
        """One control step. feedback_at is when `feedback` was read; None means it was read for this step."""
        start_q = self.q.copy()
        dt = self.period if self.last_time is None else now-self.last_time
        actual_dt = dt
        self.last_time = now
        if not np.isfinite(dt) or dt <= 0 or dt > self.config['max_step_interval_s']:
            raise RuntimeError('Control loop interval is invalid; stopping')
        dt = min(dt, self.config['max_limit_dt_s'])
        tracking_error = None
        if feedback is not None:
            if not self.model.valid_feedback(feedback):
                raise RuntimeError('Invalid robot feedback')
            tracking_error = float(np.max(np.abs(np.asarray(feedback)-self.q)))
            tracking_limit = self.config.get('max_tracking_error_rad')
            if tracking_limit is not None and tracking_error > tracking_limit:
                raise RuntimeError(f'实际关节落后指令 {np.rad2deg(tracking_error):.1f}°（上限 '
                                   f'{np.rad2deg(tracking_limit):.1f}°），停止；检查控制器报警，'
                                   '并用 python -m marvin_arm.servo_probe 复测跟随是否实时')
        valid, press = self.gate.check(frame, now)
        self.home_refused = None
        if press and self.mode == 'FOLLOW':
            self.start_home(now)
        if self.mode != 'FOLLOW':
            if now > self.home_deadline:
                raise RuntimeError(f'回位超时：已用 {now-self.home_started:.1f} s（规划时长之外允许 '
                                   f"{self.config.get('home_timeout_s', 20.0):g} s），实际关节仍未到起始位置")
            if self.mode == 'HOMING':
                self.q = self.path.step(dt)
                if self.path.elapsed >= self.path.duration:
                    self.mode, self.settle_started = 'HOME_SETTLE', now
                    self.settle_feedback = []
            elif self.mode == 'HOME_SETTLE':
                observed = self.q if feedback is None else np.asarray(feedback)
                correction = None if feedback is None else self.home_correction(now, feedback, feedback_at)
                if np.max(np.abs(observed-self.model.home)) <= np.deg2rad(self.config['home_tolerance_deg']):
                    self.mode, self.path = 'FOLLOW', None
                    self.reset_controller()  # WAIT_RELEASE: held Grip cannot resume following.
                elif correction is not None:
                    self.path, self.mode = self.home_path(correction), 'HOMING'
                    self.extend_home_deadline(now)
                    self.home_corrections += 1
                elif (self.config.get('home_settle_timeout_s') is not None and
                      now-self.settle_started > self.config['home_settle_timeout_s']):
                    raise RuntimeError('Home command finished but actual joints did not reach home')
            snapshot = self.controller.inner.snapshot()
            reason = ('返回起始位置' if not self.home_corrections else
                      f'回位残余偏差修正（第{self.home_corrections}次）')
            snapshot.update(state=self.mode if self.mode != 'FOLLOW' else 'WAIT_RELEASE',
                            reason=reason if self.mode != 'FOLLOW' else '已回起始位置，请松开 Grip 后重新握持')
        else:
            self.sync_controller()
            snapshot = self.controller.step(frame, headset, now)
            snapshot['reason'] = snapshot['reason'].replace('离线跟随中', '机械臂相对跟随中').replace(
                '模拟姿态保持', '保持当前姿态').replace('保持模拟姿态', '保持当前姿态').replace('离线预览范围', '工作范围')
            # The shared controller owns follow-input validity and its original
            # missing-frame grace period. InputGate only supplies A edges and
            # diagnostics here; its false value must not latch a short gap.
            if snapshot['state'] == 'FOLLOWING':
                # The shared controller already applies the original Cartesian
                # and joint speed limits. A second output ramp changed following
                # speed and kept moving after release/failure, so do not add one.
                self.q = self.controller.inner.q.copy()
        if not self.model.valid_q(self.q):
            raise RuntimeError('Joint command left soft limits; stopping')
        self.sync_controller()
        pose = self.model.fk(self.q)
        start_pose = self.model.fk(start_q)
        snapshot['diagnostics'] = {
            'input_valid': bool(valid), 'step_interval_s': actual_dt, 'limit_dt_s': dt,
            'tracking_error_rad': tracking_error,
            'command_translation_speed_m_s': float(np.linalg.norm(pose.position-start_pose.position)/actual_dt),
            'command_rotation_speed_rad_s': float(Rotation.from_matrix(pose.rotation @ start_pose.rotation.T).magnitude()/actual_dt),
            'command_max_joint_speed_rad_s': float(np.max(np.abs(self.q-start_q))/actual_dt),
            'target_error_m': float(np.linalg.norm(pose.position-np.asarray(snapshot['target_m'])))
        }
        snapshot['home_refused'] = self.home_refused
        if snapshot['state'] == 'FOLLOWING' and '逆解未通过验收' in snapshot['reason']:
            # Holding because the hand asked for a pose the soft limits do not allow: say which joint is at its limit.
            at_limit = [f'J{i+1} {np.rad2deg(self.q[i]):.0f}°' for i in range(self.model.dof)
                        if min(self.q[i]-self.model.lower[i], self.model.upper[i]-self.q[i]) < np.deg2rad(1.5)]
            if at_limit:
                snapshot['reason'] += f'（{"、".join(at_limit)} 已到软限位，手往回收就会继续）'
        snapshot.update(q_deg=np.rad2deg(self.q).tolist(), flange_m=pose.position.tolist(),
                        flange_quat_xyzw=Rotation.from_matrix(pose.rotation).as_quat().tolist(),
                        links_m=[t[:3, 3].tolist() for t in self.model.chain(self.q)],
                        home_count=self.home_count, hardware_commands_sent=0)
        return self.q.copy(), snapshot
