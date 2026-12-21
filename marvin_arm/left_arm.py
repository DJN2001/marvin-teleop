"""The left arm A as a second teleoperated arm: left PICO controller -> left arm, on the right arm's connection.

It mirrors what the right arm does (ArmSession: Grip follows, release holds, X on the left controller homes),
with the left arm's own model (arm A, base +Y pointing down), home (left_home_deg) and direction matrix
(left_controller_to_robot). Both arms share the controller connection (UDP 4730 allows one client) and the
driver closes this arm first (hold, servo off) and the right arm last, which owns the connection. Any fault
on either arm stops both. Without a robot (offline PICO preview) the channel only runs the model.
"""
import time

import numpy as np

from .companion import companion_profile
from .control import ArmSession
from .model import MarvinModel
from .robot import MarvinRobot, describe_state, enable_options, exit_text
from .settings import load_pico_settings


def left_profile(profile):
    """Profile of the left arm for teleoperation: arm A, its own home and matrix, the left PICO controller."""
    other = companion_profile(profile)
    other['controller_to_robot'] = profile['left_controller_to_robot']
    other['pico'] = {**profile['pico'], 'side': 'left'}
    return other


class LeftChannel:
    name = '左臂 A'
    home_key = 'Y'

    def __init__(self, model, session, source, robot=None, period=0.01, auto_home=True, feedback_every=1, clock=time.monotonic,
                 mode='impedance'):
        self.model, self.session, self.source, self.robot = model, session, source, robot
        self.mode = mode
        self.period, self.auto_home, self.feedback_every, self.clock = period, auto_home, feedback_every, clock
        self.q0 = session.q.copy()          # the measured joints at connect (or the model home offline)
        self.count, self.latest_feedback, self.last = 0, None, None
        self.home_refused = None
        self.frame = None                   # the last left-controller frame (the driver reads its gripper button)

    @property
    def needed(self):
        """A teleoperated arm is always enabled when there is a robot."""
        return self.robot is not None

    def distance_deg(self, q):
        return float(np.rad2deg(np.max(np.abs(np.asarray(q, dtype=float)-self.model.home))))

    def problem(self):
        """Why this arm may not be started (controller state, soft limits, unsafe home path), else None; sends nothing."""
        if self.robot is None:
            return None
        info = self.robot.info
        if info.get('state') != 0 or info.get('error'):
            return f'{self.name}{describe_state(info.get("state"), info.get("error"))}，不能遥操；请先让它下伺服(0)且无错误'
        if not self.model.valid_command(self.q0):
            outside = '；'.join(f'J{j} {angle:.2f}°（软限位 {limit:.1f}°）' for j, angle, limit in self.model.outside_soft_limits(self.q0))
            return f'{self.name}停在软限位之外超过 1°（{outside}），不遥操；请用网页面板或 MarvinPlatform 把它移回起始姿态附近'
        if self.auto_home:
            return self.session.home_path_problem(arm_name=self.name)
        return None

    def start(self, now):
        """Enable (hold at the measured joints, then joint impedance or position mode); with auto_home also start the home move."""
        measured = self.robot.enable(self.period, **enable_options(self.mode))
        # The arm may sit a hair past a soft limit; plan from the limit (the hold itself was sent as measured).
        self.session.q = np.clip(np.asarray(measured, dtype=float), self.model.lower, self.model.upper)
        self.session.reset_controller()
        if self.auto_home and not self.session.start_home(now):
            self.home_refused = self.session.home_refused or f'{self.name}没有开始自动回位'
        return self.home_refused

    def step(self, now=None):
        """Poll the left controller, run one control step, send. A fault raises; the driver then stops both arms."""
        began = self.clock()
        try:
            frame, headset = self.source.poll()
        except Exception:
            if self.session.mode == 'FOLLOW':
                raise
            frame = headset = None            # homing does not depend on PICO tracking
        self.frame = frame
        # Own timestamp after the poll: the frame's received_at_s must not be later than the step time.
        now = self.clock()
        polled = self.clock()
        feedback, fresh = None, False
        if self.robot is not None:
            if self.latest_feedback is None or self.count % self.feedback_every == 0:
                self.latest_feedback, fresh = self.robot.feedback(), True
            feedback = self.latest_feedback
        snapshot, controlled = None, None
        try:
            fed_back = self.clock()
            q, snapshot = self.session.step(frame, headset, now, feedback, None if self.robot is None else self.robot.last_feedback)
            controlled = self.clock()
            if self.robot is not None:
                self.robot.send(q, limit_dt=snapshot['diagnostics']['limit_dt_s'], step_started_at=now)
        finally:
            self.count += 1
            if snapshot is not None:
                self.last = self._trace_row(snapshot, frame, now, feedback, fresh)
                ended = self.clock()
                # Where the milliseconds of the left arm go: the loop has 10 ms for both arms.
                self.last['timing_ms'] = {'poll': (polled-began)*1000, 'feedback': (fed_back-polled)*1000,
                                          'controller': ((controlled or ended)-fed_back)*1000,
                                          'send': (ended-(controlled or ended))*1000, 'total': (ended-began)*1000}
        if snapshot.get('home_refused'):
            self.home_refused = snapshot['home_refused']
        return self.last

    def _trace_row(self, snapshot, frame, now, feedback, fresh):
        """The fields worth keeping per cycle (a slim version of the right arm's row: no link origins)."""
        row = {key: snapshot.get(key) for key in ('state', 'reason', 'q_deg', 'flange_m', 'target_m', 'limits',
                                                  'input', 'ik', 'reach', 'home_refused')}
        row['diagnostics'] = snapshot['diagnostics']
        row['feedback_q_deg'] = None if feedback is None else np.rad2deg(feedback).tolist()
        row['feedback_fresh'] = fresh
        row['pico'] = None if frame is None else {'stamp_ns': frame.stamp_ns, 'age_s': round(now-frame.received_at_s, 4),
                                                  'connected': frame.connected, 'tracking_valid': frame.tracking_valid,
                                                  'home_button': bool(frame.home_button),
                                                  'gripper_button': bool(frame.gripper_button)}
        row['controller'] = self.robot.last_sample if self.robot is not None and fresh else None
        row['commands_sent'] = 0 if self.robot is None else self.robot.commands_sent
        row['mode'] = 'teleop'
        return row

    def snapshot(self):
        return self.last or {'state': 'IDLE', 'mode': 'teleop'}

    def exit_text(self):
        if self.robot is None:
            return ''
        return f'{self.name}：{exit_text(self.robot)}'


def open_left_channel(robot, profile, period, source, clock=time.monotonic, mode='impedance'):
    """The left arm on the right robot's connection (or model-only when robot is None), identity-checked; no changes."""
    lprofile = left_profile(profile)
    model = MarvinModel(lprofile)
    pico = load_pico_settings(lprofile)
    runtime = profile['runtime']
    if robot is None:
        return LeftChannel(model, ArmSession(model, pico), source, None, period, auto_home=False, clock=clock)
    other = MarvinRobot(model, robot.backend.companion('A'))
    q0 = other.connect()
    session = ArmSession(model, pico, np.clip(q0, model.lower, model.upper))
    return LeftChannel(model, session, source, other, period, auto_home=runtime['auto_home_left_arm'],
                       feedback_every=profile['servo']['feedback_every_n_steps'], clock=clock, mode=mode)
