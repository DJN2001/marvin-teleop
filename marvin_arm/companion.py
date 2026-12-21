"""The arm that is not teleoperated (left arm A): sent to its home at start-up, only if it is away from it.

It shares the controller connection with the teleoperated arm (UDP 4730 allows one client). It is enabled
only when it is farther than teleop.home_tolerance_deg from its home; it then follows the same smooth path
as the main arm's home move, and once it has settled it is held and switched to servo off (state 0, brakes
on), so a left arm nobody is driving never sits in impedance. Any fault stops both arms: the driver closes
this arm first (hold, servo off), then the main one, which owns the connection.
"""
import numpy as np

from .control import HomePath
from .model import MarvinModel
from .robot import MarvinRobot, describe_state, enable_options

IDLE, HOMING, SETTLE, DONE = 'IDLE', 'HOMING', 'SETTLE', 'DONE'


def companion_profile(profile):
    """Profile of the left arm for joint-space homing only: arm A, its own home, base +Y pointing down."""
    if profile['arm'] != 'B':
        raise ValueError('The companion arm is the left arm A; the teleoperated arm must be B')
    other = dict(profile)
    other.update(arm='A', home_deg=profile['left_home_deg'], base_up_sign=-1)
    return other


class CompanionArm:
    def __init__(self, robot, period, q0, mode='impedance'):
        self.robot, self.model, self.period, self.config = robot, robot.model, period, robot.model.config
        self.mode = mode
        self.name = '左臂 A' if self.model.profile['arm'] == 'A' else '右臂 B'
        self.q0, self.state = np.asarray(q0, dtype=float), IDLE
        self.q = self.path = self.last_step = self.deadline = self.settle_started = None
        self.tracking_error = None

    @property
    def active(self):
        return self.state in (HOMING, SETTLE)

    def distance_deg(self, q):
        return float(np.rad2deg(np.max(np.abs(np.asarray(q, dtype=float)-self.model.home))))

    @property
    def needed(self):
        """Away from home by more than the tolerance: only then is the arm enabled at all."""
        return self.distance_deg(self.q0) > self.config['home_tolerance_deg']

    def problem(self):
        """Why this arm may not be homed (controller state or an unsafe straight path), else None; nothing is sent."""
        info = self.robot.info
        if info.get('state') != 0 or info.get('error'):
            return f'{self.name}{describe_state(info.get("state"), info.get("error"))}，不能自动回位；请先让它下伺服(0)且无错误'
        if not self.model.valid_command(self.q0):
            outside = '；'.join(f'J{j} {angle:.2f}°（软限位 {limit:.1f}°）' for j, angle, limit in self.model.outside_soft_limits(self.q0))
            return f'{self.name}停在软限位之外超过 1°（{outside}），不自动回位；请用网页面板或 MarvinPlatform 把它移回起始姿态附近'
        dip_limit, outward_limit = self.config.get('home_path_max_dip_m'), self.config.get('home_path_min_outward_m')
        dip, closest = self.model.path_extremes(self.q0, self.model.home)
        way = '请用网页面板或 MarvinPlatform 先把它分两步走到起始姿态附近'
        if dip_limit is not None and dip > dip_limit:
            return f'回位被拒绝：{self.name}直线回位途中会比起点和终点都低 {dip*100:.0f} cm（上限 {dip_limit*100:.0f} cm），可能撞到桌面；{way}'
        if outward_limit is not None and closest < outward_limit:
            return (f'回位被拒绝：{self.name}直线回位途中有连杆离安装面只有 {closest*100:.0f} cm（下限 {outward_limit*100:.0f} cm），'
                    f'可能碰到机身或另一条手臂；{way}')
        return None

    def start(self, now):
        """Enable (hold at the measured joints first, then joint impedance or position mode) and plan the home path."""
        measured = self.robot.enable(self.period, **enable_options(self.mode))
        self.q = np.clip(np.asarray(measured, dtype=float), self.model.lower, self.model.upper)
        speed = self.config['max_joint_speed_rad_s']*self.config.get('home_speed_ratio', 0.3)
        self.path = HomePath(self.q, self.model.home, speed, self.config.get('home_max_joint_acceleration_rad_s2'),
                             self.config.get('home_minimum_duration_s', 0.0))
        self.state, self.last_step = HOMING, None
        self.deadline = now+self.path.duration+self.config.get('home_timeout_s', 20.0)

    def step(self, now):
        """One control cycle: read, check, advance the path, send. Raises on any fault (the driver then stops both arms)."""
        if not self.active:
            return
        feedback = self.robot.feedback()          # controller errors and the torque guard raise here
        self.tracking_error = float(np.max(np.abs(feedback-self.q)))
        limit = self.config.get('max_tracking_error_rad')
        if limit is not None and self.tracking_error > limit:
            raise RuntimeError(f'{self.name}实际关节落后指令 {np.rad2deg(self.tracking_error):.1f}°（上限 {np.rad2deg(limit):.1f}°），停止')
        if now > self.deadline:
            raise RuntimeError(f'{self.name}回位超时，实际关节仍未到起始位置（离起始姿态 {self.distance_deg(feedback):.1f}°）')
        dt = self.period if self.last_step is None else now-self.last_step
        self.last_step = now
        if not np.isfinite(dt) or dt <= 0 or dt > self.config['max_step_interval_s']:
            raise RuntimeError(f'{self.name}控制间隔异常（{dt:.3f} s），停止')
        limit_dt = min(dt, self.config['max_limit_dt_s'])
        if self.state == HOMING:
            self.q = self.path.step(limit_dt)
            if self.path.elapsed >= self.path.duration:
                self.state, self.settle_started = SETTLE, now
        self.robot.send(self.q, limit_dt=limit_dt, step_started_at=now)
        if self.state == SETTLE and self.distance_deg(feedback) <= self.config['home_tolerance_deg']:
            self.finish()

    def finish(self):
        """At home: hold where the arm is and switch it to servo off (brakes on)."""
        self.robot.backend.stop_servo()
        self.robot.enabled = False
        self.state = DONE

    def snapshot(self):
        return {'state': self.state, 'needed': self.needed,
                'q_deg': None if self.q is None else np.round(np.rad2deg(self.q), 3).tolist(),
                'tracking_error_deg': None if self.tracking_error is None else round(float(np.rad2deg(self.tracking_error)), 3),
                'commands_sent': self.robot.commands_sent}

    def exit_text(self):
        if self.state == DONE:
            return f'{self.name}：已回到起始姿态并下伺服（抱闸），累计发送 {self.robot.commands_sent} 条运动指令。'
        if self.state == IDLE:
            return f'{self.name}：{"没有开始回位" if self.needed else "本来就在起始姿态附近"}，没有给它发运动指令。'
        return f'{self.name}：回位中途停止，已原地保持并下伺服（抱闸）；累计发送 {self.robot.commands_sent} 条运动指令。'


def open_companion(robot, profile, period, mode='impedance'):
    """The left arm on the main robot's connection, attached and identity-checked; no mode or parameter changes."""
    other = MarvinRobot(MarvinModel(companion_profile(profile)), robot.backend.companion('A'))
    return CompanionArm(other, period, other.connect(), mode=mode)
