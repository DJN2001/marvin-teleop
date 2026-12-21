"""Replay a recorded teleoperation: the same joint path of both arms, and the same gripper presses, once.

  python -m marvin_arm.playback                       # offline plan for the latest real run (nothing is connected)
  python -m marvin_arm.playback --trace FILE --speed 0.5
  python -m marvin_arm.playback --enable-motion       # MOVES THE ARMS: go to the start pose, then repeat the path

Every teleop run already writes a trace (artifacts/marvin/drive-*.jsonl) with the joint command of both arms at each
step and the gripper commands. The replay takes the part of the latest real run from the first Grip-follow to the last
movement and sends exactly those commands again at the recorded timing, in the same joint impedance the run used,
so the arms trace the same path (the report compares the measured joints with the ones measured then).

  * The arms first ramp (joint space, 0.5 rad/s at most, like joint_move) from where they are to the path's first pose,
    wait until they are there, and only then play. That ramp can pass anywhere between the two poses: check that the
    way is clear, and keep the two hands apart (there is no arm-to-arm protection).
  * An arm that did not move in the segment is left alone (not enabled, no command). --arms overrides.
  * Speed: --speed scales the timing (default 1). Any joint step the recorded path takes is limited to
    teleop.max_joint_speed_rad_s, so a recording with faster peaks (timestamp jitter) is slowed just enough, and said so.
  * The same stops as teleoperation: tracking error, joint torque, controller error, send watchdog, Ctrl+C
    (hold, servo off, left arm first). Grippers are homed first (fingers must be clear) and pressed at the recorded times.

The E-stop must be at hand. The replay does not know what is in the room now.
"""
import argparse
from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import signal
import sys
import time

import numpy as np

from .companion import companion_profile
from .drive import announce_enable, cleanup_message
from .state_stream import StatePublisher, gripper_entries
from .gripper import NAMES as GRIPPER_NAMES, GripperBank
from .joint_move import MAX_MOVE_SPEED_RAD_S, MAX_TARGET_DELTA_DEG, MIN_RAMP_S, limit_ramp_s, ramp_fraction
from .model import MarvinModel
from .robot import SERVO_STATES, STATE_IDLE, MarvinRobot, close_shielded, describe_state, enable_options, exit_text
from .sdk import ROOT, load_profile

TRACE_DIR = ROOT/'artifacts/marvin'
ARM_NAMES = {'A': '左臂 A', 'B': '右臂 B'}
MOVES_DEG = 0.5            # an arm moving less than this over the segment (largest joint range) is not replayed
SPEED_MARGIN = 0.995       # the joint speed limit is never used up completely
MIN_SPEED, MAX_SPEED = 0.1, 2.0
START_TOLERANCE_DEG = 2.0  # measured joints this close to the first pose before the path starts
SETTLE_STABLE_S, SETTLE_TIMEOUT_S, FINISH_HOLD_S = 0.3, 6.0, 1.0


class PlaybackError(RuntimeError):
    """Something that makes the replay refuse to start (or to go on); the message says what."""


# ---------------------------------------------------------------------------------------------------------------
# The recording
# ---------------------------------------------------------------------------------------------------------------
@dataclass
class Trace:
    path: Path
    t: np.ndarray                      # seconds (the run's monotonic clock), strictly increasing
    q: dict                            # arm -> (N, 7) commanded joints in rad, or None when the trace has no such arm
    fb: dict                           # arm -> (N, 7) measured joints in rad (NaN where not read), or None
    state: dict                        # arm -> list of states ('FOLLOWING', 'READY', 'HOMING', ...)
    grippers: dict                     # arm -> list of the last gripper command per row ('open', 'close', None)
    hardware: bool                     # the arms really moved in that run (commands were sent)


def _forward_fill(values):
    """Rows of NaN take the last finite row before them; rows before the first finite one stay NaN."""
    finite = np.all(np.isfinite(values), axis=1)
    index = np.where(finite, np.arange(len(values)), -1)
    np.maximum.accumulate(index, out=index)
    filled = np.where((index >= 0)[:, None], values[np.maximum(index, 0)], np.nan)
    return filled


def load_trace(path):
    """Read a drive-*.jsonl trace (only the fields the replay needs). Raises PlaybackError when it holds no joints."""
    path = Path(path)
    times, rows = [], {'B': [], 'A': []}
    fbs, states, grippers = {'B': [], 'A': []}, {'B': [], 'A': []}, {'B': [], 'A': []}
    nan = [math.nan]*7
    hardware = False
    with path.open(encoding='utf-8') as handle:
        for line in handle:
            if not line.strip():
                continue
            row = json.loads(line)
            if 'q_deg' not in row or 'time_s' not in row:
                continue
            left = row.get('left_arm') or {}
            times.append(row['time_s'])
            rows['B'].append(row['q_deg'])
            rows['A'].append(left.get('q_deg') or nan)
            fbs['B'].append(row.get('feedback_q_deg') or nan)
            fbs['A'].append(left.get('feedback_q_deg') or nan)
            states['B'].append(row.get('state'))
            states['A'].append(left.get('state'))
            for arm in 'AB':
                grippers[arm].append(((row.get('grippers') or {}).get(arm) or {}).get('applied'))
            hardware = hardware or bool(row.get('hardware_commands_sent'))   # the error row at the end may say 0
    if len(times) < 2:
        raise PlaybackError(f'{path.name} 里没有可用的关节指令行（空文件，或不是遥操轨迹）')
    t = np.asarray(times, dtype=float)
    keep = np.concatenate([[True], np.diff(t) > 0])         # a replayed clock must run forward
    q, fb = {}, {}
    for arm in 'AB':
        values = np.deg2rad(np.asarray(rows[arm], dtype=float))[keep]
        q[arm] = _forward_fill(values) if np.any(np.isfinite(values)) else None
        measured = np.deg2rad(np.asarray(fbs[arm], dtype=float))[keep]
        fb[arm] = measured if np.any(np.isfinite(measured)) else None
    return Trace(path, t[keep], q, fb,
                 {arm: [s for s, k in zip(states[arm], keep) if k] for arm in 'AB'},
                 {arm: [g for g, k in zip(grippers[arm], keep) if k] for arm in 'AB'}, hardware)


def find_latest(directory=None, load=load_trace):
    """The newest run in which the arms really followed the hand: (Trace). Raises PlaybackError when there is none."""
    directory = Path(directory or TRACE_DIR)
    for path in sorted(directory.glob('drive-*.jsonl'), reverse=True):
        if path.stat().st_size == 0:
            continue
        try:
            trace = load(path)
        except (PlaybackError, ValueError):
            continue
        if trace.hardware and any('FOLLOWING' in trace.state[arm] for arm in 'AB'):
            return trace
    raise PlaybackError(f'{directory} 里没有找到手臂真实跟随过的遥操轨迹（drive-*.jsonl，要有 FOLLOWING 状态且发过运动指令）；'
                        '用 --trace 指定文件')


@dataclass
class Segment:
    i0: int
    i1: int                            # inclusive
    arms: tuple                        # arms replayed, left first ('A', 'B')


def pick_segment(trace, from_s=None, to_s=None, arms='auto'):
    """The rows to replay: from the first Grip-follow (or --from-s) to the last movement (or --to-s).

    from_s / to_s are seconds from the start of the trace file. `arms`: auto (the arms that moved), both, right, left.
    """
    present = tuple(arm for arm in 'AB' if trace.q[arm] is not None)
    if not present:
        raise PlaybackError('轨迹里没有任何手臂的关节指令')
    t = trace.t-trace.t[0]
    following = [i for i in range(len(t)) if trace.state['B'][i] == 'FOLLOWING' or trace.state['A'][i] == 'FOLLOWING']
    if from_s is None:
        if not following:
            raise PlaybackError('这份轨迹里没有“按住 Grip 跟随”的片段（没有 FOLLOWING 状态）；用 --from-s/--to-s 指定一段')
        i0 = following[0]
    else:
        i0 = int(np.searchsorted(t, from_s))
    i0 = min(i0, len(t)-2)
    if to_s is None:
        moved = np.zeros(len(t), dtype=bool)
        for arm in present:
            q = trace.q[arm]
            moved[1:] |= np.nan_to_num(np.max(np.abs(np.diff(q, axis=0)), axis=1), nan=0.0) > 1e-6
        later = np.nonzero(moved[i0+1:])[0]
        i1 = len(t)-1 if later.size == 0 else i0+1+int(later[-1])
    else:
        i1 = min(int(np.searchsorted(t, to_s)), len(t)-1)
    if i1 <= i0:
        raise PlaybackError('选出的片段是空的（结束不在开始之后）')
    wanted = {'auto': present, 'both': present, 'right': ('B',), 'left': ('A',)}[arms]
    for arm in wanted:
        if arm not in present:
            raise PlaybackError(f'轨迹里没有{ARM_NAMES[arm]}的数据，不能回放它')
    # An arm's data may start a little later than the run (the left arm is absent from the first rows).
    for arm in wanted:
        finite = np.nonzero(np.all(np.isfinite(trace.q[arm][i0:i1+1]), axis=1))[0]
        if finite.size == 0:
            raise PlaybackError(f'{ARM_NAMES[arm]}在这一段里没有有效的关节指令')
        i0 = i0+int(finite[0])
    chosen = []
    for arm in wanted:
        q = trace.q[arm][i0:i1+1]
        if arms != 'auto' or np.rad2deg(np.max(np.ptp(q, axis=0))) > MOVES_DEG:
            chosen.append(arm)
    if not chosen:
        raise PlaybackError(f'这一段里两条手臂都没有动过（各关节变化都小于 {MOVES_DEG:g}°），没有可回放的路径')
    if to_s is None:
        # A gripper pressed after the hand let go of Grip (open it again, say) is part of the action: keep it.
        for arm in chosen:
            commands = trace.grippers[arm]
            for i in range(len(commands)-1, i1, -1):
                if commands[i] in ('open', 'close') and commands[i] != commands[i-1] and commands[i-1] in ('open', 'close'):
                    i1 = i
                    break
    return Segment(i0, i1, tuple(arm for arm in 'AB' if arm in chosen))


# ---------------------------------------------------------------------------------------------------------------
# The plan: a uniform-rate path per arm, checked against the limits, plus the gripper presses
# ---------------------------------------------------------------------------------------------------------------
@dataclass
class Plan:
    trace: Path
    arms: tuple
    period: float
    grid: dict                         # arm -> (M, 7) commanded joints (rad) every `period`; the path
    measured: dict                     # arm -> (M, 7) joints measured in the original run on the same grid (NaN: unknown)
    duration: float                    # recorded seconds of the path
    speed_requested: float
    speed: float                       # the speed used (<= requested when the recording is faster than the joint limit)
    peak_rad_s: float                  # fastest joint step of the recorded path
    events: list = field(default_factory=list)    # (recorded seconds, arm, 'close'|'open'), after the start
    initial: dict = field(default_factory=dict)   # arm -> 'close'|'open': the gripper state at the start of the path
    window: tuple = (0.0, 0.0)         # segment start / end, seconds from the start of the trace file
    hardware: bool = True
    notes: list = field(default_factory=list)

    @property
    def play_seconds(self):
        return self.duration/self.speed


def _resample(t, q, grid_t):
    return np.column_stack([np.interp(grid_t, t, q[:, j]) for j in range(q.shape[1])])


def _measured(t, fb, grid_t):
    """Measured joints on the grid, interpolated between the rows that have a reading; NaN outside them."""
    columns = []
    for j in range(fb.shape[1]):
        valid = np.isfinite(fb[:, j])
        if valid.sum() < 2:
            columns.append(np.full(len(grid_t), np.nan))
            continue
        column = np.interp(grid_t, t[valid], fb[valid, j])
        column[(grid_t < t[valid][0]) | (grid_t > t[valid][-1])] = np.nan
        columns.append(column)
    return np.column_stack(columns)


def build_plan(trace, segment, models, period, speed=1.0):
    """Turn the chosen rows into a Plan; raise PlaybackError when the path is not safe to send."""
    if not math.isfinite(speed) or not MIN_SPEED <= speed <= MAX_SPEED:
        raise PlaybackError(f'--speed 要在 {MIN_SPEED:g}..{MAX_SPEED:g} 之间')
    t = trace.t[segment.i0:segment.i1+1]
    duration = float(t[-1]-t[0])
    grid_t = t[0]+np.arange(0.0, duration+period/2, period)
    if grid_t[-1] < t[-1]-1e-9:
        grid_t = np.append(grid_t, t[-1])
    grid, measured, peak = {}, {}, 0.0
    for arm in segment.arms:
        model = models[arm]
        grid[arm] = _resample(t, trace.q[arm][segment.i0:segment.i1+1], grid_t)
        low, high = model.lower-model.OVERSHOOT_RAD, model.upper+model.OVERSHOOT_RAD
        outside = np.nonzero(np.any((grid[arm] < low) | (grid[arm] > high), axis=1))[0]
        if outside.size:
            k = int(outside[0])
            joints = [f'J{j+1} {np.rad2deg(grid[arm][k, j]):.1f}°（软限位 {np.rad2deg(model.lower[j]):.1f}…{np.rad2deg(model.upper[j]):.1f}°）'
                      for j in range(model.dof) if not low[j] <= grid[arm][k, j] <= high[j]]
            raise PlaybackError(f'{ARM_NAMES[arm]}的路径在 {grid_t[k]-t[0]:.1f} s 处超出软限位：{"；".join(joints)}')
        if len(grid[arm]) > 1:
            peak = max(peak, float(np.max(np.abs(np.diff(grid[arm], axis=0)))/period))
        measured[arm] = (_measured(trace.t, trace.fb[arm], grid_t) if trace.fb[arm] is not None
                         else np.full_like(grid[arm], np.nan))
    limit = min(models[arm].config['max_joint_speed_rad_s'] for arm in segment.arms)
    notes, used = [], speed
    if peak*speed > SPEED_MARGIN*limit:
        used = SPEED_MARGIN*limit/peak
        if used < 0.3:
            raise PlaybackError(f'路径里最快的关节速度是 {peak:.2f} rad/s，要降到 {used:.2f} 倍速才不超过关节速度上限 {limit:g} rad/s，'
                                '数据不对劲，不回放')
        notes.append(f'录下来的路径里最快的关节速度 {peak:.3f} rad/s，按 {speed:g} 倍速会超过关节速度上限 {limit:g} rad/s，'
                     f'自动降到 {used:.3f} 倍速')
    events, initial = [], {}
    for arm in segment.arms:
        commands = trace.grippers[arm]
        before = [c for c in commands[:segment.i0+1] if c in ('open', 'close')]
        initial[arm] = before[-1] if before else 'open'
        previous = commands[segment.i0] if commands[segment.i0] in ('open', 'close') else initial[arm]
        for i in range(segment.i0+1, segment.i1+1):
            command = commands[i]
            if command in ('open', 'close') and command != previous:
                events.append((float(trace.t[i]-t[0]), arm, command))
            if command in ('open', 'close'):
                previous = command
    events.sort()
    return Plan(trace.path, segment.arms, period, grid, measured, duration, speed, used, peak, events, initial,
                (float(t[0]-trace.t[0]), float(t[-1]-trace.t[0])), trace.hardware, notes)


def describe(plan, models):
    """The offline report: what would be replayed."""
    lines = [f'轨迹：{plan.trace.name}（{"真实遥操" if plan.hardware else "离线预览/模拟，当时手臂没有动"}）',
             f'片段：轨迹文件的 {plan.window[0]:.1f}–{plan.window[1]:.1f} s，路径长 {plan.duration:.1f} s；'
             f'{plan.speed:g} 倍速回放约 {plan.play_seconds:.1f} s；最快关节步 {plan.peak_rad_s:.3f} rad/s（上限 '
             f'{min(models[a].config["max_joint_speed_rad_s"] for a in plan.arms):g}）']
    lines += [f'注意：{note}' for note in plan.notes]
    for arm in plan.arms:
        grid = np.rad2deg(plan.grid[arm])
        lines.append(f'{ARM_NAMES[arm]}：起点 {np.round(grid[0], 1).tolist()}°\n'
                     f'        终点 {np.round(grid[-1], 1).tolist()}°；各关节变化范围 {np.round(np.ptp(grid, axis=0), 1).tolist()}°')
    skipped = [ARM_NAMES[a] for a in 'AB' if a not in plan.arms]
    if skipped:
        lines.append(f'{"、".join(skipped)}：这一段里没有动，不使能、不发指令。')
    for arm in plan.arms:
        mine = [(s, c) for s, a, c in plan.events if a == arm]
        if mine or plan.initial.get(arm) == 'close':
            text = '、'.join(f'{s:.1f}s {"闭合" if c == "close" else "张开"}' for s, c in mine[:12])
            lines.append(f'{GRIPPER_NAMES[arm]}：{len(mine)} 次开合（{text}{"…" if len(mine) > 12 else ""}）'
                         + ('；开始时是闭合的' if plan.initial.get(arm) == 'close' else ''))
    return '\n'.join(lines)


# ---------------------------------------------------------------------------------------------------------------
# Getting to the first pose
# ---------------------------------------------------------------------------------------------------------------
def approach_problem(model, q0, goal, name):
    """Why the straight joint-space ramp from q0 to the first pose is not safe, else None (same limits as the home path)."""
    travel = float(np.rad2deg(np.max(np.abs(goal-q0))))
    way = f'请先用 python -m marvin_arm.joint_move --arm {model.profile["arm"]} --to 分步把它移到路径起点 {np.round(np.rad2deg(goal), 1).tolist()}° 附近'
    if travel > MAX_TARGET_DELTA_DEG:
        return f'{name}到路径起点有一个关节要转 {travel:.0f}°，超过 {MAX_TARGET_DELTA_DEG:g}°；{way}'
    dip_limit, outward_limit = model.config.get('home_path_max_dip_m'), model.config.get('home_path_min_outward_m')
    if dip_limit is None and outward_limit is None:
        return None
    dip, closest = model.path_extremes(q0, goal)
    if dip_limit is not None and dip > dip_limit:
        return f'{name}走到路径起点的直线途中会比起点和终点都低 {dip*100:.0f} cm（上限 {dip_limit*100:.0f} cm），可能撞到桌面；{way}'
    if outward_limit is not None and closest < outward_limit:
        return (f'{name}走到路径起点的直线途中有连杆离安装面只有 {closest*100:.0f} cm（下限 {outward_limit*100:.0f} cm），'
                f'可能碰到机身或另一条手臂；{way}')
    return None


# ---------------------------------------------------------------------------------------------------------------
# Running it
# ---------------------------------------------------------------------------------------------------------------
class _Arm:
    def __init__(self, key, robot, plan):
        self.key, self.robot, self.model = key, robot, robot.model
        self.name = ARM_NAMES[key]
        self.path = plan.grid[key]
        self.q0 = self.delta = self.cmd = self.fb = None
        self.max_error = self.play_max_error = 0.0
        self.log = []                                   # (command, feedback) per step


class Player:
    """Drives the replay on robots that are already connected (and not yet enabled). `robots`: arm -> MarvinRobot."""

    def __init__(self, plan, robots, grippers=None, clock=time.monotonic, sleep=time.sleep, emit=print, mode='impedance',
                 publisher=None):
        self.plan, self.robots, self.grippers = plan, robots, grippers
        self.mode = mode                                # joint impedance (default) or position following
        self.publisher = publisher                      # StatePublisher: the data recorder watches the replay (never raises)
        self.clock, self.sleep, self.emit = clock, sleep, emit
        self.arms = [_Arm(arm, robots[arm], plan) for arm in plan.arms]     # left first, as the start-up order needs
        self.phase_log = []

    # --- before anything is enabled ---------------------------------------------------------------------------
    def check_start(self, q0):
        """Refuse (PlaybackError) when an arm may not be started or its way to the first pose is unsafe. Sends nothing.

        q0: arm -> joints (rad) measured at connect.
        """
        for arm in self.arms:
            info = arm.robot.info
            if info.get('state') != STATE_IDLE or info.get('error'):
                raise PlaybackError(f'{arm.name}{describe_state(info.get("state"), info.get("error"))}，不能回放；请先让它下伺服(0)且无错误')
            if not arm.model.valid_command(q0[arm.key]):
                outside = '；'.join(f'J{j} {angle:.2f}°（软限位 {limit:.1f}°）' for j, angle, limit in arm.model.outside_soft_limits(q0[arm.key]))
                raise PlaybackError(f'{arm.name}停在软限位之外超过 1°（{outside}），不使能；请先把它移回路径起点附近')
            goal = arm.path[0]
            problem = approach_problem(arm.model, np.asarray(q0[arm.key], dtype=float), goal, arm.name)
            if problem:
                raise PlaybackError(problem)

    def ramp_seconds(self, q0):
        """One ramp for all arms: the slowest arm's, never faster than joint_move's 0.5 rad/s."""
        ramp = 0.0
        for arm in self.arms:
            travel = float(np.max(np.abs(arm.path[0]-q0[arm.key])))
            if np.rad2deg(travel) < 0.05:
                continue
            limit = min(arm.model.config['max_joint_speed_rad_s'], MAX_MOVE_SPEED_RAD_S)
            ramp = max(ramp, MIN_RAMP_S, 2*limit_ramp_s(travel, limit))
        return ramp

    # --- the run --------------------------------------------------------------------------------------------------
    def run(self, q0):
        """Enable the arms (left first), go to the first pose, play the path, hold, and return the result dict.

        The caller closes the robots afterwards (hold, servo off), also when this raises. Stops raise
        RuntimeError/PlaybackError from the checks; KeyboardInterrupt passes through.
        """
        plan, clock = self.plan, self.clock
        period = plan.period
        config = self.arms[0].model.config
        max_dt = config['max_limit_dt_s']
        track_limit = config.get('max_tracking_error_rad')
        ramp = self.ramp_seconds(q0)
        for arm in self.arms:
            measured = arm.robot.enable(period, **enable_options(self.mode))
            arm.q0 = np.clip(np.asarray(measured, dtype=float), arm.model.lower, arm.model.upper)
            arm.delta = arm.path[0]-arm.q0
            arm.cmd = arm.q0.copy()
        # Enabling the second arm took longer than the send watchdog allows the first to sit without a command.
        for arm in self.arms:
            arm.robot.rearm()
        events = list(plan.events)
        pointer = 0
        phase, tau, play_tau = 'approach' if ramp > 0 else 'settle', 0.0, 0.0
        stable_since = finish_started = None
        started = last_start = deadline = settle_started = clock()
        step = 0
        completed = False
        while True:
            now = clock()
            limit_dt = period if step == 0 else min(now-last_start, max_dt)
            last_start = now
            executed = phase                                # the phase this step belongs to (phase may change below)
            for arm in self.arms:
                arm.fb = arm.robot.feedback()                 # controller errors and the torque guard raise here
                error = float(np.max(np.abs(arm.fb-arm.cmd)))
                arm.max_error = max(arm.max_error, error)
                if phase == 'play':
                    arm.play_max_error = max(arm.play_max_error, error)
                if track_limit is not None and error > track_limit:
                    worst = int(np.argmax(np.abs(arm.fb-arm.cmd)))
                    raise RuntimeError(f'{arm.name} J{worst+1} 落后指令 {np.rad2deg(error):.1f}°（上限 {np.rad2deg(track_limit):.1f}°），停止；'
                                       '检查手臂是否顶到东西或控制器报警')
            play_s = math.nan
            if phase == 'approach':
                tau += limit_dt
                fraction = ramp_fraction(tau, ramp)
                for arm in self.arms:
                    arm.cmd = arm.q0+arm.delta*fraction
                if tau >= ramp:
                    phase, settle_started, stable_since = 'settle', now, None
                    self.emit('到达路径起点附近，等手臂稳住…')
            elif phase == 'settle':
                for arm in self.arms:
                    arm.cmd = arm.path[0].copy()
                off = max(float(np.rad2deg(np.max(np.abs(arm.fb-arm.path[0])))) for arm in self.arms)
                if off <= START_TOLERANCE_DEG:
                    stable_since = now if stable_since is None else stable_since
                    if now-stable_since >= SETTLE_STABLE_S:
                        phase, play_tau = 'play', 0.0
                        self.emit(f'开始回放（{plan.speed:g} 倍速，约 {plan.play_seconds:.0f} s）。Ctrl+C 随时停止。')
                        if self.grippers is not None:
                            for arm in plan.arms:
                                if plan.initial.get(arm) == 'close':
                                    self.grippers.command(arm, 'close')
                else:
                    stable_since = None
                    if now-settle_started > SETTLE_TIMEOUT_S:
                        raise PlaybackError(f'{SETTLE_TIMEOUT_S:g} s 内没有到路径起点（最远的关节还差 {off:.1f}°，要求 {START_TOLERANCE_DEG:g}° 以内）；'
                                            '停止，没有开始回放')
            elif phase == 'play':
                play_tau += limit_dt
                play_s = play_tau*plan.speed
                if play_s >= plan.duration:
                    play_s = plan.duration
                    for arm in self.arms:
                        arm.cmd = arm.path[-1].copy()
                    phase, finish_started = 'finish', now
                else:
                    position = play_s/period
                    i = min(int(position), len(self.arms[0].path)-2)
                    fraction = position-i
                    for arm in self.arms:
                        arm.cmd = arm.path[i]*(1-fraction)+arm.path[i+1]*fraction
                while pointer < len(events) and events[pointer][0] <= play_s:
                    _, gripper_arm, action = events[pointer]
                    pointer += 1
                    if self.grippers is not None:
                        self.grippers.command(gripper_arm, action)
            else:   # finish: hold the last pose a moment
                play_s = plan.duration
                for arm in self.arms:
                    arm.cmd = arm.path[-1].copy()
                if now-finish_started >= FINISH_HOLD_S:
                    completed = True
            for arm in self.arms:
                arm.robot.send(arm.cmd, limit_dt=limit_dt, step_started_at=now)
                arm.log.append((arm.cmd.copy(), arm.fb.copy()))
            self.phase_log.append((executed, now-started, play_s))
            self._publish(step, executed)
            if completed:
                break
            step += 1
            deadline = max(deadline+period, clock())
            wait = deadline-clock()
            if wait > 0:
                self.sleep(wait)
        return self.result(completed)

    def _publish(self, step, phase):
        """What this step commanded and measured, in the format of the teleop state stream (see state_stream.py)."""
        if self.publisher is None:
            return
        arms = {arm.key: {'state': phase.upper(), 'cmd_deg': [round(float(v), 4) for v in np.rad2deg(arm.cmd)],
                          'meas_deg': [round(float(v), 4) for v in np.rad2deg(arm.fb)]} for arm in self.arms}
        grippers = gripper_entries(self.grippers.snapshot()) if self.grippers is not None else None
        self.publisher.publish_arms(step, arms, grippers, phase=phase)

    def result(self, completed):
        out = {'completed': completed, 'steps': len(self.phase_log), 'speed': self.plan.speed, 'arms': {}}
        play = np.array([phase == 'play' or phase == 'finish' for phase, _, _ in self.phase_log])
        play_s = np.array([s for _, _, s in self.phase_log])
        for arm in self.arms:
            commands = np.array([c for c, _ in arm.log])
            feedback = np.array([f for _, f in arm.log])
            row = {'max_tracking_error_deg': float(np.rad2deg(arm.max_error)),
                   'play_max_tracking_error_deg': float(np.rad2deg(arm.play_max_error)),
                   'start_deg': np.rad2deg(arm.path[0]).tolist(), 'goal_deg': np.rad2deg(arm.path[-1]).tolist(),
                   'final_deg': np.rad2deg(feedback[-1]).tolist() if len(feedback) else None}
            # How alike the two runs are: the joints measured now against the joints measured then, at the same
            # point of the path (only where the original run read them).
            if len(feedback) and play.any():
                position = np.clip(play_s[play]/self.plan.period, 0, len(arm.path)-1)
                original = np.column_stack([np.interp(position, np.arange(len(arm.path)), self.plan.measured[arm.key][:, j])
                                            for j in range(7)])
                valid = np.all(np.isfinite(original), axis=1)
                if valid.any():
                    diff = np.rad2deg(np.abs(feedback[play][valid]-original[valid]))
                    row['vs_original_max_deg'] = float(diff.max())
                    row['vs_original_rms_deg'] = float(np.sqrt(np.mean(diff**2)))
            out['arms'][arm.key] = row
        return out

    def series(self):
        """What the run sent and measured, for the record file."""
        return {arm.key: {'command_deg': np.round(np.rad2deg([c for c, _ in arm.log]), 3).tolist(),
                          'measured_deg': np.round(np.rad2deg([f for _, f in arm.log]), 3).tolist()} for arm in self.arms}


def open_robots(profile, arms, models):
    """Connect (read-only) the controller for the arms to replay. Returns (robots, owner, q0).

    The right robot always opens the connection (the controller takes one UDP client); the left arm rides on it.
    owner is the right robot, to be closed last. robots has only the arms to replay.
    """
    owner = MarvinRobot(models['B'])
    robots, q0 = {}, {}
    try:
        q0['B'] = owner.connect()
        if 'B' in arms:
            robots['B'] = owner
        if 'A' in arms:
            left = MarvinRobot(models['A'], owner.backend.companion('A'))
            robots['A'] = left
            q0['A'] = left.connect()
    except BaseException:
        for robot in (robots.get('A'), owner):
            if robot is not None:
                close_shielded(robot)
        raise
    return robots, owner, q0


def close_all(robots, owner, emit=cleanup_message):
    """Hold, servo off, disconnect: the left arm first, the owner of the connection last."""
    errors = []
    for robot in (robots.get('A'), owner):
        if robot is None:
            continue
        try:
            errors += close_shielded(robot)
        except KeyboardInterrupt:
            errors.append('停止过程中再次收到停止指令（停止和断开步骤均已执行）')
    if robots.get('A') is not None:
        emit(f'{ARM_NAMES["A"]}：{exit_text(robots["A"])}')
    emit(f'{ARM_NAMES["B"]}：{exit_text(owner)}' if 'B' in robots else f'右臂 B（只用来连接，没有使能）：{exit_text(owner)}')
    if errors:
        emit(f'停止/清理返回错误：{errors}')


def write_record(plan, player, result, stopped, directory=None):
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    out = Path(directory or TRACE_DIR)/f'playback-{stamp}.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({'trace': str(plan.trace), 'window_s': plan.window, 'speed': plan.speed,
                               'speed_requested': plan.speed_requested, 'rate_hz': 1/plan.period, 'stopped': stopped,
                               'result': result, 'phase': [p for p, _, _ in player.phase_log],
                               'series': player.series()}, ensure_ascii=False)+'\n', encoding='utf-8')
    return out


def report(result, stopped, emit=print):
    for key, row in result['arms'].items():
        line = (f'{ARM_NAMES[key]}：最大跟随误差 {row["max_tracking_error_deg"]:.2f}°（回放段 {row["play_max_tracking_error_deg"]:.2f}°）')
        if 'vs_original_max_deg' in row:
            line += f'；与当时实测的关节相比，最大差 {row["vs_original_max_deg"]:.2f}°，均方根 {row["vs_original_rms_deg"]:.2f}°'
        emit(line)
    emit('回放完成。' if result['completed'] else f'回放没有完成：{stopped}')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--trace', help='a drive-*.jsonl trace; default: the latest real run')
    parser.add_argument('--speed', type=float, default=1.0, help=f'timing factor {MIN_SPEED:g}..{MAX_SPEED:g} (default 1)')
    parser.add_argument('--from-s', type=float, help='segment start, seconds from the start of the trace file (default: first Grip-follow)')
    parser.add_argument('--to-s', type=float, help='segment end, seconds from the start of the trace file (default: last movement)')
    parser.add_argument('--from-time', type=float, help='segment start as the trace rows\' own time_s (an episode.json source.time_s)')
    parser.add_argument('--to-time', type=float, help='segment end as the trace rows\' own time_s')
    parser.add_argument('--servo-mode', choices=sorted(SERVO_STATES), default='impedance',
                        help='joint impedance (default, what a teleop run used) or position following')
    parser.add_argument('--publish-state', metavar='HOST:PORT',
                        help='send every step to this UDP address in the teleop state format, with the phase (the GUI\'s replay recording)')
    parser.add_argument('--arms', choices=('auto', 'both', 'right', 'left'), default='auto',
                        help='which arms to replay (default auto: the ones that moved in the segment)')
    parser.add_argument('--no-gripper', action='store_true', help='do not replay the gripper presses (and do not open the gripper port)')
    parser.add_argument('--enable-motion', action='store_true', help='MOVE THE ARMS (default: print the plan only)')
    args = parser.parse_args(argv)
    profile = load_profile()
    models = {'B': MarvinModel(), 'A': MarvinModel(companion_profile(profile))}
    period = 1/models['B'].config['rate_hz']
    try:
        trace = load_trace(args.trace) if args.trace and args.trace != 'latest' else find_latest()
        if args.from_time is not None:
            args.from_s = args.from_time-float(trace.t[0])
        if args.to_time is not None:
            args.to_s = args.to_time-float(trace.t[0])
        segment = pick_segment(trace, args.from_s, args.to_s, args.arms)
        plan = build_plan(trace, segment, models, period, args.speed)
    except (PlaybackError, OSError, ValueError) as error:
        print(f'不能回放：{error}', flush=True)
        return 1
    print(describe(plan, models), flush=True)
    if not args.enable_motion:
        print('\n离线计划，没有连接控制器、没有发任何指令。加 --enable-motion 才会让手臂动。', flush=True)
        return 0
    return execute(plan, profile, models, args.no_gripper, mode=args.servo_mode, publish=args.publish_state)


def execute(plan, profile, models, no_gripper=False, clock=time.monotonic, sleep=time.sleep, directory=None,
            open_robots=open_robots, bank_class=GripperBank, mode='impedance', publish=None):
    """Connect, check, enable, replay, stop. Returns the exit code (0 = the path was replayed to the end)."""
    def terminate(signum, frame):
        raise KeyboardInterrupt
    previous_handler = signal.signal(signal.SIGTERM, terminate)
    robots = owner = grippers = player = publisher = None
    result = {'completed': False, 'steps': 0, 'speed': plan.speed, 'arms': {}}
    stopped = None
    try:
        robots, owner, q0 = open_robots(profile, plan.arms, models)
        if publish:
            publisher = StatePublisher(publish, 'hardware')       # before anything is enabled, like drive.py
            print(f'状态广播：每一步把关节、夹爪和回放阶段发到 UDP {publish}（给数据采集用）。', flush=True)
        player = Player(plan, robots, None, clock, sleep, mode=mode, publisher=publisher)
        player.check_start(q0)                                  # nothing is enabled yet
        settings = profile['gripper']
        pressed = [arm for arm in plan.arms if plan.initial.get(arm) == 'close' or any(a == arm for _, a, _ in plan.events)]
        if pressed and settings['enabled'] and not no_gripper:
            grippers = bank_class(settings, tuple(pressed))
            grippers.connect()
            print(f"夹爪：串口 {settings['port']}；回零只动手指，手臂还没使能（手指之间不要有东西）。", flush=True)
            grippers.home(emit=lambda text: print(text, flush=True))
            grippers.start()
            player.grippers = grippers
        elif pressed:
            print('这一段里有夹爪开合，但这次不回放夹爪（--no-gripper 或配置里夹爪已关）。', flush=True)
        ramp = player.ramp_seconds(q0)
        for arm in player.arms:
            announce_enable(arm.model, arm.robot.info, q0[arm.key],
                            other_arm=f'先用 {ramp:.1f} s 走到路径起点 {np.round(np.rad2deg(arm.path[0]), 1).tolist()}°，再回放。',
                            mode=mode)
        print('两条臂一起使能、一起停；走到起点的直线途中没有互撞保护，手和身体都要让开。急停在手边。', flush=True)
        result = player.run(q0)
    except KeyboardInterrupt:
        stopped = '收到停止指令'
    except (RuntimeError, ValueError) as error:
        stopped = str(error)
    finally:
        signal.signal(signal.SIGTERM, previous_handler)
        if robots is not None:
            close_all(robots, owner)
        if publisher is not None:
            publisher.close()
        if grippers is not None:
            try:
                for line in grippers.close():
                    cleanup_message(line)
            except Exception as error:
                cleanup_message(f'夹爪关闭出错：{type(error).__name__}: {error}')
    if player is not None and player.phase_log:
        result = player.result(result['completed'])
        report(result, stopped, emit=lambda text: print(text, flush=True))
        print(f'记录：{write_record(plan, player, result, stopped, directory)}', flush=True)
    elif stopped:
        print(f'停止：{stopped}', flush=True)
    return 0 if result['completed'] else 1


if __name__ == '__main__':
    sys.exit(main())
