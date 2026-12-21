"""Move one joint by a fixed angle, or all joints to absolute angles, in joint impedance (default) or position mode and leave it there.

  python -m marvin_arm.joint_move --joint 1 --delta-deg 20
  python -m marvin_arm.joint_move --joint 1 --delta-deg -20   # back again
  python -m marvin_arm.joint_move --to "90, 90, -90, -90, 0, 0, 0"   # J1..J7 in degrees
  python -m marvin_arm.joint_move --arm A --joint 7 --delta-deg 5     # the left arm (default: the right arm B)

MOVES THE ARM and ENABLES IT (joint impedance, or position mode with --servo-mode position), without a prompt. The E-stop must be closed and
at hand. All joints ramp together along a straight line in joint space, hold the target for --hold-s
while feedback is recorded, then the arm holds where it is, goes servo off (brakes on) and the
connection is released. It does not return by itself. The ramp is slow enough for
max_joint_speed_rad_s with a margin; the run stops if any joint lags its command by more than
--max-error-deg.
"""
import argparse
from datetime import datetime, timezone
import json
import math
import signal
import time

import numpy as np

from .companion import companion_profile
from .drive import announce_enable
from .model import MarvinModel
from .robot import SERVO_STATES, STATE_IDLE, MarvinRobot, close_shielded, describe_state, enable_options, exit_text
from .sdk import ROOT, load_profile

MAX_DELTA_DEG = 30.0          # --joint mode; larger moves need a reviewed change here, not a flag
MAX_TARGET_DELTA_DEG = 120.0  # --to mode: the largest single-joint travel
# Point-to-point moves stay at the 0.5 rad/s they were tested at on the arm (2026-11-04), whatever
# teleop.max_joint_speed_rad_s is set to for teleoperation (0.8 since the second speed tier).
MAX_MOVE_SPEED_RAD_S = 0.5
MIN_RAMP_S = 3.0       # default ramp floor: gentle even for small moves
SPEED_MARGIN = 1.5     # --ramp-s may not be faster than this times the limit-speed ramp


def ramp_fraction(t, ramp):
    """Commanded fraction of the move at time t: smoothstep, 0 before 0 and 1 after `ramp`."""
    u = min(1.0, max(0.0, t/ramp))
    return u*u*(3-2*u)


def limit_ramp_s(delta_rad, max_speed_rad_s):
    """Shortest ramp whose peak speed (1.5x the mean for smoothstep) equals the joint speed limit."""
    return 1.5*abs(delta_rad)/max_speed_rad_s


def parse_target(words):
    """Seven joint angles in degrees from '90, 90, -90 ...' or '[90, 90, ...]', split over any argv words."""
    text = ' '.join(words).replace('[', ' ').replace(']', ' ').replace(',', ' ')
    values = [float(value) for value in text.split()]
    if len(values) != 7 or not all(math.isfinite(value) for value in values):
        raise ValueError(f'need exactly 7 finite angles, got {len(values)}')
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--joint', type=int, choices=range(1, 8), help='joint number 1..7 (with --delta-deg)')
    mode.add_argument('--to', nargs='+', metavar='DEG', help='absolute J1..J7 in degrees, e.g. "90, 90, -90, -90, 0, 0, 0"')
    parser.add_argument('--arm', choices=('A', 'B'), default='B',
                        help='A = left arm, B = right arm (default, the arm in config/marvin.json)')
    parser.add_argument('--servo-mode', choices=sorted(SERVO_STATES), default='impedance',
                        help='joint impedance (default) or position following (stiff, does not give way)')
    parser.add_argument('--delta-deg', type=float,
                        help=f'with --joint: angle to add to the current joint, 0 < |delta| <= {MAX_DELTA_DEG:g}')
    parser.add_argument('--ramp-s', type=float, help='ramp duration; default max(3, 2x the speed-limit ramp)')
    parser.add_argument('--hold-s', type=float, default=3.0, help='recording at the target, 0.2..20 s')
    parser.add_argument('--rate', type=float, help='command rate Hz, 20..200; default teleop.rate_hz')
    parser.add_argument('--max-error-deg', type=float, default=8.0,
                        help='stop if the joint lags its command by more than this')
    args = parser.parse_args()
    target_deg = None
    if args.to is not None:
        if args.delta_deg is not None:
            parser.error('--delta-deg is only for --joint')
        try:
            target_deg = parse_target(args.to)
        except ValueError as error:
            parser.error(f'--to: {error}')
    elif args.delta_deg is None:
        parser.error('--joint needs --delta-deg')
    elif not math.isfinite(args.delta_deg) or not 0 < abs(args.delta_deg) <= MAX_DELTA_DEG:
        parser.error(f'--delta-deg must be nonzero and at most {MAX_DELTA_DEG:g}')
    if not math.isfinite(args.hold_s) or not .2 <= args.hold_s <= 20:
        parser.error('--hold-s must be in 0.2..20')
    if not math.isfinite(args.max_error_deg) or args.max_error_deg <= 0:
        parser.error('--max-error-deg must be positive')
    model = MarvinModel() if args.arm == 'B' else MarvinModel(companion_profile(load_profile()))
    arm_name = '左臂 A' if args.arm == 'A' else '右臂 B'
    rate = model.config['rate_hz'] if args.rate is None else args.rate
    if not math.isfinite(rate) or not 20 <= rate <= 200:
        parser.error('--rate must be in 20..200')
    period = 1/rate
    if args.ramp_s is not None and (not math.isfinite(args.ramp_s) or args.ramp_s <= 0):
        parser.error('--ramp-s must be positive')
    def terminate(signum, frame):
        raise KeyboardInterrupt
    # A plain SIGTERM would kill the move without leaving servo mode.
    signal.signal(signal.SIGTERM, terminate)
    robot = MarvinRobot(model)
    commands, samples, extras, final, q0, goal, ramp = [], [], [], None, None, None, None
    try:
        q0 = robot.connect()
        if target_deg is None:
            goal = q0.copy()
            goal[args.joint-1] += np.deg2rad(args.delta_deg)
        else:
            goal = np.deg2rad(target_deg)
        delta = goal-q0
        outside = [f'J{i+1} {np.rad2deg(goal[i]):.1f}° 超出 [{np.rad2deg(model.lower[i]):.1f}°, '
                   f'{np.rad2deg(model.upper[i]):.1f}°]'
                   for i in range(model.dof) if not model.lower[i] <= goal[i] <= model.upper[i]]
        if outside:
            raise ValueError('目标超出软限位：'+'；'.join(outside))
        travel = float(np.max(np.abs(delta)))
        if target_deg is not None and np.rad2deg(travel) > MAX_TARGET_DELTA_DEG:
            raise ValueError(f'单个关节要转 {np.rad2deg(travel):.1f}°，超过 {MAX_TARGET_DELTA_DEG:g}°；请分两次走')
        if np.rad2deg(travel) < .05:
            raise ValueError('已经在目标位置（各关节相差都小于 0.05°），不需要移动')
        fastest = limit_ramp_s(travel, min(model.config['max_joint_speed_rad_s'], MAX_MOVE_SPEED_RAD_S))
        ramp = max(MIN_RAMP_S, 2*fastest) if args.ramp_s is None else args.ramp_s
        if ramp < SPEED_MARGIN*fastest:
            raise ValueError(f'--ramp-s 至少要 {SPEED_MARGIN*fastest:.2f} s，才能在关节限速内转 '
                             f'{np.rad2deg(travel):.1f}°')
        total = ramp+args.hold_s
        print(f'{arm_name}关节移动：从 {np.round(np.rad2deg(q0), 2).tolist()}°\n'
              f'        到 {np.round(np.rad2deg(goal), 2).tolist()}° 后停住\n'
              f'        各关节变化 {np.round(np.rad2deg(delta), 2).tolist()}°；关节空间直线，斜坡 {ramp:.1f} s'
              f'（最快关节峰值约 {np.rad2deg(1.5*travel/ramp):.1f}°/s），保持 {args.hold_s:g} s，{rate:g} Hz。'
              'Ctrl+C 随时停止。', flush=True)
        state, error = robot.info.get('state'), robot.info.get('error')
        if state != STATE_IDLE or error:
            raise RuntimeError(f'{arm_name}{describe_state(state, error)}，本程序只从下伺服(0)且无错误开始；'
                               '请在 MarvinPlatform 点该臂的 Disable，确认状态 0 后断开再运行')
        announce_enable(model, robot.info, q0, mode=args.servo_mode)
        robot.enable(period, **enable_options(args.servo_mode))
        start = deadline = last = time.monotonic()
        step = 0
        while True:
            now = time.monotonic()
            t = now-start
            if t >= total:
                break
            q = robot.feedback()
            fraction = ramp_fraction(t, ramp)
            lag = np.rad2deg(np.abs(q-(q0+delta*fraction)))
            if lag.max() > args.max_error_deg:
                worst = int(np.argmax(lag))
                raise RuntimeError(f'J{worst+1} 落后指令 {lag[worst]:.1f}°（上限 {args.max_error_deg:g}°），停止')
            samples.append((t, np.round(np.rad2deg(q), 4).tolist()))
            if robot.last_sample:
                extras.append((t, robot.last_sample.get('encoder_deg'), robot.last_sample['sensor_torque_nm'],
                               robot.last_sample.get('motor_torque')))
            target = q0+delta*fraction
            limit_dt = period if step == 0 else min(now-last, model.config['max_limit_dt_s'])
            robot.send(target, limit_dt=limit_dt, step_started_at=now)
            commands.append((t, np.round(np.rad2deg(target), 4).tolist()))
            last, step = now, step+1
            deadline = max(deadline+period, time.monotonic())
            wait = deadline-time.monotonic()
            if wait > 0:
                time.sleep(wait)
        final = np.rad2deg(robot.feedback())
    except KeyboardInterrupt:
        print('收到停止指令。', flush=True)
    except (RuntimeError, ValueError) as error:
        print(f'停止：{error}', flush=True)
    finally:
        try:
            errors = close_shielded(robot)
        except KeyboardInterrupt:
            # Raised only after every stop step was tried: a repeated Ctrl+C or SIGTERM.
            errors = ['停止过程中再次收到停止指令（停止和断开步骤均已执行）']
        print(exit_text(robot), flush=True)
        if errors:
            print(f'停止/清理返回错误：{errors}', flush=True)
    if final is not None:
        print(f'最终读数 {np.round(final, 2).tolist()}°\n'
              f'目标     {np.round(np.rad2deg(goal), 2).tolist()}°\n'
              f'最大偏差 {np.max(np.abs(final-np.rad2deg(goal))):.2f}°', flush=True)
    if not samples:
        return
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    out = ROOT/'artifacts/marvin'/f'move-{stamp}.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({'start_deg': np.rad2deg(q0).tolist(), 'goal_deg': np.rad2deg(goal).tolist(),
                               'ramp_s': ramp, 'hold_s': args.hold_s, 'rate_hz': rate,
                               'final_deg': None if final is None else final.tolist(),
                               'commands': commands, 'samples': samples,
                               'encoder_and_torque': extras},        # (t, fb_joint_posE deg, sensor torque N*m, motor torque)
                              ensure_ascii=False)+'\n',
                   encoding='utf-8')
    print(f'记录：{out}', flush=True)


if __name__ == '__main__':
    main()
