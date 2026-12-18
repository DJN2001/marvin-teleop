"""Force one arm's brakes open (BRAKx = 2) to move it by hand, and force them shut again (BRAKx = 1).

  python -m marvin_arm.brake release              # right arm B: countdown, brakes open, live joint readout, Ctrl+C = hold
  python -m marvin_arm.brake release --arm A      # left arm
  python -m marvin_arm.brake release --wait-s 0   # no countdown
  python -m marvin_arm.brake hold                 # force the brakes shut now (e.g. after a killed release session)

This is the MarvinPlatform "强制松闸 / 强制抱闸" for one arm (SDK demo showcase_apply-brake_release-brake.py): for
an arm that crashed or twisted into a heap and cannot be enabled. THE ARM LOSES ALL HOLDING TORQUE when the brakes
open and falls under gravity: support it before the countdown ends. Release needs state 0 (servo off) with no error;
clear errors first. MarvinPlatform also asks to confirm the servo drives are in the 166 hybrid control mode before
(un)holding the brakes; this program cannot check that.

The release session stays connected so that it can always shut the brakes again: Ctrl+C, SIGTERM, the time limit
(--seconds) or a lost connection all end with BRAKx = 1. If the program is killed outright (kill -9, power loss) the
brakes may stay open: run `python -m marvin_arm.brake hold` or press "强制抱闸" in MarvinPlatform / the panel at once.
Only one program may talk to the controller (UDP 4730): close MarvinPlatform and the panel first.
"""
import argparse
import signal
import sys
import time

import numpy as np

from .robot import STATE_ERROR, STATE_IDLE, MarvinBackend, describe_state
from .sdk import load_profile, load_sdk

BRAKE_HOLD, BRAKE_RELEASE = 1, 2
ARM_NAMES = {'A': '左臂 A', 'B': '右臂 B'}
NEAR_LIMIT_DEG = 5.0      # a joint this close to the controller's own limit is marked in the readout
MOVED_DEG = 0.3           # print a new readout when any joint moved this much ...
HEARTBEAT_S = 5.0         # ... or at least this often
READBACK_S = 1.0
FAILED_READS = 5          # consecutive failed readouts before the session gives up and shuts the brakes

WARNING = ('强制松闸后各关节刹车打开，手臂没有任何保持力，会在重力作用下掉下来：请现在用手扶住手臂，或让它靠在支撑上。\n'
           'MarvinPlatform 在松/抱闸前提醒：请确认伺服参数是 166 混合控制模式（本程序检查不了这一点）。')


def brake_name(backend):
    return f"BRAK{'AB'.index(backend.arm)}"


def write_brake(backend, value, emit, clock=time.monotonic, sleep=time.sleep):
    """Write BRAKx and read it back. True when the controller reports the value; otherwise warns and returns False."""
    name = brake_name(backend)
    backend.set_parameter(name, value)
    deadline, got = clock()+READBACK_S, None
    while True:
        got = backend._parameter(name, 'int')
        if got == value:
            return True
        if clock() > deadline:
            break
        sleep(0.01)
    emit(f'  注意：{name} 写入 {value} 后控制器读回 {got}，没法用读回确认；请用手轻推手臂确认闸的状态。')
    return False


def read_arm(backend):
    """(state, error, joints in degrees) from a fresh frame."""
    data = backend._fresh()
    state, error = backend._status(data)
    return state, error, np.asarray(data['outputs'][backend.index]['fb_joint_pos'], dtype=float)


def readout(backend, joints):
    limits = np.asarray(backend.profile['joint_limits_deg'], dtype=float)
    near = (joints < limits[:, 0]+NEAR_LIMIT_DEG) | (joints > limits[:, 1]-NEAR_LIMIT_DEG)
    return '  '.join(f'J{i+1} {joints[i]:7.1f}°{"!" if near[i] else " "}' for i in range(len(joints)))


def shielded(function):
    """Run function with Ctrl+C and SIGTERM held back until it returns; they are delivered right after."""
    try:
        previous = signal.pthread_sigmask(signal.SIG_BLOCK, (signal.SIGINT, signal.SIGTERM))
    except (AttributeError, ValueError, OSError):
        return function()
    try:
        return function()
    finally:
        signal.pthread_sigmask(signal.SIG_SETMASK, previous)


def hold_now(backend, emit=print, clock=time.monotonic, sleep=time.sleep):
    """Force this arm's brakes shut. Refused for an enabled arm (use servo_off there); allowed in state 0 and in error."""
    name = ARM_NAMES[backend.arm]
    state, error, _ = read_arm(backend)
    emit(f'{name}：{describe_state(state, error)}')
    if state not in (STATE_IDLE, STATE_ERROR):
        raise RuntimeError(f'{name}{describe_state(state, error)}，不是下伺服状态，不强制抱闸；'
                           '要让它停下请用 python -m marvin_arm.servo_off')
    confirmed = write_brake(backend, BRAKE_HOLD, emit, clock, sleep)
    emit(f'{name}已强制抱闸（{brake_name(backend)}={BRAKE_HOLD}）' + ('，控制器读回一致。' if confirmed else '。'))
    return confirmed


def release_session(backend, seconds=None, wait_s=5.0, emit=print, clock=time.monotonic, sleep=time.sleep, interval=0.5):
    """Open the brakes, show the joints while the operator moves the arm, and always shut the brakes at the end.

    Returns True when the brakes were opened and shut again; False when nothing was opened (cancelled in the countdown).
    """
    name = ARM_NAMES[backend.arm]
    state, error, joints = read_arm(backend)
    emit(f'{name}：{describe_state(state, error)}；关节 {readout(backend, joints)}')
    if state != STATE_IDLE or error:
        raise RuntimeError(f'{name}{describe_state(state, error)}，不能强制松闸：需要下伺服(0)且没有错误。'
                           '有错误请先在 MarvinPlatform 或网页面板清错（急停要先复位）；已使能请先 python -m marvin_arm.servo_off')
    emit(WARNING)
    try:
        for remaining in range(int(round(wait_s)), 0, -1):
            emit(f'  {remaining} 秒后松闸……（Ctrl+C 取消，此时什么都没有发送）')
            sleep(1)
    except KeyboardInterrupt:
        emit('已取消，没有改变闸的状态。')
        return False
    opened = True          # from here on the brakes are shut again in the finally, whatever happens
    try:
        confirmed = write_brake(backend, BRAKE_RELEASE, emit, clock, sleep)
        emit(f'{name}已强制松闸（{brake_name(backend)}={BRAKE_RELEASE}）' + ('，控制器读回一致。' if confirmed else '。') +
             f'\n用手把手臂移到想要的位置；有关节动了 {MOVED_DEG:g}° 就刷新读数，离控制器限位 {NEAR_LIMIT_DEG:g}° 内标“!”。'
             '\n调整完按 Ctrl+C：程序会强制抱闸再断开。')
        started = shown_at = clock()
        shown, failures = joints, 0
        while seconds is None or clock()-started < seconds:
            sleep(interval)
            try:
                state, error, joints = read_arm(backend)
                failures = 0
            except RuntimeError as problem:
                failures += 1
                emit(f'  读数失败（{failures}/{FAILED_READS}）：{problem}')
                if failures >= FAILED_READS:
                    emit('连续读不到控制器数据，停止并强制抱闸。')
                    break
                continue
            if state != STATE_IDLE or error:
                emit(f'  {describe_state(state, error)}（手臂状态变了，仍按计划抱闸）')
                break
            if np.max(np.abs(joints-shown)) >= MOVED_DEG or clock()-shown_at >= HEARTBEAT_S:
                emit(f'  {readout(backend, joints)}')
                shown, shown_at = joints, clock()
    except KeyboardInterrupt:
        emit('收到停止指令，强制抱闸。')
    finally:
        if opened:
            def hold():
                try:
                    confirmed = write_brake(backend, BRAKE_HOLD, emit, clock, sleep)
                    emit(f'{name}已强制抱闸（{brake_name(backend)}={BRAKE_HOLD}）' + ('，控制器读回一致。' if confirmed else '。')
                         + '请用手轻推确认已抱紧，再做后续操作。')
                except Exception as problem:
                    emit(f'！！抱闸失败：{problem}。手臂的闸可能还开着：立刻扶住手臂，在 MarvinPlatform 点“强制抱闸”，必要时按急停。')
            shielded(hold)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    actions = parser.add_subparsers(dest='action', required=True)
    release = actions.add_parser('release', help='open the brakes, hold them shut again on Ctrl+C')
    release.add_argument('--wait-s', type=float, default=5.0, help='countdown before the brakes open, 0 = none (default 5)')
    release.add_argument('--seconds', type=float, help='shut the brakes automatically after this long (default: wait for Ctrl+C)')
    hold = actions.add_parser('hold', help='force the brakes shut now')
    for sub in (release, hold):
        sub.add_argument('--arm', choices=('A', 'B'), help='default: the arm in config/marvin.json (B, the right arm)')
    args = parser.parse_args()
    if args.action == 'release' and not 0 <= args.wait_s <= 60:
        parser.error('--wait-s must be in 0..60')
    if args.action == 'release' and args.seconds is not None and args.seconds <= 0:
        parser.error('--seconds must be positive')
    profile = load_profile()
    backend = MarvinBackend(profile, load_sdk(profile), arm=args.arm or profile['arm'])

    def terminate(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    backend.connect()
    try:
        if args.action == 'release':
            release_session(backend, seconds=args.seconds, wait_s=args.wait_s)
        else:
            hold_now(backend)
    except RuntimeError as problem:
        print(f'停止：{problem}', flush=True)
        sys.exit(1)
    finally:
        backend.disconnect()


if __name__ == '__main__':
    main()
