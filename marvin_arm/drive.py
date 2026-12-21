"""PICO Marvin arm control. Default is simulation, with no robot connection.

With --enable-motion the program itself enables the arm (joint impedance) right after its checks pass,
without a prompt (removed 2026-11-04 at the user's request); it leaves by holding position and switching
the arm to servo off (brakes on).

Buttons: right controller B / left Y return that arm to its start pose; right A / left X close and open that arm's
gripper (first press closes). With --enable-motion the grippers are homed before the arms are enabled (marvin_arm/gripper.py).
"""
import argparse
import cProfile
from contextlib import nullcontext
from datetime import datetime, timezone
import json
import math
import marshal
from pathlib import Path
import signal
import sys
import time
from uuid import uuid4

import numpy as np
from pico_vr.preview import fake_inputs
from pico_vr.xr_source import open_pico_source, open_second_source
from .companion import open_companion
from .left_arm import open_left_channel
from .control import ArmSession
from .grip_log import GripLogger
from .gripper import ACTION_TEXT, KEYS as GRIPPER_KEYS, NAMES as GRIPPER_NAMES, GripperBank
from .model import MarvinModel, ModelNotProvided
from .robot import SERVO_STATES, SERVO_TEXT, MarvinRobot, close_shielded, describe_state, enable_options, exit_text
from .runtime_io import RuntimeOutput
from .trace_report import print_report
from .settings import load_pico_settings
from .state_stream import StatePublisher, parse_address
from .sdk import ROOT


def simulation_inputs():
    yield from fake_inputs('normal')


def advance_deadline(deadline, period, now):
    """Drop late slots instead of bunching commands together to catch up."""
    return max(deadline+period, now)


def trace_path():
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
    return ROOT/'artifacts/marvin'/f'drive-{stamp}-{uuid4().hex[:8]}.jsonl'


def remember_log_directory(directory, configured):
    """Let the reader find the most recent command-line --log-dir."""
    path = ROOT/'artifacts/marvin/last-grip-directory.json'
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f'.{path.name}.{uuid4().hex}.tmp')
    temporary.write_text(json.dumps({'directory': str(directory.resolve()),
                                    'configured_directory': str(configured.resolve())}), encoding='utf-8')
    temporary.replace(path)


def cleanup_message(message):
    """Report after stopping; a broken output stream must not interrupt cleanup."""
    for stream in (sys.stdout, sys.stderr):
        try:
            print(message, file=stream, flush=True)
            return
        except Exception:
            pass


def announce_enable(model, info, q, other_arm='另一条臂不会收到任何指令。', mode='impedance'):
    """Print what is about to be enabled. There is no prompt: --enable-motion is the operator's go-ahead."""
    side = {'A': '左臂 A', 'B': '右臂 B'}[model.profile['arm']]
    tool = model.profile['tool'][model.profile['arm']]
    tool_text = ('空载（没有设置工具）' if tool is None else
                 f"工具 {tool['mass_kg']:g} kg，质心 {tool['com_mm']} mm（法兰系）")
    if mode == 'position':
        what = '即将进入位置模式（状态 1，刚性跟随，碰到东西不会让开）：'
    else:
        what = f"即将进入关节阻抗：刚度 {model.profile['servo']['joint_stiffness_nm_per_deg']} N·m/°，"
    print(f"已连接：控制器 {info.get('controller_version')}，{side}，{describe_state(info.get('state'), info.get('error'))}。\n"
          f"当前关节（度）：{np.round(np.rad2deg(q), 2).tolist()}\n"
          f"{what}{tool_text}，"
          f"关节速度上限 {model.config['max_joint_speed_rad_s']:g} rad/s。{other_arm}\n"
          '急停在手边；Ctrl+C 随时停止。', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', choices=['fake', 'pico'], default='fake')
    parser.add_argument('--enable-motion', action='store_true', help='enable the real Marvin arm (no prompt)')
    parser.add_argument('--seconds', type=float,
                        help='duration; default runtime.default_run_seconds in marvin_speed.yaml (null = until Ctrl+C)')
    parser.add_argument('--out', type=Path, help='new trace file; existing files are never overwritten')
    parser.add_argument('--log-dir', type=Path, help='directory for Grip-triggered captures')
    parser.add_argument('--profile', action='store_true', help='save CPU profiling beside the trace (.prof)')
    parser.add_argument('--no-gripper', action='store_true', help='do not open the gripper port (config gripper)')
    parser.add_argument('--servo-mode', choices=sorted(SERVO_STATES), default='impedance',
                        help='how the arms are enabled: joint impedance (default) or position following (stiff)')
    parser.add_argument('--publish-state', metavar='HOST:PORT',
                        help='send each cycle\'s joints and gripper state to this UDP address (data recorder; see state_stream.py)')
    args = parser.parse_args()
    if args.publish_state:
        try:
            parse_address(args.publish_state)
        except ValueError as error:
            parser.error(str(error))
    try:
        model = MarvinModel()
    except ModelNotProvided as error:
        parser.exit(2, f'{error}\n')
    pico = load_pico_settings(model.profile)
    runtime, trace_settings = model.profile['runtime'], model.profile['trace']
    seconds = runtime['default_run_seconds'] if args.seconds is None else args.seconds
    if seconds is not None and (not math.isfinite(seconds) or seconds <= 0):
        parser.error('--seconds must be finite and positive')
    if args.enable_motion and args.source != 'pico':
        parser.error('--enable-motion requires --source pico')
    home_key = 'B' if pico['side'] == 'right' else 'Y'
    main_arm = model.profile['arm']
    gripper_key = GRIPPER_KEYS[main_arm]
    hand = '右' if pico['side'] == 'right' else '左'
    period = 1/pico['rate_hz']
    out = args.out or trace_path()
    def terminate(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    source = robot = left = logger = output = grippers = publisher = None
    profiler = cProfile.Profile() if args.profile else None
    profile_output = None
    last_now, exit_reason = None, 'program_exit'
    try:
        if trace_settings['enabled'] or profiler:
            out.parent.mkdir(parents=True, exist_ok=True)
        # Reserve the output before enabling, so a path error cannot start movement.
        output = RuntimeOutput(out if trace_settings['enabled'] else None, trace_settings['queue_items'])
        # Ownership stays with output until finally, after the robot is stopped.
        with nullcontext(output):
            if profiler:
                profile_output = out.with_suffix('.prof').open('xb')
                profiler.enable()
            left_source = None
            if args.source == 'pico':
                source = open_pico_source(pico['side'], pico['stale_timeout_s'])
                if runtime['teleop_left_arm']:
                    left_source = open_second_source(source, 'left', pico['stale_timeout_s'])
            initial_q = model.home
            if args.enable_motion:
                robot = MarvinRobot(model)
                initial_q = robot.connect()
                if not model.valid_command(initial_q):
                    outside = '；'.join(f'J{j} 现在 {now_deg:.2f}°，软限位 {limit:.1f}°' for j, now_deg, limit in model.outside_soft_limits(initial_q))
                    raise RuntimeError(f'手臂停在软限位之外超过 1°（{outside}），不使能；'
                                       '请先用 python -m marvin_arm.joint_move --to 把它移回起始姿态附近')
                announce_enable(model, robot.info, initial_q, other_arm=(
                    '左臂 A 也会同时使能，由左手柄控制（两条臂一起使能、一起停）。' if left_source is not None
                    else '另一条臂不会收到任何指令。'), mode=args.servo_mode)
                print(f'准备使能 Marvin {model.profile["arm"]} 臂（{SERVO_TEXT[args.servo_mode] if args.servo_mode == "position" else "关节阻抗"}）：按{hand}手柄 {home_key} 回起始位置，{gripper_key} 开合夹爪；'
                      '按住 Grip 跟随；Ctrl+C 停止，停止时原地保持后下伺服（抱闸）。', flush=True)
                if left_source is not None:
                    left = open_left_channel(robot, model.profile, period, left_source, mode=args.servo_mode)
                    # Refuse before anything is enabled: a faulty arm or an unsafe path stops the whole start.
                    problem = left.problem()
                    if problem:
                        raise RuntimeError(problem)
                    print(f'{left.name}：由左手柄遥操（按住 Grip 跟随，松开保持，{left.home_key} 键回起始姿态，X 键开合左夹爪）；'
                          f'离起始姿态 {left.distance_deg(left.q0):.1f}°，'
                          + ('使能后自动回起始姿态。' if left.auto_home else f'使能后原地保持，按 {left.home_key} 才回位。'), flush=True)
                elif runtime['auto_home_left_arm']:
                    left = open_companion(robot, model.profile, period, mode=args.servo_mode)
                    if left.needed:
                        # Refuse before anything is enabled: an unsafe path or a faulty arm stops the whole start.
                        problem = left.problem()
                        if problem:
                            raise RuntimeError(problem)
                        print(f'{left.name}：离起始姿态 {left.distance_deg(left.q0):.1f}°，使能后自动回起始姿态，'
                              '到位后下伺服（抱闸）；回位期间也要守着急停。', flush=True)
                    else:
                        print(f'{left.name}：已在起始姿态附近，不使能、不发指令。', flush=True)
            else:
                print(f'离线模式：Marvin {model.profile["model"]} {model.profile["arm"]} 臂模型（{model.dof} 轴），'
                      '不连接控制器、不发送运动指令。', flush=True)
            if robot is None and left_source is not None:
                left = open_left_channel(None, model.profile, period, left_source)
                print('离线预览：左臂只在模型里跟随左手柄（不连控制器、不发指令）。', flush=True)
            session = ArmSession(model, pico, initial_q)
            if robot is not None and runtime['auto_home']:
                problem = session.home_path_problem(arm_name=f'右臂 B ')
                if problem:
                    raise RuntimeError(problem)       # nothing is enabled yet
                print('使能后自动回位：到位后先松开 Grip，再按住开始跟随。', flush=True)
            settings = model.profile['grip_log']
            if settings['enabled']:
                mode = 'hardware' if robot is not None else 'pico-preview' if source is not None else 'simulation'
                configured = ROOT/settings['directory']
                directory = args.log_dir or configured
                logger = GripLogger(directory, model, pico, mode, settings['window_s'], settings['queue_items'])
                remember_log_directory(directory, configured)
                print(f"日志已就绪：松开后按下{hand} Grip，记录 {settings['window_s']:g} 秒。", flush=True)
            print(f"配置：config/marvin_speed.yaml；位移比例 {model.config['translation_scale']:g}；"
                  f"平移上限 {model.config['max_translation_speed_m_s']:g} m/s；"
                  f"旋转上限 {model.config['max_rotation_speed_rad_s']:g} rad/s；"
                  f"关节上限 {model.config['max_joint_speed_rad_s']:g} rad/s。", flush=True)
            workspace = model.config['workspace_half_width_m']
            print(f"人为位置范围：{'关闭' if workspace is None else workspace}；"
                  f"控制频率 {pico['rate_hz']:g} Hz；"
                  f"{'不限运行时长，Ctrl+C 停止' if seconds is None else f'程序运行 {seconds:g} 秒'}（实机/PICO）。", flush=True)
            # Complete thread creation, directory writes and startup output before
            # ServoJ starts. Once enabled, only lightweight state setup precedes
            # the first loop command; refreshed feedback/calibrated DH win over
            # the earlier read-only connection sample.
            if args.publish_state:
                publisher = StatePublisher(args.publish_state, 'hardware' if robot is not None
                                           else 'pico-preview' if source is not None else 'simulation',
                                           trace=out.name if trace_settings['enabled'] else None)
                print(f'状态广播：每个控制周期把关节和夹爪状态发到 UDP {args.publish_state}（给数据采集用）。', flush=True)
            gripper_settings = model.profile['gripper']
            if source is not None and gripper_settings['enabled'] and not args.no_gripper:
                grippers = GripperBank(gripper_settings, (main_arm, 'A') if left_source is not None else (main_arm,))
                if robot is not None:
                    # Before any arm is enabled: a missing or faulty gripper stops the start with nothing enabled.
                    grippers.connect()
                    print(f"夹爪：串口 {gripper_settings['port']}，"
                          + '、'.join(f"{GRIPPER_NAMES[arm]}地址 {gripper_settings['address'][arm]}" for arm in grippers.arms)
                          + '；回零只动手指，手臂还没使能。', flush=True)
                    grippers.home(emit=lambda text: print(text, flush=True))
                    grippers.start()
                else:
                    print('离线预览：夹爪键（右 A / 左 X）只在终端显示开合，不连夹爪、不发指令。', flush=True)
            if robot is not None:
                if left is not None and left.needed:
                    left.start(time.monotonic())      # the helper arm first: if it fails the teleoperated arm is never enabled
                # The arm may sit a hair past a soft limit; plan from the limit (the hold itself was sent as measured).
                session.q = np.clip(np.asarray(robot.enable(period, **enable_options(args.servo_mode)), dtype=float), model.lower, model.upper)
                session.reset_controller()
                if runtime['auto_home'] and not session.start_home(time.monotonic()):
                    print(session.home_refused or '没有开始自动回位', flush=True)
            if robot is not None:
                # Enabling the second arm (and the start-up output) took longer than the send watchdog allows
                # the first arm to sit without a command; the loop starts now, so restart both watchdogs.
                for enabled in (left.robot if left is not None and left.needed else None, robot):
                    if enabled is not None:
                        enabled.rearm()
            inputs = simulation_inputs() if source is None else None
            started = deadline = time.monotonic()
            last_state = last_status = None
            count, write_ms, sleep_over_ms = 0, 0.0, 0.0
            feedback_every, latest_feedback = model.profile['servo']['feedback_every_n_steps'], None
            while True:
                poll_started = time.monotonic()
                if source is None:
                    try:
                        now, frame, headset = next(inputs)
                    except StopIteration:
                        break
                else:
                    if seconds is not None and time.monotonic()-started >= seconds:
                        break
                    try:
                        frame, headset = source.poll()
                    except Exception:
                        if session.mode == 'FOLLOW':
                            raise
                        frame = headset = None  # home does not depend on PICO tracking
                    now = time.monotonic()
                polled = time.monotonic()
                last_now = now
                feedback, snapshot, command_sent, fresh = None, None, False, False
                try:
                    if robot is not None:
                        # Joints are read every servo.feedback_every_n_steps cycles (1 = every cycle: the
                        # subscription is a local buffer); between reads the latest reading stands in.
                        # robot.send still refuses to move without a reading newer than feedback_timeout_s.
                        if latest_feedback is None or count % feedback_every == 0:
                            latest_feedback, fresh = robot.feedback(), True
                        feedback = latest_feedback
                    fed_back = time.monotonic()
                    q, snapshot = session.step(frame, headset, now, feedback,
                                               None if robot is None else robot.last_feedback)
                    controlled = time.monotonic()
                    if robot is not None:
                        robot.send(q, limit_dt=snapshot['diagnostics']['limit_dt_s'], step_started_at=now)
                        command_sent = True
                        snapshot['hardware_commands_sent'] = robot.commands_sent
                    if left is not None:
                        left.step(now)                # a fault here stops both arms (the except below, then the cleanup)
                        snapshot['left_arm'] = left.snapshot()
                    sent_at = time.monotonic()
                except Exception as error:
                    failed = dict(snapshot or session.controller.inner.snapshot())
                    failed.update(state='ERROR', reason=f'{type(error).__name__}: {error}')
                    if trace_settings['enabled']:
                        # The stop reason belongs in the trace too (it used to reach only the Grip log, which
                        # is not running when no Grip is held): the last row says why the run ended.
                        try:
                            output.record({'time_s': now, **failed})
                        except Exception:
                            pass
                    if logger is not None:
                        logger.record(now, frame, headset, failed, feedback, command_sent, failed['reason'])
                        logger.report(output.message)
                    raise
                snapshot['timing_ms'] = {
                    'poll': (polled-poll_started)*1000, 'feedback': (fed_back-polled)*1000,
                    'controller': (controlled-fed_back)*1000, 'send': (sent_at-controlled)*1000,
                    'prev_write': write_ms, 'prev_sleep_over': sleep_over_ms,
                }
                snapshot['feedback_q_deg'] = None if feedback is None else np.rad2deg(feedback).tolist()
                snapshot['feedback_fresh'] = fresh
                # PICO sample timing: a stamp that stops changing, or a growing age, is a stalled stream.
                snapshot['pico'] = None if frame is None else {
                    'stamp_ns': frame.stamp_ns, 'age_s': round(now-frame.received_at_s, 4),
                    'connected': frame.connected, 'tracking_valid': frame.tracking_valid}
                snapshot['controller'] = robot.last_sample if robot is not None and fresh else None
                if grippers is not None:
                    # Gripper buttons: right A / left X. A press only queues the command; the bus thread sends it.
                    left_frame = getattr(left, 'frame', None)
                    for arm, arm_frame in ((main_arm, frame), ('A', left_frame)):
                        action = grippers.button(arm, None if arm_frame is None else arm_frame.gripper_button)
                        if action and not grippers.live:
                            output.message(f'[预览] {GRIPPER_NAMES[arm]} → {ACTION_TEXT[action]}（没有连接夹爪，不发指令）')
                    for text in grippers.drain():
                        output.message(text)
                    snapshot['grippers'] = grippers.snapshot()
                if publisher is not None:
                    publisher.publish(count, snapshot, main_arm, time_s=now)   # never raises
                if logger is not None:
                    logger.record(now, frame, headset, snapshot, feedback, command_sent)
                    logger.report(output.message)
                if trace_settings['enabled'] and count % trace_settings['every_n_steps'] == 0:
                    output.record({'time_s': now, **snapshot})
                write_ms = (time.monotonic()-sent_at)*1000
                count += 1
                if snapshot.get('home_refused'):
                    output.message(snapshot['home_refused'])
                if snapshot['state'] != last_state:
                    output.message(f"{snapshot['state']}: {snapshot['reason']}")
                    last_state = snapshot['state']
                if source is not None and (last_status is None or now-last_status >= runtime['status_print_interval_s']):
                    if frame is not None:
                        output.message(f"[输入] Grip={frame.grip:.2f} Trigger={frame.trigger:.2f} "
                              f"{home_key}={int(frame.home_button)} {gripper_key}={int(frame.gripper_button)} 连接={frame.connected} 追踪={frame.tracking_valid} "
                              f"状态={snapshot['state']}：{snapshot['reason']}")
                    else:
                        output.message(f"[输入] 暂无 PICO 数据；状态={snapshot['state']}：{snapshot['reason']}")
                    left_row = snapshot.get('left_arm')
                    if left_row and left_row.get('mode') == 'teleop' and left_row.get('input'):
                        pico_row = left_row.get('pico') or {}
                        output.message(f"[左输入] Grip={left_row['input']['grip']:.2f} {left.home_key}={int(pico_row.get('home_button', False))} X={int(pico_row.get('gripper_button', False))} "
                                       f"连接={pico_row.get('connected')} 追踪={pico_row.get('tracking_valid')} "
                                       f"状态={left_row['state']}：{left_row['reason']}")
                    last_status = now
                if source is not None:
                    deadline = advance_deadline(deadline, period, time.monotonic())
                    wait = deadline-time.monotonic()
                    sleep_over_ms = 0.0
                    if wait > 0:
                        before = time.monotonic()
                        time.sleep(wait)
                        sleep_over_ms = max(0.0, (time.monotonic()-before-wait)*1000)
            output.message(f'完成 {count} 帧；轨迹：{out if trace_settings["enabled"] else "已在 YAML 中关闭"}')
    except KeyboardInterrupt:
        exit_reason = 'interrupted'
        if output is not None:
            output.message('收到停止指令。')
    except Exception as error:
        exit_reason = f'{type(error).__name__}: {error}'
        raise
    finally:
        try:
            if robot is not None:
                errors = []
                # The left arm first (hold, servo off): the teleoperated arm owns the connection and closes it last.
                for arm_robot in (None if left is None else left.robot, robot):
                    if arm_robot is None:
                        continue
                    try:
                        errors += close_shielded(arm_robot)
                    except KeyboardInterrupt:
                        # Raised only after every stop step was tried: a repeated Ctrl+C or SIGTERM.
                        errors.append('停止过程中再次收到停止指令（停止和断开步骤均已执行）')
                if left is not None:
                    cleanup_message(left.exit_text())
                cleanup_message(exit_text(robot))
                if errors:
                    cleanup_message(f'停止/清理返回错误：{errors}')
        finally:
            try:
                if grippers is not None:
                    # After the arms: they are already holding / servo off; a closed gripper keeps its grip.
                    try:
                        for line in grippers.close():
                            cleanup_message(line)
                    except Exception as error:
                        cleanup_message(f'夹爪关闭出错：{type(error).__name__}: {error}')
                if source is not None:
                    source.close()
                if publisher is not None:
                    publisher.close()
            finally:
                try:
                    if logger is not None:
                        stopped = time.monotonic() if source is not None else last_now or 0.0
                        logger.close(stopped, exit_reason, emit=cleanup_message)
                finally:
                    try:
                        if output is not None:
                            for error in output.close():
                                cleanup_message(f'[输出] {error}')
                            # The robot is already stopped and the trace closed; reading it cannot affect motion.
                            if trace_settings['enabled'] and out.exists():
                                print_report(out, emit=cleanup_message)
                    finally:
                        if profile_output is not None:
                            with profile_output:
                                profiler.disable()
                                profiler.create_stats()
                                marshal.dump(profiler.stats, profile_output)
                            cleanup_message(f'性能剖析：{out.with_suffix(".prof")}')


if __name__ == '__main__':
    main()
