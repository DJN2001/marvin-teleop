"""Summarize a Marvin drive trace: loop timing, states, and each Grip follow segment. Reads the file only.

  python -m marvin_arm.trace_report            # newest artifacts/marvin/drive-*.jsonl
  python -m marvin_arm.trace_report --trace FILE

marvin_arm.drive prints the same report after every run, once the robot has been stopped.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from .replay import latest_trace

SETTLE_S = 0.5      # actual joints are compared this long after a segment ends
STILL_DEG = 0.05    # actual joints that span less than this never moved
MOTION_KEPT = 0.9   # a lag candidate must keep this share of the command motion in its overlap


def percentiles(values):
    values = np.asarray(values, dtype=float)
    return f'p50 {np.percentile(values, 50):6.2f}  p95 {np.percentile(values, 95):6.2f}  max {values.max():6.2f} ms'


def lag_text(rows, command, actual, longest_s=10.0):
    """Constant command-to-actual delay that best explains the feedback, searched up to longest_s.

    A large residual at the best delay means the lag was not constant, e.g. a growing controller queue.
    Shifting the command later shortens the compared overlap; a candidate is only considered while
    the overlap still holds most of the command motion. Otherwise a run that stopped soon after the
    command left a joint that never moved compared only the still pose before the motion and showed
    a plausible lag with zero error (trace drive-20261026T070249).
    """
    moved = float(np.max(np.ptp(command, axis=0)))
    if moved < 1.0:
        return '指令几乎没动，未估计滞后'
    if float(np.max(np.ptp(actual, axis=0))) < STILL_DEG:
        return f'实际关节完全没动（指令最大移动 {moved:.1f}°）：控制器没有执行指令，或延迟比这次记录还长'
    period = float(np.median(np.diff([row['time_s'] for row in rows])))
    best = last = None
    for shift in range(min(len(rows)-1, int(longest_s/period))):
        # Overlaps only shrink as the shift grows, so the first one that loses the motion ends the search.
        if float(np.max(np.ptp(command[:len(command)-shift], axis=0))) < MOTION_KEPT*moved:
            break
        last = shift
        residual = float(np.mean(np.abs(actual[shift:]-command[:len(command)-shift])))
        if best is None or residual < best[1]:
            best = shift, residual
    if best is None:
        return '无法估计滞后'
    if best[0] == last and last > 0:
        return (f'整体滞后 ≥ {best[0]*period:.2f} s（已到可估计的上限，平均残差 {best[1]:.2f}°）：'
                '检查控制器排队，或运动太靠近记录末尾')
    return f'整体滞后约 {best[0]*period:.2f} s（该滞后下平均残差 {best[1]:.2f}°）'


GAP_S = 0.25       # a PICO pause at least this long is counted as a stall


def pico_text(rows):
    """New-sample rate, stalls and the longest pause of the PICO stream, from the per-row stamps."""
    stamped = [(row['time_s'], row['pico']['stamp_ns'], row['state']) for row in rows if row.get('pico')]
    if len(stamped) < 2:
        return None
    # Row indices where the stamp changed; a stall is the time between two such rows.
    changes = [index for index, (_, stamp, _) in enumerate(stamped) if index == 0 or stamp != stamped[index-1][1]]
    if len(changes) < 2:
        return None
    times = [stamped[index][0] for index in changes]
    gaps = np.diff(times)
    span = stamped[-1][0]-stamped[0][0]
    # The first gap is the start-up wait for the headset stream, not a stall in the middle of a run.
    inner = [(gap, stamped[changes[k+1]][2]) for k, gap in enumerate(gaps) if k > 0 or stamped[changes[0]][0] > stamped[0][0]]
    following = [gap for gap, state in inner if state == 'FOLLOWING']
    count = lambda values: sum(1 for gap in values if gap >= GAP_S)
    text = (f'  PICO 数据  新样本 {len(changes)/span if span > 0 else 0:.1f} Hz；'
            f'跟随期间停顿 ≥{GAP_S*1000:.0f} ms 共 {count(following)} 次，最长 {max(following, default=0)*1000:.0f} ms'
            f'（超过 stale_timeout 会锁定，需要松开 Grip 重新握持）')
    if gaps[0] >= GAP_S:
        text += f'；启动时等头显数据 {gaps[0]*1000:.0f} ms'
    return text


def controller_text(rows):
    """Host-to-controller command delay, controller-side missed frames, and the peak joint torque."""
    paired = [row for row in rows if row.get('controller')]
    if len(paired) < 20:
        return None
    torque = np.max(np.abs([row['controller']['sensor_torque_nm'] for row in paired]), axis=0)
    text = f'  关节扭矩峰值(N·m) {np.round(torque, 1).tolist()}'
    misses = [row['controller'].get('max_frame_miss_cnt') for row in paired if 'max_frame_miss_cnt' in row['controller']]
    if misses:
        text += (f'；控制器丢帧计数 {max(row["controller"].get("frame_miss_cnt", 0) for row in paired)}'
                 f'（运行中最大 {max(misses)}），实时周期丢失 {max(row["controller"].get("max_sys_cyc_miss_cnt", 0) for row in paired)}')
    received = [row for row in paired if row['controller'].get('received_cmd_deg')]
    if len(received) < 20:
        return text
    sent = np.array([row['q_deg'] for row in received])
    echoed = np.array([row['controller']['received_cmd_deg'] for row in received])
    if float(np.max(np.ptp(sent, axis=0))) < 1.0:
        return text
    period = float(np.median(np.diff([row['time_s'] for row in received])))
    best = min(range(0, min(len(received)-1, 50)),
               key=lambda shift: float(np.mean(np.abs(echoed[shift:]-sent[:len(sent)-shift]))))
    residual = float(np.mean(np.abs(echoed[best:]-sent[:len(sent)-best])))
    return f'  主机指令→控制器收到 约 {best*period*1000:.0f} ms（残差 {residual:.3f}°）；{text.strip()}'


def follow_segments(rows):
    """[first, last] row indices of each uninterrupted FOLLOWING run, i.e. one Grip hold."""
    segments = []
    for index, row in enumerate(rows):
        if row['state'] == 'FOLLOWING':
            if segments and segments[-1][1] == index-1:
                segments[-1][1] = index
            else:
                segments.append([index, index])
    return segments


def left_lines(rows):
    """Summary of the left arm (teleoperated by the left controller) from the 'left_arm' part of each row.

    The left rows are turned into right-arm-shaped rows so the same lag, PICO, controller and segment code reads them.
    """
    pseudo = []
    for row in rows:
        left = row.get('left_arm')
        if left and left.get('mode') == 'teleop' and left.get('q_deg') is not None:
            pseudo.append({'time_s': row['time_s'], 'state': left['state'], 'reason': left.get('reason') or '',
                           'q_deg': left['q_deg'], 'flange_m': left.get('flange_m'), 'feedback_q_deg': left.get('feedback_q_deg'),
                           'feedback_fresh': left.get('feedback_fresh', True), 'pico': left.get('pico'),
                           'controller': left.get('controller'), 'limits': left.get('limits'), 'ik': left.get('ik')})
    if not pseudo:
        return []
    lines = [f'左臂 A（左手柄遥操）：{len(pseudo)} 帧']
    timed = [row['left_arm']['timing_ms'] for row in rows if row.get('left_arm') and row['left_arm'].get('timing_ms')]
    if timed:
        lines.append(f"  左臂每步耗时 {percentiles([item['total'] for item in timed])}；"
                     f"其中逆解等控制计算 {percentiles([item['controller'] for item in timed])}")
    tracked = [row for row in pseudo if row.get('feedback_q_deg') is not None]
    if tracked:
        command = np.array([row['q_deg'] for row in tracked])
        actual = np.array([row['feedback_q_deg'] for row in tracked])
        lines.append(f'  指令−实际 最大关节差 {np.max(np.abs(command-actual)):.2f}°；{lag_text(tracked, command, actual)}')
    for text in (pico_text(pseudo), controller_text(pseudo)):
        if text:
            lines.append(text)
    lines.append('  状态（帧数）：')
    for (state, reason), count in Counter((row['state'], row['reason']) for row in pseudo).most_common(6):
        lines.append(f'  {count:8d}  {state:13s} {reason}')
    segments = follow_segments(pseudo)
    limits = Counter(name for first, last in segments for row in pseudo[first:last+1] for name in row.get('limits') or [])
    failed = sum(1 for row in pseudo if row['state'] == 'FOLLOWING' and row.get('ik') and not row['ik']['success'])
    seconds = sum(pseudo[last]['time_s']-pseudo[first]['time_s'] for first, last in segments)
    lines.append(f'  Grip 跟随段：{len(segments)} 段，共 {seconds:.1f} s；IK失败 {failed}；限速帧 {dict(limits)}')
    return lines


def report(path):
    rows = [json.loads(line) for line in Path(path).read_text(encoding='utf-8').splitlines() if line.strip()]
    lines = [f'轨迹 {path}：{len(rows)} 帧']
    if not rows:
        return lines
    timed = [row for row in rows if 'timing_ms' in row]
    # Joints are read only every few cycles; feedback timing counts the cycles that read them.
    read = [row for row in timed if row.get('feedback_fresh', True)]
    for key, chosen in (('feedback', read), ('controller', timed), ('send', timed)):
        if chosen:
            lines.append(f'  {key:10s} {percentiles([row["timing_ms"][key] for row in chosen])}')
    if len(rows) > 1:
        lines.append(f"  {'loop dt':10s} {percentiles(np.diff([row['time_s'] for row in rows])*1000)}")
    tracked = [row for row in rows if row.get('feedback_q_deg') is not None]
    if tracked:
        command = np.array([row['q_deg'] for row in tracked])
        actual = np.array([row['feedback_q_deg'] for row in tracked])
        lines.append(f'  指令−实际 最大关节差 {np.max(np.abs(command-actual)):.2f}°；{lag_text(tracked, command, actual)}')
    for text in (pico_text(rows), controller_text(rows)):
        if text:
            lines.append(text)
    lines.append('状态（帧数）：')
    for (state, reason), count in Counter((row['state'], row['reason']) for row in rows).most_common(10):
        lines.append(f'  {count:6d}  {state:13s} {reason}')
    segments = follow_segments(rows)
    lines.append(f'Grip 跟随段：{len(segments)} 段（手位移在头显参考系，法兰位移在机械臂基座系，单位 m）')
    for number, (first, last) in enumerate(segments, 1):
        part = rows[first:last+1]
        hand = [np.linalg.norm(np.subtract(row['hand_reference_position'], row['hand_anchor_position']))
                for row in part if row.get('hand_reference_position') and row.get('hand_anchor_position')]
        command = np.linalg.norm(np.subtract(part[-1]['flange_m'], part[0]['flange_m']))
        # By time, not by row count: the loop rate and trace.every_n_steps change the rows per second.
        after = next((row for row in rows[last:] if row['time_s'] >= part[-1]['time_s']+SETTLE_S
                      and row.get('feedback_fresh', True)), rows[-1])
        if part[0].get('feedback_q_deg') is None or after.get('feedback_q_deg') is None:
            actual = '无反馈'
        else:
            actual = str(np.round(np.subtract(after['feedback_q_deg'], part[0]['feedback_q_deg']), 1).tolist())
        limits = Counter(name for row in part for name in row.get('limits') or [])
        failed = sum(1 for row in part if row.get('ik') and not row['ik']['success'])
        lines.append(f"  #{number} {part[-1]['time_s']-part[0]['time_s']:5.2f} s  "
                     f"手 末{hand[-1] if hand else 0.0:.3f}/最大{max(hand, default=0.0):.3f}  "
                     f"指令法兰 {command:.3f}  实际关节变化(deg) {actual}  IK失败 {failed}  限速帧 {dict(limits)}")
    lines += left_lines(rows)
    return lines


def print_report(path, emit=print):
    """Report without ever raising: called from drive's cleanup after the robot has stopped."""
    try:
        for line in report(path):
            emit(line)
    except Exception as error:
        emit(f'[报告] 无法汇总 {path}：{type(error).__name__}: {error}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--trace', type=Path, help='drive trace; default is the newest artifacts/marvin/drive-*.jsonl')
    args = parser.parse_args()
    for line in report(args.trace or latest_trace()):
        print(line)


if __name__ == '__main__':
    main()
