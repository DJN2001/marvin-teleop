"""Read Grip captures without opening a PICO or robot connection."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from .sdk import ROOT, load_profile


def series_stats(samples):
    """Rates use local sample intervals; ignore gaps/nonfinite or missing samples."""
    speeds, distance = [], 0.0
    previous = None
    for timestamp, value in samples:
        if value is None:
            previous = None
            continue
        vector = np.asarray(value, dtype=float)
        if vector.ndim != 1 or not np.all(np.isfinite(vector)):
            previous = None
            continue
        if previous is not None:
            t0, v0 = previous
            dt = timestamp-t0
            if 0 < dt <= 0.1+1e-6:
                step = float(np.linalg.norm(vector-v0))
                distance += step
                speeds.append(step/dt)
        previous = timestamp, vector
    return {'distance_m': distance, 'peak_m_s': max(speeds, default=0.0),
            'p95_m_s': float(np.percentile(speeds, 95)) if speeds else 0.0,
            'mean_m_s': float(np.mean(speeds)) if speeds else 0.0,
            'rate_samples': len(speeds)}


def read_capture(path):
    header, footer, rows, malformed = None, None, [], 0
    with Path(path).open() as source:
        for line in source:
            try:
                entry = json.loads(line)
            except json.JSONDecodeError:
                malformed += 1
                continue
            kind = entry.get('type')
            if kind == 'header':
                header = entry
            elif kind == 'footer':
                footer = entry
            elif kind == 'frame':
                rows.append(entry)
    if not header or header.get('schema') != 'marvin_grip_log_v1':
        raise ValueError('不是 Grip 日志；请选择记录目录中的 grip-*.jsonl')
    return header, footer, rows, malformed


def follow_interruptions(rows):
    """Group recorded faults/holds; ordinary released Grip is not an interruption.

    End times use the next sample only across gaps <= 100 ms. If a capture ends
    during a hold, its eventual duration is unknown and open_at_end is true.
    These are control states, not a claim that measured joints were stationary.
    """
    events, active, previous_t = [], None, None
    for row in rows:
        state, reason = row['state'], row['reason']
        ik = row['snapshot'].get('ik')
        if state in ('LATCHED', 'ERROR'):
            kind = state.lower()
        elif state == 'FOLLOWING' and ik and not ik.get('success'):
            kind = 'ik_hold'
        elif state == 'FOLLOWING' and ('重复数据' in reason or '等待新数据' in reason):
            kind = 'input_wait'
        else:
            kind = None
        timestamp = row['t']
        gap = previous_t is not None and not 0 <= timestamp-previous_t <= .1+1e-6
        # Old traces can overwrite a latched fault's reason with "duplicate data".
        # One uninterrupted LATCHED state is one event; retain its entry reason.
        if active is not None and (gap or kind != active['kind']):
            active['end_s'] = active['last_sample_s'] if gap else timestamp
            active['observed_duration_s'] = active['end_s']-active['start_s']
            active['open_at_end'] = bool(gap)
            active = None
        if kind is not None:
            if active is None:
                active = {'kind': kind, 'reason': reason, 'start_s': timestamp,
                          'last_sample_s': timestamp, 'end_s': timestamp, 'frames': 0,
                          'observed_duration_s': 0.0, 'open_at_end': True}
                events.append(active)
            active['frames'] += 1
            active['last_sample_s'] = active['end_s'] = timestamp
            active['observed_duration_s'] = timestamp-active['start_s']
        previous_t = timestamp
    return events


def summarize(path):
    header, footer, rows, malformed = read_capture(path)
    states = Counter(row['state'] for row in rows)
    reasons = Counter(row['reason'] for row in rows)
    limits = Counter(limit for row in rows for limit in row['snapshot'].get('limits', []))
    grips = [row['input']['grip'] for row in rows
             if row.get('input') and row['input'].get('grip') is not None]
    stamps = {row['input']['stamp_ns'] for row in rows if row.get('input')}
    valid = sum(bool(row['snapshot'].get('diagnostics', {}).get('input_valid')) for row in rows)
    following = [row for row in rows if row['state'] == 'FOLLOWING']
    rates = {}
    for scope, records in [('all', rows), ('following', following)]:
        rates[scope] = {
            'hand': series_stats((r['time_s'], (r.get('input') or {}).get('position')) for r in records),
            'target': series_stats((r['time_s'], r['snapshot'].get('target_m')) for r in records),
            'command': series_stats((r['time_s'], r['snapshot'].get('flange_m')) for r in records),
            'feedback': series_stats((r['time_s'], r.get('feedback_flange_m')) for r in records),
        }
    joint_errors = [np.max(np.abs(np.asarray(r['snapshot']['q_deg'])-np.asarray(r['q_feedback_deg'])))
                    for r in rows if r.get('q_feedback_deg') is not None]
    dt = [r['snapshot']['diagnostics']['step_interval_s'] for r in rows
          if r['snapshot'].get('diagnostics', {}).get('step_interval_s') is not None]
    ik_times = [r['snapshot']['ik']['ms'] for r in rows if r['snapshot'].get('ik')]
    config = header['profile']['teleop']
    interruptions = follow_interruptions(rows)
    result = {
        'path': str(Path(path).resolve()), 'mode': header['mode'],
        'started_utc': header['started_utc'], 'requested_window_s': header['window_s'],
        'complete': bool(footer and footer.get('complete') and not malformed
                         and footer.get('frames') == len(rows)),
        'footer': footer, 'malformed_lines': malformed, 'frames': len(rows),
        'recorded_span_s': rows[-1]['t']-rows[0]['t'] if len(rows) > 1 else 0.0,
        'valid_input_frames': valid, 'unique_input_stamps': len(stamps),
        'grip_min': min(grips, default=None), 'grip_max': max(grips, default=None),
        'states': dict(states), 'reasons': dict(reasons), 'limit_frames': dict(limits),
        'follow_interruptions': interruptions,
        'interruption_counts': dict(Counter(event['kind'] for event in interruptions)),
        'rates': rates, 'hardware_command_frames': sum(bool(r.get('command_sent')) for r in rows),
        'max_joint_tracking_error_deg': float(max(joint_errors)) if joint_errors else None,
        'max_loop_interval_ms': max(dt, default=0)*1000,
        'ik_p95_ms': float(np.percentile(ik_times, 95)) if ik_times else None,
        'translation_scale': config['translation_scale'], 'configured_limits': {
            key: config[key] for key in ('max_translation_speed_m_s', 'max_rotation_speed_rad_s',
                                         'max_joint_speed_rad_s', 'max_joint_acceleration_rad_s2') if key in config},
        'controller_to_robot': header['profile']['controller_to_robot'],
        'errors': [r['error'] for r in rows if r.get('error')],
    }
    return result


def format_summary(result):
    state = '完整' if result['complete'] else '未完成或仍在记录'
    lines = [f"日志：{result['path']}",
             f"模式：{result['mode']}；{state}；{result['frames']} 帧，覆盖 {result['recorded_span_s']:.2f} 秒",
             f"Grip：{result['grip_min']} ～ {result['grip_max']}；有效输入 {result['valid_input_frames']} 帧；时间戳 {result['unique_input_stamps']} 个",
             f"状态：{result['states']}",
             f"位移比例：{result['translation_scale']:g}；平移上限 {result['configured_limits']['max_translation_speed_m_s']*100:g} cm/s",
             f"跟随帧中的峰值速度（cm/s）："]
    labels = {'hand': '手柄', 'target': '映射目标', 'command': '关节指令对应法兰', 'feedback': '反馈关节对应法兰'}
    for key, label in labels.items():
        stats = result['rates']['following'][key]
        text = f"{stats['peak_m_s']*100:.2f}（P95 {stats['p95_m_s']*100:.2f}）" if stats['rate_samples'] else '无有效样本'
        lines.append(f'  {label}：{text}')
    lines.extend([f"限速/减速帧数：{result['limit_frames']}",
                  f"最长循环间隔：{result['max_loop_interval_ms']:.2f} ms；逆解 P95：{result['ik_p95_ms']} ms",
                  f"已发送实机指令帧数：{result['hardware_command_frames']}；最大关节跟踪差：{result['max_joint_tracking_error_deg']}°",
                  f"状态原因：{result['reasons']}"])
    lines.append(f"跟随中断/等待次数：{result['interruption_counts']}（不含松开 Grip 的正常保持）")
    for event in result['follow_interruptions'][:8]:
        suffix = '（后续未观测）' if event['open_at_end'] else ''
        lines.append(f"  记录开始后 {event['start_s']:.2f}～{event['end_s']:.2f} s："
                     f"{event['reason']}，观测 {event['observed_duration_s']:.2f} s{suffix}")
    if len(result['follow_interruptions']) > 8:
        lines.append('  其余时段可用 --json 查看完整 follow_interruptions。')
    if not result['states'].get('FOLLOWING'):
        lines.append('没有进入跟随状态：先检查 Grip、有效输入和状态原因。')
    if result['mode'] != 'hardware':
        lines.append('当前记录无实机反馈，指令速度属于模型计算值。')
    if result['errors']:
        lines.append(f"运行异常：{result['errors']}")
    if result['malformed_lines']:
        lines.append(f"有 {result['malformed_lines']} 行不完整，文件可能仍在写入或曾异常中断。")
    return '\n'.join(lines)


def default_log_directory():
    configured = (ROOT/load_profile()['grip_log']['directory']).resolve()
    pointer = ROOT/'artifacts/marvin/last-grip-directory.json'
    try:
        entry = json.loads(pointer.read_text(encoding='utf-8'))
        if entry['configured_directory'] == str(configured):
            return Path(entry['directory'])
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return configured


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', nargs='?', type=Path, help='defaults to the newest Grip capture')
    parser.add_argument('--json', action='store_true')
    parser.add_argument('--log-dir', type=Path, help='search this directory for the newest Grip capture')
    args = parser.parse_args()
    path = args.path
    if path is None:
        directory = args.log_dir or default_log_directory()
        files = list(directory.glob('grip-*.jsonl'))
        if not files:
            parser.exit(1, f'目录 {directory} 中还没有 Grip 日志。运行 scripts/run_marvin.sh，松开后按下 Grip 开始记录。\n')
        path = max(files, key=lambda p: p.stat().st_mtime_ns)
    try:
        result = summarize(path)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(1, f'无法读取日志：{error}\n')
    print(json.dumps(result, ensure_ascii=False, indent=2) if args.json else format_summary(result))


if __name__ == '__main__':
    main()
