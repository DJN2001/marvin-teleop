# 【文件作用】运动日志。手柄或机械臂开始运动时，记录之后 window_s 秒内的手柄位姿、
# 指令关节角、反馈关节角和领先量，每段一个 segment-NNN.jsonl 文件，用于事后分析跟随效果。
"""Motion-triggered log: when the controller or the arm starts to move, record the next window_s seconds.

One file per window (segment-001.jsonl, ...). After a window closes, a new one only starts once the
motion has stopped for idle_s: with idle_s > 0 a long continuous movement is one file (its first window_s
seconds); with idle_s = 0 it is recorded in back-to-back windows, so nothing is missed after the first 10 s.
Motion is judged by displacement over check_s (not per-sample speed), so duplicate PICO samples and
sensor jitter do not trigger it.
"""
import json
from pathlib import Path

import numpy as np


class MotionLogger:
    def __init__(self, directory, settings):
        self.directory = Path(directory)
        self.window_s, self.idle_s, self.check_s = settings['window_s'], settings['idle_s'], settings['check_s']
        self.hand_move_m, self.joint_move_rad = settings['hand_move_m'], np.deg2rad(settings['joint_move_deg'])
        self.file, self.started_at, self.count = None, None, 0
        self.armed, self.last_motion = True, None
        self.ref = None                       # (time, hand position, joint feedback) of the last displacement check

    def _moving(self, now, frame, q_feedback):
        hand = None if frame is None else np.asarray(frame.position, dtype=float)
        if self.ref is None:
            self.ref = (now, hand, q_feedback.copy())
            return None
        t0, hand0, q0 = self.ref
        if now-t0 < self.check_s:
            return None
        moved_q = np.max(np.abs(q_feedback-q0)) > self.joint_move_rad
        moved_hand = hand is not None and hand0 is not None and np.linalg.norm(hand-hand0) > self.hand_move_m
        self.ref = (now, hand, q_feedback.copy())
        if moved_q and moved_hand:
            return 'hand+arm'
        return 'arm' if moved_q else 'hand' if moved_hand else False

    def _open(self, now, cause):
        self.directory.mkdir(parents=True, exist_ok=True)
        self.count += 1
        path = self.directory/f'segment-{self.count:03d}.jsonl'
        self.file, self.started_at, self.armed = path.open('w', buffering=1), now, False
        self.file.write(json.dumps({'segment': self.count, 'trigger': cause, 'window_s': self.window_s,
                                    'start_time_s': now})+'\n')
        print(f'[运动日志] 开始记录 {path.name}（触发: {cause}，{self.window_s:g} s）', flush=True)

    def close(self):
        if self.file:
            self.file.close()
            self.file = None

    def record(self, now, frame, snapshot, q_feedback, command_sent):
        cause = self._moving(now, frame, q_feedback)
        if cause:
            self.last_motion = now
        if self.file is None:
            if not self.armed and self.last_motion is not None and now-self.last_motion >= self.idle_s:
                self.armed = True
            if not (self.armed and cause):
                return
            self._open(now, cause)
        q_command = np.asarray(snapshot['q_deg'], dtype=float)
        q_feedback_deg = np.rad2deg(q_feedback)
        self.file.write(json.dumps({
            't': round(now-self.started_at, 4), 'time_s': now, 'state': snapshot['state'], 'reason': snapshot['reason'],
            'command_sent': bool(command_sent), 'hardware_commands_sent': snapshot.get('hardware_commands_sent'),
            'hand_position': None if frame is None else list(frame.position),
            'hand_quaternion_xyzw': None if frame is None else list(frame.quaternion_xyzw),
            'grip': None if frame is None else frame.grip, 'trigger': None if frame is None else frame.trigger,
            'headset_yaw_deg': (snapshot.get('input') or {}).get('headset_yaw_deg'),
            'target_m': snapshot.get('target_m'), 'flange_m': snapshot.get('flange_m'),
            'q_command_deg': q_command.tolist(), 'q_feedback_deg': q_feedback_deg.tolist(),
            'lead_deg': (q_command-q_feedback_deg).tolist()})+'\n')
        if now-self.started_at >= self.window_s:
            self.close()
            print(f'[运动日志] 已记录 {self.window_s:g} s，结束 segment-{self.count:03d}', flush=True)
