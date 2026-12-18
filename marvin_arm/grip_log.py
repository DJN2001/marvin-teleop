"""Grip-edge captures. Only reads telemetry; file I/O runs off the control thread."""
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Thread
from uuid import uuid4

import numpy as np

from .control import InputGate


class GripLogger:
    def __init__(self, directory, model, pico_config, mode, window_s=30.0, queue_items=4096):
        if not math.isfinite(window_s) or window_s <= 0:
            raise ValueError('Grip log window must be finite and positive')
        self.directory, self.model = Path(directory), model
        self.window_s, self.mode = float(window_s), mode
        self.gate = InputGate(model.config['stale_timeout_s'])
        self.grip_on, self.grip_off = model.config['grip_on'], model.config['grip_off']
        self.side = pico_config['side']
        self.armed, self.last_stamp = False, None
        self.started, self.path, self.rows = None, None, 0
        self.error, self.reported_error, self.closed = None, False, False
        # At 50 Hz this holds over two complete 30 s windows if storage stalls.
        if isinstance(queue_items, bool) or not isinstance(queue_items, int) or queue_items <= 0:
            raise ValueError('Grip log queue size must be a positive integer')
        self.queue, self.messages = Queue(maxsize=queue_items), Queue()
        self.metadata = {
            'schema': 'marvin_grip_log_v1', 'mode': mode, 'window_s': self.window_s,
            'profile': model.profile, 'pico_config': pico_config,
            'feedback_sample_phase': 'before_current_command',
            'reference_frame': 'headset_yaw_locked_at_each_grip',
            'feedback_flange_source': 'FK of measured joints using active model',
        }
        self.worker = Thread(target=self._write, name='grip-log-writer', daemon=True)
        self.worker.start()

    def _write(self):
        output = None
        try:
            while True:
                item = self.queue.get()
                if item is None:
                    break
                kind, value = item
                if kind == 'open':
                    path, header = value
                    path.parent.mkdir(parents=True, exist_ok=True)
                    output = path.open('x', buffering=1)
                    output.write(json.dumps(header, ensure_ascii=False, allow_nan=False)+'\n')
                else:
                    output.write(json.dumps(value, ensure_ascii=False, allow_nan=False)+'\n')
                    if kind == 'close':
                        output.close()
                        output = None
        except Exception as error:
            self.error = f'{type(error).__name__}: {error}'
        finally:
            if output is not None:
                output.close()

    @staticmethod
    def _clean(value):
        # Invalid input is useful evidence. JSON null represents NaN/Inf explicitly.
        if isinstance(value, (float, np.floating)):
            return float(value) if math.isfinite(value) else None
        if isinstance(value, (bool, np.bool_)):
            return bool(value)
        if isinstance(value, np.integer):
            return int(value)
        if isinstance(value, dict):
            return {k: GripLogger._clean(v) for k, v in value.items()}
        if isinstance(value, (list, tuple, np.ndarray)):
            return [GripLogger._clean(v) for v in value]
        return value

    def _enqueue(self, kind, value):
        if self.error:
            return False
        try:
            self.queue.put_nowait((kind, value))
            return True
        except Full:
            self.error = '日志写入队列已满，本次记录不完整；控制循环未等待磁盘'
            return False

    def _finish(self, now, complete, reason):
        if self.started is None:
            return
        self._enqueue('close', {
            'type': 'footer', 'complete': complete, 'reason': reason,
            'elapsed_s': max(0.0, now-self.started), 'frames': self.rows,
        })
        description = f'{self.window_s:g} 秒记录完成' if complete else '提前结束'
        self.messages.put(f'[Grip日志] {description}：{self.path}')
        self.started, self.path = None, None

    def record(self, now, frame, headset, snapshot, feedback=None, command_sent=False, error=None):
        if self.closed or self.error:
            return
        if self.started is not None and now-self.started >= self.window_s-1e-9:
            self._finish(now, True, 'window_elapsed')
        valid, _ = self.gate.check(frame, now)
        stamp = None if frame is None else frame.stamp_ns
        new = stamp != self.last_stamp
        self.last_stamp = stamp
        press = False
        if not valid:
            self.armed = False
        elif new:
            if frame.grip <= self.grip_off:
                self.armed = True
            elif frame.grip >= self.grip_on:
                press, self.armed = self.armed, False
        if press and self.started is None:
            utc = datetime.now(timezone.utc)
            self.path = self.directory/f'grip-{utc.strftime("%Y%m%dT%H%M%S.%fZ")}-{uuid4().hex[:8]}.jsonl'
            self.started, self.rows = now, 0
            header = self._clean({
                **self.metadata, 'type': 'header', 'trigger': f'{self.side}_grip_press',
                'started_utc': utc.isoformat(), 'start_time_s': now,
            })
            self._enqueue('open', (self.path, header))
            self.messages.put(f'[Grip日志] {"右" if self.side == "right" else "左"} Grip 按下，开始记录 {self.window_s:g} 秒：{self.path}')
        if self.started is None:
            return
        q_feedback = None if feedback is None else np.asarray(feedback, dtype=float)
        observed = None
        if q_feedback is not None and self.model.valid_feedback(q_feedback):
            observed = self.model.fk(q_feedback).position.tolist()
        row = {
            'type': 'frame', 't': now-self.started, 'time_s': now,
            'input': None if frame is None else vars(frame).copy(), 'headset_pose_xyzw': headset,
            'state': snapshot['state'], 'reason': snapshot['reason'], 'snapshot': snapshot,
            'command_sent': bool(command_sent),
            'q_feedback_deg': None if q_feedback is None else np.rad2deg(q_feedback).tolist(),
            'feedback_flange_m': observed, 'error': error,
        }
        if self._enqueue('row', self._clean(row)):
            self.rows += 1

    def report(self, emit=None):
        if emit is None:
            emit = lambda message: print(message, flush=True)
        while True:
            try:
                emit(self.messages.get_nowait())
            except Empty:
                break
        if self.error and not self.reported_error:
            emit(f'[Grip日志] 写入失败，日志可能不完整：{self.error}')
            self.reported_error = True

    def close(self, now, reason='program_exit', emit=None):
        if self.closed:
            return
        self._finish(now, False, reason)
        self.closed = True
        try:
            self.queue.put(None, timeout=2)
            self.worker.join(timeout=2)
            if self.worker.is_alive() and not self.error:
                self.error = '日志写入线程未能在退出等待时间内结束'
        except Full:
            self.error = self.error or '日志退出队列已满'
        self.report(emit)
