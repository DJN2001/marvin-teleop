"""Bounded asynchronous trace/terminal output, with no waits in control steps."""
import json
from pathlib import Path
from queue import Empty, Full, Queue
import sys
from threading import Event, Thread


class RuntimeOutput:
    def __init__(self, path=None, queue_items=4096, terminal=None):
        # Reserve the file synchronously before devices are enabled. The worker
        # owns it thereafter; close/join is only called after robot.stop/close.
        self.trace = None if path is None else Path(path).open('x', encoding='utf-8')
        self.terminal = sys.stdout if terminal is None else terminal
        self.queue = Queue(maxsize=queue_items)
        self.stopping = Event()
        self.trace_error = self.terminal_error = None
        self.dropped_traces = self.dropped_messages = 0
        self.worker = Thread(target=self._write, name='marvin-runtime-output', daemon=True)
        try:
            self.worker.start()
        except BaseException:
            if self.trace is not None:
                self.trace.close()
            raise

    def _enqueue(self, kind, value):
        if self.stopping.is_set():
            return False
        try:
            self.queue.put_nowait((kind, value))
            return True
        except Full:
            if kind == 'trace':
                self.dropped_traces += 1
            else:
                self.dropped_messages += 1
            return False

    def record(self, row):
        """Transfer a completed snapshot; caller must not mutate it afterwards."""
        if self.trace is not None and self.trace_error is None:
            return self._enqueue('trace', row)
        return False

    def message(self, message):
        if self.terminal_error is None:
            return self._enqueue('message', str(message))
        return False

    def _write(self):
        try:
            while not self.stopping.is_set() or not self.queue.empty():
                try:
                    kind, value = self.queue.get(timeout=.05)
                except Empty:
                    continue
                try:
                    if kind == 'trace' and self.trace_error is None:
                        self.trace.write(json.dumps(value, ensure_ascii=False)+'\n')
                    elif kind == 'message' and self.terminal_error is None:
                        print(value, file=self.terminal, flush=True)
                except Exception as error:
                    if kind == 'trace':
                        self.trace_error = f'{type(error).__name__}: {error}'
                    else:
                        self.terminal_error = f'{type(error).__name__}: {error}'
        finally:
            if self.trace is not None:
                try:
                    self.trace.close()
                except Exception as error:
                    self.trace_error = f'{type(error).__name__}: {error}'

    def close(self):
        """Drain after motion has stopped; report incomplete output explicitly."""
        self.stopping.set()
        self.worker.join(timeout=2)
        errors = []
        if self.trace_error:
            errors.append(f'轨迹写入失败，记录可能不完整：{self.trace_error}')
        if self.terminal_error:
            errors.append(f'终端输出失败：{self.terminal_error}')
        if self.dropped_traces:
            errors.append(f'输出队列已满，轨迹缺少 {self.dropped_traces} 帧；控制循环未等待写盘')
        if self.dropped_messages:
            errors.append(f'输出队列已满，跳过 {self.dropped_messages} 条终端消息')
        if self.worker.is_alive():
            errors.append('输出线程未在退出等待时间内完成，记录可能不完整')
        return errors
