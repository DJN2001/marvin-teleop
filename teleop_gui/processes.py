"""Run one script (scripts/*.sh) at a time and stream its output to the GUI.

Stop = SIGINT (what Ctrl+C does in a terminal: the teleop then holds, switches to servo off and disconnects),
then SIGTERM after a grace period, never SIGKILL from here: a killed teleop leaves the arms without the orderly stop.
"""
import os
import queue
import signal
import subprocess
import threading
import time

from data_collect.settings import ROOT


class ScriptRunner:
    def __init__(self, name, output):
        """output: callable(text) — called from a reader thread; the GUI puts it on its own queue."""
        self.name, self.output = name, output
        self.process = self.label = None
        self.started = None

    @property
    def running(self):
        return self.process is not None and self.process.poll() is None

    def start(self, label, command, nice=0):
        if self.running:
            raise RuntimeError(f'{self.label} 还在运行，先停止它')
        env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
        env['PYTHONUNBUFFERED'] = '1'
        if nice:
            command = ['nice', '-n', str(nice), *command]
        self.output(f'\n▶ {label}：{" ".join(command)}\n')
        self.process = subprocess.Popen(command, cwd=ROOT, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, bufsize=1, start_new_session=True)
        self.label, self.started = label, time.monotonic()
        threading.Thread(target=self._read, args=(self.process, label), daemon=True).start()

    def _read(self, process, label):
        for line in process.stdout:
            self.output(line)
        code = process.wait()
        self.output(f'■ {label} 结束（退出码 {code}，{time.monotonic()-self.started:.0f} s）\n')

    def stop(self, grace_s=15.0):
        """SIGINT now; SIGTERM if still running after grace_s (on a thread, so the GUI stays responsive)."""
        process = self.process
        if process is None or process.poll() is not None:
            return
        self.output(f'⏹ 停止 {self.label}（Ctrl+C）…\n')
        try:
            process.send_signal(signal.SIGINT)
        except ProcessLookupError:
            return

        def escalate():
            try:
                process.wait(timeout=grace_s)
            except subprocess.TimeoutExpired:
                self.output(f'{self.label} {grace_s:g} s 内没有退出，发 SIGTERM\n')
                process.terminate()
        threading.Thread(target=escalate, daemon=True).start()

    def wait(self, timeout):
        if self.process is None:
            return True
        try:
            self.process.wait(timeout=timeout)
            return True
        except subprocess.TimeoutExpired:
            return False


class OutputQueue:
    """Thread-safe sink of (text, level) the window drains on its timer."""

    def __init__(self):
        self.queue = queue.Queue()

    def __call__(self, text, level='script'):
        self.queue.put((text, level))

    def drain(self, limit=500):
        out = []
        for _ in range(limit):
            try:
                out.append(self.queue.get_nowait())
            except queue.Empty:
                break
        return out
