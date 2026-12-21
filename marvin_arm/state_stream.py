"""The teleop state on a local UDP port, for the data recorder (data_collect/) in another process.

drive.py sends one datagram per control cycle when started with --publish-state HOST:PORT (the GUI does this);
without the flag nothing is opened and the loop is unchanged. Sending never raises into the arm loop: a missing
listener, a full buffer or an encoding problem only bumps a counter.

One message (JSON, version 1):
  {"v": 1, "t": <time.monotonic() of the sender; CLOCK_MONOTONIC is shared by all processes on Linux>,
   "seq": <cycle number>, "mode": "hardware" | "pico-preview" | "simulation",
   "arms": {"B": {"state": ..., "cmd_deg": [7], "meas_deg": [7] | null},
            "A": {...} (when the left arm runs)},
   "grippers": {"A": {"closed": bool, "applied": "open"|"close"|null, "position_deg": float|null, "error": str|null},
                "B": {...}} | null}
cmd_deg is what this cycle commanded (after the rate limit), meas_deg the measured joints (null without a robot).
Optional fields: "time_s" (the sender's trace row time, same clock as the drive-*.jsonl trace), "trace" (that trace
file's name; together they tell the recorder which part of which trace an episode is, so it can be replayed) and
"phase" (playback only: approach / settle / play / finish; the recorder starts at settle and stops at finish).
"""
import json
import socket
import threading
import time

VERSION = 1


def parse_address(text):
    """'127.0.0.1:47300' -> ('127.0.0.1', 47300)."""
    host, _, port = str(text).rpartition(':')
    if not host or not port.isdigit() or not 0 < int(port) < 65536:
        raise ValueError(f'address must look like 127.0.0.1:47300, got {text!r}')
    return host, int(port)


def _rounded(values, digits=4):
    return None if values is None else [round(float(v), digits) for v in values]


def arm_entry(row):
    """The recorder's view of one arm from a drive snapshot row (right arm row or snapshot['left_arm'])."""
    if not row:
        return None
    return {'state': row.get('state'), 'cmd_deg': _rounded(row.get('q_deg')),
            'meas_deg': _rounded(row.get('feedback_q_deg'))}


def gripper_entries(grippers):
    if not grippers:
        return None
    return {arm: {'closed': bool(g.get('closed')), 'applied': g.get('applied'),
                  'position_deg': g.get('position_deg'), 'error': g.get('error')} for arm, g in grippers.items()}


class StatePublisher:
    def __init__(self, address, mode, clock=time.monotonic, trace=None):
        self.address, self.mode, self.clock = parse_address(address) if isinstance(address, str) else address, mode, clock
        self.trace = trace
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sent = self.failed = 0

    def publish(self, seq, snapshot, main_arm='B', time_s=None):
        """Send one cycle; never raises."""
        try:
            arms = {main_arm: arm_entry(snapshot)}
            left = arm_entry(snapshot.get('left_arm'))
            if left is not None:
                arms['A'] = left
            self.publish_arms(seq, arms, gripper_entries(snapshot.get('grippers')), time_s=time_s)
        except Exception:                               # noqa: BLE001  the arm loop must not stop for the recorder
            self.failed += 1

    def publish_arms(self, seq, arms, grippers, time_s=None, phase=None):
        """Send arms {'A'|'B': {'state', 'cmd_deg', 'meas_deg'}} as they are (playback uses this); never raises."""
        try:
            message = {'v': VERSION, 't': self.clock(), 'seq': seq, 'mode': self.mode, 'arms': arms, 'grippers': grippers}
            if time_s is not None:
                message['time_s'] = time_s
            if self.trace:
                message['trace'] = self.trace
            if phase:
                message['phase'] = phase
            self.sock.sendto(json.dumps(message, separators=(',', ':')).encode(), self.address)
            self.sent += 1
        except Exception:                               # noqa: BLE001
            self.failed += 1

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


class StateReceiver:
    """Background listener: keeps the newest message and when it arrived (time.monotonic())."""

    def __init__(self, address, clock=time.monotonic):
        host, port = parse_address(address) if isinstance(address, str) else address
        self.clock = clock
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # No SO_REUSEADDR: a second GUI must fail to bind instead of silently sharing the stream.
        self.sock.bind((host, port))
        self.sock.settimeout(0.2)
        self.lock = threading.Lock()
        self.latest = self.received_at = None
        self.count = self.bad = 0
        self._rate_window = []
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, name='state-receiver', daemon=True)
        self.thread.start()

    def _run(self):
        while not self.stop_event.is_set():
            try:
                data, _ = self.sock.recvfrom(65536)
            except socket.timeout:
                continue
            except OSError:
                if self.stop_event.is_set():
                    return
                continue
            now = self.clock()
            try:
                message = json.loads(data)
                if message.get('v') != VERSION:
                    raise ValueError('version')
            except Exception:                           # noqa: BLE001
                self.bad += 1
                continue
            with self.lock:
                self.latest, self.received_at = message, now
                self.count += 1
                self._rate_window.append(now)
                while self._rate_window and now-self._rate_window[0] > 1.0:
                    self._rate_window.pop(0)

    def get(self):
        """(message, age_s) of the newest message, or (None, None)."""
        with self.lock:
            if self.latest is None:
                return None, None
            return self.latest, self.clock()-self.received_at

    def rate_hz(self):
        with self.lock:
            now = self.clock()
            return sum(1 for t in self._rate_window if now-t <= 1.0)

    def close(self):
        self.stop_event.set()
        try:
            self.sock.close()
        except OSError:
            pass
        self.thread.join(timeout=1.0)
