"""A camera read on its own thread: the newest RGB frame, when it arrived (time.monotonic()) and a frame counter.

Drivers implement _open() / _grab() / _close(); _grab() blocks until the next frame and returns an RGB uint8
array (H, W, 3) or None on a timeout. The recorder and the GUI only call latest(), which never blocks.

Exposure: `controls` is {'auto': bool, 'exposure': int, 'gain': int} (any key may be missing). Empty = leave the camera
as it comes (auto exposure), which is what recorded data had until 2026-12-21. Drivers implement _control_info() (the
ranges and current values) and _apply_controls(); set_controls() may be called from the GUI thread while frames run.
"""
import threading
import time

import numpy as np


class CameraError(RuntimeError):
    pass


class Camera:
    kind = 'base'

    def __init__(self, name, width=640, height=480, fps=30, serial=None, clock=time.monotonic, controls=None):
        self.name, self.width, self.height, self.fps, self.serial = name, int(width), int(height), int(fps), serial
        self.controls = dict(controls or {})
        self.unsupported = set()                        # controls the device lists but refuses to write (e.g. D405 gain)
        self.clock = clock
        self.lock = threading.Lock()
        self.frame = self.stamp = None
        self.count = 0
        self.error = None
        self._stamps = []
        self.stop_event = threading.Event()
        self.thread = None

    # --- driver hooks ---
    def _open(self):
        raise NotImplementedError

    def _grab(self):
        raise NotImplementedError

    def _close(self):
        pass

    def _control_info(self):
        """{'auto': bool, 'exposure': (min, max, step, value), 'gain': (min, max, step, value)}; {} = no controls."""
        return {}

    def _apply_controls(self):
        """Write self.controls to the device (auto first, then manual values only when auto is off)."""

    # --- public ---
    def control_info(self):
        """What the exposure sliders need; {} when the camera is closed or has no such controls."""
        try:
            return self._control_info() if self.count else {}
        except Exception as error:                      # noqa: BLE001
            self.error = f'读曝光参数失败：{type(error).__name__}: {error}'
            return {}

    def set_controls(self, **values):
        """Change exposure settings on the running camera (keys: auto, exposure, gain). Raises CameraError."""
        old = dict(self.controls)
        self.controls.update({k: v for k, v in values.items() if v is not None})
        try:
            self._apply_controls()
        except Exception as error:                      # noqa: BLE001
            self.controls = old
            raise CameraError(f'{self.name}：设置曝光失败：{type(error).__name__}: {error}') from error

    def start(self, timeout_s=5.0):
        """Open the device and wait for the first frame; raises CameraError."""
        try:
            self._open()
            if self.controls:
                self._apply_controls()
        except CameraError:
            raise
        except Exception as error:                      # noqa: BLE001
            raise CameraError(f'{self.name}（{self.kind} {self.serial or ""}）打不开：{type(error).__name__}: {error}') from error
        self.thread = threading.Thread(target=self._run, name=f'camera-{self.name}', daemon=True)
        self.thread.start()
        deadline = time.monotonic()+timeout_s
        while time.monotonic() < deadline:
            if self.count or self.error:
                break
            time.sleep(0.02)
        if not self.count:
            self.stop()
            raise CameraError(f'{self.name}：{timeout_s:g} s 内没有收到图像' + (f'（{self.error}）' if self.error else ''))

    def _run(self):
        while not self.stop_event.is_set():
            try:
                image = self._grab()
            except Exception as error:                  # noqa: BLE001
                self.error = f'{type(error).__name__}: {error}'
                time.sleep(0.05)
                continue
            if image is None:
                continue
            if image.shape != (self.height, self.width, 3) or image.dtype != np.uint8:
                self.error = f'图像尺寸 {image.shape} {image.dtype}，要求 ({self.height}, {self.width}, 3) uint8'
                continue
            now = self.clock()
            with self.lock:
                self.frame, self.stamp = image, now
                self.count += 1
                self.error = None
                self._stamps.append(now)
                while self._stamps and now-self._stamps[0] > 1.0:
                    self._stamps.pop(0)

    def latest(self):
        """(frame RGB, arrival time, frame number) of the newest frame; frame is None before the first one."""
        with self.lock:
            return self.frame, self.stamp, self.count

    def rate_hz(self):
        with self.lock:
            now = self.clock()
            return sum(1 for t in self._stamps if now-t <= 1.0)

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
        try:
            self._close()
        except Exception:                               # noqa: BLE001
            pass

    def describe(self):
        return f'{self.name}: {self.kind} {self.serial or "?"} {self.width}x{self.height}@{self.fps}'
