# 【文件作用】PICO 手柄数据源（只读）。
# 从 xrobotoolkit_sdk 读取手柄位姿、Grip、Trigger 和头显位姿，整理成 ControllerFrame，不向任何设备发送指令。
"""Read-only PICO adapter. Produces ControllerFrame from the xrobotoolkit_sdk calls; sends nothing.

The SDK module is injected, so the offline tests use a fake. Only open_pico_source() imports the
real library and calls init(), which contacts the local XRoboToolkit PC service.
"""
import ctypes
import importlib
import os
from pathlib import Path
import time

import numpy as np

from offline_preview.control import ControllerFrame

from .frame_mapper import valid_pose

LIBRARY_CANDIDATES = ('XROBOTOOLKIT_SDK_LIBRARY', 'XR_RUNTIME_LIBRARY_PATH')
DEFAULT_LIBRARY = '/opt/apps/roboticsservice/SDK/x64/libPXREARobotSDK.so'
REQUIRED_CALLS = ('get_time_stamp_ns', 'get_headset_pose')
# Marvin layout (user 2026-12-18): the secondary button (B right, Y left) returns the arm to its start pose,
# the primary one (A right, X left) opens/closes that arm's gripper.
HOME_BUTTONS = {'right': 'B', 'left': 'Y'}
GRIPPER_BUTTONS = {'right': 'A', 'left': 'X'}


class PicoSource:
    def __init__(self, sdk, side='right', stale_timeout_s=0.15, clock=time.monotonic,
                 strict_home_button=False):
        if side not in ('left', 'right'):
            raise ValueError("side must be 'left' or 'right'")
        for name in (*REQUIRED_CALLS, f'get_{side}_controller_pose', f'get_{side}_grip', f'get_{side}_trigger'):
            if not callable(getattr(sdk, name, None)):
                raise RuntimeError(f'XR SDK has no {name}; cannot detect cached or stale input')
        self.sdk, self.side, self.stale_timeout_s, self.clock = sdk, side, stale_timeout_s, clock
        self.strict_home_button = strict_home_button
        if strict_home_button and not callable(getattr(sdk, f'get_{HOME_BUTTONS[side]}_button', None)):
            raise RuntimeError('XR SDK has no home-button reader')
        self.last_stamp = self.received_at = None

    def _button(self, letter, strict=False):
        """One PICO button. A missing call or a failed read counts as not pressed (unless strict)."""
        read = getattr(self.sdk, f'get_{letter}_button', None)
        try:
            value = read() if callable(read) else False
            if strict and not (
                    isinstance(value, (bool, np.bool_))
                    or isinstance(value, (int, np.integer)) and value in (0, 1)):
                raise RuntimeError(f'XR SDK returned an invalid {letter}-button value')
            return bool(value)
        except Exception:
            if strict:
                raise
            return False

    def _home_button(self):
        """B on the right controller, Y on the left."""
        return self._button(HOME_BUTTONS[self.side], self.strict_home_button)

    def _gripper_button(self):
        """A on the right controller, X on the left; never strict (a gripper button must not stop the arm)."""
        return self._button(GRIPPER_BUTTONS[self.side])

    def poll(self):
        """Return (ControllerFrame, headset_pose). A repeated or rolled-back stamp never counts as fresh."""
        stamp = int(self.sdk.get_time_stamp_ns())
        if stamp <= 0 or (self.last_stamp is not None and stamp < self.last_stamp):
            self.received_at = None
        elif self.last_stamp is not None and stamp > self.last_stamp:
            self.received_at = self.clock()   # the first reading is only a baseline, not proof of streaming
        self.last_stamp = stamp
        now = self.clock()
        pose = getattr(self.sdk, f'get_{self.side}_controller_pose')()
        parsed = valid_pose(pose)
        # An untracked controller is assumed to read as all zeros; this is not confirmed against the SDK.
        tracked = parsed is not None and bool(np.any(np.asarray(pose, dtype=float) != 0.0))
        position, quaternion = parsed if parsed is not None else ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])
        fresh = self.received_at is not None and now-self.received_at <= self.stale_timeout_s
        frame = ControllerFrame(
            stamp_ns=max(stamp, 1), received_at_s=self.received_at if self.received_at is not None else now,
            position=list(position), quaternion_xyzw=list(quaternion),
            grip=float(getattr(self.sdk, f'get_{self.side}_grip')()),
            trigger=float(getattr(self.sdk, f'get_{self.side}_trigger')()),
            tracking_valid=tracked, connected=bool(fresh), home_button=self._home_button(),
            gripper_button=self._gripper_button())
        return frame, list(self.sdk.get_headset_pose())


def open_second_source(first, side, stale_timeout_s=0.15, strict_home_button=False):
    """A source for the other controller on the SDK connection `first` already opened (one init, one stream).

    The SDK is initialised once by open_pico_source; this source reads the other controller from the same
    object, keeps its own stamp bookkeeping, and leaves closing the SDK to `first`.
    """
    if first.side == side:
        raise ValueError('The second source must read the other controller')
    source = PicoSource(first.sdk, side, stale_timeout_s, strict_home_button=strict_home_button)
    source.close = lambda: None
    return source


def open_pico_source(side='right', stale_timeout_s=0.15, strict_home_button=False):
    """Import the real SDK and connect to the local PC service. Reads only."""
    try:
        sdk = importlib.import_module('xrobotoolkit_sdk')
    except ImportError as error:
        for candidate in [os.environ.get(name) for name in LIBRARY_CANDIDATES]+[DEFAULT_LIBRARY]:
            if candidate and Path(candidate).is_file():
                try:
                    ctypes.CDLL(candidate, mode=ctypes.RTLD_GLOBAL)
                    sdk = importlib.import_module('xrobotoolkit_sdk')
                    break
                except (ImportError, OSError):
                    pass
        else:
            raise RuntimeError('XRoboToolkit SDK is unavailable; install it or use --source fake') from error
    source = PicoSource(sdk, side, stale_timeout_s, strict_home_button=strict_home_button)
    sdk.init()
    source.close = sdk.close
    return source
