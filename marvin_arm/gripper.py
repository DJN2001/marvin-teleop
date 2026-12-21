"""LZ two-finger grippers (RS485, SDK in vendor/lzgripper) opened and closed from the PICO controllers while teleoperating.

Right controller A toggles the right arm B's gripper, left controller X the left arm A's (user 2026-12-18): the first press
closes (a current-limited grip, grip_current_a), the next one opens, and so on. Both grippers hang on one serial port,
left A at address 2 and right B at address 1 (config gripper.address; swapped 2026-12-19 to match the wiring).

The bus is slow next to the 100 Hz arm loop (a grip is three request/reply exchanges), so one background thread owns it;
the loop only hands over button readings and reads a snapshot. A gripper error is reported and never stops the arms.

Homing (open against the open stop, close against the closed stop = 0 deg, open again) is needed after every power-up and
the SDK keeps the zero only in memory, so every teleop start homes the grippers before any arm is enabled. At exit an open
gripper is released (free(), the vendor's advice); a closed one keeps gripping, so a held object does not drop.
"""
import queue
import sys
import threading
import time

from .sdk import ROOT

VENDOR = ROOT/'vendor/lzgripper'
NAMES = {'A': '左夹爪（左臂 A）', 'B': '右夹爪（右臂 B）'}
KEYS = {'A': 'X', 'B': 'A'}                      # the PICO button that toggles each arm's gripper
ACTION_TEXT = {'close': '闭合（夹持）', 'open': '张开'}


def load_lzgripper():
    if str(VENDOR) not in sys.path:
        sys.path.insert(0, str(VENDOR))
    import lzgripper
    return lzgripper


class PressEdge:
    """True once per press. A button already down at the first reading is not a press (it may be held from before)."""

    def __init__(self):
        self.down = None

    def press(self, value):
        if not isinstance(value, bool):
            return False                                  # no frame this cycle: keep the last state
        pressed = self.down is False and value
        self.down = value
        return pressed


class GripperBank:
    """The grippers of the teleoperated arms. Without connect()/start() it only tracks presses (preview, nothing is sent)."""

    def __init__(self, settings, arms, bus=None, make_gripper=None, clock=time.monotonic, poll_s=0.2):
        self.settings, self.arms, self.clock, self.poll_s = settings, tuple(arms), clock, poll_s
        self.bus, self.make_gripper, self.grippers = bus, make_gripper, {}
        self.closed = {arm: False for arm in self.arms}       # what the operator asked for last
        self.applied = {arm: None for arm in self.arms}       # the last command the gripper accepted
        self.sent = {arm: 0 for arm in self.arms}
        self.edges = {arm: PressEdge() for arm in self.arms}
        self.status = {arm: None for arm in self.arms}
        self.errors = {arm: None for arm in self.arms}
        self.commands, self.messages = queue.Queue(), queue.Queue()
        self.lock, self.stop_event, self.thread = threading.Lock(), threading.Event(), None
        self.live = False

    # --- start-up (main thread, before any arm is enabled) -----------------------------------------------------------
    def connect(self):
        """Open the port and read each gripper's status. Read-only: nothing moves. Raises RuntimeError on any problem."""
        lz = load_lzgripper()
        port = self.settings['port']
        if self.bus is None:
            try:
                self.bus = lz.Bus(port, self.settings['baudrate'])
            except ImportError as error:
                raise RuntimeError('缺少 pyserial，连不了夹爪：在遥操的 Python 环境里 pip install pyserial；'
                                   '或者这次不用夹爪：加 --no-gripper') from error
            except Exception as error:
                raise RuntimeError(f'打不开夹爪串口 {port}：{error}；检查 USB 转 RS485 是否插好、config/marvin_speed.yaml 的 gripper.port，'
                                   '串口是否被夹爪上位机占用；或者这次不用夹爪：加 --no-gripper') from error
        for arm in self.arms:
            address = self.settings['address'][arm]
            gripper = (self.make_gripper or self._gripper)(lz, arm, address)
            try:
                state = gripper.status()
            except lz.LZError as error:
                raise RuntimeError(f'{NAMES[arm]}（地址 {address}）无应答：{error}；检查地址、波特率和 A/B 接线') from error
            if state.fault:
                raise RuntimeError(f'{NAMES[arm]}（地址 {address}）报故障 0x{state.fault:X}（{state.fault_text}），'
                                   '先用夹爪上位机清除故障')
            self.grippers[arm] = gripper

    def values(self, arm):
        """The shared gripper settings with this arm's own overrides on top (the two grippers carry different fixtures)."""
        return {**self.settings, **(self.settings.get('per_arm', {}).get(arm) or {})}

    def _gripper(self, lz, arm, address):
        s = self.values(arm)
        gripper = lz.Gripper(self.bus, address, travel_deg=s['travel_deg'], speed_rpm=s['speed_rpm'],
                             move_current=s['move_current_a'], grip_current=s['grip_current_a'], acc_rpm_s=s['acc_rpm_s'])
        gripper.home_current, gripper.home_rpm = s['home_current_a'], s['home_rpm']
        return gripper

    def home(self, emit=print):
        """Home every gripper in turn (fingers open, close, open). Raises RuntimeError if one fails or its travel is short."""
        lz = load_lzgripper()
        for arm, gripper in self.grippers.items():
            emit(f'{NAMES[arm]}回零：先张开、再闭合到限位、再张开（手指之间不要有东西）…')
            try:
                gripper.home()
            except (lz.LZError, TimeoutError) as error:
                raise RuntimeError(f'{NAMES[arm]}回零失败：{error}（SDK 已释放该夹爪电机）') from error
            if gripper.home_ok is False:
                raise RuntimeError(f'{NAMES[arm]}回零检测到的行程只有 {gripper.measured_travel_deg:.0f}°（应 ≥ {abs(gripper.travel_deg):g}°），'
                                   '闭合途中可能被挡住，零点不准；清理手指之间后重新启动，或按这只夹爪的夹具改 config 的 gripper.per_arm')
            self.applied[arm] = 'open'
            emit(f'{NAMES[arm]}回零完成，张开；按{"右" if arm == "B" else "左"}手柄 {KEYS[arm]} 闭合/张开。')

    def start(self):
        self.live = True
        self.thread = threading.Thread(target=self._run, name='grippers', daemon=True)
        self.thread.start()

    # --- the arm loop (main thread) ------------------------------------------------------------------------------------
    def button(self, arm, value):
        """Feed one reading of the arm's gripper button. On a press: toggle, hand the command to the bus thread, return it."""
        if arm not in self.edges or not self.edges[arm].press(value):
            return None
        with self.lock:
            self.closed[arm] = not self.closed[arm]
            action = 'close' if self.closed[arm] else 'open'
        if self.live:
            self.commands.put((arm, action))
        return action

    def command(self, arm, action):
        """Close or open one gripper from a program (the replay), as a button press does. False for an arm not in this bank."""
        if arm not in self.closed or action not in ('close', 'open'):
            return False
        with self.lock:
            self.closed[arm] = action == 'close'
        if self.live:
            self.commands.put((arm, action))
        return True

    def drain(self):
        """Messages from the bus thread since the last call (commands carried out, errors)."""
        out = []
        while True:
            try:
                out.append(self.messages.get_nowait())
            except queue.Empty:
                return out

    def snapshot(self):
        with self.lock:
            return {arm: {'closed': self.closed[arm], 'applied': self.applied[arm], 'commands': self.sent[arm],
                          'error': self.errors[arm], **(self.status[arm] or {})} for arm in self.arms}

    # --- the bus thread -------------------------------------------------------------------------------------------------
    def _run(self):
        next_poll = self.clock()
        while not self.stop_event.is_set():
            try:
                arm, action = self.commands.get(timeout=0.02)
            except queue.Empty:
                arm = None
            if arm is not None:
                self._apply(arm, action)
            if self.clock() >= next_poll:
                for name in self.arms:
                    self._poll(name)
                next_poll = self.clock()+self.poll_s

    def _apply(self, arm, action):
        gripper = self.grippers[arm]
        try:
            if action == 'close':
                gripper.grip(wait=False)          # current-limited: stops on the object with grip_current_a
            else:
                gripper.open(wait=False)
        except Exception as error:                # noqa: BLE001  a gripper problem must not reach the arm loop
            self._error(arm, f'{ACTION_TEXT[action]}失败：{type(error).__name__}: {error}')
            return
        with self.lock:
            self.applied[arm], self.errors[arm] = action, None
            self.sent[arm] += 1
        self.messages.put(f'{NAMES[arm]}：{ACTION_TEXT[action]}')

    def _poll(self, arm):
        try:
            state = self.grippers[arm].status()
            reading = {'position_deg': round(self.grippers[arm].position(state.total_deg), 1),
                       'current_a': round(state.iq_A, 3), 'temp_c': state.temp_C, 'fault': state.fault}
        except Exception as error:                # noqa: BLE001
            self._error(arm, f'读状态失败：{type(error).__name__}: {error}')
            return
        with self.lock:
            self.status[arm] = reading
        if reading['fault']:
            self._error(arm, f'报故障 0x{reading["fault"]:X}')

    def _error(self, arm, text):
        with self.lock:
            repeated = self.errors[arm] == text
            self.errors[arm] = text
        if not repeated:                          # report each new problem once, not every poll
            self.messages.put(f'{NAMES[arm]}{text}（手臂继续运行）')

    # --- exit -----------------------------------------------------------------------------------------------------------
    def close(self):
        """Stop the bus thread; release open grippers, leave closed ones gripping; close the port. Returns report lines."""
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
        lines = []
        for arm, gripper in self.grippers.items():
            try:
                if self.applied[arm] == 'close':
                    lines.append(f'{NAMES[arm]}：仍在夹持，没有释放（免得夹着的东西掉下来）。'
                                 '要松开：用夹爪上位机，或下次启动遥操（回零第一步会先张开）。')
                else:
                    gripper.free()
                    lines.append(f'{NAMES[arm]}：张开，已释放电机；累计 {self.sent[arm]} 条开合指令。')
            except Exception as error:            # noqa: BLE001
                lines.append(f'{NAMES[arm]}：退出时出错 {type(error).__name__}: {error}')
        if self.bus is not None:
            try:
                self.bus.close()
            except Exception as error:            # noqa: BLE001
                lines.append(f'夹爪串口关闭出错：{error}')
        return lines
