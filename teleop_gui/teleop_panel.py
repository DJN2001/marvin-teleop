"""Step ② teleop: start / stop the teleop, the controller connection, the brakes, and what the teleop sends right now.

One program talks to the controller at a time (UDP 4730), so every button except 抱闸 is disabled while a script runs;
a running brake release is ended by 抱闸 or 停止 (both shut the brakes again: Ctrl+C is what brake.py waits for).
"""
import json
import subprocess
import threading
import time

from PySide6.QtCore import QTimer, Qt
from PySide6.QtWidgets import QCheckBox, QComboBox, QGridLayout, QHBoxLayout, QLabel, QMenu, QMessageBox, QToolButton

from data_collect.settings import ROOT

from . import actions
from .widgets import Card, Chip, button, hint

ARMS = (('A', '左臂 A'), ('B', '右臂 B'))
MODES = {'hardware': '实机', 'pico-preview': 'PICO 离线预览', 'simulation': '模拟'}


def controller_ip():
    """robot_ip from config/marvin.json (nested somewhere); None when not found."""
    try:
        data = json.loads((ROOT/'config/marvin.json').read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None
    stack = [data]
    while stack:
        item = stack.pop()
        if isinstance(item, dict):
            if isinstance(item.get('robot_ip'), str):
                return item['robot_ip']
            stack += list(item.values())
        elif isinstance(item, list):
            stack += item
    return None


class TeleopCard(Card):
    def __init__(self, window, runner, address, demo=False):
        super().__init__('遥操', step=2)
        self.window, self.runner, self.address, self.demo = window, runner, address, demo
        self.running_action = None
        self.status = Chip('未运行', 'idle')
        self.head.addWidget(self.status)
        self.buttons, self.hold_buttons = [], []

        start = QHBoxLayout()
        start.setSpacing(8)
        self.start_button = button('开始遥操', 'primary', actions.find('开始遥操').tip, self.start)
        self.start_button.setMinimumHeight(40)
        self.stop_button = button('■  停止', 'stop', '和终端里 Ctrl+C 一样：遥操原地保持、下伺服后退出；松闸会话则重新抱闸。\n15 s 不退出再发 SIGTERM。', self.runner.stop)
        self.stop_button.setMinimumHeight(40)
        start.addWidget(self.start_button, 3)
        start.addWidget(self.stop_button, 2)
        self.body.addLayout(start)
        self.use_gripper = QCheckBox('连接夹爪')
        self.use_gripper.setChecked(True)
        self.use_gripper.setToolTip('开始遥操前先让两只夹爪回零（会动夹爪）；不勾选则不连夹爪，数据里夹爪记为张开 0')
        self.body.addWidget(self.use_gripper)

        # How the arms are enabled (遥操 and 回起始姿态 both use it). Switching = stop, pick the other, start again.
        mode_row = QHBoxLayout()
        mode_row.setSpacing(8)
        mode_row.addWidget(QLabel('模式'))
        self.mode_box = QComboBox()
        self.mode_box.addItem('阻抗模式（柔顺，默认）', 'impedance')
        self.mode_box.addItem('位置模式（刚性跟随）', 'position')
        self.mode_box.setFocusPolicy(Qt.NoFocus)
        self.mode_box.setToolTip('阻抗：手臂像弹簧一样跟随，碰到东西会让开。\n位置：控制器刚性地跟随指令，不会让开，也不会因为负载下垂。\n'
                                 '两种模式都从「下伺服（状态 0）」开始，换模式要先停止、等手臂下伺服，再重新开始。')
        self.mode_box.currentIndexChanged.connect(self._mode_changed)
        mode_row.addWidget(self.mode_box, 1)
        self.body.addLayout(mode_row)
        self.mode_note = hint('')
        self.body.addWidget(self.mode_note)
        self._mode_changed()

        # Connection to the controller: a ping (does not take the UDP port) and a read-only status read.
        self.ip = controller_ip()
        row = QHBoxLayout()
        row.setSpacing(8)
        row.addWidget(QLabel('控制器'))
        self.link = Chip('检测中…', 'idle')
        row.addWidget(self.link)
        row.addStretch(1)
        read = actions.group('connection')[0]
        self.read_button = button('读取状态', tip=read.tip, slot=lambda: self.run(read))
        row.addWidget(self.read_button)
        self.buttons.append(self.read_button)
        self.more = self._more_menu()
        row.addWidget(self.more)
        self.body.addLayout(row)
        self.reachable = None
        self.ping_lock = threading.Lock()
        self.ping_busy = False
        self.ping_timer = QTimer(self)
        self.ping_timer.timeout.connect(self._ping)
        self.ping_timer.start(3000)
        self._ping()

        # Brakes.
        brakes = QGridLayout()
        brakes.setHorizontalSpacing(8)
        brakes.setVerticalSpacing(6)
        brakes.addWidget(QLabel('松闸'), 0, 0)
        brakes.addWidget(QLabel('抱闸'), 1, 0)
        for column, (arm, _) in enumerate(ARMS, start=1):
            release = actions.find(f'松闸 {"左臂 A" if arm == "A" else "右臂 B"}')
            hold = actions.find(f'抱闸 {"左臂 A" if arm == "A" else "右臂 B"}')
            r = button(release.label[3:], 'warn', release.tip, lambda _=False, a=release: self.run(a))
            h = button(hold.label[3:], None, hold.tip, lambda _=False, a=hold: self.run(a))
            for b in (r, h):
                b.setMinimumHeight(34)
            brakes.addWidget(r, 0, column)
            brakes.addWidget(h, 1, column)
            self.buttons.append(r)
            self.hold_buttons.append(h)
        brakes.setColumnStretch(1, 1)
        brakes.setColumnStretch(2, 1)
        self.body.addLayout(brakes)
        note = hint('松闸会让手臂失去保持力：先扶住手臂，手放在急停上。')
        note.setToolTip('松闸前会再确认一次，并倒计时 5 s；松闸期间点「抱闸」或「停止」重新抱闸。\n'
                        '同一时间只运行一个程序（控制器只接受一个连接）。负载辨识请用终端。')
        self.body.addWidget(note)

        # What the teleop is sending right now (this is what gets recorded).
        live = QGridLayout()
        live.setHorizontalSpacing(10)
        live.setVerticalSpacing(4)
        self.arm_state, self.arm_joints, self.grip = {}, {}, {}
        for row_index, (arm, name) in enumerate(ARMS):
            live.addWidget(QLabel(name), row_index*2, 0)
            self.arm_state[arm] = Chip('—', 'idle')
            live.addWidget(self.arm_state[arm], row_index*2, 1, Qt.AlignLeft)
            self.grip[arm] = Chip('夹爪 —', 'idle')
            live.addWidget(self.grip[arm], row_index*2, 2, Qt.AlignLeft)
            joints = QLabel('J  —')
            joints.setObjectName('mono')
            self.arm_joints[arm] = joints
            live.addWidget(joints, row_index*2+1, 0, 1, 3)
        live.setColumnStretch(3, 1)
        title = QLabel('遥操状态')
        title.setObjectName('cardTitle')
        self.stream = Chip('无', 'idle')
        head = QHBoxLayout()
        head.addWidget(title)
        head.addWidget(self.stream)
        head.addStretch(1)
        self.body.addSpacing(4)
        self.body.addLayout(head)
        self.body.addLayout(live)

    def _more_menu(self):
        more = QToolButton()
        more.setText('更多  ▾')
        more.setPopupMode(QToolButton.InstantPopup)
        more.setFocusPolicy(Qt.NoFocus)
        menu = QMenu(more)
        tools = actions.group('tools')
        for action in tools:
            if action.moves and not any(t.moves for t in tools[:tools.index(action)]):
                menu.addSeparator()
            item = menu.addAction(('⚠ ' if action.moves else '')+action.label)
            item.triggered.connect(lambda _=False, a=action: self.run(a))
            item.setToolTip(action.tip)
        menu.setToolTipsVisible(True)
        more.setMenu(menu)
        return more

    # ---------------------------------------------------------------- connection
    def _ping(self):
        if not self.ip or self.ping_busy:
            return
        self.ping_busy = True

        def work():
            try:
                ok = subprocess.run(['ping', '-c', '1', '-W', '1', self.ip], stdout=subprocess.DEVNULL,
                                    stderr=subprocess.DEVNULL, timeout=3).returncode == 0
            except (OSError, subprocess.TimeoutExpired):
                ok = False
            with self.ping_lock:
                self.reachable, self.ping_busy = ok, False
        threading.Thread(target=work, daemon=True).start()

    # ---------------------------------------------------------------- actions
    def mode(self):
        return self.mode_box.currentData()

    def _mode_changed(self, _index=None):
        self.mode_note.setText('位置模式不会让开：碰到东西也照样推，急停必须在手边。' if self.mode() == 'position'
                               else '阻抗模式：碰到东西会让开，速度由跟踪误差保护限制。')

    def start(self):
        self.run(actions.find('开始遥操' if self.use_gripper.isChecked() else '开始遥操（不连夹爪）'))

    def run(self, action):
        releasing = self.running_action is not None and self.running_action.args[:1] == ('release',)
        if self.runner.running:
            if action.script == 'brake.sh' and action.args[:1] == ('hold',) and releasing:
                self.window.log(f'{self.runner.label} 结束：重新抱闸', 'info')
                self.runner.stop()
                return
            QMessageBox.information(self, '请先停止', f'{self.runner.label} 还在运行，先点「停止」。')
            return
        if self.demo and (action.moves or action.script == 'brake.sh'):
            self.window.log(f'演示模式不运行这个命令：{action.label}', 'warn')
            return
        if action.confirm:
            box = QMessageBox(QMessageBox.Warning, action.label, action.confirm, QMessageBox.Yes | QMessageBox.No, self)
            box.setDefaultButton(QMessageBox.No)
            if box.exec() != QMessageBox.Yes:
                return
        self.running_action = action
        self.runner.start(action.label, actions.command(action, self.address, self.mode()))

    # ---------------------------------------------------------------- periodic
    def refresh(self, message, age, rate):
        running = self.runner.running
        replaying = self.window.collect.series.active          # a replay series owns the arms, also between two replays
        releasing = running and self.running_action is not None and self.running_action.args[:1] == ('release',)
        for b in self.buttons + [self.start_button, self.more, self.use_gripper, self.mode_box]:
            b.setEnabled(not running and not replaying)
        for b in self.hold_buttons:
            b.setEnabled(not running or releasing)
        self.stop_button.setEnabled(running)
        if running:
            seconds = int(time.monotonic()-self.runner.started)
            self.status.set(f'运行中 · {self.runner.label} · {seconds//60:02d}:{seconds % 60:02d}', 'busy')
        else:
            self.status.set('未运行', 'idle')

        with self.ping_lock:
            reachable = self.reachable
        if self.ip is None:
            self.link.set('地址未知', 'idle')
        elif reachable is None:
            self.link.set(f'{self.ip} 检测中…', 'idle')
        else:
            self.link.set(f'{self.ip} · {"在线" if reachable else "不通"}', 'ok' if reachable else 'bad')
            self.link.setToolTip('ping 控制器（不占用 UDP 4730）。「不通」时检查网线和有线口：nmcli connection up NERO-Web')

        if message is None or age > 1.0:
            self.stream.set('无数据' if message is None else f'{age:.0f} s 没更新', 'idle' if message is None else 'bad')
            for arm, _ in ARMS:
                self.arm_state[arm].set('—', 'idle')
                self.grip[arm].set('夹爪 —', 'idle')
                self.arm_joints[arm].setText('J  —')
            return
        mode = MODES.get(message.get('mode'), message.get('mode'))
        self.stream.set(f'{mode} · {rate} Hz', 'ok' if message.get('mode') == 'hardware' else 'idle')
        arms = message.get('arms') or {}
        grippers = message.get('grippers') or {}
        for arm, _ in ARMS:
            entry = arms.get(arm)
            if not entry:
                self.arm_state[arm].set('无数据', 'bad')
                self.arm_joints[arm].setText('J  —')
            else:
                text = entry.get('state') or '?'
                self.arm_state[arm].set(text, 'ok' if text == 'FOLLOWING' else 'bad' if text == 'ERROR' else 'idle')
                values = entry.get('meas_deg') or entry.get('cmd_deg') or []
                self.arm_joints[arm].setText('J  ' + ' '.join(f'{v:6.1f}' for v in values) + ('' if entry.get('meas_deg') else '  (指令)'))
            g = grippers.get(arm)
            if not g:
                self.grip[arm].set('夹爪 未连接', 'idle')
            elif g.get('error'):
                self.grip[arm].set('夹爪 出错', 'bad')
                self.grip[arm].setToolTip(g['error'])
            else:
                self.grip[arm].set('夹爪 闭合' if g.get('closed') else '夹爪 张开', 'ok' if g.get('closed') else 'idle')
                self.grip[arm].setToolTip('')
