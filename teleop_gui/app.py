"""天机 Marvin 双臂：遥操 + LeRobot ACT 数据采集，一个窗口（PySide6）。

    bash scripts/gui.sh            # 真机 / 真相机
    bash scripts/gui.sh --demo     # 假相机 + 假遥操状态，试界面和录制流程，不连任何设备

Layout: the three camera views on top; below, left to right, the workflow in the order it is used —
① 相机 → ② 遥操 → ③ 数据集与任务 → ④ 录制 — and the episode list and the log underneath.
The window never talks to the controller itself: arm actions run the existing scripts (one at a time, Stop = Ctrl+C);
the teleop is started with --publish-state so the recorder in this window receives its joints and gripper state.
Key: Space starts an episode and, while recording, stops it; a dialog then asks whether to save or discard it
(not while typing in a field).
"""
import argparse
import math
import os
import sys
import threading
import time

from PySide6.QtCore import QTimer, Qt
from PySide6.QtGui import QFont, QKeySequence, QShortcut, QTextCursor
from PySide6.QtWidgets import (QApplication, QComboBox, QFrame, QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox,
                               QPlainTextEdit, QScrollArea, QSpinBox, QSplitter, QVBoxLayout, QWidget)

from data_collect import settings as collect_settings
from marvin_arm.state_stream import StatePublisher, StateReceiver

from . import theme
from .camera_panel import CameraCard, PreviewRow
from .collect_panel import Collector, DatasetCard, EpisodeTable, RecordCard
from .processes import OutputQueue, ScriptRunner
from .teleop_panel import TeleopCard
from .widgets import Chip, button

LOG_COLOURS = {'bad': theme.DANGER}            # everything else in the normal text colour


class DemoStream:
    """--demo: a fake teleop publishing both arms and grippers at 100 Hz."""

    def __init__(self, address):
        self.publisher = StatePublisher(address, 'simulation')
        self.stop_event = threading.Event()
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        seq = 0
        while not self.stop_event.is_set():
            t = time.monotonic()
            q = [30*math.sin(0.5*t+i) for i in range(7)]
            closed = int(t/4) % 2 == 1
            g = {'closed': closed, 'applied': 'close' if closed else 'open', 'position_deg': None, 'error': None}
            self.publisher.publish(seq, {'state': 'FOLLOWING', 'q_deg': q, 'feedback_q_deg': q,
                                         'left_arm': {'state': 'FOLLOWING', 'q_deg': q, 'feedback_q_deg': q},
                                         'grippers': {'A': g, 'B': g}})
            seq += 1
            time.sleep(0.01)

    def close(self):
        self.stop_event.set()


class MainWindow(QMainWindow):
    def __init__(self, settings, demo=False):
        super().__init__()
        self.settings, self.demo = settings, demo
        self.address = settings['state_stream']['address']
        self.receiver = StateReceiver(self.address)
        self.demo_stream = DemoStream(self.address) if demo else None
        self.output = OutputQueue()
        self.arm_runner = ScriptRunner('arm', self.output)
        self.convert_runner = ScriptRunner('convert', self.output)
        self.convert_was_running = False
        self.setWindowTitle('天机 Marvin 双臂 · 遥操与数据采集' + ('（演示）' if demo else ''))
        self.resize(1560, 980)
        self.setMinimumSize(1180, 760)
        self._build()
        self._table_toggle_text()
        self.collect = Collector(self, settings, self.receiver, self.camera_card, self.dataset_card, self.record_card, self.table)
        self.camera_card.refresh()
        for key, handler in ((Qt.Key_Space, self.collect.toggle),):
            shortcut = QShortcut(QKeySequence(key), self)
            shortcut.setContext(Qt.WindowShortcut)
            shortcut.activated.connect(lambda h=handler: self._shortcut(h))
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(66)

    def _shortcut(self, handler):
        if isinstance(QApplication.focusWidget(), (QLineEdit, QComboBox, QSpinBox, QPlainTextEdit)):
            return
        handler()

    # ------------------------------------------------------------------ layout
    def _build(self):
        central = QWidget()
        central.setObjectName('central')
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(16, 12, 16, 12)
        root.setSpacing(10)

        header = QHBoxLayout()
        title = QLabel('天机 Marvin 双臂')
        title.setObjectName('title')
        sub = QLabel('遥操  →  LeRobot ACT 数据采集')
        sub.setObjectName('hint')
        header.addWidget(title)
        header.addWidget(sub)
        header.addStretch(1)
        self.episodes_count = 0
        self.table_toggle = button('', tip='显示 / 隐藏片段列表（只是藏起来，录制、保存、转换都照常）', slot=self.toggle_table)
        header.addWidget(self.table_toggle)
        self.convert_chip = Chip('', 'idle')
        self.convert_chip.hide()
        header.addWidget(self.convert_chip)
        root.addLayout(header)

        body = QHBoxLayout()
        body.setSpacing(14)
        root.addLayout(body, 1)

        # Main area: what is being recorded (cameras), the recording controls, then the episodes and the log.
        main = QVBoxLayout()
        main.setSpacing(12)
        self.previews = PreviewRow(self.settings)
        main.addWidget(self.previews, 0)
        self.record_card = RecordCard()
        main.addWidget(self.record_card, 0)
        self.table = EpisodeTable()
        table_card = QFrame()
        table_card.setObjectName('card')
        table_layout = QVBoxLayout(table_card)
        table_layout.setContentsMargins(0, 0, 0, 0)
        table_layout.addWidget(self.table)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(5000)
        log_card = QFrame()
        log_card.setObjectName('card')
        log_layout = QVBoxLayout(log_card)
        log_layout.setContentsMargins(0, 0, 0, 4)
        log_head = QLabel('运行日志')
        log_head.setObjectName('hint')
        log_head.setContentsMargins(12, 8, 12, 0)
        log_layout.addWidget(log_head)
        log_layout.addWidget(self.log_view)
        splitter = QSplitter(Qt.Horizontal)
        self.table_card = table_card
        splitter.addWidget(table_card)
        splitter.addWidget(log_card)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)
        splitter.setChildrenCollapsible(False)
        main.addWidget(splitter, 1)
        body.addLayout(main, 1)

        # Sidebar: the set-up steps in the order they are done.
        self.camera_card = CameraCard(self, self.settings, self.demo)
        self.teleop_card = TeleopCard(self, self.arm_runner, self.address, self.demo)
        self.dataset_card = DatasetCard(self.settings)
        side = QWidget()
        side.setObjectName('sidebar')
        side_layout = QVBoxLayout(side)
        side_layout.setContentsMargins(0, 0, 4, 0)
        side_layout.setSpacing(12)
        for card in (self.camera_card, self.teleop_card, self.dataset_card):
            side_layout.addWidget(card)
        side_layout.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidget(side)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setFixedWidth(470)
        body.addWidget(scroll, 0)

    # ------------------------------------------------------------------ callbacks from the panels
    def log(self, text, level='info'):
        self.output(text.rstrip('\n')+'\n', level)

    def busy_cursor(self, on):
        if on:
            QApplication.setOverrideCursor(Qt.WaitCursor)
            QApplication.processEvents()
        else:
            QApplication.restoreOverrideCursor()

    def cameras_changed(self):
        self.camera_card.refresh()

    def episodes_changed(self, count):
        self.episodes_count = count
        self._table_toggle_text()

    def toggle_table(self):
        self.table_card.setVisible(self.table_card.isHidden())
        self._table_toggle_text()

    def _table_toggle_text(self):
        shown = not self.table_card.isHidden()
        self.table_toggle.setText(f'片段列表 · {self.episodes_count} 段   ' + ('▾ 收起' if shown else '▸ 展开'))

    # ------------------------------------------------------------------ periodic
    def tick(self):
        self._drain_log()
        message, age = self.receiver.get()
        rate = self.receiver.rate_hz()
        recording = self.collect.tick()
        self.previews.refresh(self.camera_card.cameras, recording)
        self.teleop_card.refresh(message, age, rate)
        self.camera_card.refresh()
        running = self.convert_runner.running
        if running:
            self.convert_chip.set('后台删除中…' if self.convert_runner.label.startswith('删除') else '后台转换中…', 'busy')
            self.convert_chip.show()
        elif self.convert_was_running:
            self.convert_chip.hide()
            self.collect.on_convert_finished()
        self.convert_was_running = running

    def _drain_log(self):
        items = self.output.drain()
        if not items:
            return
        cursor = self.log_view.textCursor()
        cursor.movePosition(QTextCursor.End)
        stamp = time.strftime('%H:%M:%S')
        for text, level in items:
            for line in text.splitlines():
                bare = line.strip()
                if not bare or 'Svt[' in bare or bare.startswith('SVT [') or set(bare) <= set('-'):
                    continue                              # blank lines and the AV1 encoder's start-up chatter
                colour = LOG_COLOURS.get(level, theme.TEXT)
                if line[0] in '■▶⏹':
                    colour = theme.ACCENT
                line = line.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
                cursor.insertHtml(f'<span style="color:#9ca3af">{stamp}</span>&nbsp;&nbsp;'
                                  f'<span style="color:{colour}">{line}</span><br>')
        self.log_view.setTextCursor(cursor)
        self.log_view.verticalScrollBar().setValue(self.log_view.verticalScrollBar().maximum())

    # ------------------------------------------------------------------ closing
    def closeEvent(self, event):
        if self.arm_runner.running:
            answer = QMessageBox.question(self, '退出', f'{self.arm_runner.label} 还在运行。\n停止它（Ctrl+C，手臂原地保持后下伺服）并退出？')
            if answer != QMessageBox.StandardButton.Yes:
                event.ignore()
                return
            self.arm_runner.stop()
            began = time.monotonic()
            while self.arm_runner.running and time.monotonic()-began < 30:
                QApplication.processEvents()
                time.sleep(0.05)
        self.timer.stop()
        self.collect.shutdown()
        self.camera_card.shutdown()
        if self.demo_stream:
            self.demo_stream.close()
        self.receiver.close()
        event.accept()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--demo', action='store_true', help='fake cameras and fake teleop state; nothing is connected')
    parser.add_argument('--data-root', help='(demo/test) put raw/ and lerobot/ here instead of config dataset.root')
    args = parser.parse_args(argv)
    settings = collect_settings.load()
    if args.demo:
        settings['dataset']['name'] = settings['dataset']['name']+'_demo'
        settings['state_stream']['address'] = '127.0.0.1:47399'
    if args.data_root:
        settings['dataset']['root'] = args.data_root
    os.environ.pop('QT_QPA_PLATFORM_PLUGIN_PATH', None)         # cv2 sets these for its own Qt build
    os.environ.pop('QT_QPA_FONTDIR', None)
    app = QApplication(sys.argv[:1])
    app.setStyleSheet(theme.STYLE)
    font = QFont(theme.UI_FONT)
    font.setPointSize(10)
    app.setFont(font)
    try:
        window = MainWindow(settings, demo=args.demo)
    except OSError as error:
        sys.exit(f'打不开状态端口 {settings["state_stream"]["address"]}：{error}（另一个 GUI 已经在运行？）')
    window.showMaximized()
    sys.exit(app.exec())


if __name__ == '__main__':
    main()
