"""回放采集: replay one recorded demonstration again and again, recording every replay as a new episode.

The object always sits in the same place, so one good teleop demonstration is enough: pick it in the episode list,
「回放采集」, choose how many times. For each repetition this runs marvin_arm.playback (the arms go to the demonstration's
first pose, repeat its joint path and its gripper presses, hold, servo off) with --publish-state, and the recorder
records it exactly as it records teleoperation:

  LAUNCH   the playback process starts (enable, gripper homing, ramp to the first pose). Recording starts when the
           stream says phase "settle" (the arms stand on the first pose).
  RUN      recording. Recording stops when the stream says phase "finish" (the last pose is reached).
  DECIDE   the usual 保存 / 丢弃 / 稍后决定 dialog; the process is closing the arms (hold, servo off) meanwhile.
  WAIT     the arms are servo off (brakes on). The operator puts the object back and presses Space (or 继续下一次);
           that starts the next repetition. 「结束回放采集」 ends the series.

A repetition counts when it is saved (a discarded one is simply done again). Anything that stops the process in the
middle (tracking error, the stop button, an error) discards that repetition and ends the series: a half path is not data.
Which part of which teleop trace an episode is comes from its episode.json "source" (written by the recorder from the
teleop state stream); episodes recorded before that existed, or recorded by a replay, cannot be replayed.
"""
import time

from PySide6.QtWidgets import QComboBox, QDialog, QDialogButtonBox, QFormLayout, QLabel, QMessageBox, QSpinBox, QVBoxLayout

from data_collect.recorder import read_episode
from data_collect.settings import ROOT

TRACE_DIR = ROOT/'artifacts/marvin'
IDLE, LAUNCH, RUN, DECIDE, WAIT = 'idle', 'launch', 'run', 'decide', 'wait'
MESSAGE_MAX_AGE_S = 0.5


def replay_source(episode_path):
    """(meta, trace path, (t0, t1)) of an episode's teleop trace rows; ValueError with the reason when it cannot be replayed."""
    meta = read_episode(episode_path)
    if not meta:
        raise ValueError('这一段没有保存完整，不能回放。')
    if meta.get('replay'):
        raise ValueError('这一段本身就是回放录出来的；请选最初遥操录的那段示范。')
    source = meta.get('source')
    if not source or not source.get('trace'):
        raise ValueError('这一段没有记录它对应的遥操轨迹（它是在回放功能加入之前录的，或者不是实机遥操）。\n'
                         '请在实机遥操下重新录一段示范，再选它回放。')
    trace = TRACE_DIR/source['trace']
    if not trace.exists():
        raise ValueError(f'找不到这一段对应的遥操轨迹 {trace}（artifacts/ 里的文件被删了？），不能回放。')
    t0, t1 = source['time_s']
    if not t1 > t0:
        raise ValueError('这一段对应的遥操轨迹时间范围是空的，不能回放。')
    return meta, trace, (float(t0), float(t1))


class ReplayDialog(QDialog):
    def __init__(self, parent, episode, duration_s, mode_text, has_gripper):
        super().__init__(parent)
        self.setWindowTitle('回放采集')
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel(f'示范：{episode}（{duration_s:.1f} s）\n'
                                f'手臂模式：{mode_text}（在 ② 遥操里选）\n'
                                f'夹爪：{"按示范里的开合回放" if has_gripper else "不连夹爪"}'))
        form = QFormLayout()
        self.count = QSpinBox()
        self.count.setRange(1, 500)
        self.count.setValue(10)
        form.addRow('回放次数', self.count)
        self.speed = QComboBox()
        for value, text in ((1.0, '1 倍（和示范一样快）'), (0.75, '0.75 倍'), (0.5, '0.5 倍')):
            self.speed.addItem(text, value)
        form.addRow('速度', self.speed)
        layout.addLayout(form)
        note = QLabel('每次回放：手臂先从现在的位置走到示范的起点，再重复示范的动作，结束后下伺服（抱闸）。\n'
                      '每次结束后会停下来，等你把物体放回原位、按空格再开始下一次。\n'
                      '回放的每一次都会录成数据集里的一段，结束时弹窗问保存还是丢弃。')
        note.setWordWrap(True)
        layout.addWidget(note)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        buttons.button(QDialogButtonBox.StandardButton.Ok).setText('下一步')
        buttons.button(QDialogButtonBox.StandardButton.Cancel).setText('取消')
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)


class ReplaySeries:
    def __init__(self, collector):
        self.c, self.window = collector, collector.window
        self.state = IDLE
        self.count = self.saved = 0
        self.episode = self.trace = self.window_s = self.speed = None
        self.launched_at = 0.0
        self.last_phase = None
        self.stop_requested = False
        self.repetition = 0

    @property
    def active(self):
        return self.state != IDLE

    @property
    def can_continue(self):
        return self.state == WAIT

    # ------------------------------------------------------------ starting a series
    def open_dialog(self):
        c, window = self.c, self.window
        paths = c.table.selected_paths()
        if len(paths) != 1:
            QMessageBox.information(window, '回放采集', '在片段列表里选中一段作为示范（只选一段）。')
            return
        if self.active or c.busy():
            QMessageBox.information(window, '回放采集', '正在录制或回放，先结束它。')
            return
        if window.arm_runner.running:
            QMessageBox.information(window, '回放采集', f'{window.arm_runner.label} 还在运行，先在 ② 里点「停止」。')
            return
        if not c.camera_card.cameras:
            QMessageBox.information(window, '回放采集', '先在 ① 打开相机。')
            return
        if not c.name_ok():
            QMessageBox.information(window, '回放采集', '数据集名只能用字母、数字、_ - .')
            return
        if window.demo:
            window.log('演示模式不运行回放（它会让手臂动）。', 'warn')
            return
        try:
            meta, trace, span = replay_source(paths[0])
        except ValueError as error:
            QMessageBox.information(window, '回放采集', str(error))
            return
        teleop = window.teleop_card
        dialog = ReplayDialog(window, paths[0].rsplit('/', 1)[-1], meta['summary'].get('duration_s', span[1]-span[0]),
                              teleop.mode_box.currentText(), teleop.use_gripper.isChecked())
        if dialog.exec() != QDialog.DialogCode.Accepted:
            return
        count, speed = dialog.count.value(), dialog.speed.currentData()
        box = QMessageBox(QMessageBox.Icon.Warning, '回放采集：手臂会动',
                          f'即将让两条手臂按示范动 {count} 次（{speed:g} 倍速，{teleop.mode_box.currentText()}）。\n\n'
                          '· 每次开始前，手臂从现在的位置走直线到示范起点，两条臂之间没有互撞保护；\n'
                          '· 回放会重复示范里的动作，它不知道现在工作区里有什么：物体放在示范时的位置，手和身体让开；\n'
                          '· 急停在手边。\n\n确定开始吗？',
                          QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, window)
        box.setDefaultButton(QMessageBox.StandardButton.No)
        if box.exec() != QMessageBox.StandardButton.Yes:
            return
        self.begin(paths[0].rsplit('/', 1)[-1], trace, span, count, speed)

    def begin(self, episode, trace, span, count, speed):
        self.episode, self.trace, self.window_s, self.count, self.speed = episode, trace, span, count, speed
        self.saved = self.repetition = 0
        self.stop_requested = False
        self.window.log(f'回放采集开始：示范 {episode}，{count} 次，{speed:g} 倍速', 'ok')
        self._launch()

    # ------------------------------------------------------------ one repetition
    def command(self):
        teleop = self.window.teleop_card
        t0, t1 = self.window_s
        command = ['bash', 'scripts/playback.sh', '--trace', str(self.trace), '--from-time', repr(t0), '--to-time', repr(t1),
                   '--arms', 'both', '--speed', str(self.speed), '--enable-motion', '--publish-state', self.window.address]
        if teleop.mode() != 'impedance':
            command += ['--servo-mode', teleop.mode()]
        if not teleop.use_gripper.isChecked():
            command.append('--no-gripper')
        return command

    def _launch(self):
        runner = self.window.arm_runner
        if runner.running:
            self.window.log(f'{runner.label} 还在运行，回放采集不能开始下一次。', 'bad')
            return self.end('上一个程序还没退出')
        self.repetition += 1
        self.c.last_outcome = None
        self.last_phase = None
        self.launched_at = time.monotonic()
        self.state = LAUNCH
        runner.start(f'回放 {self.episode}（第 {self.saved+1}/{self.count} 次）', self.command())

    def on_space(self):
        if self.state == WAIT:
            self._launch()

    def end_by_user(self):
        """「结束回放采集」: stop a running replay (the arms hold, servo off) or just leave the series."""
        runner = self.window.arm_runner
        if self.state in (LAUNCH, RUN) and runner.running:
            self.stop_requested = True
            runner.stop()
            return
        self.end('已结束')

    def end(self, reason):
        if self.state == IDLE:
            return
        self.state = IDLE
        self.window.log(f'回放采集结束：{reason}。保存了 {self.saved} 段（要 {self.count} 段）', 'ok' if self.saved >= self.count else 'warn')
        self.c.refresh_episodes()

    # ------------------------------------------------------------ polled by the window's timer
    def _phase(self):
        """The replay's phase from the newest fresh state message of THIS process, else None."""
        message, age = self.c.receiver.get()
        if message is None or age is None or age > MESSAGE_MAX_AGE_S or message.get('t', 0) < self.launched_at:
            return None
        return message.get('phase')

    def tick(self):
        if self.state == IDLE:
            return
        c, runner = self.c, self.window.arm_runner
        phase = self._phase()
        if phase:
            self.last_phase = phase
        recorder = c.recorder
        if self.state == LAUNCH:
            if phase in ('settle', 'play') and recorder is None:
                if c.begin_recording({'replay': {'of': self.episode, 'repetition': self.repetition,
                                                 'speed': self.speed}}):
                    self.state = RUN
                else:
                    runner.stop()
                    self.end('不能开始录制（见运行日志）')
            elif not runner.running:
                self.end('回放没有开始（连不上控制器、手臂状态不对、路径不安全…，原因见运行日志）')
        elif self.state == RUN:
            if recorder is None:
                self.end('录制丢了')
            elif not recorder.recording:                      # stopped by itself (disk full, stream lost): the dialog is up
                self.state = DECIDE
            elif self.last_phase == 'finish':
                c.stopped_reason = None
                c.stop()                                      # the end of the path: stop, then ask 保存 / 丢弃
                self.state = DECIDE
            elif not runner.running:
                recorder.stop()
                recorder.discard()
                c.recorder = None
                c.refresh_episodes()
                self.window.log('回放中途停止，这一次没有录完，已丢弃。', 'warn')
                self.end('回放中途停止' if not self.stop_requested else '你停止了回放')
        elif self.state == DECIDE:
            if c.recorder is None and c.dialog is None and not runner.running:
                if c.last_outcome == 'saved':
                    self.saved += 1
                if self.stop_requested:
                    self.end('你停止了回放')
                elif self.saved >= self.count:
                    self.end('全部完成')
                else:
                    self.state = WAIT
                    self.window.log(f'第 {self.saved}/{self.count} 次完成。请把物体放回原位，再按空格继续。', 'ok')

    def status(self):
        """(title, state, detail) for the record card while there is no episode in progress."""
        progress = f'{self.saved}/{self.count}'
        if self.state == LAUNCH:
            return (f'回放采集  第 {self.saved+1}/{self.count} 次', 'warn',
                    '正在连接控制器、夹爪回零、走到示范起点…手臂会动，急停在手边。')
        if self.state == WAIT:
            return (f'已完成 {progress} 次', 'ok', '手臂已抱闸。请把物体放回原位、手离开工作区，然后按空格（或点「继续下一次」）。')
        return (f'回放采集  已完成 {progress} 次', 'warn', '正在收尾（保持、下伺服）…')
