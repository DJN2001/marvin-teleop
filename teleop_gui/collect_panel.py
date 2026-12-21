"""Steps ③ dataset and ④ recording, and the episode list.

Recording states (what the record card shows and which buttons work):
  未就绪 — a check fails (cameras, teleop state, both arms); the checklist says which.
  就绪   — Space starts the next episode.
  录制中 — frames at 30 fps until Space / 停止 (no time limit; dataset.episode_time_s can set one). Nothing is saved
           or thrown away while recording.
  已停止 — recording is paused (by the operator, or by itself: teleop state lost, disk full, time limit). A dialog
           asks 保存 / 丢弃 / 稍后决定; 稍后 leaves the episode here with the 保存 and 丢弃 buttons.
After a save the episode is converted to the LeRobot dataset in the background (if 自动转换 is on).
"""
from datetime import datetime
import re
import shutil
import subprocess

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (QAbstractItemView, QCheckBox, QComboBox, QFormLayout, QHBoxLayout, QHeaderView, QLabel,
                               QLineEdit, QMessageBox, QTableWidget, QTableWidgetItem,
                               QVBoxLayout, QWidget)

from data_collect import features
from data_collect import settings as collect_settings
from data_collect.recorder import EPISODE_FORMAT, EpisodeRecorder, episode_dirs, next_index, read_episode

from . import theme
from .replay import ReplaySeries
from .widgets import Card, CheckItem, button, hint

NAME_RE = re.compile(r'^[A-Za-z0-9_.-]+$')


class DatasetCard(Card):
    def __init__(self, settings):
        super().__init__('数据集与任务', step=3)
        d = settings['dataset']
        form = QFormLayout()
        form.setHorizontalSpacing(12)
        form.setVerticalSpacing(8)
        form.setLabelAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.name = QComboBox()
        self.name.setEditable(True)
        self.name.setToolTip('选已有的数据集继续追加，或输入新名字（字母、数字、_ - .）')
        self.task = QLineEdit(d['task'])
        self.task.setToolTip('任务描述，写进每一帧的 task。换任务时最好换一个数据集名')
        self.auto = QCheckBox('保存后自动转换')
        self.auto.setToolTip('每段保存后在后台转成 LeRobot 数据集（lerobot 环境，nice 10）')
        self.auto.setChecked(bool(d.get('auto_convert', True)))
        form.addRow('名称', self.name)
        form.addRow('任务', self.task)
        self.body.addLayout(form)
        row = QHBoxLayout()
        self.convert_button = button('立即转换', tip='把还没转换的片段写进 LeRobot 数据集')
        self.folder_button = button('打开目录')
        row.addWidget(self.auto)
        row.addStretch(1)
        row.addWidget(self.convert_button)
        row.addWidget(self.folder_button)
        self.body.addLayout(row)
        self.paths = self.folder_button               # the paths are shown as its tooltip

    def set_names(self, current, base):
        names = sorted(p.name for p in base.iterdir() if p.is_dir()) if base.is_dir() else []
        self.name.blockSignals(True)
        self.name.clear()
        self.name.addItems(names)
        self.name.setEditText(current)
        self.name.blockSignals(False)

    def lock(self, locked):
        for widget in (self.name, self.task):
            widget.setEnabled(not locked)


class RecordCard(Card):
    def __init__(self):
        super().__init__('录制', step=4)
        top = QHBoxLayout()
        top.setSpacing(24)
        left = QVBoxLayout()
        left.setSpacing(6)
        self.big = QLabel('未就绪')
        self.big.setObjectName('bigStatus')
        self.detail = QLabel('')
        self.detail.setObjectName('hint')
        self.detail.setWordWrap(True)
        left.addWidget(self.big)
        left.addWidget(self.detail)
        buttons = QHBoxLayout()
        buttons.setSpacing(8)
        self.start_button = button('●  开始录制    Space', 'record')
        self.save_button = button('✓  保存', 'save')
        self.discard_button = button('丢弃', 'plain')
        self.replay_end_button = button('结束回放采集', 'plain', '停止正在回放的手臂（保持、下伺服），或结束这一轮回放采集')
        self.replay_end_button.hide()
        buttons.addWidget(self.start_button)
        buttons.addWidget(self.save_button)
        buttons.addWidget(self.discard_button)
        buttons.addWidget(self.replay_end_button)
        buttons.addStretch(1)
        left.addSpacing(4)
        left.addLayout(buttons)
        top.addLayout(left, 3)
        checks = QVBoxLayout()
        checks.setSpacing(3)
        title = QLabel('录制前检查')
        title.setObjectName('hint')
        checks.addWidget(title)
        self.checks = {key: CheckItem() for key in ('cameras', 'stream', 'arms', 'grippers', 'name')}
        for item in self.checks.values():
            checks.addWidget(item)
        checks.addStretch(1)
        top.addLayout(checks, 2)
        self.body.addLayout(top)

    def set_status(self, title, state, detail=''):
        colour = {'ok': theme.ACCENT, 'bad': theme.DANGER, 'rec': theme.DANGER, 'warn': theme.TEXT}.get(state, theme.MUTED)
        if self.big.text() != title:
            self.big.setText(title)
        self.big.setStyleSheet(f'color: {colour};')
        self.detail.setText(detail)


class EpisodeTable(QWidget):
    COLUMNS = ('片段', '时间', '时长', '帧数', '任务', 'LeRobot', '提醒')

    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 8, 12, 10)
        bar = QHBoxLayout()
        self.summary = QLabel('')
        self.summary.setObjectName('hint')
        self.replay_button = button('回放采集…', tip='选中一段遥操示范，让手臂把它重复回放多次，每次回放录成一段新数据')
        bar_buttons = (self.replay_button,)
        self.delete_button = button('删除所选', tip='删除选中的片段。已写进 LeRobot 数据集的会重新生成数据集，被删的段永久消失。')
        bar.addWidget(self.summary, 1)
        for b in bar_buttons:
            bar.addWidget(b)
        bar.addWidget(self.delete_button)
        layout.addLayout(bar)
        self.table = QTableWidget(0, len(self.COLUMNS))
        self.table.setHorizontalHeaderLabels(self.COLUMNS)
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setAlternatingRowColors(True)
        self.table.setShowGrid(False)
        self.table.setWordWrap(False)
        self.table.verticalHeader().setDefaultSectionSize(30)
        header = self.table.horizontalHeader()
        header.setDefaultAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        header.setSectionResizeMode(QHeaderView.ResizeToContents)
        header.setSectionResizeMode(4, QHeaderView.Stretch)      # task and warnings share what is left
        header.setSectionResizeMode(6, QHeaderView.Stretch)
        self.table.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.table.setTextElideMode(Qt.ElideRight)
        layout.addWidget(self.table)

    def fill(self, rows):
        self.table.setRowCount(len(rows))
        for r, (path, values, colours) in enumerate(rows):
            for c, value in enumerate(values):
                item = QTableWidgetItem(str(value))
                if c == 0:
                    item.setData(Qt.UserRole, str(path))
                if colours.get(c):
                    item.setForeground(QColor(colours[c]))
                if c in (4, 6) and value:
                    item.setToolTip(str(value).replace('；', '\n'))
                self.table.setItem(r, c, item)
        if rows:
            self.table.scrollToBottom()

    def selected_paths(self):
        rows = {index.row() for index in self.table.selectionModel().selectedRows()}
        return [self.table.item(r, 0).data(Qt.UserRole) for r in sorted(rows)]


class Collector:
    """The recording logic behind cards ③ and ④ and the episode table."""

    def __init__(self, window, settings, receiver, camera_card, dataset_card, record_card, table):
        self.window, self.settings, self.receiver = window, settings, receiver
        self.camera_card, self.dataset, self.record, self.table = camera_card, dataset_card, record_card, table
        self.recorder = None
        self.auto_stop_reason = None
        self.stopped_reason = None
        self.dialog = None                        # the 保存/丢弃 question while it is open
        self.last_outcome = None                  # 'saved' / 'discarded': how the last episode ended (the replay series reads it)
        self.series = ReplaySeries(self)
        self.convert_again = False
        self.record.start_button.clicked.connect(self.toggle)
        self.record.save_button.clicked.connect(self.save)
        self.record.discard_button.clicked.connect(self.discard)
        self.dataset.convert_button.clicked.connect(self.convert)
        self.dataset.folder_button.clicked.connect(self.open_folder)
        self.dataset.name.currentTextChanged.connect(lambda _text: self.refresh_episodes())
        self.table.delete_button.clicked.connect(self.delete_selected)
        self.table.replay_button.clicked.connect(self.series.open_dialog)
        self.record.replay_end_button.clicked.connect(self.series.end_by_user)
        raw, _, _ = collect_settings.dataset_paths(settings)
        self.dataset.set_names(settings['dataset']['name'], raw.parent)
        self.refresh_episodes()

    # ---------------------------------------------------------------- helpers
    def name(self):
        return self.dataset.name.currentText().strip()

    def name_ok(self):
        return bool(NAME_RE.match(self.name()))

    def paths(self):
        return collect_settings.dataset_paths(self.settings, self.name() if self.name_ok() else None)

    def busy(self):
        return self.recorder is not None and (self.recorder.recording or self.recorder.path is not None)

    def locked(self):
        """An episode is in progress or a replay series is running: cameras, dataset name and the teleop buttons stay put."""
        return self.busy() or self.series.active

    def checks(self):
        """{key: (state, text)} for the checklist. Whether recording may start is decided by EpisodeRecorder.ready()."""
        cams = self.camera_card.cameras
        total = len(self.settings['cameras'])
        out = {}
        if not cams:
            out['cameras'] = ('bad', f'相机 0/{total}：在 ① 打开相机')
        else:
            stale = [n for n, c in cams.items() if c.latest()[0] is None or c.error]
            out['cameras'] = ('bad', f'相机没有图像：{"、".join(stale)}') if stale else ('ok', f'相机 {len(cams)}/{total} 有图像')
        message, age = self.receiver.get()
        if message is None:
            out['stream'] = ('bad', '收不到遥操状态：在 ② 启动遥操')
        elif age > 0.5:
            out['stream'] = ('bad', f'遥操状态 {age:.0f} s 没更新')
        elif message.get('mode') == 'hardware':
            out['stream'] = ('ok', f'遥操状态：实机 · {self.receiver.rate_hz()} Hz')
        else:
            out['stream'] = ('warn', '遥操不是实机（state 用指令值，只适合试流程）')
        if message is None or age > 0.5:
            out['arms'] = ('idle', '两臂关节数据')
            out['grippers'] = ('idle', '夹爪')
        else:
            try:
                _, _, flags = features.vectors(message)
                out['arms'] = ('ok', '两臂关节数据齐全')
                grippers = message.get('grippers') or {}
                errors = [g.get('error') for g in grippers.values() if g and g.get('error')]
                out['grippers'] = (('warn', f'夹爪出错：{errors[0]}') if errors else
                                   ('warn', '没连夹爪：夹爪记为张开 0') if flags['no_gripper'] else ('ok', '两只夹爪在线'))
            except features.MissingData as error:
                out['arms'] = ('bad', str(error))
                out['grippers'] = ('idle', '夹爪')
        out['name'] = (('ok', f'写入数据集 {self.name()}') if self.name_ok()
                       else ('bad', '数据集名只能用字母、数字、_ - .'))
        return out

    # ---------------------------------------------------------------- episode
    def toggle(self):
        """Space / the big button: start when ready, pause (and ask) while recording; in a replay series: continue."""
        if self.series.active:
            self.series.on_space()                # the replay ends its own recording; Space only starts the next repetition
        elif self.recorder is not None and self.recorder.recording:
            self.stop()
        else:
            self.start()

    def start(self):
        if self.busy() or self.series.active or not self.record.start_button.isEnabled():
            return
        self.begin_recording()

    def begin_recording(self, extra=None):
        """Start an episode now (the checks are EpisodeRecorder.start's own). extra: more episode.json fields. True when started."""
        self.recorder = EpisodeRecorder(self.settings, self.camera_card.cameras, self.receiver, self.paths()[0],
                                        on_auto_stop=self._auto_stopped)
        try:
            index = self.recorder.start(self.dataset.task.text())
        except RuntimeError as error:
            self.recorder = None
            self.window.log(f'不能开始录制：{error}', 'bad')
            return False
        self.recorder.extra = dict(extra or {})              # after start(): it resets the recorder
        self.stopped_reason = self.auto_stop_reason = None
        self.window.log(f'开始录制 {self.name()} / {EPISODE_FORMAT.format(index)}（任务：{self.recorder.task}）')
        return True

    def _auto_stopped(self, reason):              # recorder thread
        self.auto_stop_reason = reason

    def stop(self):
        """Pause the recording, then ask whether to keep it. Nothing is written or deleted before the answer."""
        recorder = self.recorder
        if recorder is None or not recorder.recording:
            return
        recorder.stop()
        self.window.log(f'已停止录制 {recorder.path.name}')
        self.ask()

    def ask(self):
        recorder = self.recorder
        if recorder is None or recorder.path is None or self.dialog is not None:
            return
        summary = recorder.summary()
        frames = summary.get('frames', 0)
        lines = [f"{recorder.path.name}：{frames} 帧，{summary.get('duration_s', 0):.1f} s"]
        if self.stopped_reason:
            lines.append(f'停止原因：{self.stopped_reason}')
        lines += [f'提醒：{w}' for w in recorder.warnings(summary)]
        box = QMessageBox(QMessageBox.Icon.Question, '保存这段录制？', '\n'.join(lines), parent=self.window)
        save = box.addButton('保存', QMessageBox.ButtonRole.AcceptRole)
        discard = box.addButton('丢弃', QMessageBox.ButtonRole.DestructiveRole)
        later = box.addButton('稍后决定', QMessageBox.ButtonRole.RejectRole)
        box.setDefaultButton(save)
        box.setEscapeButton(later)
        box.setWindowModality(Qt.WindowModality.WindowModal)

        def answered(_=None):
            clicked = box.clickedButton()
            self.dialog = None
            box.deleteLater()
            if clicked is save:
                self.save()
            elif clicked is discard:
                self.discard()
        box.finished.connect(answered)
        self.dialog = box
        box.open()

    def save(self):
        recorder = self.recorder
        if recorder is None or recorder.path is None or recorder.recording:
            return
        self.window.busy_cursor(True)
        try:
            path, summary, warnings = recorder.save()
        except RuntimeError as error:
            self.window.log(str(error), 'bad')
            self.recorder = None
            self.last_outcome = 'discarded'
            return
        finally:
            self.window.busy_cursor(False)
        self.recorder = None
        self.last_outcome = 'saved'
        self.window.log(f"已保存 {path.name}：{summary['frames']} 帧，{summary['duration_s']:.1f} s，"
                        f"帧间隔平均 {summary['mean_interval_ms']} ms、最大 {summary['max_interval_ms']} ms", 'ok')
        for warning in warnings:
            self.window.log(f'{path.name}：{warning}', 'warn')
        self.refresh_episodes()
        if self.dataset.auto.isChecked():
            self.convert()

    def discard(self):
        recorder = self.recorder
        if recorder is None or recorder.path is None or recorder.recording:
            return
        name = recorder.path.name
        recorder.discard()
        self.recorder = None
        self.last_outcome = 'discarded'
        self.window.log(f'已丢弃 {name}')
        self.refresh_episodes()

    # ---------------------------------------------------------------- list / conversion
    def refresh_episodes(self):
        raw, root, repo_id = self.paths()
        rows, converted, seconds = [], 0, 0.0
        for path in episode_dirs(raw):
            meta = read_episode(path)
            if meta is None:
                rows.append((path, (path.name, '', '', '', '', '未保存完', ''), {5: theme.DANGER}))
                continue
            s = meta.get('summary', {})
            done = meta.get('converted')
            converted += bool(done)
            seconds += s.get('duration_s') or 0
            try:
                when = datetime.fromisoformat(meta['created_utc']).astimezone().strftime('%m-%d %H:%M')
            except (KeyError, TypeError, ValueError):
                when = ''
            rows.append((path, (path.name, when, f"{s.get('duration_s', 0):.1f} s", s.get('frames', ''), meta.get('task', ''),
                                f"第 {done['episode_index']} 段" if done else '待转换', '；'.join(meta.get('warnings') or [])),
                         {5: theme.ACCENT if done else theme.MUTED}))
        self.table.fill(rows)
        self.table.summary.setText(f'{len(rows)} 段 · 已转换 {converted} 段 · 共 {seconds/60:.1f} 分钟' if rows
                                   else '这个数据集还没有片段')
        self.dataset.paths.setToolTip(f'原始片段  {raw}\nLeRobot  {root}\nrepo_id  {repo_id}')
        self.window.episodes_changed(len(rows))

    def convert(self):
        runner = self.window.convert_runner
        if runner.running:
            self.convert_again = True
            return
        if not self.name_ok():
            return
        raw = self.paths()[0]
        if not raw.is_dir():
            self.window.log(f'{self.name()} 还没有片段，不用转换')
            return
        self.convert_again = False
        runner.start(f'转换 {self.name()}', ['bash', 'scripts/convert_dataset.sh', '--name', self.name(),
                                            '--data-root', str(raw.parent.parent)], nice=10)

    def delete_selected(self):
        """Raw episodes not converted yet are just removed; converted ones are cut out of the LeRobot dataset
        (data_collect/delete.py: a new dataset is built and checked, then replaces the old one; nothing is kept)."""
        paths = self.table.selected_paths()
        if not paths:
            return
        if self.busy():
            QMessageBox.information(self.window, '删除', '正在录制，先保存或丢弃这一段再删除。')
            return
        runner = self.window.convert_runner
        if runner.running:
            QMessageBox.information(self.window, '删除', f'{runner.label} 还在后台运行，等它结束再删除。')
            return
        raw, root, _ = self.paths()
        loose, in_dataset = [], []
        for item in paths:
            meta = read_episode(item)
            done = meta.get('converted') if meta else None
            if done and done.get('dataset') == str(root):
                in_dataset.append((done['episode_index'], item))
            elif done:
                QMessageBox.information(self.window, '删除', f"{item.rsplit('/', 1)[-1]} 属于另一个数据集 {done.get('dataset')}，这里不删。")
            else:
                loose.append(item)
        if not loose and not in_dataset:
            return
        lines = []
        if loose:
            lines.append(f'{len(loose)} 段还没转换的原始片段：直接删除，不能恢复。')
        if in_dataset:
            numbers = '、'.join(str(i) for i, _ in sorted(in_dataset))
            lines.append(f'{len(in_dataset)} 段已写进数据集 {self.name()}（第 {numbers} 段）：重新生成一份不含它们的数据集并替换，'
                         '后面的段号会前移；视频要重新编码，需要几十秒到几分钟（后台进行，这段时间新录的片段会在它结束后再转换）。\n'
                         '删除是永久的，不留备份。')
        box = QMessageBox(QMessageBox.Icon.Warning, '删除所选片段', '\n\n'.join(lines), QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, self.window)
        box.setDefaultButton(QMessageBox.StandardButton.No)
        if box.exec() != QMessageBox.StandardButton.Yes:
            return
        for item in loose:
            shutil.rmtree(item, ignore_errors=True)
            self.window.log(f'已删除 {item}')
        self.refresh_episodes()
        if in_dataset:
            runner.start(f'删除 {self.name()} 的 {len(in_dataset)} 段',
                         ['bash', 'scripts/delete_episodes.sh', '--name', self.name(), '--data-root', str(raw.parent.parent),
                          '--episodes', *[str(i) for i, _ in sorted(in_dataset)]], nice=10)

    def open_folder(self):
        raw = self.paths()[0]
        target = raw.parent.parent if raw.parent.parent.exists() else collect_settings.ROOT
        subprocess.Popen(['xdg-open', str(target)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def on_convert_finished(self):
        self.refresh_episodes()
        if self.convert_again:
            self.convert()

    # ---------------------------------------------------------------- periodic
    def tick(self):
        """Update card ④; returns True while recording."""
        if self.recorder is not None and self.auto_stop_reason:
            reason, self.auto_stop_reason = self.auto_stop_reason, None
            self.stopped_reason = reason
            self.window.log(f'录制停止：{reason}', 'warn')
            self.ask()
        self.series.tick()
        recorder = self.recorder
        series = self.series
        checks = self.checks()
        for key, (state, text) in checks.items():
            self.record.checks[key].set(state, text)
        busy = self.busy()
        self.dataset.lock(self.locked())
        rec = self.record
        ready = False
        if recorder is not None and recorder.recording:
            frames = recorder.frames
            elapsed = frames/recorder.fps
            rec.set_status(f'●  录制中    {recorder.path.name}', 'rec',
                           f'{elapsed:.1f} s  ·  {frames} 帧  ·  待写图片 {recorder.pending_writes()}  ·  ' +
                           (f'回放第 {series.saved+1}/{series.count} 次，到终点自动停止' if series.active else '按空格停止'))
        elif busy:
            frames = recorder.frames
            rec.set_status(f'已停止    {recorder.path.name}', 'warn',
                           f'{frames/recorder.fps:.1f} s · {frames} 帧。{self.stopped_reason or ""}还没保存：选「保存」或「丢弃」')
        elif series.active:
            rec.set_status(*series.status())
        else:
            if not self.camera_card.cameras:
                problem = '先在 ① 打开相机'
            elif not self.name_ok():
                problem = checks['name'][1]
            else:
                problem = EpisodeRecorder(self.settings, self.camera_card.cameras, self.receiver, self.paths()[0]).ready()
            if problem:
                rec.set_status('未就绪', 'idle', problem)
            else:
                ready = True
                index = next_index(self.paths()[0])
                rec.set_status('就绪', 'ok', f'下一段：{self.name()} / {EPISODE_FORMAT.format(index)}  ·  按空格开始')
        recording = recorder is not None and recorder.recording
        if series.active:
            rec.start_button.setText('▶  继续下一次    Space')
            rec.start_button.setEnabled(series.can_continue)
        else:
            rec.start_button.setText('■  停止录制    Space' if recording else '●  开始录制    Space')
            rec.start_button.setEnabled(ready or recording)
        rec.replay_end_button.setVisible(series.active)
        rec.save_button.setEnabled(busy and not recording)
        rec.discard_button.setEnabled(busy and not recording)
        self.table.replay_button.setEnabled(not series.active and not busy and not self.window.arm_runner.running
                                            and len(self.table.selected_paths()) == 1)
        return recorder is not None and recorder.recording

    def shutdown(self):
        if self.series.active and self.recorder is not None and self.recorder.path is not None:
            self.recorder.stop()
            self.recorder.discard()              # half a replayed path is not data
            self.recorder = None
        if self.recorder is not None and self.recorder.path is not None:
            self.recorder.stop()
            try:
                path, _, _ = self.recorder.save()
                self.window.log(f'退出前保存了 {path.name}')
            except RuntimeError:
                pass
