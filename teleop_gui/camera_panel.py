"""Step ① cameras: bind each role to a serial number, open / close, and the live previews."""
import time

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QCheckBox, QComboBox, QGridLayout, QHBoxLayout, QLabel, QMessageBox, QSlider,
                               QToolButton, QVBoxLayout, QWidget)

from cameras import CameraError, list_devices, make_camera
from data_collect import settings as collect_settings

from . import theme
from .widgets import Card, CameraView, button

TYPE_NAMES = {'realsense': 'D405', 'orbbec': 'Gemini'}


def label_of(name, spec):
    return spec.get('label') or name


class CameraCard(Card):
    def __init__(self, window, settings, demo=False):
        super().__init__('相机', step=1)
        self.window, self.settings, self.demo = window, settings, demo
        self.cameras = {}
        self.devices = []
        self.last_auto_read = 0.0
        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(6)
        self.combos = {}
        for row, (name, spec) in enumerate(settings['cameras'].items()):
            grid.addWidget(QLabel(label_of(name, spec)), row, 0)
            combo = QComboBox()
            combo.setMinimumWidth(150)
            combo.currentIndexChanged.connect(self._binding_changed)
            self.combos[name] = combo
            grid.addWidget(combo, row, 1)
        grid.setColumnStretch(1, 1)
        self.body.addLayout(grid)
        buttons = QHBoxLayout()
        self.detect_button = button('识别相机', tip='枚举 USB 上的 D405 和 Gemini，按类型自动绑定', slot=self.detect)
        self.swap_button = button('左右腕交换', tip='两台 D405 谁左谁右是猜的：对着预览挡一下镜头确认，不对就交换', slot=self.swap)
        self.open_button = button('打开相机', 'primary', slot=self.toggle)
        for b in (self.detect_button, self.swap_button):
            buttons.addWidget(b)
        buttons.addStretch(1)
        buttons.addWidget(self.open_button)
        self.body.addLayout(buttons)
        self.exposure = ExposurePanel(self)
        self.body.addWidget(self.exposure)
        self.title.setToolTip(f"每台 {self._format()}，和 LeRobot 默认一样")
        self.title.setText(f"相机  <span style='color:{theme.MUTED}; font-size:9pt; font-weight:400'>{self._format()}</span>")
        self._fill(initial=True)

    def _format(self):
        spec = next(iter(self.settings['cameras'].values()))
        return f"{spec['width']}×{spec['height']} RGB · {spec['fps']} fps"

    # ---------------------------------------------------------------- binding
    def _fill(self, initial=False):
        """Put the detected serials of each type into the combos, keeping the current binding selected."""
        for name, spec in self.settings['cameras'].items():
            combo = self.combos[name]
            current = spec.get('serial')
            combo.blockSignals(True)
            combo.clear()
            combo.addItem('— 未绑定 —', None)
            serials = [d for d in self.devices if d['type'] == spec['type'] and d['serial']]
            for device in serials:
                combo.addItem(f"{device['serial']}  {TYPE_NAMES.get(device['type'], device['type'])}", device['serial'])
            if current and all(d['serial'] != current for d in serials):
                combo.addItem(f'{current}  {"（未检测）" if initial else "（没找到）"}', current)
            combo.setCurrentIndex(max(0, combo.findData(current)))
            combo.blockSignals(False)

    def _binding_changed(self):
        for name, combo in self.combos.items():
            self.settings['cameras'][name]['serial'] = combo.currentData()
        if not self.demo:
            collect_settings.save_serials({name: spec.get('serial') for name, spec in self.settings['cameras'].items()})

    def detect(self):
        if self.cameras:
            QMessageBox.information(self, '识别相机', '先关闭相机再识别（相机打开时枚举会冲突）。')
            return
        self.devices = [{'type': spec['type'], 'serial': f'DEMO-{name}', 'name': 'demo'}
                        for name, spec in self.settings['cameras'].items()] if self.demo else list_devices()
        if not self.devices:
            self.window.log('没有找到相机：检查 USB 线、udev 规则，以及 pyrealsense2 / pyorbbecsdk 是否装在 nero_vr 里', 'bad')
        for device in self.devices:
            self.window.log(f"找到相机：{device['name']}，序列号 {device['serial']}")
        # Bind each role whose serial is missing to a free serial of its type (the order of the two D405 is a guess).
        cams = self.settings['cameras']
        for kind in {spec['type'] for spec in cams.values()}:
            serials = [d['serial'] for d in self.devices if d['type'] == kind and d['serial']]
            roles = [n for n, s in cams.items() if s['type'] == kind]
            used = {cams[n].get('serial') for n in roles if cams[n].get('serial') in serials}
            free = [s for s in serials if s not in used]
            for name in roles:
                if cams[name].get('serial') not in serials and free:
                    cams[name]['serial'] = free.pop(0)
        self._fill()
        self._binding_changed()
        missing = [label_of(n, s) for n, s in cams.items() if not s.get('serial')]
        if missing:
            self.window.log('还没绑定：' + '、'.join(missing), 'warn')

    def swap(self):
        names = [n for n, s in self.settings['cameras'].items() if s['type'] == 'realsense']
        if len(names) != 2:
            return
        cams = self.settings['cameras']
        cams[names[0]]['serial'], cams[names[1]]['serial'] = cams[names[1]].get('serial'), cams[names[0]].get('serial')
        self._fill()
        self._binding_changed()
        self.window.log('已交换左右腕相机' + ('；重新打开相机后生效' if self.cameras else ''))

    # ---------------------------------------------------------------- open / close
    def toggle(self):
        self.close_cameras() if self.cameras else self.open_cameras()

    def open_cameras(self):
        unbound = [label_of(n, s) for n, s in self.settings['cameras'].items() if not s.get('serial') and not self.demo]
        if unbound:
            QMessageBox.information(self, '打开相机', '这些相机还没绑定序列号：' + '、'.join(unbound) + '\n先点「识别相机」。')
            return
        opened = {}
        self.window.busy_cursor(True)
        try:
            for name, spec in self.settings['cameras'].items():
                spec = dict(spec, type='fake') if self.demo else spec
                camera = make_camera(name, spec, spec.get('serial'))
                camera.start()
                opened[name] = camera
                self.window.log(f'已打开 {camera.describe()}')
        except CameraError as error:
            for camera in opened.values():
                camera.stop()
            self.window.log(str(error), 'bad')
            QMessageBox.critical(self, '打开相机失败', str(error))
            return
        finally:
            self.window.busy_cursor(False)
        self.cameras = opened
        self.exposure.opened()
        self.window.cameras_changed()

    def close_cameras(self):
        if self.window.collect.locked():
            QMessageBox.information(self, '关闭相机', '先保存或丢弃当前片段。')
            return
        for camera in self.cameras.values():
            camera.stop()
        self.cameras = {}
        self.exposure.opened()
        self.window.cameras_changed()

    def refresh(self):
        opened = bool(self.cameras)
        self.open_button.setText('关闭相机' if opened else '打开相机')
        self.open_button.setProperty('kind', 'plain' if opened else 'primary')
        self.open_button.style().unpolish(self.open_button)
        self.open_button.style().polish(self.open_button)
        busy = self.window.collect.locked()
        self.open_button.setEnabled(not (opened and busy))
        self.detect_button.setEnabled(not opened)
        for combo in self.combos.values():
            combo.setEnabled(not opened)
        self.exposure.setEnabled(opened and not busy)        # the exposure stays fixed inside one episode
        if opened and time.monotonic()-self.last_auto_read > 0.5:
            self.last_auto_read = time.monotonic()
            self.exposure.refresh_auto()

    def shutdown(self):
        for camera in self.cameras.values():
            camera.stop()
        self.cameras = {}


class ExposurePanel(QWidget):
    """Per camera: 自动 (auto exposure) or sliders for exposure and gain, applied live to the open camera.

    The ranges come from the camera itself (D405: exposure in 100 us; Gemini: its own units), so nothing is hard-coded.
    保存曝光 writes config/camera_controls.json; the next 打开相机 starts the cameras with those values. Without a saved
    value the camera is left on its own auto exposure (what the first recordings used). Fixed exposure keeps the picture
    the same from episode to episode, which is what the policy sees at training and at run time.
    """

    def __init__(self, card):
        super().__init__()
        self.card, self.rows = card, {}
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(4)
        head = QHBoxLayout()
        title = QLabel('曝光（相机打开后可调）')
        title.setObjectName('hint')
        head.addWidget(title)
        head.addStretch(1)
        self.save_button = button('保存曝光', tip='把现在的曝光写进 config/camera_controls.json，下次打开相机自动套用', slot=self.save)
        self.reset_button = button('恢复自动', tip='三台相机都改回自动曝光', slot=self.all_auto)
        head.addWidget(self.reset_button)
        head.addWidget(self.save_button)
        layout.addLayout(head)
        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(4)
        for row, (name, spec) in enumerate(card.settings['cameras'].items()):
            auto = QCheckBox('自动')
            exposure, exposure_value = self._slider(), QLabel('')
            gain, gain_value = self._slider(), QLabel('')
            for label in (exposure_value, gain_value):
                label.setMinimumWidth(56)             # five digits (D405 exposure goes to 165000)
                label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
                label.setObjectName('hint')
            grid.addWidget(QLabel(label_of(name, spec).split(' · ')[0]), row*2, 0)
            grid.addWidget(auto, row*2, 1)
            grid.addWidget(QLabel('曝光'), row*2, 2)
            grid.addLayout(self._with_steppers(exposure, 50), row*2, 3)
            grid.addWidget(exposure_value, row*2, 4)
            grid.addWidget(QLabel('增益'), row*2+1, 2)
            grid.addLayout(self._with_steppers(gain), row*2+1, 3)
            grid.addWidget(gain_value, row*2+1, 4)
            self.rows[name] = {'auto': auto, 'exposure': exposure, 'gain': gain, 'exposure_label': exposure_value,
                               'gain_label': gain_value}
            auto.toggled.connect(lambda _on, n=name: self._changed(n))
            exposure.valueChanged.connect(lambda _v, n=name: self._changed(n))
            gain.valueChanged.connect(lambda _v, n=name: self._changed(n))
        grid.setColumnStretch(3, 1)
        layout.addLayout(grid)
        self.loading = False
        self.setEnabled(False)

    @staticmethod
    def _slider():
        slider = QSlider(Qt.Horizontal)
        slider.setFocusPolicy(Qt.NoFocus)                # Space / arrows stay with the recorder shortcuts
        slider.setMinimumHeight(24)                      # room for the round handle, so rows do not overlap
        return slider

    @staticmethod
    def _with_steppers(slider, click_step=None):
        """[−] slider [+]: exposure moves 50 per click (D405: 5 ms), gain 1 % of its range (at least one step); holding repeats."""
        row = QHBoxLayout()
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(6)
        for text, sign in (('−', -1), ('+', 1)):
            b = QToolButton()
            b.setText(text)
            b.setFocusPolicy(Qt.NoFocus)
            b.setAutoRepeat(True)
            b.setAutoRepeatInterval(60)
            b.setFixedSize(26, 26)
            b.setStyleSheet('QToolButton { padding: 0; font-size: 12pt; font-weight: 700; }')
            b.clicked.connect(lambda _=False, sg=sign: slider.setValue(
                slider.value()+sg*(click_step or max(slider.singleStep(), (slider.maximum()-slider.minimum())//100))))
            b.setEnabled(False)
            slider.stepper = getattr(slider, 'stepper', []) + [b]
            if sign < 0:
                row.addWidget(b)
                row.addWidget(slider, 1)
            else:
                row.addWidget(b)
        return row

    def opened(self):
        """Cameras were opened or closed: read the ranges and current values from each camera."""
        self.loading = True
        try:
            for name, row in self.rows.items():
                camera = self.card.cameras.get(name)
                info = camera.control_info() if camera is not None else {}
                for key in ('exposure', 'gain'):
                    slider = row[key]
                    if key in info:
                        low, high, step, value = info[key]
                        slider.setRange(int(low), int(high))
                        slider.setSingleStep(max(1, int(step)))
                        slider.setPageStep(max(1, int((high-low)/20)))
                        slider.setValue(int(value))
                    row[key+'_label'].setText(str(slider.value()) if key in info else '')
                row['has_gain'] = 'gain' in info
                row['auto'].setChecked(bool(info.get('auto', True)))
                for key in ('auto', 'exposure', 'gain'):
                    row[key].setEnabled(bool(info))
                self._sync(name)
        finally:
            self.loading = False

    def _sync(self, name):
        row = self.rows[name]
        present = row['auto'].isEnabled()
        manual = not row['auto'].isChecked() and present
        for key in ('exposure', 'gain'):
            usable = manual and (key != 'gain' or row.get('has_gain', True))
            row[key].setEnabled(usable)
            for b in getattr(row[key], 'stepper', []):
                b.setEnabled(usable)
            shown = present and (key != 'gain' or row.get('has_gain', True))
            row[key+'_label'].setText(str(row[key].value()) if shown else '')
            row[key+'_label'].setStyleSheet('' if manual else f'color: {theme.MUTED};')    # grey = what auto picked

    def refresh_auto(self):
        """While a camera is on auto, show the exposure / gain it has picked (grey), about twice a second."""
        for name, row in self.rows.items():
            camera = self.card.cameras.get(name)
            if camera is None or row['auto'].isChecked() is False:
                continue
            info = camera.control_info()
            self.loading = True
            try:
                for key in ('exposure', 'gain'):
                    if key in info:
                        row[key].setValue(int(info[key][3]))
                        row[key+'_label'].setText(str(row[key].value()))
            finally:
                self.loading = False

    def _changed(self, name):
        self._sync(name)
        if self.loading:
            return
        camera, row = self.card.cameras.get(name), self.rows[name]
        if camera is None:
            return
        try:
            if row['auto'].isChecked():
                camera.set_controls(auto=True)
            else:
                camera.set_controls(auto=False, exposure=row['exposure'].value(),
                                    gain=row['gain'].value() if row.get('has_gain', True) else None)
        except CameraError as error:
            self.card.window.log(str(error), 'bad')

    def current(self):
        out = {}
        for name, row in self.rows.items():
            if not row['auto'].isEnabled():
                continue
            out[name] = ({'auto': True} if row['auto'].isChecked() else
                         {'auto': False, 'exposure': row['exposure'].value()})
            if not row['auto'].isChecked() and row.get('has_gain', True):
                out[name]['gain'] = row['gain'].value()
        return out

    def all_auto(self):
        for row in self.rows.values():
            if row['auto'].isEnabled():
                row['auto'].setChecked(True)

    def save(self):
        values = self.current()
        if not values:
            return
        for name, controls in values.items():
            self.card.settings['cameras'][name]['controls'] = dict(controls)
        if not self.card.demo:
            collect_settings.save_controls({n: s['controls'] for n, s in self.card.settings['cameras'].items() if s.get('controls')})
        self.card.window.log('已保存曝光：' + '；'.join(
            f"{label_of(n, self.card.settings['cameras'][n]).split(' · ')[0]} " + ('自动' if c['auto'] else f"曝光 {c['exposure']}" + (f" 增益 {c['gain']}" if 'gain' in c else ''))
            for n, c in values.items()))


class PreviewRow(QWidget):
    """The three camera views side by side."""

    def __init__(self, settings):
        super().__init__()
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)
        self.views = {}
        for name, spec in settings['cameras'].items():
            view = CameraView(label_of(name, spec))
            self.views[name] = view
            layout.addWidget(view, 1)

    def refresh(self, cameras, recording):
        now = time.monotonic()
        for name, view in self.views.items():
            camera = cameras.get(name)
            view.set_recording(recording and camera is not None)
            if camera is None:
                if view.image is not None or view.message != '相机未打开':
                    view.set_frame(None)
                    view.set_info('', message='相机未打开')
                continue
            frame, stamp, _ = camera.latest()
            if frame is None:
                view.set_info('等待图像…', 'warn')
                continue
            view.set_frame(frame)
            age = (now-stamp)*1000
            rate = camera.rate_hz()
            state = 'bad' if camera.error or age > 500 else 'warn' if rate < camera.fps*0.9 or age > 100 else 'ok'
            text = f'{rate} fps · {age:.0f} ms'
            if camera.error:
                text += f' · {camera.error[:40]}'
            view.set_info(text, state)
