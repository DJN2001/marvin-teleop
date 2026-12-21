"""Small building blocks of the window: cards, status chips, check items, the camera view."""
import numpy as np
from PySide6.QtCore import QRectF, Qt
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QPushButton, QSizePolicy, QVBoxLayout, QWidget

from . import theme


def restyle(widget):
    widget.style().unpolish(widget)
    widget.style().polish(widget)


def button(text, kind=None, tip='', slot=None):
    b = QPushButton(text)
    if kind:
        b.setProperty('kind', kind)
    if tip:
        b.setToolTip(tip)
    if slot is not None:
        b.clicked.connect(slot)
    b.setFocusPolicy(Qt.NoFocus)           # Space / arrows stay with the recorder shortcuts
    b.setCursor(Qt.PointingHandCursor)
    return b


def hint(text):
    label = QLabel(text)
    label.setObjectName('hint')
    label.setWordWrap(True)
    return label


class Card(QFrame):
    """White rounded panel with an optional step number and a title; add widgets to .body (a QVBoxLayout)."""

    def __init__(self, title, step=None, parent=None):
        super().__init__(parent)
        self.setObjectName('card')
        outer = QVBoxLayout(self)
        outer.setContentsMargins(14, 10, 14, 12)
        outer.setSpacing(8)
        head = QHBoxLayout()
        head.setSpacing(8)
        if step is not None:
            badge = QLabel(str(step))
            badge.setObjectName('step')
            head.addWidget(badge)
        self.title = QLabel(title)
        self.title.setObjectName('cardTitle')
        head.addWidget(self.title)
        head.addStretch(1)
        self.head = head
        outer.addLayout(head)
        self.body = QVBoxLayout()
        self.body.setSpacing(8)
        outer.addLayout(self.body)


class Chip(QLabel):
    """A rounded status label: chip.set('实机 · 100 Hz', 'ok')."""

    def __init__(self, text='', state='idle'):
        super().__init__()
        self.setObjectName('chip')
        self._value = None
        self.set(text, state)

    def set(self, text, state='idle'):
        if self._value == (text, state):
            return
        self._value = (text, state)
        self.setText(text)
        self.setStyleSheet(theme.chip_style(state))


class CheckItem(QLabel):
    """One line of a checklist: ✓ green, ! amber, ✗ red, · grey."""
    MARKS = {'ok': ('✓', theme.ACCENT), 'warn': ('!', theme.TEXT), 'bad': ('✗', theme.DANGER), 'idle': ('·', theme.MUTED)}

    def __init__(self):
        super().__init__()
        self.setTextFormat(Qt.RichText)
        self._value = None

    def set(self, state, text):
        if self._value == (state, text):
            return
        self._value = (state, text)
        mark, colour = self.MARKS[state]
        self.setText(f'<span style="color:{colour}; font-weight:700">{mark}</span>&nbsp;&nbsp;{text}')


class CameraView(QWidget):
    """The newest frame of one camera, letterboxed, with its name, rate and latency drawn on top."""

    def __init__(self, title, parent=None):
        super().__init__(parent)
        self.title = title
        self.image = None
        self.info, self.info_state = '', 'idle'
        self.message = '相机未打开'
        self.recording = False
        self.setMinimumSize(280, 210)
        policy = QSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        policy.setHeightForWidth(True)
        self.setSizePolicy(policy)

    def hasHeightForWidth(self):
        return True

    def heightForWidth(self, width):
        return int(width*3/4)

    def set_frame(self, rgb):
        if rgb is None:
            self.image = None
        else:
            rgb = np.ascontiguousarray(rgb)
            h, w, _ = rgb.shape
            self.image = QImage(rgb.data, w, h, 3*w, QImage.Format_RGB888).copy()
        self.update()

    def set_info(self, text, state='idle', message=None):
        self.info, self.info_state = text, state
        if message is not None:
            self.message = message
        self.update()

    def set_recording(self, recording):
        if recording != self.recording:
            self.recording = recording
            self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setRenderHint(QPainter.SmoothPixmapTransform)
        rect = QRectF(self.rect()).adjusted(1, 1, -1, -1)
        path = QPainterPath()
        path.addRoundedRect(rect, 10, 10)
        p.setClipPath(path)
        p.fillRect(rect, QColor('#14181f'))
        if self.image is not None:
            iw, ih = self.image.width(), self.image.height()
            scale = min(rect.width()/iw, rect.height()/ih)
            w, h = iw*scale, ih*scale
            target = QRectF(rect.x()+(rect.width()-w)/2, rect.y()+(rect.height()-h)/2, w, h)
            p.drawImage(target, self.image)
        else:
            p.setPen(QColor('#8b93a1'))
            p.drawText(rect, Qt.AlignCenter, self.message)
        font = QFont(theme.UI_FONT)
        font.setPointSizeF(9.5)
        font.setBold(True)
        p.setFont(font)
        self._tag(p, rect.x()+10, rect.y()+10, self.title, QColor(0, 0, 0, 150), QColor('white'))
        if self.info:
            colour = QColor('#fca5a5') if self.info_state == 'bad' else QColor('#ffffff')       # on a dark tag
            width = p.fontMetrics().horizontalAdvance(self.info)+16
            self._tag(p, rect.right()-10-width, rect.bottom()-10-24, self.info, QColor(0, 0, 0, 150), colour)
        if self.recording:
            width = p.fontMetrics().horizontalAdvance('● REC')+16
            self._tag(p, rect.right()-10-width, rect.y()+10, '● REC', QColor(theme.DANGER), QColor('white'))
        p.setClipping(False)
        if self.recording:
            p.setBrush(Qt.NoBrush)                     # _tag() left a fill brush set
            p.setPen(QPen(QColor(theme.DANGER), 3))
            p.drawRoundedRect(rect.adjusted(1, 1, -1, -1), 10, 10)
        p.end()

    @staticmethod
    def _tag(p, x, y, text, background, foreground):
        width = p.fontMetrics().horizontalAdvance(text)+16
        box = QRectF(x, y, width, 24)
        p.setPen(Qt.NoPen)
        p.setBrush(background)
        p.drawRoundedRect(box, 6, 6)
        p.setPen(foreground)
        p.drawText(box, Qt.AlignCenter, text)
