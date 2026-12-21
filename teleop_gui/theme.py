"""Colours and the Qt stylesheet of the window (light theme, one accent colour, red only for what moves the arms)."""

ACCENT = '#2563eb'
DANGER = '#dc2626'           # only: recording, errors
OK = ACCENT                  # "fine" is shown in the accent colour, not green
WARN = '#4b5563'             # warnings are bold grey text, not amber
MUTED = '#6b7280'
TEXT = '#111827'

UI_FONT = 'Noto Sans CJK SC'
MONO_FONT = 'Noto Sans Mono CJK SC'

# Chip / status colours: (text, background)
STATES = {
    'ok': (ACCENT, '#e8effd'),
    'busy': (ACCENT, '#e8effd'),
    'warn': (TEXT, '#e5e7eb'),
    'bad': (DANGER, '#fdecec'),
    'rec': ('#ffffff', DANGER),
    'idle': (MUTED, '#eef0f3'),
}

STYLE = f"""
* {{ font-family: '{UI_FONT}'; font-size: 10pt; color: {TEXT}; }}
QMainWindow, QWidget#central, QScrollArea, QWidget#sidebar {{ background: #eef0f3; }}
QFrame#card {{ background: #ffffff; border: 1px solid #dde1e6; border-radius: 10px; }}
QLabel#cardTitle {{ font-size: 11pt; font-weight: 600; }}
QLabel#step {{ background: {ACCENT}; color: white; border-radius: 10px; font-size: 9pt; font-weight: 600;
              min-width: 20px; max-width: 20px; min-height: 20px; max-height: 20px; qproperty-alignment: AlignCenter; }}
QLabel#hint {{ color: {MUTED}; font-size: 9pt; }}
QLabel#title {{ font-size: 13pt; font-weight: 700; }}
QLabel#bigStatus {{ font-size: 13pt; font-weight: 600; }}
QLabel#mono {{ font-family: '{MONO_FONT}'; font-size: 9pt; }}
QLabel#chip {{ border-radius: 11px; padding: 3px 10px; font-size: 9pt; font-weight: 600; }}

QPushButton, QToolButton {{ background: #ffffff; border: 1px solid #cdd3db; border-radius: 6px; padding: 6px 12px; }}
QPushButton:hover, QToolButton:hover {{ background: #f3f6fa; border-color: #9aa5b4; }}
QPushButton:pressed, QToolButton:pressed {{ background: #e4e8ee; }}
QPushButton:disabled, QToolButton:disabled {{ color: #a3aab4; background: #f6f7f9; border-color: #e4e7eb; }}
QToolButton::menu-indicator {{ image: none; width: 0; }}

QPushButton[kind="primary"] {{ background: {ACCENT}; color: white; border: none; font-weight: 600; }}
QPushButton[kind="primary"]:hover {{ background: #1d4ed8; }}
QPushButton[kind="primary"]:disabled {{ background: #b9c9ef; color: #f3f6fd; }}
QPushButton[kind="danger"], QPushButton[kind="warn"] {{ background: #ffffff; color: {TEXT}; border: 1px solid #6b7280; font-weight: 600; }}
QPushButton[kind="danger"]:hover, QPushButton[kind="warn"]:hover {{ background: #f3f4f6; border-color: {TEXT}; }}
QPushButton[kind="danger"]:disabled, QPushButton[kind="warn"]:disabled {{ background: #f6f7f9; color: #a3aab4; border-color: #e4e7eb; }}
QPushButton[kind="record"] {{ background: {DANGER}; color: white; border: none; font-weight: 700; font-size: 11pt; padding: 8px 18px; }}
QPushButton[kind="record"]:hover {{ background: #b91c1c; }}
QPushButton[kind="record"]:disabled {{ background: #f0c4c4; color: #fbeeee; }}
QPushButton[kind="save"] {{ background: {ACCENT}; color: white; border: none; font-weight: 700; font-size: 11pt; padding: 8px 18px; }}
QPushButton[kind="save"]:hover {{ background: #1d4ed8; }}
QPushButton[kind="save"]:disabled {{ background: #b9c9ef; color: #f3f6fd; }}
QPushButton[kind="plain"] {{ font-size: 11pt; padding: 8px 18px; }}
QPushButton[kind="stop"] {{ background: {TEXT}; color: white; border: none; font-weight: 700; padding: 8px 12px; }}
QPushButton[kind="stop"]:hover {{ background: #374151; }}
QPushButton[kind="stop"]:disabled {{ background: #d4d7dc; color: #f4f5f7; }}

QLineEdit, QComboBox, QSpinBox {{ background: #ffffff; border: 1px solid #cdd3db; border-radius: 6px; padding: 4px 8px; min-height: 22px; }}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus {{ border-color: {ACCENT}; }}
QComboBox QAbstractItemView {{ background: white; selection-background-color: #dbe6fd; selection-color: {TEXT}; }}
QCheckBox {{ spacing: 8px; }}
QSlider::groove:horizontal {{ height: 4px; background: #d5dae1; border-radius: 2px; }}
QSlider::sub-page:horizontal {{ background: {ACCENT}; border-radius: 2px; }}
QSlider::handle:horizontal {{ background: white; border: 2px solid {ACCENT}; width: 12px; height: 12px; margin: -6px 0; border-radius: 8px; }}
QSlider::groove:horizontal {{ margin: 0 8px; }}
QSlider::groove:horizontal:disabled {{ background: #e6e9ee; }}
QSlider::sub-page:horizontal:disabled {{ background: #c3cde5; }}
QSlider::handle:horizontal:disabled {{ border-color: #b9c3d6; }}

QTabWidget::pane {{ border: 1px solid #dde1e6; border-radius: 10px; background: #ffffff; top: -1px; }}
QTabBar::tab {{ background: transparent; padding: 7px 18px; margin-right: 2px; color: {MUTED}; border: none;
               border-bottom: 2px solid transparent; }}
QTabBar::tab:selected {{ color: {TEXT}; font-weight: 600; border-bottom: 2px solid {ACCENT}; }}
QTabBar::tab:hover {{ color: {TEXT}; }}

QTableWidget {{ border: none; gridline-color: #eef0f3; selection-background-color: #dbe6fd; selection-color: {TEXT};
               alternate-background-color: #fafbfc; }}
QTableWidget::item {{ padding: 0px 10px; }}
QHeaderView::section {{ background: #f6f7f9; border: none; border-bottom: 1px solid #dde1e6; padding: 6px 8px;
                       font-weight: 600; color: #4b5563; }}
QPlainTextEdit {{ font-family: '{MONO_FONT}'; font-size: 9pt; border: none; background: #ffffff; }}
QProgressBar {{ border: none; background: #e7e9ed; border-radius: 4px; max-height: 8px; min-height: 8px; }}
QProgressBar::chunk {{ background: {DANGER}; border-radius: 4px; }}
QToolTip {{ background: #1f2937; color: white; border: none; padding: 6px 8px; border-radius: 4px; }}
QMenu {{ background: white; border: 1px solid #dde1e6; padding: 4px; }}
QMenu::item {{ padding: 6px 22px; border-radius: 4px; }}
QMenu::item:selected {{ background: #e8effd; }}
QMenu::separator {{ height: 1px; background: #e5e7eb; margin: 4px 8px; }}
QScrollBar:vertical {{ background: transparent; width: 10px; }}
QScrollBar::handle:vertical {{ background: #c9ced6; border-radius: 4px; min-height: 30px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height: 0; }}
"""


def chip_style(state):
    fg, bg = STATES.get(state, STATES['idle'])
    return f'color: {fg}; background: {bg};'
