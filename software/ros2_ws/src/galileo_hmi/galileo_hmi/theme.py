# Copyright 2026 Équipe Galileo
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
The screen's own dark theme, whatever the desktop's.

Every colour the screen draws comes from here. The Qt style and palette are
forced too, so a light or dark desktop theme can never mix its text colour
with these backgrounds (the unreadable buttons of a dark Linux desktop).
"""

from __future__ import annotations

from galileo_hmi.screen_model import Level, StepState
from python_qt_binding.QtGui import QColor, QPalette
from python_qt_binding.QtWidgets import QApplication, QWidget

BACKGROUND = '#0f141a'
SURFACE = '#1a212b'
RAISED = '#252e3a'
BORDER = '#334152'
TEXT = '#eef2f6'
MUTED = '#95a3b5'
FAINT = '#5b6878'
# Primary actions: violet, so it is never mistaken for a team, a state or the stop.
ACCENT = '#8b5cf6'
ACCENT_PRESSED = '#7042e0'
OK = '#22c55e'
WARN = '#f59e0b'
ERROR = '#ef4444'
YELLOW_TEAM = '#facc15'
BLUE_TEAM = '#3b82f6'

LEVEL_COLOURS = {Level.OK: OK, Level.WARN: WARN, Level.ERROR: ERROR}
STEP_COLOURS = {StepState.DONE: OK, StepState.WARN: WARN, StepState.TODO: MUTED}

# Sized for a ~7 inch 800 x 480 panel: every touch target is at least 60 px.
TOUCH_HEIGHT = 60

STYLE = f"""
QWidget {{ font-size: 18px; color: {TEXT}; }}
QWidget#window {{ background: {BACKGROUND}; }}
QLabel {{ background: transparent; }}

QFrame#rail {{ background: {SURFACE}; border-radius: 14px; }}
QPushButton#step, QPushButton#tool {{
    min-height: {TOUCH_HEIGHT}px; border: none; border-radius: 10px;
    background: transparent; text-align: left;
}}
QPushButton#step[current="true"], QPushButton#tool[current="true"] {{ background: {RAISED}; }}
QLabel#stepTitle {{ font-size: 18px; font-weight: bold; }}
QLabel#stepSummary {{ font-size: 14px; color: {MUTED}; }}
QLabel#stepTitle:disabled, QLabel#stepSummary:disabled {{ color: {FAINT}; }}
QLabel#badge {{
    min-width: 30px; max-width: 30px; min-height: 30px; max-height: 30px;
    border-radius: 15px; font-size: 15px; font-weight: bold;
    border: 2px solid {MUTED}; color: {MUTED};
}}
QLabel#badge[state="done"] {{ background: {OK}; border-color: {OK}; color: {BACKGROUND}; }}
QLabel#badge[state="warn"] {{ background: {WARN}; border-color: {WARN}; color: {BACKGROUND}; }}
QLabel#badge[current="true"] {{ border-color: {ACCENT}; }}
QLabel#badge[current="true"][state="todo"] {{ background: {ACCENT}; color: white; }}
QLabel#marker {{ background: transparent; border-radius: 2px; }}
QLabel#marker[current="true"] {{ background: {ACCENT}; }}

QLabel#title {{ font-size: 26px; font-weight: bold; }}
QLabel#purpose {{ font-size: 15px; color: {MUTED}; }}
QLabel#status {{ font-size: 15px; font-weight: bold; padding: 6px 12px; border-radius: 14px; }}
QLabel#notice {{
    font-size: 15px; padding: 8px 12px; border-radius: 8px;
    background: {RAISED}; border-left: 4px solid {ACCENT};
}}
QFrame#card {{ background: {SURFACE}; border-radius: 14px; }}
QLabel#headline {{ font-size: 24px; font-weight: bold; }}
QLabel#advice {{ font-size: 17px; color: {MUTED}; }}
QLabel#pose {{ font-size: 15px; color: {MUTED}; }}
QLabel#headline[big="true"] {{ font-size: 44px; }}
QLabel#headline[tone="ok"] {{ color: {OK}; }}
QLabel#headline[tone="warn"] {{ color: {WARN}; }}

QPushButton {{
    min-height: {TOUCH_HEIGHT}px; padding: 0 12px; border-radius: 12px;
    border: 2px solid {BORDER}; background: {RAISED}; color: {TEXT};
    font-size: 17px; font-weight: bold;
}}
QPushButton:pressed {{ background: {BORDER}; }}
QPushButton:disabled {{ color: {FAINT}; border-color: {SURFACE}; background: {SURFACE}; }}
QPushButton#primary {{ background: {ACCENT}; border-color: {ACCENT}; color: white; }}
QPushButton#primary:pressed {{ background: {ACCENT_PRESSED}; }}
QPushButton#primary:disabled {{ background: {SURFACE}; border-color: {SURFACE}; color: {FAINT}; }}
QPushButton#danger {{ background: transparent; border-color: {ERROR}; color: {ERROR}; }}
QPushButton#stop {{
    min-height: 72px; background: {ERROR}; border-color: {ERROR}; color: white;
    font-size: 22px;
}}
QPushButton#stop:pressed {{ background: #b91c1c; }}
QPushButton#rearm {{
    min-height: 72px; background: {WARN}; border-color: {WARN}; color: {BACKGROUND};
    font-size: 17px;
}}

QPushButton#yellow, QPushButton#blue {{ min-height: 180px; font-size: 30px; border-width: 3px; }}
QPushButton#yellow {{ border-color: {YELLOW_TEAM}; color: {YELLOW_TEAM}; background: {SURFACE}; }}
QPushButton#blue {{ border-color: {BLUE_TEAM}; color: {BLUE_TEAM}; background: {SURFACE}; }}
QPushButton#yellow:checked {{ background: {YELLOW_TEAM}; color: {BACKGROUND}; }}
QPushButton#blue:checked {{ background: {BLUE_TEAM}; color: white; }}
QPushButton#yellow:disabled:!checked, QPushButton#blue:disabled:!checked {{
    border-color: {SURFACE}; color: {FAINT};
}}

QPushButton#choice {{ text-align: left; padding-left: 16px; }}
QPushButton#tile {{ min-height: 84px; text-align: left; padding: 8px 18px; font-size: 18px; }}
QPushButton#back {{
    min-height: 44px; max-height: 44px; min-width: 44px; max-width: 44px;
    padding: 0; border-radius: 22px; font-size: 22px;
}}
QPushButton#jog {{ min-width: 64px; font-size: 28px; }}
QLabel#reading {{ font-size: 34px; font-weight: bold; }}
QLabel#target {{ font-size: 17px; color: {MUTED}; }}
QLabel#result {{ font-size: 15px; color: {MUTED}; }}
QLabel#result[tone="ok"] {{ color: {OK}; }}
QLabel#result[tone="warn"] {{ color: {WARN}; }}
QLabel#result[tone="error"] {{ color: {ERROR}; }}
QComboBox#picker {{
    min-height: 52px; padding: 0 14px; border-radius: 10px; font-size: 18px;
    border: 2px solid {BORDER}; background: {RAISED}; color: {TEXT};
}}
QComboBox#picker:disabled {{ color: {FAINT}; background: {SURFACE}; }}
QComboBox#picker::drop-down {{ width: 36px; border: none; }}
QComboBox#picker QAbstractItemView {{
    background: {RAISED}; color: {TEXT}; selection-background-color: {ACCENT};
    border: 2px solid {BORDER}; outline: none;
}}
QComboBox#picker QAbstractItemView::item {{ min-height: 48px; padding: 0 12px; }}
QPushButton#choice:checked {{ border-color: {ACCENT}; background: {RAISED}; }}
QPushButton#toggle:checked {{ border-color: {ACCENT}; }}
QScrollArea {{ border: none; }}
"""


def palette() -> QPalette:
    """Return a palette matching the theme, for whatever the style sheet leaves."""
    colours = QPalette()
    roles = QPalette.ColorRole
    for role, colour in (
        (roles.Window, BACKGROUND), (roles.WindowText, TEXT), (roles.Base, SURFACE),
        (roles.AlternateBase, RAISED), (roles.Text, TEXT), (roles.Button, RAISED),
        (roles.ButtonText, TEXT), (roles.Highlight, ACCENT), (roles.HighlightedText, TEXT),
        (roles.ToolTipBase, RAISED), (roles.ToolTipText, TEXT),
    ):
        colours.setColor(role, QColor(colour))
    return colours


def apply(application: QApplication) -> None:
    """Force the style and palette, so the desktop theme has no say."""
    application.setStyle('Fusion')
    application.setPalette(palette())


def restyle(widget: QWidget) -> None:
    """Apply a changed dynamic property: Qt only restyles after a polish pass."""
    widget.style().unpolish(widget)
    widget.style().polish(widget)
