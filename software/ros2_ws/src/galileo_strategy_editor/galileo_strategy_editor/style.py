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

"""The editor's look: one palette, one style sheet, for every widget it draws."""

from __future__ import annotations

from python_qt_binding.QtGui import QColor, QPalette
from python_qt_binding.QtWidgets import QApplication

# One source for each colour the editor paints or styles.
INK = '#1f2933'
MUTED = '#66788a'
PAGE = '#eef1f5'
SURFACE = '#ffffff'
LINE = '#d9dfe7'
ACCENT = '#1565c0'
ACCENT_SOFT = '#e3effc'
GOOD = '#2e7d32'
WARN = '#ef6c00'
BAD = '#c62828'
TOPBAR = '#1b2430'
TOPBAR_INK = '#e8edf3'
# Around the table on the canvas.
STAGE = '#1e2730'

STYLE = f"""
QWidget {{ color: {INK}; }}
EditorWindow, QDialog {{ background: {PAGE}; }}
QFrame#topbar {{ background: {TOPBAR}; border: none; }}
QFrame#topbar QLabel {{ color: {TOPBAR_INK}; }}
QFrame#topbar QLabel#brand {{ font-size: 15px; font-weight: 600; }}
QFrame#topbar QPushButton {{
    background: transparent; color: {TOPBAR_INK}; border: 1px solid #3a4756;
    border-radius: 6px; padding: 5px 12px; }}
QFrame#topbar QPushButton:hover {{ background: #2a3644; }}
QFrame#topbar QPushButton:disabled {{ color: #5d6b7a; border-color: #2c3746; }}
QFrame#topbar QComboBox {{
    background: #2a3644; color: white; border: 1px solid #3a4756; border-radius: 6px;
    padding: 4px 10px; min-height: 20px; }}
QFrame#topbar QComboBox QAbstractItemView {{ background: white; color: {INK}; }}
QPushButton {{
    background: {SURFACE}; border: 1px solid {LINE}; border-radius: 6px; padding: 5px 12px; }}
QPushButton:hover {{ border-color: {ACCENT}; background: {ACCENT_SOFT}; }}
QPushButton:pressed {{ background: #d0e3f8; }}
QPushButton:checked {{ background: {ACCENT}; color: white; border-color: {ACCENT}; }}
QPushButton:disabled {{ color: #a7b1bc; background: #f6f7f9; border-color: #e3e7ec; }}
QPushButton::menu-indicator {{ subcontrol-position: right center; right: 6px; }}
QPushButton#primary, QFrame#topbar QPushButton#primary {{
    background: {ACCENT}; color: white; font-weight: bold; border: none;
    padding: 6px 20px; }}
QPushButton#primary:hover {{ background: #0d47a1; }}
QPushButton#primary:disabled, QFrame#topbar QPushButton#primary:disabled {{
    background: #3a4756; color: #8796a5; }}
QPushButton#play {{ background: {GOOD}; color: white; border: none; font-weight: bold; }}
QPushButton#play:hover {{ background: #1b5e20; }}
QPushButton#play:disabled {{ background: #c8d3c9; color: #f1f4f1; }}
QPushButton#stop {{ background: {BAD}; color: white; border: none; font-weight: bold; }}
QPushButton#stop:disabled {{ background: #e3c9c9; color: #f6eeee; }}
QComboBox, QLineEdit {{
    background: {SURFACE}; border: 1px solid {LINE}; border-radius: 6px; padding: 3px 8px;
    min-height: 20px; }}
QComboBox:focus, QLineEdit:focus {{ border-color: {ACCENT}; }}
QCheckBox {{ spacing: 6px; }}
QTabWidget::pane {{ border: none; background: transparent; top: -1px; }}
QTabBar::tab {{
    background: transparent; color: {MUTED}; padding: 7px 14px; margin-right: 2px;
    border: none; border-bottom: 3px solid transparent; font-weight: 600; }}
QTabBar::tab:selected {{ color: {ACCENT}; border-bottom-color: {ACCENT}; }}
QTabBar::tab:hover:!selected {{ color: {INK}; }}
QListWidget, QTableWidget {{
    background: {SURFACE}; border: 1px solid {LINE}; border-radius: 8px;
    alternate-background-color: #f7f9fb; outline: none; }}
QListWidget#cards {{ background: transparent; border: none; }}
QTableWidget {{ gridline-color: #edf0f4; selection-background-color: {ACCENT_SOFT};
               selection-color: {INK}; }}
QHeaderView::section {{
    background: #f3f5f8; color: {MUTED}; border: none; border-bottom: 1px solid {LINE};
    padding: 5px 6px; font-weight: 600; }}
QGroupBox {{
    background: {SURFACE}; border: 1px solid {LINE}; border-radius: 8px;
    margin-top: 14px; padding: 10px 8px 8px 8px; font-weight: bold; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 10px; padding: 0 4px; color: {MUTED}; }}
QLabel#hint {{ color: {MUTED}; }}
QLabel#notice {{ color: {WARN}; }}
QFrame#problems {{
    background: #fff4f2; border: 1px solid #f3c7c0; border-left: 4px solid {BAD};
    border-radius: 6px; }}
QFrame#problems QListWidget {{ background: transparent; border: none; }}
QFrame#simulation {{
    background: {SURFACE}; border: 1px solid {LINE}; border-radius: 8px; }}
QFrame#statusbar {{ background: {SURFACE}; border-top: 1px solid {LINE}; }}
QSplitter::handle {{ background: {PAGE}; width: 6px; }}
QSplitter::handle:hover {{ background: {LINE}; }}
QMenu {{ background: {SURFACE}; border: 1px solid {LINE}; padding: 4px; }}
QMenu::item {{ padding: 5px 22px; border-radius: 4px; }}
QMenu::item:selected {{ background: {ACCENT_SOFT}; color: {INK}; }}
QToolTip {{ background: {TOPBAR}; color: white; border: none; padding: 5px; }}
"""


def apply_style(app: QApplication) -> None:
    """Give every window of the application the editor's look."""
    app.setStyle('Fusion')
    palette = app.palette()
    for role, colour in (
            (QPalette.ColorRole.Window, PAGE), (QPalette.ColorRole.Base, SURFACE),
            (QPalette.ColorRole.Highlight, ACCENT),
            (QPalette.ColorRole.HighlightedText, '#ffffff'),
            (QPalette.ColorRole.Text, INK), (QPalette.ColorRole.WindowText, INK),
            (QPalette.ColorRole.ButtonText, INK)):
        palette.setColor(role, QColor(colour))
    app.setPalette(palette)
    app.setStyleSheet(STYLE)
