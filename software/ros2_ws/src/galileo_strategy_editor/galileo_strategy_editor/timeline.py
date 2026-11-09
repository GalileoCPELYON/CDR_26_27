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

"""Match timeline: each step on a 100 s bar, the return, the margin."""

from __future__ import annotations

from typing import List, Optional, Tuple

from python_qt_binding.QtCore import QPointF, QRectF, Qt, Signal
from python_qt_binding.QtGui import QColor, QPainter, QPen
from python_qt_binding.QtWidgets import QWidget


STEP_COLOURS = (QColor('#42a5f5'), QColor('#1e88e5'))
WAIT_COLOUR = QColor('#b0bec5')
HOME_COLOURS = {'ok': QColor('#43a047'), 'tight': QColor('#fb8c00'), 'late': QColor('#e53935')}
TRACK = QColor('#edf1f5')
MARGIN_TINT = QColor(106, 27, 154, 28)
MARGIN_LINE = QColor('#6a1b9a')
SELECTED = QColor('#1f2933')
TICKS = QColor('#66788a')


PAD = 16.0
TOP = 6.0


class TimelineBar(QWidget):
    """Draws an estimate; it decides nothing. A click picks the step under it."""

    stepClicked = Signal(int)

    def __init__(self) -> None:
        super().__init__()
        self.setMinimumHeight(54)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self._selected = -1
        self._duration = 100.0
        self._margin = 0.0
        # (label, start, end, is_wait) per step, then the return leg.
        self._segments: List[Tuple[str, float, float, bool]] = []
        self._home: Optional[Tuple[str, float, float, str]] = None

    def show_timing(
        self, duration: float, margin: float,
        segments: List[Tuple[str, float, float, bool]],
        home: Optional[Tuple[str, float, float, str]],
    ) -> None:
        """Keep the timeline to draw; ``home`` is (label, start, end, verdict)."""
        self._duration, self._margin = duration, margin
        self._segments, self._home = segments, home
        tips = [f'{label} : {start:.0f} → {end:.0f} s' for label, start, end, _ in segments]
        if home is not None:
            tips.append(f'{home[0]} : {home[1]:.0f} → {home[2]:.0f} s')
        self.setToolTip('\n'.join(tips) + '\n\nCliquer sur une étape pour la sélectionner.')
        self.update()

    def set_selected(self, index: int) -> None:
        """Outline one step, or none with -1."""
        self._selected = index
        self.update()

    def _rect(self, start: float, end: float) -> QRectF:
        scale = (self.width() - 2.0 * PAD) / max(self._duration, 1e-6)
        left = PAD + max(0.0, start) * scale
        right = PAD + min(self._duration, end) * scale
        return QRectF(left, TOP, max(1.0, right - left), self.height() - 26.0)

    def step_at(self, point: QPointF) -> int:
        """Return the index of the step drawn under a pixel, or -1."""
        for index, (_, start, end, _) in enumerate(self._segments):
            if end > start and self._rect(start, end).contains(point):
                return index
        return -1

    def mousePressEvent(self, event: object) -> None:  # noqa: N802 (Qt override)
        index = self.step_at(QPointF(event.pos()))  # type: ignore[attr-defined]
        if index >= 0:
            self.stepClicked.emit(index)

    def paintEvent(self, _event: object) -> None:  # noqa: N802 (Qt override)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        # Side padding keeps the 0 and last tick labels inside the widget.
        pad, top = PAD, TOP
        width, height = self.width() - 2.0 * pad, self.height() - 26.0
        scale = width / max(self._duration, 1e-6)
        rect = self._rect
        track = QRectF(pad, top, width, height)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(TRACK)
        painter.drawRoundedRect(track, 6.0, 6.0)
        # Past the margin the tree heads home: that end of the track is tinted.
        cut = pad + (self._duration - self._margin) * scale
        painter.setBrush(MARGIN_TINT)
        painter.drawRect(QRectF(cut, top, pad + width - cut, height))
        for index, (label, start, end, is_wait) in enumerate(self._segments):
            area = rect(start, end).adjusted(0.5, 0.0, -0.5, 0.0)
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(WAIT_COLOUR if is_wait else STEP_COLOURS[index % 2])
            painter.drawRoundedRect(area, 3.0, 3.0)
            painter.setPen(QPen(QColor('white')))
            if area.width() > 18.0:
                painter.drawText(area, Qt.AlignmentFlag.AlignCenter, str(index + 1))
            if index == self._selected and end > start:
                painter.setPen(QPen(SELECTED, 3.0))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawRoundedRect(area.adjusted(1.5, 1.5, -1.5, -1.5), 3.0, 3.0)
        if self._home is not None:
            label, start, end, verdict = self._home
            area = rect(start, end).adjusted(0.5, 0.0, -0.5, 0.0)
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(HOME_COLOURS[verdict])
            painter.drawRoundedRect(area, 3.0, 3.0)
            painter.setPen(QPen(QColor('white')))
            if area.width() > 30.0:
                painter.drawText(area, Qt.AlignmentFlag.AlignCenter, '⌂')
        # Where the tree stops touring and heads home.
        painter.setPen(QPen(MARGIN_LINE, 2.0, Qt.PenStyle.DashLine))
        painter.drawLine(int(cut), int(top - 4), int(cut), int(top + height + 4))
        painter.setPen(QPen(TICKS, 1.0))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        for second in range(0, int(self._duration) + 1, 10):
            x = pad + second * scale
            painter.drawLine(int(x), int(top + height + 1), int(x), int(top + height + 4))
            painter.drawText(
                QRectF(x - 15.0, top + height + 4.0, 30.0, 14.0),
                Qt.AlignmentFlag.AlignCenter, f'{second}')
        painter.end()
