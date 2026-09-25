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

from python_qt_binding.QtCore import QRectF, Qt
from python_qt_binding.QtGui import QColor, QPainter, QPen
from python_qt_binding.QtWidgets import QWidget


STEP_COLOURS = (QColor('#42a5f5'), QColor('#1e88e5'))
WAIT_COLOUR = QColor('#bdbdbd')
HOME_COLOURS = {'ok': QColor('#43a047'), 'tight': QColor('#fb8c00'), 'late': QColor('#e53935')}


class TimelineBar(QWidget):
    """Draws an estimate; it decides nothing."""

    def __init__(self) -> None:
        super().__init__()
        self.setMinimumHeight(54)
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
        self.setToolTip('\n'.join(tips))
        self.update()

    def paintEvent(self, _event: object) -> None:  # noqa: N802 (Qt override)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        # Side padding keeps the 0 and last tick labels inside the widget.
        pad = 16.0
        width, top, height = self.width() - 2.0 * pad, 6.0, self.height() - 26.0
        scale = width / max(self._duration, 1e-6)

        def rect(start: float, end: float) -> QRectF:
            left = pad + max(0.0, start) * scale
            right = pad + min(self._duration, end) * scale
            return QRectF(left, top, max(1.0, right - left), height)

        painter.fillRect(QRectF(pad, top, width, height), QColor('#f5f5f5'))
        for index, (label, start, end, is_wait) in enumerate(self._segments):
            area = rect(start, end)
            painter.fillRect(area, WAIT_COLOUR if is_wait else STEP_COLOURS[index % 2])
            painter.setPen(QPen(QColor('white')))
            if area.width() > 18.0:
                painter.drawText(area, Qt.AlignmentFlag.AlignCenter, str(index + 1))
        if self._home is not None:
            label, start, end, verdict = self._home
            area = rect(start, end)
            painter.fillRect(area, HOME_COLOURS[verdict])
            painter.setPen(QPen(QColor('white')))
            if area.width() > 30.0:
                painter.drawText(area, Qt.AlignmentFlag.AlignCenter, '⌂')
        # Where the tree stops touring and heads home.
        cut = pad + (self._duration - self._margin) * scale
        painter.setPen(QPen(QColor('#6a1b9a'), 2.0, Qt.PenStyle.DashLine))
        painter.drawLine(int(cut), int(top - 4), int(cut), int(top + height + 4))
        painter.setPen(QPen(QColor('#424242'), 1.0))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawRect(QRectF(pad, top, width, height))
        for second in range(0, int(self._duration) + 1, 10):
            x = pad + second * scale
            painter.drawLine(int(x), int(top + height), int(x), int(top + height + 4))
            painter.drawText(
                QRectF(x - 15.0, top + height + 4.0, 30.0, 14.0),
                Qt.AlignmentFlag.AlignCenter, f'{second}')
        painter.end()
