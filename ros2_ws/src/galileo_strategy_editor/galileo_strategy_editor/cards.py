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

"""Steps and actions drawn as cards: a numbered badge, what it does, its details."""

from __future__ import annotations

from enum import Enum

from python_qt_binding.QtCore import QModelIndex, QPointF, QRectF, QSize, Qt
from python_qt_binding.QtGui import QColor, QFont, QPainter, QPalette, QPen
from python_qt_binding.QtWidgets import (
    QListWidgetItem,
    QStyle,
    QStyledItemDelegate,
    QStyleOptionViewItem,
)


# Item data beside Qt.UserRole, which keeps the model index across a drag.
TITLE = Qt.ItemDataRole.UserRole + 1
DETAIL = Qt.ItemDataRole.UserRole + 2
BADGE = Qt.ItemDataRole.UserRole + 3
STATE = Qt.ItemDataRole.UserRole + 4
# Actions done with the one before are drawn under it, shifted right.
INDENTED = Qt.ItemDataRole.UserRole + 5

BADGE_RADIUS = 11.0
PADDING = 6.0
INDENT = 26.0
# The badge takes the canvas marker colour: the same number on the map.
ROUTE = QColor('#ff1744')


class CardState(Enum):
    """How the estimate or the checks see a card."""

    PLAYED = ''
    # Not played in the estimate: its conditions, or the return margin.
    DIMMED = 'dimmed'
    # The engine would refuse it: the problems say why.
    WRONG = 'wrong'


BADGE_COLOURS = {
    CardState.PLAYED: ROUTE, CardState.DIMMED: QColor('#9e9e9e'),
    CardState.WRONG: QColor('#e65100'),
}


def card(
    text: str, title: str, detail: str = '', badge: str = '',
    state: CardState = CardState.PLAYED, indented: bool = False,
) -> QListWidgetItem:
    """Return a list item drawn as a card; ``text`` stays what the item says."""
    item = QListWidgetItem(text)
    item.setData(TITLE, title)
    item.setData(DETAIL, detail)
    item.setData(BADGE, badge)
    item.setData(STATE, state.value)
    item.setData(INDENTED, indented)
    return item


class CardDelegate(QStyledItemDelegate):
    """Paints cards; editing, selection and dragging stay the list's."""

    def sizeHint(  # noqa: N802 (Qt override)
        self, option: QStyleOptionViewItem, index: QModelIndex,
    ) -> QSize:
        lines = 2 if index.data(DETAIL) else 1
        height = option.fontMetrics.height()
        return QSize(200, int(max(2 * BADGE_RADIUS, lines * height + 2) + 2 * PADDING))

    def paint(  # noqa: D102 (Qt override)
        self, painter: QPainter, option: QStyleOptionViewItem, index: QModelIndex,
    ) -> None:
        painter.save()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        style = option.widget.style() if option.widget is not None else None
        if style is not None:
            # Selection and hover backgrounds as the platform draws them.
            plain = QStyleOptionViewItem(option)
            self.initStyleOption(plain, index)
            plain.text = ''
            style.drawControl(QStyle.ControlElement.CE_ItemViewItem, plain, painter,
                              option.widget)
        state = CardState(index.data(STATE) or '')
        selected = bool(option.state & QStyle.StateFlag.State_Selected)
        palette = option.palette
        text_colour = palette.color(
            QPalette.ColorRole.HighlightedText if selected else QPalette.ColorRole.Text)
        muted = QColor(text_colour)
        muted.setAlphaF(0.65)
        if state is CardState.DIMMED:
            text_colour = muted
        area = QRectF(option.rect).adjusted(PADDING, PADDING, -PADDING, -PADDING)
        if index.data(INDENTED):
            painter.setPen(QPen(muted, 2.0))
            painter.drawLine(QPointF(area.left() + 6.0, area.top() - PADDING),
                             QPointF(area.left() + 6.0, area.bottom() + PADDING))
            area.setLeft(area.left() + INDENT)
        badge = str(index.data(BADGE) or '')
        if badge:
            centre = QPointF(area.left() + BADGE_RADIUS, area.center().y())
            painter.setPen(QPen(QColor('white'), 1.5))
            painter.setBrush(BADGE_COLOURS[state])
            painter.drawEllipse(centre, BADGE_RADIUS, BADGE_RADIUS)
            painter.drawText(
                QRectF(centre.x() - BADGE_RADIUS, centre.y() - BADGE_RADIUS,
                       2 * BADGE_RADIUS, 2 * BADGE_RADIUS),
                Qt.AlignmentFlag.AlignCenter, badge)
            area.setLeft(area.left() + 2 * BADGE_RADIUS + 8.0)
        detail = str(index.data(DETAIL) or '')
        title_font = QFont(option.font)
        title_font.setBold(True)
        painter.setFont(title_font)
        painter.setPen(QColor('#e65100') if state is CardState.WRONG and not selected
                       else text_colour)
        height = option.fontMetrics.height()
        top = area.center().y() - (height if detail else height / 2.0)
        title = str(index.data(TITLE) or index.data(Qt.ItemDataRole.DisplayRole) or '')
        painter.drawText(
            QRectF(area.left(), top, area.width(), height),
            Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
            painter.fontMetrics().elidedText(
                title, Qt.TextElideMode.ElideRight, int(area.width())))
        if detail:
            painter.setFont(option.font)
            painter.setPen(muted)
            painter.drawText(
                QRectF(area.left(), top + height, area.width(), height),
                Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                painter.fontMetrics().elidedText(
                    detail, Qt.TextElideMode.ElideRight, int(area.width())))
        painter.restore()
