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
from python_qt_binding.QtGui import QColor, QFont, QPainter, QPen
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
# Colour of the stripe on the card's left edge: what kind of thing it does.
ACCENT = Qt.ItemDataRole.UserRole + 6

BADGE_RADIUS = 11.0
PADDING = 6.0
INDENT = 26.0
# Space between two cards, and the rounding of their corners.
GAP = 3.0
RADIUS = 8.0
STRIPE = 4.0
# The badge takes the canvas marker colour: the same number on the map.
ROUTE = QColor('#ff1744')
SURFACE = QColor('#ffffff')
SELECTED = QColor('#e3effc')
BORDER = QColor('#dde3ea')
SELECTED_BORDER = QColor('#1565c0')
HOVER_BORDER = QColor('#9fb7d3')
TEXT = QColor('#1f2933')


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
    state: CardState = CardState.PLAYED, indented: bool = False, accent: str = '',
) -> QListWidgetItem:
    """Return a list item drawn as a card; ``text`` stays what the item says."""
    item = QListWidgetItem(text)
    item.setData(TITLE, title)
    item.setData(DETAIL, detail)
    item.setData(BADGE, badge)
    item.setData(STATE, state.value)
    item.setData(INDENTED, indented)
    item.setData(ACCENT, accent)
    return item


class CardDelegate(QStyledItemDelegate):
    """Paints cards; editing, selection and dragging stay the list's."""

    def sizeHint(  # noqa: N802 (Qt override)
        self, option: QStyleOptionViewItem, index: QModelIndex,
    ) -> QSize:
        lines = 2 if index.data(DETAIL) else 1
        height = option.fontMetrics.height()
        return QSize(
            200, int(max(2 * BADGE_RADIUS, lines * height + 2) + 2 * PADDING + 2 * GAP + 4))

    def paint(  # noqa: D102 (Qt override)
        self, painter: QPainter, option: QStyleOptionViewItem, index: QModelIndex,
    ) -> None:
        painter.save()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        state = CardState(index.data(STATE) or '')
        selected = bool(option.state & QStyle.StateFlag.State_Selected)
        hovered = bool(option.state & QStyle.StateFlag.State_MouseOver)
        indented = bool(index.data(INDENTED))
        # A card of its own, a little inside the row: rows read apart.
        shape = QRectF(option.rect).adjusted(
            2.0 + (INDENT if indented else 0.0), GAP, -2.0, -GAP)
        border = (SELECTED_BORDER if selected else QColor('#e65100')
                  if state is CardState.WRONG else HOVER_BORDER if hovered else BORDER)
        painter.setPen(QPen(border, 1.5 if selected else 1.0))
        painter.setBrush(SELECTED if selected else SURFACE)
        painter.drawRoundedRect(shape, RADIUS, RADIUS)
        accent = str(index.data(ACCENT) or '')
        if accent:
            stripe = QRectF(shape.left() + 1.0, shape.top() + 6.0, STRIPE,
                            shape.height() - 12.0)
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QColor(accent))
            painter.drawRoundedRect(stripe, 2.0, 2.0)
        text_colour = QColor(TEXT)
        muted = QColor(text_colour)
        muted.setAlphaF(0.6)
        if state is CardState.DIMMED:
            text_colour = muted
        area = shape.adjusted(PADDING + STRIPE + 2.0, PADDING - GAP, -PADDING, -PADDING + GAP)
        if indented:
            painter.setPen(QPen(BORDER, 2.0))
            painter.drawLine(QPointF(option.rect.left() + 2.0 + INDENT / 2.0, option.rect.top()),
                             QPointF(option.rect.left() + 2.0 + INDENT / 2.0,
                                     option.rect.bottom()))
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
        painter.setPen(QColor('#e65100') if state is CardState.WRONG else text_colour)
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
