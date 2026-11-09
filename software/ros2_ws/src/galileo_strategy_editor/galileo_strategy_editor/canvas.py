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

"""Interactive top view of the table, usable with a trackpad alone."""

from __future__ import annotations

from enum import Enum
import math
from typing import Dict, List, Optional, Set, Tuple

from galileo_config import Pose, ProjectConfig
from galileo_config.field_svg import initial_layout_svg
from galileo_strategy_editor.motion import Roads
from python_qt_binding.QtCore import QPointF, QRectF, Qt, Signal
from python_qt_binding.QtGui import QBrush, QColor, QImage, QPainter, QPen, QPolygonF
from python_qt_binding.QtSvg import QSvgRenderer
from python_qt_binding.QtWidgets import QWidget


MARGIN_PX = 10.0
# The heading handle sits ahead of the bumper, far enough to grab on a trackpad.
HANDLE_AHEAD = 0.07
HANDLE_RADIUS_PX = 9.0
HEADING_STEP = math.radians(15.0)
MARKER_RADIUS_PX = 10.0
# Arrows along the route, one per leg long enough to carry one.
ARROW_PX = 9.0
COLOURS = {
    'table': QColor('#4f7d45'), 'border': QColor('#10161c'), 'route': QColor('#ff1744'),
    'carrying': QColor('#ff9100'), 'halo': QColor(255, 255, 255, 170),
    'place': QColor(255, 255, 255, 105), 'outline': QColor(255, 255, 255, 235),
    'selected': QColor(255, 202, 40, 215), 'hover': QColor('#40c4ff'),
    'invalid': QColor(229, 57, 53, 200),
    'start': QColor(176, 190, 197, 150), 'mirror': QColor(30, 136, 229, 80),
    'plate': QColor(16, 22, 28, 205), 'plate_ink': QColor('#ffffff'),
    'focus': QColor('#00b0ff'), 'banner': QColor(16, 22, 28, 215),
    'stage': QColor('#1e2730'), 'shade': QColor(0, 0, 0, 38),
    'robot': QColor(124, 77, 255, 170), 'trail': QColor(179, 136, 255, 230),
}
# Where the robot was, as a trail behind it: enough for a whole sequence.
TRAIL_LENGTH = 600


class Mode(Enum):
    """What a click on empty table does."""

    SELECT = 'select'
    ADD = 'add'


def snap(value: float, grid: float) -> float:
    """Round to the grid, or keep the value when the grid is free (0)."""
    return round(value / grid) * grid if grid > 0.0 else value


def snap_heading(angle: float, free: bool) -> float:
    """Headings snap to 15 degrees unless the operator asks for a free angle."""
    return angle if free else round(angle / HEADING_STEP) * HEADING_STEP


class TableCanvas(QWidget):
    """Edits yellow places in table coordinates and draws the plan over them."""

    placeAdded = Signal(float, float)
    placeMoved = Signal(str, float, float)
    placeTurnedTo = Signal(str, float)
    placeSelected = Signal(str)
    placeActivated = Signal(str)
    menuRequested = Signal(str, QPointF)
    # Emitted once before a drag changes anything: one undo step per gesture.
    dragStarted = Signal()
    cursorMoved = Signal(float, float, bool)

    def __init__(self, config: ProjectConfig, table_image: str = '') -> None:
        super().__init__()
        self.setMinimumSize(480, 320)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
        self._config = config
        # Driven empty, or with a stack on the plate (ADR-047).
        self._roads = Roads.of(config)
        self._carrying_roads = Roads.of(config, carrying=True)
        self.initial_layout_visible = True
        self._layout_renderer = QSvgRenderer(initial_layout_svg(
            config.field.game_map, config.field.length_x, config.field.width_y,
        ))
        image = QImage(table_image) if table_image else QImage()
        self._image: Optional[QImage] = None if image.isNull() else image
        self._points: Dict[str, Pose] = {}
        self._route: List[str] = []
        # Along the route: whether each place is reached carrying.
        self._carried: List[bool] = []
        self._invalid: Set[str] = set()
        self._selected = ''
        self._hovered = ''
        self._mirror = False
        # (place, label) per stop: each step's number where it drives, ⌂ home.
        self._markers: List[Tuple[str, str]] = []
        # Places of the step or action selected in the lists.
        self._focus: Set[str] = set()
        self.mode = Mode.SELECT
        self.grid = 0.01
        # (what, name): 'move' drags the body, 'turn' the heading handle.
        self._drag: Optional[Tuple[str, str]] = None
        self._drag_offset = (0.0, 0.0)
        self.names_visible = True
        # The robot as the simulation believes it, and where it went.
        self._robot: Optional[Pose] = None
        self._trail: List[Pose] = []

    def show_theme(
        self, points: Dict[str, Pose], route: List[str], invalid: Set[str],
        selected: str, mirror: bool, markers: Optional[List[Tuple[str, str]]] = None,
        focus: Optional[Set[str]] = None, carried: Optional[List[bool]] = None,
    ) -> None:
        """Display the theme as the editor currently holds it."""
        self._points, self._route, self._invalid = dict(points), list(route), set(invalid)
        self._carried = list(carried or [])
        self._selected, self._mirror = selected, mirror
        self._markers, self._focus = list(markers or []), set(focus or ())
        self.update()

    def route_legs(self) -> List[Tuple[List[Pose], bool]]:
        """Return each leg of the drawn route, from its start, and whether it carries."""
        places = {'start': self._config.field.start_pose('yellow'), **self._points}
        carried = self._carried + [False] * (len(self._route) - len(self._carried))
        stops = [(places[name], loaded) for name, loaded in zip(self._route, carried)
                 if name in places]
        return [
            ([here, *(self._carrying_roads if loaded else self._roads).waypoints(here, there)],
             loaded)
            for (here, _), (there, loaded) in zip(stops, stops[1:])]

    def route_path(self) -> List[Pose]:
        """Return the poses the drawn route passes: around the stones when needed (ADR-041)."""
        legs = self.route_legs()
        if not legs:
            places = {'start': self._config.field.start_pose('yellow'), **self._points}
            return [places[name] for name in self._route[:1] if name in places]
        return legs[0][0][:1] + [pose for leg, _ in legs for pose in leg[1:]]

    def set_names_visible(self, visible: bool) -> None:
        """Write every place's name, or only those hovered, selected or in focus."""
        self.names_visible = visible
        self.update()

    def set_robot(self, pose: Optional[Pose]) -> None:
        """Draw the robot where the simulation believes it, or not at all."""
        if pose is None:
            self._trail.clear()
        elif self._robot is None or math.hypot(
                pose.x - self._robot.x, pose.y - self._robot.y) > 0.005:
            self._trail.append(pose)
            del self._trail[:-TRAIL_LENGTH]
        if pose != self._robot:
            self._robot = pose
            self.update()

    def clear_trail(self) -> None:
        """Forget where the robot went: a new try starts."""
        self._trail = self._trail[-1:]
        self.update()

    def set_initial_layout_visible(self, visible: bool) -> None:
        """Show nominal starting geometry independently of strategy mirroring."""
        self.initial_layout_visible = visible
        self.update()

    # -- geometry -------------------------------------------------------------

    def _scale(self) -> Tuple[float, float, float]:
        field = self._config.field
        scale = max(0.0, min((self.width() - 2 * MARGIN_PX) / field.length_x,
                             (self.height() - 2 * MARGIN_PX) / field.width_y))
        return (scale, (self.width() - field.length_x * scale) / 2.0,
                (self.height() - field.width_y * scale) / 2.0)

    def to_widget(self, x: float, y: float) -> QPointF:
        """Map table metres to pixels, y pointing up."""
        scale, left, top = self._scale()
        return QPointF(left + x * scale, top + (self._config.field.width_y - y) * scale)

    def to_table(self, point: QPointF) -> Tuple[float, float]:
        """Map pixels back to table metres."""
        scale, left, top = self._scale()
        if scale <= 0.0:
            return 0.0, 0.0
        return ((point.x() - left) / scale,
                self._config.field.width_y - (point.y() - top) / scale)

    def handle(self, pose: Pose) -> QPointF:
        """Pixel position of a place's heading handle."""
        reach = self._config.robot.bumper_offset + HANDLE_AHEAD
        return self.to_widget(pose.x + reach * math.cos(pose.theta),
                              pose.y + reach * math.sin(pose.theta))

    def hit(self, point: QPointF) -> Tuple[str, str]:
        """Return ('turn' | 'move' | '', name) under a pixel."""
        if self._selected in self._points:
            grip = self.handle(self._points[self._selected])
            if math.hypot(grip.x() - point.x(), grip.y() - point.y()) <= HANDLE_RADIUS_PX + 4:
                return 'turn', self._selected
        x, y = self.to_table(point)
        best, best_distance = '', self._config.robot.footprint_radius
        for name, pose in self._points.items():
            distance = math.hypot(pose.x - x, pose.y - y)
            if distance <= best_distance:
                best, best_distance = name, distance
        return ('move', best) if best else ('', '')

    def _inside(self, x: float, y: float) -> bool:
        field = self._config.field
        return 0.0 <= x <= field.length_x and 0.0 <= y <= field.width_y

    # -- interaction ----------------------------------------------------------

    def mousePressEvent(self, event: object) -> None:  # noqa: N802 (Qt override)
        point = QPointF(event.pos())  # type: ignore[attr-defined]
        what, name = self.hit(point)
        button = event.button()  # type: ignore[attr-defined]
        if button == Qt.MouseButton.RightButton:
            # A two-finger tap on a trackpad; every entry is also a button.
            if name:
                self.placeSelected.emit(name)
            self.menuRequested.emit(name, point)
            return
        if button != Qt.MouseButton.LeftButton:
            return
        if what:
            self.placeSelected.emit(name)
            self._drag = (what, name)
            pose = self._points[name]
            x, y = self.to_table(point)
            self._drag_offset = (pose.x - x, pose.y - y)
            self.dragStarted.emit()
            return
        x, y = self.to_table(point)
        if self.mode is Mode.ADD and self._inside(x, y):
            self.placeAdded.emit(snap(x, self.grid), snap(y, self.grid))
        else:
            self.placeSelected.emit('')

    def mouseMoveEvent(self, event: object) -> None:  # noqa: N802 (Qt override)
        point = QPointF(event.pos())  # type: ignore[attr-defined]
        x, y = self.to_table(point)
        self.cursorMoved.emit(x, y, self._inside(x, y))
        if self._drag is None:
            what, name = self.hit(point)
            self._hovered = name
            self.setCursor(
                Qt.CursorShape.CrossCursor if what == 'turn'
                else Qt.CursorShape.OpenHandCursor if what == 'move'
                else Qt.CursorShape.CrossCursor if self.mode is Mode.ADD
                else Qt.CursorShape.ArrowCursor)
            self.update()
            return
        what, name = self._drag
        pose = self._points[name]
        if what == 'move':
            self.placeMoved.emit(name, snap(x + self._drag_offset[0], self.grid),
                                 snap(y + self._drag_offset[1], self.grid))
        else:
            modifiers = event.modifiers()  # type: ignore[attr-defined]
            free = bool(modifiers & Qt.KeyboardModifier.ShiftModifier)
            angle = math.atan2(y - pose.y, x - pose.x)
            self.placeTurnedTo.emit(name, snap_heading(angle, free))

    def mouseReleaseEvent(self, _event: object) -> None:  # noqa: N802 (Qt override)
        self._drag = None

    def mouseDoubleClickEvent(self, event: object) -> None:  # noqa: N802 (Qt override)
        _, name = self.hit(QPointF(event.pos()))  # type: ignore[attr-defined]
        if name:
            self.placeActivated.emit(name)

    def leaveEvent(self, _event: object) -> None:  # noqa: N802 (Qt override)
        self._hovered = ''
        self.update()

    # -- drawing --------------------------------------------------------------

    def paintEvent(self, _event: object) -> None:  # noqa: N802 (Qt override)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), COLOURS['stage'])
        field = self._config.field
        table = QRectF(self.to_widget(0.0, field.width_y), self.to_widget(field.length_x, 0.0))
        painter.fillRect(table.translated(3.0, 4.0), QColor(0, 0, 0, 90))
        if self._image is not None:
            painter.drawImage(table, self._image)
        else:
            painter.fillRect(table, COLOURS['table'])
        if self.initial_layout_visible:
            self._layout_renderer.render(painter, table)
        # A light shade: the plan reads over the busy picture of the table.
        painter.fillRect(table, COLOURS['shade'])
        painter.setPen(QPen(COLOURS['border'], 3.0))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawRect(table)
        start = field.start_pose('yellow')
        if self._mirror:
            for pose in (start, *self._points.values()):
                self._draw_body(painter, field.mirror(pose), COLOURS['mirror'], False)
        places = {'start': start, **self._points}
        self._draw_route(painter)
        self._draw_body(painter, start, COLOURS['start'], False)
        self._label(painter, 'start', start, self.names_visible)
        for name, pose in self._points.items():
            colour = (COLOURS['invalid'] if name in self._invalid
                      else COLOURS['selected'] if name == self._selected
                      else COLOURS['place'])
            self._draw_body(painter, pose, colour, name == self._hovered)
        for name, pose in self._points.items():
            self._label(painter, name, pose, self.names_visible or name in (
                self._selected, self._hovered) or name in self._focus)
        for name in self._focus:
            if name in places:
                self._draw_focus(painter, places[name])
        # Several stops at one place line up beside each other.
        shown: Dict[str, int] = {}
        for name, label in self._markers:
            if name in places:
                self._marker(painter, label, places[name], shown.get(name, 0),
                             name in self._focus)
                shown[name] = shown.get(name, 0) + 1
        if self._selected in self._points:
            self._draw_handle(painter, self._points[self._selected])
        self._draw_robot(painter)
        self._draw_legend(painter, table)
        self._draw_banner(painter, table)
        painter.end()

    def _draw_route(self, painter: QPainter) -> None:
        """Draw each leg, haloed, orange where the robot carries, with its direction."""
        for leg, loaded in self.route_legs():
            points = [self.to_widget(pose.x, pose.y) for pose in leg]
            if len(points) < 2:
                continue
            line = QPolygonF(points)
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.setPen(QPen(COLOURS['halo'], 6.5, Qt.PenStyle.SolidLine,
                                Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin))
            painter.drawPolyline(line)
            colour = COLOURS['carrying' if loaded else 'route']
            painter.setPen(QPen(colour, 3.0, Qt.PenStyle.SolidLine,
                                Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin))
            painter.drawPolyline(line)
            for here, there in zip(points, points[1:]):
                self._arrow(painter, here, there, colour)

    def _arrow(self, painter: QPainter, here: QPointF, there: QPointF, colour: QColor) -> None:
        length = math.hypot(there.x() - here.x(), there.y() - here.y())
        if length < 4.0 * ARROW_PX:
            return
        angle = math.atan2(there.y() - here.y(), there.x() - here.x())
        tip = QPointF((here.x() + there.x()) / 2.0 + math.cos(angle) * ARROW_PX / 2.0,
                      (here.y() + there.y()) / 2.0 + math.sin(angle) * ARROW_PX / 2.0)
        wings = [QPointF(tip.x() - ARROW_PX * math.cos(angle + side),
                         tip.y() - ARROW_PX * math.sin(angle + side)) for side in (0.5, -0.5)]
        painter.setPen(QPen(COLOURS['halo'], 1.5))
        painter.setBrush(QBrush(colour))
        painter.drawPolygon(QPolygonF([tip, *wings]))

    def _draw_robot(self, painter: QPainter) -> None:
        if len(self._trail) > 1:
            painter.setPen(QPen(COLOURS['trail'], 2.0, Qt.PenStyle.DotLine))
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawPolyline(QPolygonF([self.to_widget(p.x, p.y) for p in self._trail]))
        if self._robot is None:
            return
        corners = self._config.robot.footprint_corners(self._robot)
        painter.setPen(QPen(QColor('white'), 2.0))
        painter.setBrush(QBrush(COLOURS['robot']))
        painter.drawPolygon(QPolygonF([self.to_widget(*corners[i]) for i in (0, 1, 3, 2)]))
        reach = self._config.robot.bumper_offset
        painter.drawLine(
            self.to_widget(self._robot.x, self._robot.y),
            self.to_widget(self._robot.x + reach * math.cos(self._robot.theta),
                           self._robot.y + reach * math.sin(self._robot.theta)))
        self._label(painter, 'robot (sim)', self._robot, True)

    def _draw_legend(self, painter: QPainter, table: QRectF) -> None:
        """Say what the colours mean, in a corner of the table."""
        entries = [('route', 'trajet à vide'), ('carrying', 'trajet chargé'),
                   ('focus', 'étape choisie')]
        if self._robot is not None:
            entries.append(('trail', 'robot simulé'))
        metrics = painter.fontMetrics()
        line = metrics.height() + 2
        width = max(metrics.horizontalAdvance(text) for _, text in entries) + 34.0
        plate = QRectF(table.left() + 8.0, table.bottom() - 8.0 - line * len(entries) - 8.0,
                       width, line * len(entries) + 8.0)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(COLOURS['plate']))
        painter.drawRoundedRect(plate, 6.0, 6.0)
        for row, (key, text) in enumerate(entries):
            y = plate.top() + 4.0 + row * line + line / 2.0
            painter.setPen(QPen(COLOURS[key], 3.0))
            painter.drawLine(QPointF(plate.left() + 8.0, y), QPointF(plate.left() + 24.0, y))
            painter.setPen(QPen(COLOURS['plate_ink']))
            painter.drawText(QRectF(plate.left() + 30.0, y - line / 2.0, width, line),
                             Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, text)

    def _draw_banner(self, painter: QPainter, table: QRectF) -> None:
        """Say what a click does when it is not obvious: adding, or nothing yet."""
        if self.mode is Mode.ADD:
            text = 'Mode ajout : cliquer sur la table pour poser un lieu  ·  Échap pour finir'
        elif not self._points:
            text = ('Aucun lieu : touche A (ou « Ajouter un lieu »), '
                    'puis cliquer sur la table')
        else:
            return
        metrics = painter.fontMetrics()
        plate = QRectF(0.0, 0.0, metrics.horizontalAdvance(text) + 24.0,
                       metrics.height() + 12.0)
        plate.moveCenter(QPointF(table.center().x(), table.top() + plate.height()))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(COLOURS['banner']))
        painter.drawRoundedRect(plate, 6.0, 6.0)
        painter.setPen(QPen(QColor('white')))
        painter.drawText(plate, Qt.AlignmentFlag.AlignCenter, text)

    def _draw_focus(self, painter: QPainter, pose: Pose) -> None:
        corners = self._config.robot.footprint_corners(pose)
        painter.setPen(QPen(COLOURS['focus'], 3.0))
        painter.setBrush(QBrush(QColor(0, 176, 255, 45)))
        painter.drawPolygon(QPolygonF([self.to_widget(*corners[i]) for i in (0, 1, 3, 2)]))

    def _draw_body(self, painter: QPainter, pose: Pose, colour: QColor, hovered: bool) -> None:
        corners = self._config.robot.footprint_corners(pose)
        painter.setPen(QPen(COLOURS['hover'] if hovered else COLOURS['outline'],
                            3.0 if hovered else 1.5))
        painter.setBrush(QBrush(colour))
        painter.drawPolygon(QPolygonF([self.to_widget(*corners[i]) for i in (0, 1, 3, 2)]))
        reach = self._config.robot.bumper_offset
        painter.setPen(QPen(COLOURS['border'], 2.0))
        painter.drawLine(
            self.to_widget(pose.x, pose.y),
            self.to_widget(pose.x + reach * math.cos(pose.theta),
                           pose.y + reach * math.sin(pose.theta)),
        )

    def _draw_handle(self, painter: QPainter, pose: Pose) -> None:
        grip = self.handle(pose)
        painter.setPen(QPen(COLOURS['hover'], 2.0))
        painter.drawLine(self.to_widget(pose.x, pose.y), grip)
        painter.setBrush(QBrush(QColor('white')))
        painter.drawEllipse(grip, HANDLE_RADIUS_PX, HANDLE_RADIUS_PX)

    def _label(self, painter: QPainter, name: str, pose: Pose, shown: bool) -> None:
        if not shown:
            return
        anchor = self.to_widget(pose.x, pose.y)
        plate = QRectF(painter.fontMetrics().boundingRect(name).adjusted(-6, -2, 6, 2))
        plate.moveBottomLeft(QPointF(anchor.x() + 14.0, anchor.y() - 10.0))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(COLOURS['plate']))
        painter.drawRoundedRect(plate, plate.height() / 2.0, plate.height() / 2.0)
        painter.setPen(QPen(COLOURS['plate_ink']))
        painter.drawText(plate, Qt.AlignmentFlag.AlignCenter, name)

    def _marker(
        self, painter: QPainter, label: str, pose: Pose, rank: int, focused: bool,
    ) -> None:
        centre = self.to_widget(pose.x, pose.y)
        centre = QPointF(centre.x() - 16.0 + rank * 2.2 * MARKER_RADIUS_PX, centre.y() + 14.0)
        painter.save()
        radius = MARKER_RADIUS_PX * (1.25 if focused else 1.0)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(QColor(0, 0, 0, 90)))
        painter.drawEllipse(QPointF(centre.x() + 1.0, centre.y() + 1.5), radius, radius)
        painter.setPen(QPen(QColor('white'), 2.0))
        painter.setBrush(QBrush(COLOURS['focus'] if focused else COLOURS['route']))
        painter.drawEllipse(centre, radius, radius)
        font = painter.font()
        font.setBold(True)
        painter.setFont(font)
        painter.drawText(
            QRectF(centre.x() - radius, centre.y() - radius, 2 * radius, 2 * radius),
            Qt.AlignmentFlag.AlignCenter, label)
        painter.restore()
