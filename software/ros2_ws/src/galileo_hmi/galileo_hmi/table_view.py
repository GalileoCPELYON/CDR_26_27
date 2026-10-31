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

"""Top view of the table with the robot where it believes it is."""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

from galileo_config import Pose, ProjectConfig
from galileo_config.field_svg import initial_layout_svg
from galileo_hmi.screen_model import Place, ScanSnapshot
from python_qt_binding.QtCore import QPointF, QRectF, Qt
from python_qt_binding.QtGui import (
    QBrush,
    QColor,
    QImage,
    QPainter,
    QPen,
    QPixmap,
    QPolygonF,
)
from python_qt_binding.QtSvg import QSvgRenderer
from python_qt_binding.QtWidgets import QWidget


MARGIN_PX = 6.0
TABLE_COLOUR = '#4f7d45'
BORDER_COLOUR = '#262626'
ZONE_COLOURS = {'yellow': QColor(253, 216, 53, 150), 'blue': QColor(30, 136, 229, 150)}
ROBOT_COLOUR = QColor(255, 255, 255, 210)
STALE_COLOUR = QColor(158, 158, 158, 210)
BOUNDS_COLOUR = '#c62828'
SCAN_COLOUR = '#d500f9'
ROUTE_COLOUR = '#ff1744'
PLACE_COLOUR = QColor(255, 255, 255, 110)
MARKER_RADIUS = 9.0

Triple = Tuple[float, float, float]


def fit_table(
    width_px: float, height_px: float, length_x: float, width_y: float,
) -> Tuple[float, float, float]:
    """Return the scale and offsets placing the whole table in the widget."""
    scale = max(0.0, min(
        (width_px - 2.0 * MARGIN_PX) / length_x,
        (height_px - 2.0 * MARGIN_PX) / width_y,
    ))
    return (
        scale,
        (width_px - length_x * scale) / 2.0,
        (height_px - width_y * scale) / 2.0,
    )


def scan_points(
    estimate: Triple, mount: Pose, scan: ScanSnapshot,
) -> List[Tuple[float, float]]:
    """Place every valid return on the table, seen from the estimated pose."""
    x, y, theta = estimate
    # Sensor origin and heading on the table: the mount is planar in the
    # footprint frame, whatever its height.
    origin_x = x + mount.x * math.cos(theta) - mount.y * math.sin(theta)
    origin_y = y + mount.x * math.sin(theta) + mount.y * math.cos(theta)
    heading = theta + mount.theta
    points = []
    for index, distance in enumerate(scan.ranges):
        if not (math.isfinite(distance) and scan.range_min <= distance <= scan.range_max):
            continue
        bearing = heading + scan.angle_min + index * scan.angle_increment
        points.append((
            origin_x + distance * math.cos(bearing),
            origin_y + distance * math.sin(bearing),
        ))
    return points


class TableView(QWidget):
    """Draw the estimated pose only: the screen never sees the real robot."""

    def __init__(self, config: ProjectConfig, table_image: str = '') -> None:
        super().__init__()
        self.setMinimumSize(240, 160)
        self._config = config
        self.initial_layout_visible = False
        self._layout_renderer = QSvgRenderer(initial_layout_svg(
            config.field.game_map, config.field.length_x, config.field.width_y,
        ))
        image = QImage(table_image) if table_image else QImage()
        self._image: Optional[QImage] = None if image.isNull() else image
        # The table only changes on resize; each pose then costs one blit.
        self._background: Optional[QPixmap] = None
        self._estimate: Optional[Triple] = None
        self._bounds: Optional[Triple] = None
        self._valid = False
        self._footprint: Optional[Tuple[Tuple[float, float], ...]] = None
        self._scan: Optional[ScanSnapshot] = None
        self._places: Tuple[Place, ...] = ()
        self._route: Tuple[Place, ...] = ()
        self._overlay = False
        lidar = config.robot.lidar
        self._mount = Pose(lidar['x'], lidar['y'], lidar['yaw'])

    @property
    def estimate(self) -> Optional[Triple]:
        """Return the pose currently drawn, if any."""
        return self._estimate

    def show_estimate(
        self, estimate: Optional[Triple], bounds: Optional[Triple], valid: bool,
        scan: Optional[ScanSnapshot] = None,
        footprint: Optional[Tuple[Tuple[float, float], ...]] = None,
    ) -> None:
        """Draw a new estimate; an unchanged one costs nothing."""
        state = (estimate, bounds, valid, scan, footprint)
        if state == (self._estimate, self._bounds, self._valid, self._scan, self._footprint):
            return
        self._estimate, self._bounds, self._valid, self._scan, self._footprint = state
        self.update()

    @property
    def overlay_visible(self) -> bool:
        """Return whether the strategy is drawn over the table."""
        return self._overlay

    def set_overlay_visible(self, visible: bool) -> None:
        """Show or hide the strategy; the operator's choice, not a state."""
        if visible != self._overlay:
            self._overlay = visible
            self.update()

    def set_initial_layout_visible(self, visible: bool) -> None:
        """Show the initial plan, never substitute it for live observations."""
        if visible != self.initial_layout_visible:
            self.initial_layout_visible = visible
            self._background = None
            self.update()

    def show_strategy(self, places: Tuple[Place, ...], route: Tuple[Place, ...]) -> None:
        """Keep the chosen theme's geometry; an unchanged one costs nothing."""
        if (places, route) != (self._places, self._route):
            self._places, self._route = places, route
            if self._overlay:
                self.update()

    def to_widget(self, x: float, y: float) -> QPointF:
        """Map a table point to widget pixels, table y pointing up."""
        field = self._config.field
        scale, left, top = fit_table(self.width(), self.height(), field.length_x, field.width_y)
        return QPointF(left + x * scale, top + (field.width_y - y) * scale)

    def resizeEvent(self, event: object) -> None:  # noqa: N802 (Qt override)
        self._background = None
        super().resizeEvent(event)

    def paintEvent(self, _event: object) -> None:  # noqa: N802 (Qt override)
        if self._background is None:
            self._background = self._render_background()
        painter = QPainter(self)
        painter.drawPixmap(0, 0, self._background)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        if self._overlay:
            self._draw_strategy(painter)
        if self._estimate is None:
            painter.drawText(
                QRectF(self.rect()), Qt.AlignmentFlag.AlignCenter, 'Pose inconnue',
            )
        else:
            if self._scan is not None:
                self._draw_scan(painter, self._estimate, self._scan)
            self._draw_robot(painter, self._estimate)
        painter.end()

    def _table_rect(self) -> QRectF:
        field = self._config.field
        return QRectF(self.to_widget(0.0, field.width_y), self.to_widget(field.length_x, 0.0))

    def _render_background(self) -> QPixmap:
        pixmap = QPixmap(self.size())
        pixmap.fill(self.palette().color(self.backgroundRole()))
        painter = QPainter(pixmap)
        table = self._table_rect()
        if self._image is not None:
            # Scaled once per resize here, never on each pose.
            painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            painter.drawImage(table, self._image)
        else:
            painter.fillRect(table, QColor(TABLE_COLOUR))
            for side, colour in ZONE_COLOURS.items():
                zone = self._config.field.start_zone(side)
                painter.fillRect(
                    QRectF(self.to_widget(zone.x_min, zone.y_max),
                           self.to_widget(zone.x_max, zone.y_min)),
                    colour,
                )
        if self.initial_layout_visible:
            self._layout_renderer.render(painter, table)
        painter.setPen(QPen(QColor(BORDER_COLOUR), 3.0))
        painter.drawRect(table)
        painter.end()
        return pixmap

    def _draw_robot(self, painter: QPainter, estimate: Triple) -> None:
        x, y, theta = estimate
        if self._footprint is not None:
            # As the HAL publishes it: a held stack shows on the plate (ADR-047).
            cosine, sine = math.cos(theta), math.sin(theta)
            outline = QPolygonF([
                self.to_widget(x + cosine * along - sine * across,
                               y + sine * along + cosine * across)
                for along, across in self._footprint])
        else:
            # footprint_corners lists front-left, front-right, rear-left, rear-right.
            corners = self._config.robot.footprint_corners(Pose(x, y, theta))
            outline = QPolygonF([self.to_widget(*corners[i]) for i in (0, 1, 3, 2)])
        painter.setPen(QPen(QColor(BORDER_COLOUR), 2.0))
        painter.setBrush(QBrush(ROBOT_COLOUR if self._valid else STALE_COLOUR))
        painter.drawPolygon(outline)
        reach = self._config.robot.bumper_offset
        painter.drawLine(
            self.to_widget(x, y),
            self.to_widget(x + reach * math.cos(theta), y + reach * math.sin(theta)),
        )
        if self._bounds is not None:
            # Error envelope around the reference point, in table axes, drawn
            # last so the chassis never hides it.
            bound_x, bound_y, _ = self._bounds
            painter.setPen(QPen(QColor(BOUNDS_COLOUR), 1.5, Qt.PenStyle.DashLine))
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawRect(QRectF(self.to_widget(x - bound_x, y + bound_y),
                                    self.to_widget(x + bound_x, y - bound_y)))

    def _draw_scan(self, painter: QPainter, estimate: Triple, scan: ScanSnapshot) -> None:
        pen = QPen(QColor(SCAN_COLOUR), 3.0)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        painter.setPen(pen)
        # One call for the whole revolution.
        painter.drawPoints(QPolygonF([
            self.to_widget(x, y) for x, y in scan_points(estimate, self._mount, scan)
        ]))

    def _draw_strategy(self, painter: QPainter) -> None:
        # Places first, faint, so the route and the robot stay readable.
        for name, (x, y, theta) in self._places:
            corners = self._config.robot.footprint_corners(Pose(x, y, theta))
            painter.setPen(QPen(QColor(BORDER_COLOUR), 1.0, Qt.PenStyle.DotLine))
            painter.setBrush(QBrush(PLACE_COLOUR))
            painter.drawPolygon(QPolygonF([self.to_widget(*corners[i]) for i in (0, 1, 3, 2)]))
            # A light plate keeps the name readable on the dark table areas.
            anchor = self.to_widget(x, y)
            plate = painter.fontMetrics().boundingRect(name).adjusted(-3, -1, 3, 1)
            corner = QPointF(anchor.x() + MARKER_RADIUS + 2.0, anchor.y() - 2.0)
            plate.moveBottomLeft(corner.toPoint())
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QBrush(QColor(255, 255, 255, 200)))
            painter.drawRoundedRect(QRectF(plate), 3.0, 3.0)
            painter.setPen(QPen(QColor(BORDER_COLOUR)))
            painter.drawText(QRectF(plate), Qt.AlignmentFlag.AlignCenter, name)
        if len(self._route) > 1:
            painter.setPen(QPen(QColor(ROUTE_COLOUR), 3.0, Qt.PenStyle.DashLine))
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawPolyline(QPolygonF([
                self.to_widget(x, y) for _, (x, y, _) in self._route
            ]))
        # Numbered stops, the start pose being stop zero.
        for index, (_, (x, y, _)) in enumerate(self._route[1:], start=1):
            centre = self.to_widget(x, y)
            painter.setPen(QPen(QColor('white'), 1.5))
            painter.setBrush(QBrush(QColor(ROUTE_COLOUR)))
            painter.drawEllipse(centre, MARKER_RADIUS, MARKER_RADIUS)
            painter.drawText(
                QRectF(centre.x() - MARKER_RADIUS, centre.y() - MARKER_RADIUS,
                       2 * MARKER_RADIUS, 2 * MARKER_RADIUS),
                Qt.AlignmentFlag.AlignCenter, str(index),
            )
