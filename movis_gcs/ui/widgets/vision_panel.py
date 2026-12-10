"""Left operational panel: single switchable viewport (ARENA MAP / CAMERA) + compact bottom pose bar."""

from __future__ import annotations

import math

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from movis_gcs.comms.ros_codecs import (
    OCC_COLOR_FREE,
    OCC_COLOR_OCCUPIED,
    OCC_COLOR_UNKNOWN,
)
from movis_gcs.core.config_schema import GcsConfig
from movis_gcs.core.telemetry_models import (
    CameraFrameData,
    DataStatus,
    OccupancyGridData,
    TelemetrySnapshot,
)
from movis_gcs.ui.design_system import PALETTE


class ArenaMapWidget(QWidget):
    """Lightweight 2D Arena Map (M2 fixed_world) OR SLAM OccupancyGrid (CAC 2026 slam_map)."""

    def __init__(self, config: GcsConfig, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._cfg = config
        self._snap: TelemetrySnapshot | None = None
        self._grid: OccupancyGridData | None = None
        self._grid_bytes: bytes | None = None
        self._grid_qimage: QImage | None = None
        self._last_grid_seq: int = -1
        self._last_render_key: tuple | None = None
        self.setMinimumSize(360, 260)

    @property
    def is_slam_mode(self) -> bool:
        return bool(
            self._cfg.ros_simulation is not None
            and self._cfg.ros_simulation.arena_frame_mode == "slam_map"
        )

    @property
    def map_caption(self) -> str:
        snap = self._snap
        if self.is_slam_mode:
            if snap and snap.is_mock_session:
                return "SLAM MAP (MAP FRAME — NOT ARENA-FIXED) · OFFLINE MOCK"
            if self._grid is not None and self._grid.status.is_active and self._grid.width > 0:
                return (
                    f"SLAM MAP ({self._grid.frame_id.upper()} FRAME — NOT ARENA-FIXED) · "
                    f"/map ({self._grid.width}x{self._grid.height} @ {self._grid.resolution:.2f}m)"
                )
            return "SLAM MAP (MAP FRAME — NOT ARENA-FIXED) · /map UNAVAILABLE"
        if snap and not snap.is_mock_session and snap.odometry.status == DataStatus.SIMULATION_LIVE:
            loc_init = snap.ros_diagnostics.localization_initialized
            loc_tag = (
                "LOC: FIXED"
                if loc_init is True
                else "LOC: SEARCHING"
                if loc_init is False
                else "LOC: ODOM"
            )
            return f"ARENA MAP · SIMULATION LIVE ({snap.odometry.frame_id.upper()}) · {loc_tag}"
        if snap and not snap.is_mock_session:
            return "ARENA MAP · SIMULATION DISCONNECTED"
        return "ARENA MAP · OFFLINE MOCK PLACEHOLDER"

    def set_config(self, config: GcsConfig) -> None:
        self._cfg = config
        self._grid = None
        self._grid_bytes = None
        self._grid_qimage = None
        self._last_grid_seq = -1
        self._last_render_key = None
        self.update()

    def update_snapshot(
        self, snap: TelemetrySnapshot, grid: OccupancyGridData | None = None
    ) -> None:
        if grid is not None and grid.seq != self._last_grid_seq:
            self._last_grid_seq = grid.seq
            self._grid = grid
            if (
                grid.status.is_active
                and grid.rgba_bytes is not None
                and grid.width > 0
                and grid.height > 0
                and grid.bytes_per_line == grid.width * 4
                and len(grid.rgba_bytes) == grid.height * grid.bytes_per_line
            ):
                # Hold strong reference to 4-byte-aligned RGBA8888 buffer before constructing QImage
                self._grid_bytes = grid.rgba_bytes
                self._grid_qimage = QImage(
                    self._grid_bytes,
                    grid.width,
                    grid.height,
                    grid.bytes_per_line,
                    QImage.Format.Format_RGBA8888,
                )
            else:
                self._grid_bytes = None
                self._grid_qimage = None

        key = (
            snap.map_version,
            snap.map_grid_seq,
            snap.odometry.status,
            snap.odometry.frame_id,
            snap.is_mock_session,
            snap.ros_diagnostics.localization_initialized,
        )
        self._snap = snap
        if key != self._last_render_key:
            self._last_render_key = key
            self.update()

    def _slam_viewport_rect(self) -> QRectF:
        return QRectF(
            10.0,
            24.0,
            max(60.0, self.width() - 20.0),
            max(60.0, self.height() - 34.0),
        )

    @staticmethod
    def _grid_world_corners(grid: OccupancyGridData) -> list[tuple[float, float]]:
        """Return the 4 OccupancyGrid corners in map coordinates respecting origin_yaw."""
        map_w = grid.width * grid.resolution
        map_h = grid.height * grid.resolution
        c = math.cos(grid.origin_yaw)
        s = math.sin(grid.origin_yaw)
        local_corners = ((0.0, 0.0), (map_w, 0.0), (map_w, map_h), (0.0, map_h))
        return [
            (grid.origin_x + c * u - s * v, grid.origin_y + s * u + c * v)
            for u, v in local_corners
        ]

    def _compute_slam_view(
        self, rect: QRectF, grid: OccupancyGridData
    ) -> tuple[float, float, float]:
        """Compute isotropic metric view center (cx_m, cy_m) and scale (px/m) without over-zooming."""
        corners = self._grid_world_corners(grid)
        xs = [pt[0] for pt in corners]
        ys = [pt[1] for pt in corners]
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        cx_m = 0.5 * (min_x + max_x)
        cy_m = 0.5 * (min_y + max_y)

        # Avoid excessively enlarging small startup maps while preserving equal X/Y metric scale
        span_x = max((max_x - min_x) + 1.0, 9.0)
        span_y = max((max_y - min_y) + 1.0, 6.0)
        scale = min(rect.width() / max(span_x, 1e-6), rect.height() / max(span_y, 1e-6))
        return cx_m, cy_m, scale

    def slam_map_to_px(self, mx: float, my: float) -> QPointF | None:
        """Project a point in map coordinates (m) to widget pixel coordinates for the active SLAM grid."""
        if self._grid is None or self._grid.resolution <= 0.0 or self._grid.width <= 0:
            return None
        rect = self._slam_viewport_rect()
        cx_m, cy_m, scale = self._compute_slam_view(rect, self._grid)
        return QPointF(
            rect.center().x() + (mx - cx_m) * scale,
            rect.center().y() - (my - cy_m) * scale,
        )

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        p.fillRect(self.rect(), QColor(PALETTE["bg_canvas"]))

        if self.is_slam_mode:
            self._paint_slam_map(p)
        else:
            self._paint_fixed_arena(p)
        p.end()

    def _paint_slam_map(self, p: QPainter) -> None:
        """Render RTAB-Map OccupancyGrid strictly in its native map frame (never arena-fixed)."""
        rect = self._slam_viewport_rect()
        p.fillRect(rect, QColor("#0B0F14"))

        snap = self._snap
        grid = self._grid
        if (
            grid is not None
            and self._grid_qimage is not None
            and not self._grid_qimage.isNull()
            and grid.status.is_active
            and grid.resolution > 0.0
        ):
            cx_m, cy_m, scale = self._compute_slam_view(rect, grid)
            cx_px = rect.center().x()
            cy_px = rect.center().y()

            def map_to_px(mx: float, my: float) -> QPointF:
                return QPointF(
                    cx_px + (mx - cx_m) * scale,
                    cy_px - (my - cy_m) * scale,
                )

            map_w_m = grid.width * grid.resolution
            map_h_m = grid.height * grid.resolution
            draw_w = map_w_m * scale
            draw_h = map_h_m * scale

            # Clip ALL map, gridline, origin, and rover overlays strictly to the viewport rect
            p.save()
            p.setClipRect(rect)

            # 1. Draw rotated OccupancyGrid preserving aspect ratio, origin, and origin_yaw
            orig_px = map_to_px(grid.origin_x, grid.origin_y)
            p.save()
            p.translate(orig_px)
            if grid.origin_yaw != 0.0:
                p.rotate(-math.degrees(grid.origin_yaw))
            grid_local_rect = QRectF(0.0, -draw_h, draw_w, draw_h)
            p.drawImage(grid_local_rect, self._grid_qimage)
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.setPen(QPen(QColor("#3A4B63"), 1.0))
            p.drawRect(grid_local_rect)
            p.restore()

            # 2. Subtle 1 m metric grid lines in native map coordinates
            half_w_m = (rect.width() / 2.0) / max(scale, 1e-6)
            half_h_m = (rect.height() / 2.0) / max(scale, 1e-6)
            gx_min = int(math.floor(cx_m - half_w_m))
            gx_max = int(math.ceil(cx_m + half_w_m))
            gy_min = int(math.floor(cy_m - half_h_m))
            gy_max = int(math.ceil(cy_m + half_h_m))

            grid_pen = QPen(QColor(255, 255, 255, 18), 1.0)
            axis_pen = QPen(QColor(255, 255, 255, 38), 1.0, Qt.PenStyle.DashLine)
            for gx in range(gx_min, gx_max + 1):
                px_x = map_to_px(float(gx), 0.0).x()
                p.setPen(axis_pen if gx == 0 else grid_pen)
                p.drawLine(QPointF(px_x, rect.top()), QPointF(px_x, rect.bottom()))
            for gy in range(gy_min, gy_max + 1):
                px_y = map_to_px(0.0, float(gy)).y()
                p.setPen(axis_pen if gy == 0 else grid_pen)
                p.drawLine(QPointF(rect.left(), px_y), QPointF(rect.right(), px_y))

            # 3. Startup map (0, 0) origin crosshair
            o0 = map_to_px(0.0, 0.0)
            p.setPen(QPen(QColor(PALETTE["warn"]), 1.2))
            p.drawLine(QPointF(o0.x() - 7, o0.y()), QPointF(o0.x() + 7, o0.y()))
            p.drawLine(QPointF(o0.x(), o0.y() - 7), QPointF(o0.x(), o0.y() + 7))
            p.setFont(QFont("DejaVu Sans Mono", 7))
            p.drawText(QPointF(o0.x() + 6, o0.y() - 4), f"{grid.frame_id}(0,0)")

            # 4. Plot rover ONLY when odometry/TF frame strictly matches the OccupancyGrid frame
            if (
                snap is not None
                and snap.odometry.status.is_active
                and snap.odometry.frame_id == grid.frame_id
                and snap.odometry.x_m is not None
                and snap.odometry.y_m is not None
                and snap.odometry.yaw_rad is not None
            ):
                arena = self._cfg.arena
                rx, ry, yaw = snap.odometry.x_m, snap.odometry.y_m, snap.odometry.yaw_rad
                c, s = math.cos(yaw), math.sin(yaw)
                f, r, hw = (
                    arena.footprint_front_m,
                    arena.footprint_rear_m,
                    arena.footprint_half_width_m,
                )
                corners = [(f, hw), (f, -hw), (-r, -hw), (-r, hw)]
                poly = QPolygonF(
                    [map_to_px(rx + c * lx - s * ly, ry + s * lx + c * ly) for lx, ly in corners]
                )
                p.setBrush(QBrush(QColor(26, 58, 74, 210)))
                p.setPen(QPen(QColor(PALETTE["accent"]), 1.8))
                p.drawPolygon(poly)
                nose = map_to_px(rx + c * (f + 0.28), ry + s * (f + 0.28))
                p.setPen(QPen(QColor("#E7EDF5"), 1.6))
                p.drawLine(map_to_px(rx, ry), nose)

            # 5. HUD overlays inside clipped viewport: Legend (top-right), Scale bar (bottom-left), +X/+Y triad (bottom-right)
            self._paint_slam_legend(p, rect)
            self._paint_slam_scale_bar(p, rect, scale)
            self._paint_slam_axes_triad(p, rect)

            p.restore()
        else:
            p.setPen(QColor(PALETTE["text_secondary"]))
            p.setFont(QFont("DejaVu Sans", 9))
            if snap is not None and snap.is_mock_session:
                msg = (
                    "SLAM OccupancyGrid Unavailable (Offline Mock Mode)\n"
                    "Switch to ROS 2 Sim Live in Settings to observe /map from rtabmap.launch.py.\n"
                    "SLAM map frame is startup-anchored — never fabricated as arena-fixed."
                )
            else:
                msg = (
                    "SLAM OccupancyGrid Unavailable — Waiting for /map (TRANSIENT_LOCAL)\n"
                    "Launch rtabmap.launch.py to publish RTAB-Map /map.\n"
                    "Map frame is startup-anchored, not arena-fixed ground truth."
                )
            p.drawText(rect, Qt.AlignmentFlag.AlignCenter, msg)

        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.drawRect(rect)

        p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Weight.Bold))
        has_live = (
            grid is not None
            and grid.status.is_active
            and grid.width > 0
            and (snap is None or not snap.is_mock_session)
        )
        p.setPen(QColor(PALETTE["ok"] if has_live else PALETTE["warn"]))
        p.drawText(QPointF(10, 15), self.map_caption)

    @staticmethod
    def _paint_slam_legend(p: QPainter, rect: QRectF) -> None:
        """Compact semantic legend for UNKNOWN, FREE, and OCCUPIED."""
        pill_w = 190.0
        pill_h = 20.0
        box = QRectF(rect.right() - pill_w - 8.0, rect.top() + 8.0, pill_w, pill_h)
        p.setBrush(QBrush(QColor(11, 15, 20, 215)))
        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.drawRoundedRect(box, 3.0, 3.0)

        p.setFont(QFont("DejaVu Sans Mono", 7, QFont.Weight.DemiBold))
        items = (
            ("UNKNOWN", OCC_COLOR_UNKNOWN),
            ("FREE", OCC_COLOR_FREE),
            ("OCCUPIED", OCC_COLOR_OCCUPIED),
        )
        x = box.left() + 8.0
        cy = box.center().y()
        for label, rgba in items:
            p.setBrush(QBrush(QColor(rgba[0], rgba[1], rgba[2])))
            p.setPen(QPen(QColor("#3B4C63"), 0.8))
            p.drawRect(QRectF(x, cy - 4.0, 8.0, 8.0))
            p.setPen(QColor(PALETTE["text_secondary"]))
            p.drawText(QPointF(x + 11.0, cy + 3.0), label)
            x += 11.0 + len(label) * 5.6 + 9.0

    @staticmethod
    def _paint_slam_scale_bar(p: QPainter, rect: QRectF, scale: float) -> None:
        """Draw an exact 1.0 m scale bar in the bottom-left of the SLAM viewport."""
        bar_px = max(12.0, 1.0 * scale)
        x0 = rect.left() + 12.0
        y0 = rect.bottom() - 14.0
        box = QRectF(x0 - 6.0, y0 - 15.0, bar_px + 14.0, 22.0)
        p.setBrush(QBrush(QColor(11, 15, 20, 205)))
        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.drawRoundedRect(box, 3.0, 3.0)

        p.setPen(QPen(QColor(PALETTE["text_primary"]), 1.5))
        p.drawLine(QPointF(x0, y0), QPointF(x0 + bar_px, y0))
        p.drawLine(QPointF(x0, y0 - 4.0), QPointF(x0, y0 + 2.0))
        p.drawLine(QPointF(x0 + bar_px, y0 - 4.0), QPointF(x0 + bar_px, y0 + 2.0))
        p.setFont(QFont("DejaVu Sans Mono", 7, QFont.Weight.DemiBold))
        p.drawText(QRectF(x0, y0 - 14.0, bar_px, 11.0), Qt.AlignmentFlag.AlignCenter, "1.0 m")

    @staticmethod
    def _paint_slam_axes_triad(p: QPainter, rect: QRectF) -> None:
        """Draw compact +X (right) / +Y (up) orientation indicator in map coordinates."""
        arm = 22.0
        ox = rect.right() - 48.0
        oy = rect.bottom() - 16.0
        box = QRectF(ox - 10.0, oy - arm - 14.0, arm + 32.0, arm + 22.0)
        p.setBrush(QBrush(QColor(11, 15, 20, 205)))
        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.drawRoundedRect(box, 3.0, 3.0)

        p.setFont(QFont("DejaVu Sans Mono", 7, QFont.Weight.Bold))
        # +X axis (right)
        p.setPen(QPen(QColor("#E06C75"), 1.5))
        p.drawLine(QPointF(ox, oy), QPointF(ox + arm, oy))
        p.drawText(QPointF(ox + arm + 2.0, oy + 3.0), "+X")
        # +Y axis (up)
        p.setPen(QPen(QColor("#56B688"), 1.5))
        p.drawLine(QPointF(ox, oy), QPointF(ox, oy - arm))
        p.drawText(QPointF(ox - 5.0, oy - arm - 3.0), "+Y")

    def _paint_fixed_arena(self, p: QPainter) -> None:
        arena = self._cfg.arena
        margin_x = 18.0
        top_pad = 24.0
        bot_pad = 12.0
        avail_w = max(80.0, self.width() - 2 * margin_x)
        avail_h = max(60.0, self.height() - top_pad - bot_pad)
        scale = min(avail_w / arena.length_m, avail_h / arena.width_m)

        draw_w = arena.length_m * scale
        draw_h = arena.width_m * scale
        ox = (self.width() - draw_w) / 2.0
        oy = top_pad + (avail_h - draw_h) / 2.0

        def world_to_px(wx: float, wy: float) -> QPointF:
            return QPointF(
                ox + (wx + arena.length_m / 2.0) * scale,
                oy + (arena.width_m / 2.0 - wy) * scale,
            )

        arena_rect = QRectF(ox, oy, draw_w, draw_h)
        p.fillRect(arena_rect, QColor("#10161F"))

        # Subtle 1 m grid
        p.setPen(QPen(QColor("#1A2330"), 1.0))
        for gx in range(-4, 5):
            p.drawLine(
                world_to_px(gx, -arena.width_m / 2.0),
                world_to_px(gx, arena.width_m / 2.0),
            )
        for gy in range(-2, 3):
            p.drawLine(
                world_to_px(-arena.length_m / 2.0, gy),
                world_to_px(arena.length_m / 2.0, gy),
            )

        # Zone dividers & labels
        p.setFont(QFont("DejaVu Sans", 8, QFont.Weight.DemiBold))
        zone_labels = {
            "starting": "START",
            "obstacle": "OBSTACLE",
            "excavation": "EXCAVATION",
            "construction": "CONST.",
        }
        for z_key, (x0, x1) in arena.zones.items():
            tl = world_to_px(x0, arena.width_m / 2.0)
            br = world_to_px(x1, -arena.width_m / 2.0)
            if x0 > -arena.length_m / 2.0:
                p.setPen(QPen(QColor("#2A3A4F"), 1.0, Qt.PenStyle.DashLine))
                p.drawLine(tl, QPointF(tl.x(), br.y()))
            p.setPen(QColor(PALETTE["text_muted"]))
            p.drawText(
                QRectF(tl.x() + 4, tl.y() + 4, max(20.0, br.x() - tl.x() - 8), 16),
                Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignTop,
                zone_labels.get(z_key, z_key.upper()),
            )

        # Berm target rectangle
        bx0 = arena.berm_target_x - arena.berm_target_size_x / 2.0
        by0 = arena.berm_target_y + arena.berm_target_size_y / 2.0
        b_tl = world_to_px(bx0, by0)
        b_br = world_to_px(bx0 + arena.berm_target_size_x, by0 - arena.berm_target_size_y)
        p.setPen(QPen(QColor("#4F6680"), 1.0, Qt.PenStyle.DotLine))
        p.drawRect(QRectF(b_tl, b_br))

        # Arena perimeter border
        p.setPen(QPen(QColor("#364860"), 1.4))
        p.drawRect(arena_rect)

        snap = self._snap
        if snap is not None and snap.odometry.status.is_active:
            if snap.scan_points_xy:
                scan_color = (
                    PALETTE["accent"]
                    if snap.odometry.status == DataStatus.SIMULATION_LIVE
                    else "#475B75"
                )
                p.setBrush(QBrush(QColor(scan_color)))
                p.setPen(Qt.PenStyle.NoPen)
                pt_r = 2.8 if snap.odometry.status == DataStatus.SIMULATION_LIVE else 4.2
                for sx, sy in snap.scan_points_xy:
                    p.drawEllipse(world_to_px(sx, sy), pt_r, pt_r)

            if snap.crater_points_xy:
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.setPen(QPen(QColor(PALETTE["warn"]), 1.2, Qt.PenStyle.DashLine))
                for cx, cy in snap.crater_points_xy:
                    p.drawEllipse(world_to_px(cx, cy), 6.2, 6.2)

            rx = snap.odometry.x_m or 0.0
            ry = snap.odometry.y_m or 0.0
            yaw = snap.odometry.yaw_rad or 0.0
            c, s = math.cos(yaw), math.sin(yaw)
            f, r, hw = (
                arena.footprint_front_m,
                arena.footprint_rear_m,
                arena.footprint_half_width_m,
            )
            corners = [(f, hw), (f, -hw), (-r, -hw), (-r, hw)]
            poly = QPolygonF(
                [world_to_px(rx + c * lx - s * ly, ry + s * lx + c * ly) for lx, ly in corners]
            )
            p.setBrush(QBrush(QColor("#1A3A4A")))
            p.setPen(QPen(QColor(PALETTE["accent"]), 1.8))
            p.drawPolygon(poly)

            nose = world_to_px(rx + c * (f + 0.28), ry + s * (f + 0.28))
            center = world_to_px(rx, ry)
            p.setPen(QPen(QColor("#E7EDF5"), 1.6))
            p.drawLine(center, nose)
        else:
            p.setPen(QColor(PALETTE["text_muted"]))
            p.setFont(QFont("DejaVu Sans", 10))
            msg = (
                "ROVER POSE STALE"
                if (snap and snap.odometry.status == DataStatus.STALE)
                else "ROVER POSE UNAVAILABLE"
            )
            p.drawText(arena_rect, Qt.AlignmentFlag.AlignCenter, msg)

        p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Weight.Bold))
        if snap and not snap.is_mock_session and snap.odometry.status == DataStatus.SIMULATION_LIVE:
            p.setPen(QColor(PALETTE["ok"]))
        elif snap and not snap.is_mock_session:
            p.setPen(QColor(PALETTE["fault"]))
        else:
            p.setPen(QColor(PALETTE["warn"]))
        p.drawText(QPointF(10, 15), self.map_caption)


class CameraFeedWidget(QWidget):
    """Zero-copy camera viewport rendering RGB8 QImage directly with frame-sequence gating."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(360, 260)
        self._frame_bytes: bytes | None = None
        self._qimage: QImage | None = None
        self._frame_meta: str = "CAMERA · OFFLINE MOCK MODE (NO VIDEO STREAM)"
        self._frame_status: DataStatus = DataStatus.MOCK
        self._is_mock_session: bool = True
        self._topic_label: str = "/camera/image"
        self._last_seq: int = -1
        self._last_status: DataStatus | None = None

    @property
    def has_frame(self) -> bool:
        return self._qimage is not None and not self._qimage.isNull()

    def set_expected_topic(self, topic: str) -> None:
        self._topic_label = topic or "/camera/image"

    def update_camera_frame(self, frame: CameraFrameData, is_mock_session: bool) -> None:
        if (
            frame.seq == self._last_seq
            and frame.status == self._last_status
            and is_mock_session == self._is_mock_session
            and (frame.seq > 0 or self._last_seq != -1)
        ):
            return

        self._last_seq = frame.seq
        self._last_status = frame.status
        self._is_mock_session = is_mock_session
        self._frame_status = frame.status
        topic = frame.topic or self._topic_label

        if (
            frame.status == DataStatus.SIMULATION_LIVE
            and frame.rgb_bytes is not None
            and frame.width > 0
            and frame.height > 0
        ):
            self._frame_bytes = frame.rgb_bytes
            self._qimage = QImage(
                self._frame_bytes,
                frame.width,
                frame.height,
                frame.width * 3,
                QImage.Format.Format_RGB888,
            )
            fps_txt = f"{frame.fps:.1f} Hz" if frame.fps is not None else "-- Hz"
            self._frame_meta = (
                f"CAMERA · SIMULATION LIVE · {topic} ({frame.width}x{frame.height} · {fps_txt})"
            )
        else:
            self._qimage = None
            self._frame_bytes = None
            if is_mock_session:
                self._frame_meta = "CAMERA · OFFLINE MOCK MODE (NO VIDEO STREAM)"
            elif frame.status == DataStatus.STALE:
                self._frame_meta = f"CAMERA · STALE ({topic})"
            else:
                self._frame_meta = f"CAMERA · UNAVAILABLE ({topic})"

        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(PALETTE["bg_canvas"]))

        rect = self.rect().adjusted(8, 22, -8, -8)
        p.fillRect(rect, QColor("#0E131B"))

        if (
            self._qimage is not None
            and not self._qimage.isNull()
            and rect.width() > 4
            and rect.height() > 4
        ):
            img_w = self._qimage.width()
            img_h = self._qimage.height()
            scale = min(rect.width() / img_w, rect.height() / img_h)
            tw = int(img_w * scale)
            th = int(img_h * scale)
            tx = rect.left() + (rect.width() - tw) // 2
            ty = rect.top() + (rect.height() - th) // 2
            p.drawImage(QRectF(tx, ty, tw, th), self._qimage)
        else:
            cx, cy = rect.center().x(), rect.center().y()
            p.setPen(QPen(QColor("#283648"), 1.0))
            p.drawLine(cx - 22, cy, cx - 7, cy)
            p.drawLine(cx + 7, cy, cx + 22, cy)
            p.drawLine(cx, cy - 22, cx, cy - 7)
            p.drawLine(cx, cy + 7, cx, cy + 22)
            p.setFont(QFont("DejaVu Sans", 10))
            p.setPen(QColor(PALETTE["text_secondary"]))
            sub = (
                "\n\n\nOffline Mock Mode · Open Settings to connect ROS 2 Sim"
                if self._is_mock_session
                else f"\n\n\nWaiting for {self._topic_label} frames from Gazebo"
            )
            p.drawText(rect, Qt.AlignmentFlag.AlignCenter, sub)

        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.drawRect(rect)

        p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Weight.Bold))
        color = (
            PALETTE["ok"]
            if self._frame_status == DataStatus.SIMULATION_LIVE and self._qimage is not None
            else PALETTE["warn"]
            if self._is_mock_session or self._frame_status == DataStatus.STALE
            else PALETTE["fault"]
        )
        p.setPen(QColor(color))
        p.drawText(rect.left() + 2, 15, self._frame_meta)
        p.end()


# Backward-compatible alias for existing tests / external imports
CameraPlaceholderWidget = CameraFeedWidget


class VisionPanel(QFrame):
    """Single switchable viewport (ARENA MAP default | CAMERA) with persistent bottom pose bar."""

    view_changed = Signal(str)

    def __init__(self, config: GcsConfig, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("SurfacePanel")
        self._cfg = config
        self._view_mode = "map"

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 6, 8, 6)
        layout.setSpacing(6)

        header = QHBoxLayout()
        header.setContentsMargins(2, 0, 2, 0)
        header.setSpacing(6)

        title = QLabel("OPERATIONAL VIEWPORT")
        title.setObjectName("SectionTitle")
        header.addWidget(title)
        header.addStretch()

        self._mode_buttons: dict[str, QPushButton] = {}
        for mode_key, label in (("camera", "CAMERA"), ("map", "ARENA MAP")):
            btn = QPushButton(label)
            btn.setObjectName("ModeButton")
            btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            btn.setFixedHeight(24)
            btn.setMinimumWidth(86)
            btn.setProperty("active", "true" if mode_key == "map" else "false")
            btn.clicked.connect(lambda _=False, m=mode_key: self.set_view_mode(m))
            self._mode_buttons[mode_key] = btn
            header.addWidget(btn)

        layout.addLayout(header)

        self._stack = QStackedWidget()
        self.arena_widget = ArenaMapWidget(config)
        self.camera_widget = CameraFeedWidget()
        self._apply_camera_topic(config)
        self._idx_map = self._stack.addWidget(self.arena_widget)
        self._idx_cam = self._stack.addWidget(self.camera_widget)
        self._stack.setCurrentIndex(self._idx_map)
        layout.addWidget(self._stack, 1)

        footer_frame = QFrame()
        footer_frame.setObjectName("SubPanel")
        footer_frame.setFixedHeight(26)
        footer = QHBoxLayout(footer_frame)
        footer.setContentsMargins(8, 2, 8, 2)
        footer.setSpacing(10)

        self._pose_label = QLabel("POSE: N/A")
        self._pose_label.setObjectName("MonoValue")
        self._loc_label = QLabel("LOC: N/A")
        self._loc_label.setObjectName("MonoMuted")
        self._loc_label.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)

        footer.addWidget(self._pose_label, 1)
        footer.addWidget(self._loc_label)
        layout.addWidget(footer_frame)

        self._last_pose_txt: str = ""
        self._last_loc_txt: str = ""
        self._last_loc_color: str = ""

    def _apply_camera_topic(self, config: GcsConfig) -> None:
        if config.ros_simulation and "camera_image" in config.ros_simulation.subscriptions:
            self.camera_widget.set_expected_topic(config.ros_simulation.subscriptions["camera_image"])
        else:
            self.camera_widget.set_expected_topic("/camera/image")

    @property
    def view_mode(self) -> str:
        return self._view_mode

    @property
    def camera_button(self) -> QPushButton:
        return self._mode_buttons["camera"]

    @property
    def map_button(self) -> QPushButton:
        return self._mode_buttons["map"]

    def set_view_mode(self, mode: str) -> None:
        if mode not in ("camera", "map"):
            return
        if mode == self._view_mode:
            return
        self._view_mode = mode
        self._stack.setCurrentIndex(self._idx_cam if mode == "camera" else self._idx_map)
        for key, btn in self._mode_buttons.items():
            active = "true" if key == mode else "false"
            if btn.property("active") != active:
                btn.setProperty("active", active)
                btn.style().unpolish(btn)
                btn.style().polish(btn)
        self.view_changed.emit(mode)

    def apply_config(self, config: GcsConfig) -> None:
        self._cfg = config
        self.arena_widget.set_config(config)
        self._apply_camera_topic(config)

    def update_status_bar(self, snap: TelemetrySnapshot) -> None:
        odom = snap.odometry
        if (
            odom.status.is_active
            and odom.x_m is not None
            and odom.y_m is not None
            and odom.yaw_rad is not None
        ):
            tag = odom.status.short_tag
            pose_txt = (
                f"POSE [{tag} · {odom.frame_id}]: "
                f"X {odom.x_m:+.2f} m   Y {odom.y_m:+.2f} m   "
                f"HDG {math.degrees(odom.yaw_rad):+5.1f}°"
            )
        elif odom.status == DataStatus.STALE:
            pose_txt = "POSE: STALE"
        else:
            pose_txt = "POSE: N/A"

        if pose_txt != self._last_pose_txt:
            self._pose_label.setText(pose_txt)
            self._last_pose_txt = pose_txt

        diag = snap.ros_diagnostics
        is_3d_lidar = (
            diag.lidar_mode == "cloud_3d"
            or (self._cfg.ros_simulation is not None and self._cfg.ros_simulation.lidar_mode == "cloud_3d")
        )

        if is_3d_lidar and not snap.is_mock_session:
            frame_tag = odom.frame_id.upper() if odom.status.is_active else "N/A"
            if diag.lidar_cloud_points is not None:
                loc_txt = (
                    f"FRAME: {frame_tag}  |  3D LIDAR {diag.lidar_cloud_points} pts "
                    f"({diag.lidar_cloud_frame_id}) · 3D VIEW PENDING"
                )
                loc_col = PALETTE["accent"]
            else:
                loc_txt = f"FRAME: {frame_tag}  |  3D LIDAR: N/A"
                loc_col = PALETTE["text_muted"]
        elif snap.is_mock_session and odom.status.is_active:
            pts = len(snap.scan_points_xy)
            crt = len(snap.crater_points_xy)
            loc_txt = f"LOC: MOCK  |  LIDAR {pts} pts  |  CRATERS {crt}"
            loc_col = PALETTE["warn"]
        elif odom.status == DataStatus.SIMULATION_LIVE:
            pts = len(snap.scan_points_xy)
            crt = len(snap.crater_points_xy)
            loc_init = diag.localization_initialized
            loc_state = "FIXED" if loc_init is True else "SEARCHING" if loc_init is False else odom.frame_id.upper()
            loc_txt = f"LOC: {loc_state}  |  LIDAR {pts} pts  |  CRATERS {crt}"
            loc_col = PALETTE["ok"] if loc_state == "FIXED" else PALETTE["accent"]
        elif odom.status == DataStatus.STALE:
            loc_txt = "LOC: STALE"
            loc_col = PALETTE["warn"]
        else:
            loc_txt = "LOC: UNAVAILABLE"
            loc_col = PALETTE["text_muted"]

        if loc_txt != self._last_loc_txt:
            self._loc_label.setText(loc_txt)
            self._last_loc_txt = loc_txt
        if loc_col != self._last_loc_color:
            self._loc_label.setStyleSheet(
                f"font-family: 'JetBrains Mono', 'DejaVu Sans Mono', monospace; "
                f"font-size: 10px; font-weight: 600; color: {loc_col}; background: transparent;"
            )
            self._last_loc_color = loc_col

    def update_map(
        self, snap: TelemetrySnapshot, grid: OccupancyGridData | None = None
    ) -> None:
        self.update_status_bar(snap)
        if self._view_mode == "map" and self.arena_widget.isVisible():
            self.arena_widget.update_snapshot(snap, grid)

    def update_camera(self, frame: CameraFrameData, is_mock_session: bool) -> None:
        if self._view_mode == "camera" and self.camera_widget.isVisible():
            self.camera_widget.update_camera_frame(frame, is_mock_session)
