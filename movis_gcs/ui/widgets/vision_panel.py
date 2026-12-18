"""Left operational panel: single switchable viewport (ARENA MAP / CAMERA) + compact bottom pose bar.

Phase A & B upgrades:
- Stable non-jumping SLAM viewport (bounds expansion never recenters the map under the rover).
- Interactive zoom (mouse wheel + +/- buttons), pan (left-drag), and Reset View.
- Two-layer cached OccupancyGrid QPixmap rendering so rover motion never re-rasterizes the map.
- Distinct semantic palette for Unknown, Free, Occupied, Rover footprint, Heading arrow, and Trajectory.
- Live SLAM coverage metrics, metric grid with coordinate ticks, dynamic scale bar, +X/+Y triad, and legend.
- Honest coordinate-frame separation: uses real `arena -> map` TF when available, otherwise keeps the
  Competition Arena Reference Schematic clearly separated and labeled as unaligned (never uses ground truth).
"""

from __future__ import annotations

import math
import time

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import (
    QBrush,
    QColor,
    QFont,
    QImage,
    QMouseEvent,
    QPainter,
    QPainterPath,
    QPen,
    QPixmap,
    QPolygonF,
    QWheelEvent,
)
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
    COSTMAP_COLOR_FREE,
    COSTMAP_COLOR_INFL_HIGH,
    COSTMAP_COLOR_LETHAL,
    COSTMAP_COLOR_UNKNOWN,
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

# Distinct semantic colors for rover overlays (clearly separated from unknown/free/occupied)
COLOR_TRAJECTORY = "#2DD4BF"       # Bright teal trajectory polyline
COLOR_ROVER_FILL = QColor(19, 78, 111, 220)
COLOR_ROVER_OUTLINE = "#38BDF8"    # Crisp sky cyan footprint
COLOR_ROVER_HEADING = "#F8FAFC"    # High-visibility heading arrow

# CAC 2026 rulebook arena schematic geometry (meters, arena origin at SW corner of Start zone)
CAC_ARENA_LEN = 9.0
CAC_ARENA_WID = 5.0
CAC_START_BOX = (0.0, 2.0, 0.0, 2.0)         # (xmin, xmax, ymin, ymax)
CAC_CONSTRUCTION_BOX = (6.4, 9.0, 3.0, 5.0)
CAC_BERM_BOX = (7.7 - 0.75, 7.7 + 0.75, 4.2 - 0.45, 4.2 + 0.45)
CAC_COLUMN = (4.5, 2.5, 0.13)

MIN_ZOOM = 0.25
MAX_ZOOM = 8.0


class ArenaMapWidget(QWidget):
    """Interactive 2D Arena Map (M2 fixed_world) OR Live SLAM OccupancyGrid (CAC 2026 slam_map)."""

    view_state_changed = Signal()

    def __init__(self, config: GcsConfig, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._cfg = config
        self._snap: TelemetrySnapshot | None = None
        self._grid: OccupancyGridData | None = None
        self._grid_bytes: bytes | None = None
        self._grid_qimage: QImage | None = None
        self._last_grid_seq: int = -1
        self._last_render_key: tuple | None = None

        # Cached rendered OccupancyGrid layer (eliminates full-grid rasterization on rover-only moves)
        self._cached_grid_pixmap: QPixmap | None = None
        self._cached_grid_key: tuple | None = None
        self._paint_count: int = 0
        self._grid_rebuild_count: int = 0

        # Independent 2027 map overlay grids (never overwrite primary SLAM /map)
        self._global_costmap: OccupancyGridData | None = None
        self._global_costmap_bytes: bytes | None = None
        self._global_costmap_qimage: QImage | None = None
        self._last_global_costmap_seq: int = -1

        self._local_costmap: OccupancyGridData | None = None
        self._local_costmap_bytes: bytes | None = None
        self._local_costmap_qimage: QImage | None = None
        self._last_local_costmap_seq: int = -1

        self._arena_boundary: OccupancyGridData | None = None
        self._arena_boundary_bytes: bytes | None = None
        self._arena_boundary_qimage: QImage | None = None
        self._last_arena_boundary_seq: int = -1

        # 2027 layer visibility toggles (SLAM MAP primary ON; costmaps opt-in overlays)
        self._layers: dict[str, bool] = {
            "slam_map": True,
            "global_costmap": False,
            "local_costmap": False,
            "arena_boundary": True,
            "craters_tags": True,
            "trajectory": True,
        }

        # Stable interactive viewport state (never auto-recenters when SLAM bounds grow)
        self._view_initialized: bool = False
        self._view_cx_m: float = 0.0
        self._view_cy_m: float = 0.0
        self._view_base_span_x: float = 9.0
        self._view_base_span_y: float = 6.0
        self._zoom_factor: float = 1.0
        self._fixed_pan_x_m: float = 0.0
        self._fixed_pan_y_m: float = 0.0
        self._last_2027_display_frame: str = ""
        self._dragging: bool = False
        self._drag_last_pos: QPointF | None = None

        # Toggleable Competition Arena Reference inset (honestly separated when no arena->map TF)
        self._show_arena_ref: bool = True

        self.setMinimumSize(360, 260)
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.setMouseTracking(False)

    # ------------------------------------------------------------ properties

    @property
    def is_slam_mode(self) -> bool:
        return bool(
            self._cfg.ros_simulation is not None
            and self._cfg.ros_simulation.arena_frame_mode == "slam_map"
        )

    @property
    def zoom_factor(self) -> float:
        return self._zoom_factor

    @property
    def view_center_m(self) -> tuple[float, float]:
        return (self._view_cx_m, self._view_cy_m)

    @property
    def show_arena_reference(self) -> bool:
        return self._show_arena_ref

    @property
    def paint_count(self) -> int:
        return self._paint_count

    @property
    def grid_rebuild_count(self) -> int:
        return self._grid_rebuild_count

    def _has_arena_tf(self) -> bool:
        return bool(
            self._snap is not None
            and self._snap.ros_diagnostics.arena_map_tf_available
            and self._snap.ros_diagnostics.arena_map_tf_pose is not None
        )

    @property
    def map_caption(self) -> str:
        snap = self._snap
        if self.is_slam_mode:
            if snap and snap.is_mock_session:
                return "SLAM MAP (MAP FRAME — NOT ARENA-FIXED) · OFFLINE MOCK"
            if self._grid is not None and self._grid.status.is_active and self._grid.width > 0:
                frame_note = (
                    f"{self._grid.frame_id.upper()} FRAME · TF ALIGNED TO ARENA"
                    if self._has_arena_tf()
                    else f"{self._grid.frame_id.upper()} FRAME — NOT ARENA-FIXED"
                )
                return (
                    f"SLAM MAP ({frame_note}) · "
                    f"/map ({self._grid.width}x{self._grid.height} @ {self._grid.resolution:.2f}m)"
                )
            if self._grid is not None and self._grid.status == DataStatus.STALE:
                return "SLAM MAP (MAP FRAME — NOT ARENA-FIXED) · /map STALE"
            return "SLAM MAP (MAP FRAME — NOT ARENA-FIXED) · /map UNAVAILABLE"
        if self._cfg.arena.layout_version == "2027_2d":
            loc_init = snap.ros_diagnostics.localization_initialized if snap else None
            loc_fixes = snap.ros_diagnostics.localization_fixes if snap else None
            loc_tag = (
                f"LOC: FIXED ({loc_fixes or 0})"
                if loc_init is True
                else "LOC: UNINITIALIZED"
                if loc_init is False
                else "LOC: ODOM"
            )
            has_slam = (
                self._grid is not None
                and self._grid.status.is_active
                and self._grid.width > 0
                and self._grid.resolution > 0.0
            )
            if has_slam and self._grid is not None:
                map_tag = f" · SLAM /map {self._grid.width}x{self._grid.height} @ {self._grid.resolution:.2f}m ({self._grid.frame_id})"
            elif self._grid is not None and self._grid.status == DataStatus.STALE:
                map_tag = " · SLAM /map STALE"
            elif snap and not snap.is_mock_session:
                map_tag = " · SLAM /map WAITING"
            else:
                map_tag = ""
            if snap and not snap.is_mock_session:
                if snap.odometry.status == DataStatus.LIVE:
                    return f"2027 ARENA · PHYSICAL LIVE · {loc_tag}{map_tag}"
                if snap.odometry.status == DataStatus.SIMULATION_LIVE:
                    return f"2027 ARENA · SIM LIVE · {loc_tag}{map_tag}"
                return f"2027 ARENA · DISCONNECTED{map_tag}"
            return "2027 ARENA (9×5m 2D) · OFFLINE MOCK"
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

    # --------------------------------------------------------- view controls

    def set_show_arena_reference(self, enabled: bool) -> None:
        val = bool(enabled)
        if val != self._show_arena_ref:
            self._show_arena_ref = val
            self._last_render_key = None
            self.update()

    def is_layer_enabled(self, key: str) -> bool:
        return bool(self._layers.get(key, False))

    def set_layer_enabled(self, key: str, enabled: bool) -> None:
        if key not in self._layers:
            return
        val = bool(enabled)
        if self._layers[key] != val:
            self._layers[key] = val
            self._last_render_key = None
            self.update()
            self.view_state_changed.emit()

    def zoom_in(self, factor: float = 1.25) -> None:
        self.set_zoom(self._zoom_factor * factor)

    def zoom_out(self, factor: float = 1.25) -> None:
        self.set_zoom(self._zoom_factor / max(factor, 1e-6))

    def set_zoom(self, zoom: float) -> None:
        clamped = max(MIN_ZOOM, min(MAX_ZOOM, float(zoom)))
        if abs(clamped - self._zoom_factor) < 1e-4:
            return
        self._zoom_factor = clamped
        self._invalidate_grid_cache()
        self._last_render_key = None
        self.update()
        self.view_state_changed.emit()

    def pan_by_meters(self, dx_m: float, dy_m: float) -> None:
        if self.is_slam_mode:
            self._view_initialized = True
            self._view_cx_m += float(dx_m)
            self._view_cy_m += float(dy_m)
        else:
            self._fixed_pan_x_m += float(dx_m)
            self._fixed_pan_y_m += float(dy_m)
        self._invalidate_grid_cache()
        self._last_render_key = None
        self.update()
        self.view_state_changed.emit()

    def reset_view(self) -> None:
        """Reset zoom to 1.0x and re-fit view center cleanly to current map/arena bounds."""
        self._zoom_factor = 1.0
        self._fixed_pan_x_m = 0.0
        self._fixed_pan_y_m = 0.0
        self._view_initialized = False
        if self._grid is not None and self._grid.width > 0 and self._grid.resolution > 0.0:
            self._init_slam_view_from_grid(self._grid)
        else:
            self._view_cx_m = 0.0
            self._view_cy_m = 0.0
            self._view_base_span_x = 9.0
            self._view_base_span_y = 6.0
        self._invalidate_grid_cache()
        self._last_render_key = None
        self.update()
        self.view_state_changed.emit()

    def _invalidate_grid_cache(self) -> None:
        self._cached_grid_pixmap = None
        self._cached_grid_key = None

    def set_config(self, config: GcsConfig) -> None:
        self._cfg = config
        self._grid = None
        self._grid_bytes = None
        self._grid_qimage = None
        self._last_grid_seq = -1
        self._global_costmap = None
        self._global_costmap_bytes = None
        self._global_costmap_qimage = None
        self._last_global_costmap_seq = -1
        self._local_costmap = None
        self._local_costmap_bytes = None
        self._local_costmap_qimage = None
        self._last_local_costmap_seq = -1
        self._arena_boundary = None
        self._arena_boundary_bytes = None
        self._arena_boundary_qimage = None
        self._last_arena_boundary_seq = -1
        self._last_render_key = None
        self._zoom_factor = 1.0
        self._fixed_pan_x_m = 0.0
        self._fixed_pan_y_m = 0.0
        self._view_initialized = False
        self._view_cx_m = 0.0
        self._view_cy_m = 0.0
        self._view_base_span_x = 9.0
        self._view_base_span_y = 6.0
        self._invalidate_grid_cache()
        self.update()

    @staticmethod
    def _build_grid_qimage(grid: OccupancyGridData | None) -> tuple[bytes | None, QImage | None]:
        if (
            grid is not None
            and grid.status.is_active
            and grid.rgba_bytes is not None
            and grid.width > 0
            and grid.height > 0
            and grid.bytes_per_line == grid.width * 4
            and len(grid.rgba_bytes) == grid.height * grid.bytes_per_line
        ):
            buf = grid.rgba_bytes
            img = QImage(buf, grid.width, grid.height, grid.bytes_per_line, QImage.Format.Format_RGBA8888)
            return buf, img
        return None, None

    def update_snapshot(
        self,
        snap: TelemetrySnapshot,
        grid: OccupancyGridData | None = None,
        *,
        global_costmap: OccupancyGridData | None = None,
        local_costmap: OccupancyGridData | None = None,
        arena_boundary: OccupancyGridData | None = None,
    ) -> None:
        if grid is not None and grid.seq != self._last_grid_seq:
            self._last_grid_seq = grid.seq
            self._grid = grid
            self._invalidate_grid_cache()
            self._grid_bytes, self._grid_qimage = self._build_grid_qimage(grid)
            if self._grid_qimage is not None:
                # Anchor viewport ONCE on first valid grid so future map growth never jumps/recenters
                if not self._view_initialized:
                    self._init_slam_view_from_grid(grid)
            elif grid.status == DataStatus.UNAVAILABLE:
                self._view_initialized = False

        if global_costmap is not None and global_costmap.seq != self._last_global_costmap_seq:
            self._last_global_costmap_seq = global_costmap.seq
            self._global_costmap = global_costmap
            self._global_costmap_bytes, self._global_costmap_qimage = self._build_grid_qimage(global_costmap)

        if local_costmap is not None and local_costmap.seq != self._last_local_costmap_seq:
            self._last_local_costmap_seq = local_costmap.seq
            self._local_costmap = local_costmap
            self._local_costmap_bytes, self._local_costmap_qimage = self._build_grid_qimage(local_costmap)

        if arena_boundary is not None and arena_boundary.seq != self._last_arena_boundary_seq:
            self._last_arena_boundary_seq = arena_boundary.seq
            self._arena_boundary = arena_boundary
            self._arena_boundary_bytes, self._arena_boundary_qimage = self._build_grid_qimage(arena_boundary)

        key = (
            snap.map_version,
            snap.map_grid_seq,
            snap.global_costmap_seq,
            snap.local_costmap_seq,
            snap.arena_boundary_seq,
            snap.odometry.status,
            snap.odometry.frame_id,
            snap.is_mock_session,
            snap.ros_diagnostics.localization_initialized,
            snap.ros_diagnostics.map_to_odom_tf_available,
            snap.ros_diagnostics.map_to_odom_tf,
            snap.ros_diagnostics.detected_apriltag_ids,
            snap.ros_diagnostics.arena_map_tf_available,
            snap.ros_diagnostics.arena_map_tf_pose,
            len(snap.rover_trajectory_xy),
            self._show_arena_ref,
            tuple(self._layers.items()),
            round(self._zoom_factor, 4),
            round(self._view_cx_m, 4),
            round(self._view_cy_m, 4),
            round(self._fixed_pan_x_m, 4),
            round(self._fixed_pan_y_m, 4),
        )
        self._snap = snap
        if key != self._last_render_key:
            self._last_render_key = key
            self.update()

    # ---------------------------------------------------- mouse interactions

    def wheelEvent(self, event: QWheelEvent) -> None:  # noqa: N802
        delta = event.angleDelta().y()
        if delta == 0:
            event.ignore()
            return
        factor = 1.18 if delta > 0 else (1.0 / 1.18)
        new_zoom = max(MIN_ZOOM, min(MAX_ZOOM, self._zoom_factor * factor))
        if abs(new_zoom - self._zoom_factor) < 1e-4:
            event.accept()
            return

        # Zoom smoothly around mouse cursor in SLAM mode
        if self.is_slam_mode and self._grid is not None and self._grid.resolution > 0.0:
            rect = self._slam_viewport_rect()
            pos = event.position()
            if rect.contains(pos):
                old_cx, old_cy, old_scale = self._compute_slam_view(rect, self._grid)
                mx = old_cx + (pos.x() - rect.center().x()) / max(old_scale, 1e-6)
                my = old_cy - (pos.y() - rect.center().y()) / max(old_scale, 1e-6)
                self._zoom_factor = new_zoom
                _, _, new_scale = self._compute_slam_view(rect, self._grid)
                self._view_cx_m = mx - (pos.x() - rect.center().x()) / max(new_scale, 1e-6)
                self._view_cy_m = my + (pos.y() - rect.center().y()) / max(new_scale, 1e-6)
                self._view_initialized = True
                self._invalidate_grid_cache()
                self._last_render_key = None
                self.update()
                self.view_state_changed.emit()
                event.accept()
                return

        self.set_zoom(new_zoom)
        event.accept()

    def mousePressEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton:
            self._dragging = True
            self._drag_last_pos = event.position()
            self.setCursor(Qt.CursorShape.ClosedHandCursor)
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        if self._dragging and self._drag_last_pos is not None:
            pos = event.position()
            dx_px = pos.x() - self._drag_last_pos.x()
            dy_px = pos.y() - self._drag_last_pos.y()
            self._drag_last_pos = pos
            scale = self._current_px_per_m()
            if scale > 1e-6:
                self.pan_by_meters(-dx_px / scale, dy_px / scale)
            event.accept()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton and self._dragging:
            self._dragging = False
            self._drag_last_pos = None
            self.setCursor(Qt.CursorShape.OpenHandCursor)
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def mouseDoubleClickEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton:
            self.reset_view()
            event.accept()
            return
        super().mouseDoubleClickEvent(event)

    # ------------------------------------------------------- metric geometry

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

    def _init_slam_view_from_grid(self, grid: OccupancyGridData) -> None:
        corners = self._grid_world_corners(grid)
        xs = [pt[0] for pt in corners]
        ys = [pt[1] for pt in corners]
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        self._view_cx_m = 0.5 * (min_x + max_x)
        self._view_cy_m = 0.5 * (min_y + max_y)
        self._view_base_span_x = max((max_x - min_x) + 1.0, 9.0)
        self._view_base_span_y = max((max_y - min_y) + 1.0, 6.0)
        self._view_initialized = True

    def _compute_slam_view(
        self, rect: QRectF, grid: OccupancyGridData
    ) -> tuple[float, float, float]:
        """Compute isotropic metric view center (cx_m, cy_m) and scale (px/m) without recenter jitter."""
        if not self._view_initialized:
            self._init_slam_view_from_grid(grid)
        base_scale = min(
            rect.width() / max(self._view_base_span_x, 1e-6),
            rect.height() / max(self._view_base_span_y, 1e-6),
        )
        scale = base_scale * self._zoom_factor
        return self._view_cx_m, self._view_cy_m, scale

    def _current_px_per_m(self) -> float:
        if self.is_slam_mode:
            rect = self._slam_viewport_rect()
            if self._grid is not None and self._grid.resolution > 0.0 and self._grid.width > 0:
                _, _, scale = self._compute_slam_view(rect, self._grid)
                return scale
            return min(rect.width() / 9.0, rect.height() / 6.0) * self._zoom_factor
        arena = self._cfg.arena
        if arena.layout_version == "2027_2d":
            clip_w = max(60.0, self.width() - 16.0)
            clip_h = max(60.0, self.height() - 32.0)
            disp = self._last_2027_display_frame or "map"
            tf_m2o = (
                self._snap.ros_diagnostics.map_to_odom_tf
                if (self._snap is not None and self._snap.ros_diagnostics.map_to_odom_tf_available)
                else None
            )
            _, _, span_x, span_y = self._compute_2027_view_box(disp, self._snap, tf_m2o)
            return min(clip_w / span_x, clip_h / span_y) * self._zoom_factor
        avail_w = max(80.0, self.width() - 36.0)
        avail_h = max(60.0, self.height() - 36.0)
        return min(avail_w / arena.length_m, avail_h / arena.width_m) * self._zoom_factor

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

    # ------------------------------------------------------------- rendering

    def paintEvent(self, event) -> None:  # noqa: N802
        self._paint_count += 1
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        p.fillRect(self.rect(), QColor(PALETTE["bg_canvas"]))

        if self.is_slam_mode:
            self._paint_slam_map(p)
        else:
            self._paint_fixed_arena(p)
        p.end()

    def _ensure_cached_grid_pixmap(
        self, rect: QRectF, grid: OccupancyGridData, cx_m: float, cy_m: float, scale: float
    ) -> QPixmap | None:
        """Render and cache the OccupancyGrid into an offscreen QPixmap; rebuilt only on grid/view changes."""
        if self._grid_qimage is None or self._grid_qimage.isNull():
            return None
        w_px = max(1, int(round(rect.width())))
        h_px = max(1, int(round(rect.height())))
        cache_key = (grid.seq, w_px, h_px, round(cx_m, 4), round(cy_m, 4), round(scale, 4))
        if self._cached_grid_pixmap is not None and self._cached_grid_key == cache_key:
            return self._cached_grid_pixmap

        pm = QPixmap(w_px, h_px)
        pm.fill(Qt.GlobalColor.transparent)
        gp = QPainter(pm)
        gp.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, False)

        cx_local = w_px / 2.0
        cy_local = h_px / 2.0
        orig_x_px = cx_local + (grid.origin_x - cx_m) * scale
        orig_y_px = cy_local - (grid.origin_y - cy_m) * scale
        draw_w = grid.width * grid.resolution * scale
        draw_h = grid.height * grid.resolution * scale

        gp.translate(QPointF(orig_x_px, orig_y_px))
        if grid.origin_yaw != 0.0:
            gp.rotate(-math.degrees(grid.origin_yaw))
        grid_local_rect = QRectF(0.0, -draw_h, draw_w, draw_h)
        gp.drawImage(grid_local_rect, self._grid_qimage)
        gp.setBrush(Qt.BrushStyle.NoBrush)
        gp.setPen(QPen(QColor("#3A4B63"), 1.0))
        gp.drawRect(grid_local_rect)
        gp.end()

        self._cached_grid_pixmap = pm
        self._cached_grid_key = cache_key
        self._grid_rebuild_count += 1
        return pm

    def _paint_slam_map(self, p: QPainter) -> None:
        """Render RTAB-Map OccupancyGrid strictly in its native map frame (honest TF alignment)."""
        rect = self._slam_viewport_rect()
        p.fillRect(rect, QColor("#080C12"))

        snap = self._snap
        grid = self._grid
        has_grid = (
            grid is not None
            and self._grid_qimage is not None
            and not self._grid_qimage.isNull()
            and grid.status.is_active
            and grid.resolution > 0.0
        )

        # Clip ALL map, gridline, origin, trajectory, rover, and HUD overlays strictly to rect
        p.save()
        p.setClipRect(rect)

        if has_grid and grid is not None:
            cx_m, cy_m, scale = self._compute_slam_view(rect, grid)
            cx_px = rect.center().x()
            cy_px = rect.center().y()

            def map_to_px(mx: float, my: float) -> QPointF:
                return QPointF(
                    cx_px + (mx - cx_m) * scale,
                    cy_px - (my - cy_m) * scale,
                )

            # 1. Blit cached rotated OccupancyGrid pixmap (zero re-rasterization on rover moves!)
            cached_pm = self._ensure_cached_grid_pixmap(rect, grid, cx_m, cy_m, scale)
            if cached_pm is not None:
                p.drawPixmap(rect.topLeft(), cached_pm)

            # 2. Metric grid lines (1 m major, subtle 0.5 m minor when zoomed >= 2x) + axis ticks
            self._paint_slam_metric_grid(p, rect, cx_m, cy_m, scale, map_to_px)

            # 3. If a REAL verified arena -> map TF exists, overlay competition arena zones accurately
            if self._show_arena_ref and self._has_arena_tf() and snap is not None:
                tf_pose = snap.ros_diagnostics.arena_map_tf_pose
                if tf_pose is not None:
                    self._paint_tf_aligned_arena_overlay(p, tf_pose, map_to_px)

            # 4. Startup map (0, 0) origin crosshair
            o0 = map_to_px(0.0, 0.0)
            p.setPen(QPen(QColor(PALETTE["warn"]), 1.3))
            p.drawLine(QPointF(o0.x() - 7, o0.y()), QPointF(o0.x() + 7, o0.y()))
            p.drawLine(QPointF(o0.x(), o0.y() - 7), QPointF(o0.x(), o0.y() + 7))
            p.setFont(QFont("DejaVu Sans Mono", 7))
            p.drawText(QPointF(o0.x() + 6, o0.y() - 4), f"{grid.frame_id}(0,0)")

            # 5. Rover trajectory polyline (strictly frame-matched to grid.frame_id)
            if (
                snap is not None
                and snap.rover_trajectory_frame == grid.frame_id
                and len(snap.rover_trajectory_xy) >= 2
            ):
                self._paint_trajectory(p, snap.rover_trajectory_xy, map_to_px)

            # 6. Rover footprint & heading arrow (strictly frame-matched to grid.frame_id)
            pose_mismatch_msg = ""
            if (
                snap is not None
                and snap.odometry.status.is_active
                and snap.odometry.x_m is not None
                and snap.odometry.y_m is not None
                and snap.odometry.yaw_rad is not None
            ):
                if snap.odometry.frame_id == grid.frame_id:
                    self._paint_rover_marker(
                        p,
                        snap.odometry.x_m,
                        snap.odometry.y_m,
                        snap.odometry.yaw_rad,
                        map_to_px,
                    )
                else:
                    pose_mismatch_msg = (
                        f"ROVER HIDDEN: POSE FRAME '{snap.odometry.frame_id}' ≠ "
                        f"MAP FRAME '{grid.frame_id}' (AWAITING TF)"
                    )

            # 7. HUD overlays: Coverage pill (top-left), Legend (top-right),
            #    Unaligned Arena Reference Inset (bottom-left above scale bar),
            #    Scale bar (bottom-left), +X/+Y triad (bottom-right)
            self._paint_slam_coverage_pill(p, rect, grid, pose_mismatch_msg)
            self._paint_slam_legend(p, rect)
            if self._show_arena_ref and not self._has_arena_tf():
                self._paint_unaligned_arena_inset(p, rect)
            self._paint_slam_scale_bar(p, rect, scale)
            self._paint_slam_axes_triad(p, rect, f"{grid.frame_id.upper()}")
        else:
            # Waiting / Stale / Offline Mock state — still offer Arena Reference Inset for operator clarity
            p.setPen(QColor(PALETTE["text_secondary"]))
            p.setFont(QFont("DejaVu Sans", 9))
            if snap is not None and snap.is_mock_session:
                msg = (
                    "SLAM OccupancyGrid Unavailable (Offline Mock Mode)\n"
                    "Switch to ROS 2 Sim Live in Settings to observe /map from rtabmap.launch.py.\n"
                    "SLAM map frame is startup-anchored — never fabricated as arena-fixed."
                )
            elif grid is not None and grid.status == DataStatus.STALE:
                msg = (
                    "SLAM OccupancyGrid STALE — /map Updates Interrupted\n"
                    "Check rtabmap node status and /map topic health."
                )
            else:
                msg = (
                    "WAITING FOR SLAM /map (TRANSIENT_LOCAL)\n"
                    "Launch rtabmap.launch.py to publish live RTAB-Map OccupancyGrid.\n"
                    "Map frame is spawn-anchored, not arena-fixed ground truth."
                )
            text_rect = QRectF(rect.left() + 12, rect.top() + 20, rect.width() - 24, rect.height() * 0.48)
            p.drawText(text_rect, Qt.AlignmentFlag.AlignCenter, msg)
            if self._show_arena_ref:
                self._paint_unaligned_arena_inset(p, rect)

        p.restore()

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

    def _paint_slam_metric_grid(
        self,
        p: QPainter,
        rect: QRectF,
        cx_m: float,
        cy_m: float,
        scale: float,
        map_to_px,
    ) -> None:
        half_w_m = (rect.width() / 2.0) / max(scale, 1e-6)
        half_h_m = (rect.height() / 2.0) / max(scale, 1e-6)
        step = 1.0 if scale >= 28.0 else 2.0
        gx_min = int(math.floor((cx_m - half_w_m) / step))
        gx_max = int(math.ceil((cx_m + half_w_m) / step))
        gy_min = int(math.floor((cy_m - half_h_m) / step))
        gy_max = int(math.ceil((cy_m + half_h_m) / step))

        # Optional faint 0.5 m sub-grid when zoomed in
        if self._zoom_factor >= 2.0 and scale >= 90.0:
            sub_pen = QPen(QColor(255, 255, 255, 10), 1.0)
            p.setPen(sub_pen)
            sx_min = int(math.floor((cx_m - half_w_m) * 2.0))
            sx_max = int(math.ceil((cx_m + half_w_m) * 2.0))
            sy_min = int(math.floor((cy_m - half_h_m) * 2.0))
            sy_max = int(math.ceil((cy_m + half_h_m) * 2.0))
            for ix in range(sx_min, sx_max + 1):
                if ix % 2 != 0:
                    px_x = map_to_px(ix * 0.5, 0.0).x()
                    p.drawLine(QPointF(px_x, rect.top()), QPointF(px_x, rect.bottom()))
            for iy in range(sy_min, sy_max + 1):
                if iy % 2 != 0:
                    px_y = map_to_px(0.0, iy * 0.5).y()
                    p.drawLine(QPointF(rect.left(), px_y), QPointF(rect.right(), px_y))

        grid_pen = QPen(QColor(255, 255, 255, 22), 1.0)
        axis_pen = QPen(QColor(255, 255, 255, 48), 1.0, Qt.PenStyle.DashLine)
        tick_font = QFont("DejaVu Sans Mono", 6)
        p.setFont(tick_font)

        for ix in range(gx_min, gx_max + 1):
            val = ix * step
            px_x = map_to_px(val, 0.0).x()
            p.setPen(axis_pen if ix == 0 else grid_pen)
            p.drawLine(QPointF(px_x, rect.top()), QPointF(px_x, rect.bottom()))
            if rect.left() + 45.0 < px_x < rect.right() - 60.0:
                p.setPen(QColor(150, 170, 195, 130))
                p.drawText(QPointF(px_x + 2.0, rect.bottom() - 3.0), f"{val:+.0f}m")

        for iy in range(gy_min, gy_max + 1):
            val = iy * step
            px_y = map_to_px(0.0, val).y()
            p.setPen(axis_pen if iy == 0 else grid_pen)
            p.drawLine(QPointF(rect.left(), px_y), QPointF(rect.right(), px_y))
            if rect.top() + 34.0 < px_y < rect.bottom() - 40.0:
                p.setPen(QColor(150, 170, 195, 130))
                p.drawText(QPointF(rect.left() + 4.0, px_y - 2.0), f"{val:+.0f}m")

    def _paint_trajectory(self, p: QPainter, pts_xy: tuple[tuple[float, float], ...], proj_fn) -> None:
        path = QPainterPath()
        p0 = proj_fn(pts_xy[0][0], pts_xy[0][1])
        path.moveTo(p0)
        for tx, ty in pts_xy[1:]:
            path.lineTo(proj_fn(tx, ty))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.setPen(QPen(QColor(COLOR_TRAJECTORY), 2.0, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin))
        p.drawPath(path)
        # Trajectory start dot
        p.setBrush(QBrush(QColor(COLOR_TRAJECTORY)))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawEllipse(p0, 3.0, 3.0)

    def _paint_rover_marker(
        self, p: QPainter, rx: float, ry: float, yaw: float, proj_fn
    ) -> None:
        arena = self._cfg.arena
        c, s = math.cos(yaw), math.sin(yaw)
        f, r, hw = (
            arena.footprint_front_m,
            arena.footprint_rear_m,
            arena.footprint_half_width_m,
        )
        corners = [(f, hw), (f, -hw), (-r, -hw), (-r, hw)]
        poly = QPolygonF(
            [proj_fn(rx + c * lx - s * ly, ry + s * lx + c * ly) for lx, ly in corners]
        )
        p.setBrush(QBrush(COLOR_ROVER_FILL))
        p.setPen(QPen(QColor(COLOR_ROVER_OUTLINE), 2.0))
        p.drawPolygon(poly)

        # Heading shaft + crisp arrowhead
        center = proj_fn(rx, ry)
        tip = proj_fn(rx + c * (f + 0.32), ry + s * (f + 0.32))
        p.setPen(QPen(QColor(COLOR_ROVER_HEADING), 2.0))
        p.drawLine(center, tip)

        head_len = 0.14
        head_w = 0.08
        hl = proj_fn(
            rx + c * (f + 0.32 - head_len) - s * head_w,
            ry + s * (f + 0.32 - head_len) + c * head_w,
        )
        hr = proj_fn(
            rx + c * (f + 0.32 - head_len) + s * head_w,
            ry + s * (f + 0.32 - head_len) - c * head_w,
        )
        p.setBrush(QBrush(QColor(COLOR_ROVER_HEADING)))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawPolygon(QPolygonF([tip, hl, hr]))

    def _paint_tf_aligned_arena_overlay(
        self, p: QPainter, tf_pose: tuple[float, float, float], map_to_px
    ) -> None:
        """Overlay the 9x5m CAC 2026 competition arena accurately ONLY when a real arena->map TF exists."""
        tx, ty, tyaw = tf_pose
        c, s = math.cos(tyaw), math.sin(tyaw)

        def arena_to_px(ax: float, ay: float) -> QPointF:
            mx = tx + c * ax - s * ay
            my = ty + s * ax + c * ay
            return map_to_px(mx, my)

        def draw_box(box: tuple[float, float, float, float], pen: QPen, fill: QColor | None = None) -> None:
            x0, x1, y0, y1 = box
            poly = QPolygonF([arena_to_px(x0, y0), arena_to_px(x1, y0), arena_to_px(x1, y1), arena_to_px(x0, y1)])
            p.setBrush(QBrush(fill) if fill is not None else Qt.BrushStyle.NoBrush)
            p.setPen(pen)
            p.drawPolygon(poly)

        # Outer 9x5m arena wall boundary
        draw_box((0.0, CAC_ARENA_LEN, 0.0, CAC_ARENA_WID), QPen(QColor("#60A5FA"), 1.6, Qt.PenStyle.SolidLine))
        # Mid divider at x = 4.5m
        p.setPen(QPen(QColor("#64748B"), 1.1, Qt.PenStyle.DashLine))
        p.drawLine(arena_to_px(4.5, 0.0), arena_to_px(4.5, CAC_ARENA_WID))
        # Starting zone (0..2, 0..2)
        draw_box(CAC_START_BOX, QPen(QColor("#34D399"), 1.2, Qt.PenStyle.DashLine), QColor(52, 211, 153, 24))
        # Construction zone (6.4..9.0, 3.0..5.0)
        draw_box(CAC_CONSTRUCTION_BOX, QPen(QColor("#FBBF24"), 1.2, Qt.PenStyle.DashLine), QColor(251, 191, 36, 22))
        # Berm target
        draw_box(CAC_BERM_BOX, QPen(QColor("#F59E0B"), 1.5, Qt.PenStyle.DotLine), QColor(245, 158, 11, 35))
        # Central column
        col_pt = arena_to_px(CAC_COLUMN[0], CAC_COLUMN[1])
        p.setBrush(QBrush(QColor("#94A3B8")))
        p.setPen(QPen(QColor("#E2E8F0"), 1.0))
        p.drawEllipse(col_pt, 4.0, 4.0)

    def _paint_unaligned_arena_inset(self, p: QPainter, rect: QRectF) -> None:
        """Render the CAC 2026 9x5m competition schematic cleanly separated (reference only, NO fake rover)."""
        if rect.width() < 340.0 or rect.height() < 230.0:
            return
        card_w = 196.0
        card_h = 122.0
        x0 = rect.left() + 8.0
        y0 = rect.bottom() - card_h - 38.0
        card = QRectF(x0, y0, card_w, card_h)

        p.setBrush(QBrush(QColor(11, 16, 24, 228)))
        p.setPen(QPen(QColor("#3B516E"), 1.1))
        p.drawRoundedRect(card, 4.0, 4.0)

        # Card header explicitly stating unaligned reference
        p.setFont(QFont("DejaVu Sans Mono", 6, QFont.Weight.Bold))
        p.setPen(QColor(PALETTE["warn"]))
        p.drawText(
            QRectF(card.left() + 6.0, card.top() + 3.0, card.width() - 12.0, 12.0),
            Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
            "ARENA REF (9x5m) · UNALIGNED",
        )

        # Inner schematic box preserving 9:5 aspect ratio
        pad_x = 10.0
        inner_top = card.top() + 18.0
        inner_w = card.width() - 2.0 * pad_x
        inner_h = inner_w * (CAC_ARENA_WID / CAC_ARENA_LEN)
        if inner_top + inner_h > card.bottom() - 12.0:
            inner_h = card.bottom() - 12.0 - inner_top
            inner_w = inner_h * (CAC_ARENA_LEN / CAC_ARENA_WID)
        ix = card.left() + (card.width() - inner_w) / 2.0
        iy = inner_top

        def a2p(ax: float, ay: float) -> QPointF:
            return QPointF(
                ix + (ax / CAC_ARENA_LEN) * inner_w,
                iy + (1.0 - ay / CAC_ARENA_WID) * inner_h,
            )

        arena_r = QRectF(ix, iy, inner_w, inner_h)
        p.fillRect(arena_r, QColor("#111926"))

        # Obstacle / Excavation divider (x = 4.5 m)
        p.setPen(QPen(QColor("#334863"), 1.0, Qt.PenStyle.DashLine))
        p.drawLine(a2p(4.5, 0.0), a2p(4.5, 5.0))

        # Start zone (0..2, 0..2)
        s_tl = a2p(CAC_START_BOX[0], CAC_START_BOX[3])
        s_br = a2p(CAC_START_BOX[1], CAC_START_BOX[2])
        p.fillRect(QRectF(s_tl, s_br), QColor(52, 211, 153, 45))
        p.setPen(QPen(QColor("#34D399"), 1.0, Qt.PenStyle.DashLine))
        p.drawRect(QRectF(s_tl, s_br))

        # Construction zone (6.4..9.0, 3.0..5.0)
        c_tl = a2p(CAC_CONSTRUCTION_BOX[0], CAC_CONSTRUCTION_BOX[3])
        c_br = a2p(CAC_CONSTRUCTION_BOX[1], CAC_CONSTRUCTION_BOX[2])
        p.fillRect(QRectF(c_tl, c_br), QColor(251, 191, 36, 32))
        p.setPen(QPen(QColor("#FBBF24"), 1.0, Qt.PenStyle.DashLine))
        p.drawRect(QRectF(c_tl, c_br))

        # Berm target (1.5 x 0.9 centred at 7.7, 4.2)
        b_tl = a2p(CAC_BERM_BOX[0], CAC_BERM_BOX[3])
        b_br = a2p(CAC_BERM_BOX[1], CAC_BERM_BOX[2])
        p.fillRect(QRectF(b_tl, b_br), QColor(245, 158, 11, 65))
        p.setPen(QPen(QColor("#F59E0B"), 1.1, Qt.PenStyle.DotLine))
        p.drawRect(QRectF(b_tl, b_br))

        # Central column
        p.setBrush(QBrush(QColor("#94A3B8")))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawEllipse(a2p(CAC_COLUMN[0], CAC_COLUMN[1]), 2.8, 2.8)

        # Arena perimeter
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.setPen(QPen(QColor("#526B8A"), 1.2))
        p.drawRect(arena_r)

        # Tiny zone labels
        p.setFont(QFont("DejaVu Sans Mono", 6, QFont.Weight.DemiBold))
        p.setPen(QColor("#6EE7B7"))
        p.drawText(QRectF(s_tl, s_br), Qt.AlignmentFlag.AlignCenter, "START")
        p.setPen(QColor("#94A3B8"))
        p.drawText(QRectF(a2p(0.2, 4.8), a2p(4.4, 3.4)), Qt.AlignmentFlag.AlignLeft, "OBST")
        p.drawText(QRectF(a2p(4.7, 2.2), a2p(8.8, 0.2)), Qt.AlignmentFlag.AlignCenter, "EXCAV")
        p.setPen(QColor("#FCD34D"))
        p.drawText(QRectF(b_tl, b_br), Qt.AlignmentFlag.AlignCenter, "BERM")

        # Bottom honesty note
        p.setFont(QFont("DejaVu Sans Mono", 6))
        p.setPen(QColor(PALETTE["text_muted"]))
        p.drawText(
            QRectF(card.left() + 6.0, card.bottom() - 12.0, card.width() - 12.0, 10.0),
            Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
            "No arena→map TF · Schematic only",
        )

    def _paint_slam_coverage_pill(
        self,
        p: QPainter,
        rect: QRectF,
        grid: OccupancyGridData,
        pose_mismatch_msg: str = "",
    ) -> None:
        """Top-left compact coverage, zoom, and frame-mismatch indicator inside SLAM viewport."""
        age_txt = ""
        if grid.timestamp is not None:
            age_s = max(0.0, time.monotonic() - grid.timestamp)
            if age_s > 15.0:
                age_txt = f" · AGE {age_s:.0f}s"
        cov_txt = (
            f"COV {grid.explored_pct:.1f}% ({grid.explored_area_m2:.1f}m² · "
            f"{grid.occupied_area_m2:.1f}m² obst) · {self._zoom_factor:.2f}x{age_txt}"
        )
        p.setFont(QFont("DejaVu Sans Mono", 7, QFont.Weight.DemiBold))
        fm = p.fontMetrics()
        pill_w = min(rect.width() - 250.0, max(160.0, fm.horizontalAdvance(cov_txt) + 16.0))
        box = QRectF(rect.left() + 8.0, rect.top() + 8.0, pill_w, 20.0)
        p.setBrush(QBrush(QColor(11, 15, 20, 215)))
        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.drawRoundedRect(box, 3.0, 3.0)
        p.setPen(QColor(PALETTE["text_secondary"]))
        p.drawText(
            QRectF(box.left() + 8.0, box.top(), box.width() - 12.0, box.height()),
            Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
            cov_txt,
        )

        if pose_mismatch_msg:
            warn_w = min(rect.width() - 16.0, fm.horizontalAdvance(pose_mismatch_msg) + 16.0)
            wbox = QRectF(rect.left() + 8.0, box.bottom() + 4.0, warn_w, 18.0)
            p.setBrush(QBrush(QColor(45, 24, 12, 225)))
            p.setPen(QPen(QColor(PALETTE["warn"]), 1.0))
            p.drawRoundedRect(wbox, 3.0, 3.0)
            p.setPen(QColor(PALETTE["warn"]))
            p.drawText(
                QRectF(wbox.left() + 7.0, wbox.top(), wbox.width() - 10.0, wbox.height()),
                Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                pose_mismatch_msg,
            )

    @staticmethod
    def _paint_slam_legend(p: QPainter, rect: QRectF) -> None:
        """Compact semantic legend for UNKNOWN, FREE, OCCUPIED, ROVER, and PATH."""
        items = (
            ("UNK", QColor(*OCC_COLOR_UNKNOWN[:3])),
            ("FREE", QColor(*OCC_COLOR_FREE[:3])),
            ("OCC", QColor(*OCC_COLOR_OCCUPIED[:3])),
            ("ROVER", QColor(COLOR_ROVER_OUTLINE)),
            ("PATH", QColor(COLOR_TRAJECTORY)),
        )
        p.setFont(QFont("DejaVu Sans Mono", 7, QFont.Weight.DemiBold))
        pill_w = 248.0
        pill_h = 20.0
        box = QRectF(rect.right() - pill_w - 8.0, rect.top() + 8.0, pill_w, pill_h)
        p.setBrush(QBrush(QColor(11, 15, 20, 220)))
        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.drawRoundedRect(box, 3.0, 3.0)

        x = box.left() + 7.0
        cy = box.center().y()
        for label, col in items:
            if label == "PATH":
                p.setPen(QPen(col, 2.0))
                p.drawLine(QPointF(x, cy), QPointF(x + 8.0, cy))
            else:
                p.setBrush(QBrush(col))
                p.setPen(QPen(QColor("#3B4C63"), 0.8))
                p.drawRect(QRectF(x, cy - 3.5, 7.0, 7.0))
            p.setPen(QColor(PALETTE["text_secondary"]))
            p.drawText(QPointF(x + 10.0, cy + 3.0), label)
            x += 10.0 + len(label) * 5.6 + 8.0

    @staticmethod
    def _paint_2027_legend(
        p: QPainter,
        rect: QRectF,
        *,
        show_global_costmap: bool = False,
        show_local_costmap: bool = False,
        show_craters: bool = True,
    ) -> None:
        """Compact semantic legend for live SLAM occupancy map + optional overlays."""
        items: list[tuple[str, QColor]] = [
            ("UNK", QColor(*OCC_COLOR_UNKNOWN[:3])),
            ("FREE", QColor(*OCC_COLOR_FREE[:3])),
            ("OCC", QColor(*OCC_COLOR_OCCUPIED[:3])),
        ]
        if show_global_costmap:
            items.append(("G-COST", QColor(249, 115, 22)))
        if show_local_costmap:
            items.append(("L-COST", QColor(236, 72, 153)))
        if show_craters:
            items.append(("CRT", QColor("#FACC15")))
        items.append(("ROVER", QColor(COLOR_ROVER_OUTLINE)))
        items.append(("PATH", QColor(COLOR_TRAJECTORY)))

        p.setFont(QFont("DejaVu Sans Mono", 7, QFont.Weight.DemiBold))
        pill_w = 14.0 + sum(10.0 + len(lbl) * 5.7 + 7.0 for lbl, _ in items)
        pill_h = 20.0
        box = QRectF(rect.right() - pill_w - 8.0, rect.top() + 6.0, pill_w, pill_h)
        p.setBrush(QBrush(QColor(11, 15, 20, 222)))
        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.drawRoundedRect(box, 3.0, 3.0)

        x = box.left() + 7.0
        cy = box.center().y()
        for label, col in items:
            if label == "PATH":
                p.setPen(QPen(col, 2.0))
                p.drawLine(QPointF(x, cy), QPointF(x + 8.0, cy))
            else:
                p.setBrush(QBrush(col))
                p.setPen(QPen(QColor("#3B4C63"), 0.8))
                p.drawRect(QRectF(x, cy - 3.5, 7.0, 7.0))
            p.setPen(QColor(PALETTE["text_secondary"]))
            p.drawText(QPointF(x + 10.0, cy + 3.0), label)
            x += 10.0 + len(label) * 5.7 + 7.0

    @staticmethod
    def _paint_slam_scale_bar(p: QPainter, rect: QRectF, scale: float) -> None:
        """Draw a dynamic metric scale bar (0.5m, 1.0m, 2.0m, 5.0m) in the bottom-left."""
        candidates = (0.25, 0.5, 1.0, 2.0, 5.0)
        chosen_m = 1.0
        for m in candidates:
            px = m * scale
            if 44.0 <= px <= 120.0:
                chosen_m = m
                break
        else:
            chosen_m = 0.25 if (1.0 * scale) > 120.0 else 5.0

        bar_px = max(18.0, min(140.0, chosen_m * scale))
        x0 = rect.left() + 12.0
        y0 = rect.bottom() - 12.0
        box = QRectF(x0 - 6.0, y0 - 15.0, bar_px + 14.0, 22.0)
        p.setBrush(QBrush(QColor(11, 15, 20, 215)))
        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.drawRoundedRect(box, 3.0, 3.0)

        p.setPen(QPen(QColor(PALETTE["text_primary"]), 1.5))
        p.drawLine(QPointF(x0, y0), QPointF(x0 + bar_px, y0))
        p.drawLine(QPointF(x0, y0 - 4.0), QPointF(x0, y0 + 2.0))
        p.drawLine(QPointF(x0 + bar_px, y0 - 4.0), QPointF(x0 + bar_px, y0 + 2.0))
        p.setFont(QFont("DejaVu Sans Mono", 7, QFont.Weight.DemiBold))
        lbl = f"{chosen_m:.2f} m" if chosen_m < 0.5 else f"{chosen_m:.1f} m"
        p.drawText(QRectF(x0, y0 - 14.0, bar_px, 11.0), Qt.AlignmentFlag.AlignCenter, lbl)

    @staticmethod
    def _paint_slam_axes_triad(p: QPainter, rect: QRectF, frame_label: str = "MAP") -> None:
        """Draw compact +X (right) / +Y (up) orientation triad with frame label."""
        arm = 22.0
        ox = rect.right() - 48.0
        oy = rect.bottom() - 16.0
        box = QRectF(ox - 10.0, oy - arm - 14.0, arm + 34.0, arm + 24.0)
        p.setBrush(QBrush(QColor(11, 15, 20, 215)))
        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.drawRoundedRect(box, 3.0, 3.0)

        p.setFont(QFont("DejaVu Sans Mono", 7, QFont.Weight.Bold))
        p.setPen(QPen(QColor("#E06C75"), 1.5))
        p.drawLine(QPointF(ox, oy), QPointF(ox + arm, oy))
        p.drawText(QPointF(ox + arm + 2.0, oy + 3.0), "+X")
        p.setPen(QPen(QColor("#56B688"), 1.5))
        p.drawLine(QPointF(ox, oy), QPointF(ox, oy - arm))
        p.drawText(QPointF(ox - 5.0, oy - arm - 3.0), "+Y")
        p.setFont(QFont("DejaVu Sans Mono", 6))
        p.setPen(QColor(PALETTE["text_muted"]))
        p.drawText(QPointF(ox + 5.0, oy - 7.0), frame_label[:4])

    @staticmethod
    def _draw_grid_in_frame(
        p: QPainter,
        grid: OccupancyGridData | None,
        qimg: QImage | None,
        world_to_px,
        scale: float,
        *,
        display_frame: str,
        map_to_odom_tf: tuple[float, float, float] | None,
        opacity: float = 1.0,
        border_pen: QPen | None = None,
    ) -> bool:
        """Draw an OccupancyGrid in `display_frame` using exact rigid TF composition when needed."""
        if (
            grid is None
            or qimg is None
            or qimg.isNull()
            or not grid.status.is_active
            or grid.resolution <= 0.0
            or grid.width <= 0
            or grid.height <= 0
        ):
            return False

        g_frame = (grid.frame_id or "map").strip()
        if g_frame == display_frame:
            ox, oy, oyaw = grid.origin_x, grid.origin_y, grid.origin_yaw
        elif g_frame == "odom" and display_frame == "map" and map_to_odom_tf is not None:
            tx, ty, tyaw = map_to_odom_tf
            c, s = math.cos(tyaw), math.sin(tyaw)
            ox = tx + c * grid.origin_x - s * grid.origin_y
            oy = ty + s * grid.origin_x + c * grid.origin_y
            oyaw = tyaw + grid.origin_yaw
        else:
            return False

        g_w = grid.width * grid.resolution * scale
        g_h = grid.height * grid.resolution * scale
        g_orig = world_to_px(ox, oy)
        p.save()
        p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, False)
        p.setOpacity(opacity)
        p.translate(g_orig)
        if oyaw != 0.0:
            p.rotate(-math.degrees(oyaw))
        g_rect = QRectF(0.0, -g_h, g_w, g_h)
        p.drawImage(g_rect, qimg)
        if border_pen is not None:
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.setPen(border_pen)
            p.drawRect(g_rect)
        p.restore()
        return True

    def _compute_2027_view_box(
        self,
        display_frame: str,
        snap: TelemetrySnapshot | None,
        tf_m2o: tuple[float, float, float] | None,
    ) -> tuple[float, float, float, float]:
        """Return (center_x, center_y, span_x, span_y) in `display_frame` with zero clipping."""
        arena = self._cfg.arena
        if display_frame == "map":
            return (0.0, 0.0, arena.length_m + 0.5, arena.width_m + 0.5)

        # Unlocalized odom frame: frame around rover + live SLAM /map so nothing is clipped or pushed off-screen
        xs: list[float] = []
        ys: list[float] = []
        if (
            snap is not None
            and snap.odometry.status.is_active
            and snap.odometry.x_m is not None
            and snap.odometry.y_m is not None
        ):
            rx, ry = float(snap.odometry.x_m), float(snap.odometry.y_m)
            xs.extend((rx - 0.8, rx + 0.8))
            ys.extend((ry - 0.8, ry + 0.8))
        if (
            self._grid is not None
            and self._grid.status.is_active
            and self._grid.width > 0
            and self._grid.resolution > 0.0
            and (self._grid.frame_id or "map").strip() == display_frame
        ):
            for cx, cy in self._grid_world_corners(self._grid):
                xs.append(cx)
                ys.append(cy)
        if not xs or not ys:
            return (0.0, 0.0, 6.0, 5.0)
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        cx = 0.5 * (min_x + max_x)
        cy = 0.5 * (min_y + max_y)
        span_x = max(4.5, (max_x - min_x) + 1.2)
        span_y = max(4.0, (max_y - min_y) + 1.2)
        return (cx, cy, span_x, span_y)

    def _paint_fixed_arena(self, p: QPainter) -> None:
        arena = self._cfg.arena
        margin_x = 18.0
        top_pad = 24.0
        bot_pad = 12.0
        avail_w = max(80.0, self.width() - 2 * margin_x)
        avail_h = max(60.0, self.height() - top_pad - bot_pad)

        snap = self._snap
        is_2027 = arena.layout_version == "2027_2d"
        diag = snap.ros_diagnostics if snap is not None else None
        tf_m2o = diag.map_to_odom_tf if (diag is not None and diag.map_to_odom_tf_available) else None
        is_live_session = snap is not None and not snap.is_mock_session
        is_localized = (
            (not is_live_session)
            or (tf_m2o is not None)
            or (
                snap is not None
                and snap.odometry.frame_id == "map"
                and (diag is None or diag.localization_initialized is not False)
            )
        )
        display_frame = "map" if is_localized else "odom"

        if is_2027 and display_frame != self._last_2027_display_frame:
            if self._last_2027_display_frame:
                self._fixed_pan_x_m = 0.0
                self._fixed_pan_y_m = 0.0
            self._last_2027_display_frame = display_frame

        clip_rect = QRectF(8.0, top_pad, max(60.0, self.width() - 16.0), max(60.0, self.height() - top_pad - 8.0))
        if is_2027:
            vcx, vcy, span_x, span_y = self._compute_2027_view_box(display_frame, snap, tf_m2o)
            scale = min(clip_rect.width() / span_x, clip_rect.height() / span_y) * self._zoom_factor
            cx_m = vcx + self._fixed_pan_x_m
            cy_m = vcy + self._fixed_pan_y_m
            cx_px = clip_rect.center().x()
            cy_px = clip_rect.center().y()

            def world_to_px(wx: float, wy: float) -> QPointF:
                return QPointF(
                    cx_px + (wx - cx_m) * scale,
                    cy_px - (wy - cy_m) * scale,
                )

            tl_a = world_to_px(-arena.length_m / 2.0, arena.width_m / 2.0)
            br_a = world_to_px(arena.length_m / 2.0, -arena.width_m / 2.0)
            arena_rect = QRectF(tl_a, br_a)
        else:
            scale = min(avail_w / arena.length_m, avail_h / arena.width_m) * self._zoom_factor
            draw_w = arena.length_m * scale
            draw_h = arena.width_m * scale
            ox = (self.width() - draw_w) / 2.0 - self._fixed_pan_x_m * scale
            oy = top_pad + (avail_h - draw_h) / 2.0 + self._fixed_pan_y_m * scale
            cx_m = self._fixed_pan_x_m
            cy_m = self._fixed_pan_y_m

            def world_to_px(wx: float, wy: float) -> QPointF:
                return QPointF(
                    ox + (wx + arena.length_m / 2.0) * scale,
                    oy + (arena.width_m / 2.0 - wy) * scale,
                )

            arena_rect = QRectF(ox, oy, draw_w, draw_h)

        p.save()
        p.setClipRect(clip_rect)

        # Clean dark robotics canvas outside the map
        p.fillRect(clip_rect, QColor("#090D14"))
        if not is_2027:
            p.fillRect(arena_rect, QColor("#0E141D"))

        # --- Layer 1: Primary Live SLAM /map ---
        slam_drawn = False
        if is_2027 and self._layers.get("slam_map", True):
            slam_drawn = self._draw_grid_in_frame(
                p,
                self._grid,
                self._grid_qimage,
                world_to_px,
                scale,
                display_frame=display_frame,
                map_to_odom_tf=tf_m2o,
                opacity=1.0,
                border_pen=QPen(QColor("#2F4159"), 1.0),
            )

        # --- Layer 2: Optional Global Costmap Overlay (translucent — never obscures raw SLAM /map) ---
        if is_2027 and self._layers.get("global_costmap", False):
            self._draw_grid_in_frame(
                p,
                self._global_costmap,
                self._global_costmap_qimage,
                world_to_px,
                scale,
                display_frame=display_frame,
                map_to_odom_tf=tf_m2o,
                opacity=0.88,
            )

        # --- Layer 3: Optional Local Costmap Overlay (translucent rolling window + dashed border) ---
        if is_2027 and self._layers.get("local_costmap", False):
            self._draw_grid_in_frame(
                p,
                self._local_costmap,
                self._local_costmap_qimage,
                world_to_px,
                scale,
                display_frame=display_frame,
                map_to_odom_tf=tf_m2o,
                opacity=0.88,
                border_pen=QPen(QColor("#A855F7"), 1.0, Qt.PenStyle.DashLine),
            )

        # --- Subtle 1 m metric grid (dynamic viewport bounds, 0.5 m sub-grid at >= 2x zoom) ---
        if is_2027:
            self._paint_slam_metric_grid(p, clip_rect, cx_m, cy_m, scale, world_to_px)
        else:
            p.setPen(QPen(QColor(148, 163, 184, 28), 1.0))
            for gx in range(-5, 6):
                p.drawLine(
                    world_to_px(gx, arena.width_m / 2.0 + 1.0),
                    world_to_px(gx, -arena.width_m / 2.0 - 1.0),
                )
            for gy in range(-3, 4):
                p.drawLine(
                    world_to_px(-arena.length_m / 2.0 - 1.0, gy),
                    world_to_px(arena.length_m / 2.0 + 1.0, gy),
                )

        # --- Layer 4: Optional Arena Boundary & Competition Zone Outlines (NEVER solid fill!) ---
        show_boundary = (not is_2027) or (self._layers.get("arena_boundary", True) and display_frame == "map")
        if show_boundary:
            if is_2027 and self._arena_boundary is not None and self._arena_boundary_qimage is not None:
                self._draw_grid_in_frame(
                    p,
                    self._arena_boundary,
                    self._arena_boundary_qimage,
                    world_to_px,
                    scale,
                    display_frame="map",
                    map_to_odom_tf=tf_m2o,
                    opacity=0.45,
                )

            p.setFont(QFont("DejaVu Sans", 7, QFont.Weight.DemiBold))
            zone_labels = {
                "starting": "START",
                "obstacle": "OBSTACLE",
                "excavation": "EXCAVATION",
                "construction": "CONST.",
            }
            if is_2027 and arena.zones_y:
                zone_borders = {
                    "starting": QColor(52, 211, 153, 185),
                    "construction": QColor(96, 165, 250, 185),
                    "excavation": QColor(244, 114, 182, 185),
                    "obstacle": QColor(100, 116, 139, 130),
                }
                p.setBrush(Qt.BrushStyle.NoBrush)
                for z_key in ("obstacle", "starting", "construction", "excavation"):
                    if z_key not in arena.zones:
                        continue
                    x0, x1 = arena.zones[z_key]
                    y0, y1 = arena.zones_y.get(z_key, (-arena.width_m / 2.0, arena.width_m / 2.0))
                    zrect = QRectF(world_to_px(x0, y1), world_to_px(x1, y0))
                    p.setBrush(Qt.BrushStyle.NoBrush)
                    p.setPen(QPen(zone_borders.get(z_key, QColor("#2A3A4F")), 1.0, Qt.PenStyle.DashLine))
                    p.drawRect(zrect)
                    p.setPen(zone_borders.get(z_key, QColor(PALETTE["text_muted"])))
                    p.drawText(
                        QRectF(zrect.left() + 4, zrect.top() + 3, max(24.0, zrect.width() - 8), 14),
                        Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignTop,
                        zone_labels.get(z_key, z_key.upper()),
                    )
            else:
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

            # Berm target rectangle (thin outline only)
            bx0 = arena.berm_target_x - arena.berm_target_size_x / 2.0
            by0 = arena.berm_target_y + arena.berm_target_size_y / 2.0
            b_tl = world_to_px(bx0, by0)
            b_br = world_to_px(bx0 + arena.berm_target_size_x, by0 - arena.berm_target_size_y)
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.setPen(QPen(QColor("#60A5FA" if is_2027 else "#4F6680"), 1.1, Qt.PenStyle.DotLine))
            p.drawRect(QRectF(b_tl, b_br))

            # Thin 9x5m arena perimeter border (explicit NoBrush — NEVER solid fill!)
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.setPen(QPen(QColor("#64748B"), 1.3))
            p.drawRect(arena_rect)

        # --- Layer 5: Real Topic-Only Craters & Detected AprilTags ---
        show_craters_tags = (not is_2027) or self._layers.get("craters_tags", True)
        if show_craters_tags and is_2027 and display_frame == "map" and arena.apriltag_markers:
            # Show AprilTag markers ONLY from real /localization/status detections in live sessions
            detected_set = set(diag.detected_apriltag_ids) if diag is not None else set()
            tags_to_draw = (
                [m for m in arena.apriltag_markers if m[0] in detected_set]
                if is_live_session
                else list(arena.apriltag_markers)
            )
            if tags_to_draw:
                p.save()
                p.setFont(QFont("DejaVu Sans Mono", 6, QFont.Weight.Bold))
                for mid, mx, my, _myaw in tags_to_draw:
                    mpt = world_to_px(mx, my)
                    p.setBrush(QBrush(QColor("#38BDF8")))
                    p.setPen(QPen(QColor("#0F172A"), 0.8))
                    p.drawRect(QRectF(mpt.x() - 3.0, mpt.y() - 3.0, 6.0, 6.0))
                    p.setPen(QColor("#BAE6FD"))
                    p.drawText(QPointF(mpt.x() + 4.0, mpt.y() + 8.0 if my > 2.4 else mpt.y() + 3.0), f"T{mid}")
                p.restore()

        # --- Layer 6: Craters, Filtered LiDAR, Trajectory & Localized Rover Footprint ---
        if snap is not None and snap.odometry.status.is_active:
            if show_craters_tags and snap.crater_points_xy and display_frame == "map":
                p.setBrush(QBrush(QColor(250, 204, 21, 165)))
                p.setPen(QPen(QColor("#FACC15"), 1.0))
                cr_r = max(2.2, min(4.5, 0.045 * scale)) if is_2027 else 6.2
                for cx, cy in snap.crater_points_xy:
                    p.drawEllipse(world_to_px(cx, cy), cr_r, cr_r)

            if snap.scan_points_xy and (not is_2027 or display_frame == "map"):
                scan_color = (
                    "#38BDF8"
                    if snap.odometry.status in (DataStatus.SIMULATION_LIVE, DataStatus.LIVE)
                    else "#475B75"
                )
                p.setBrush(QBrush(QColor(scan_color)))
                p.setPen(Qt.PenStyle.NoPen)
                pt_r = 2.8 if snap.odometry.status in (DataStatus.SIMULATION_LIVE, DataStatus.LIVE) else 4.2
                for sx, sy in snap.scan_points_xy:
                    p.drawEllipse(world_to_px(sx, sy), pt_r, pt_r)

            show_traj = (not is_2027) or self._layers.get("trajectory", True)
            if show_traj and len(snap.rover_trajectory_xy) >= 2:
                if (not is_2027) or snap.rover_trajectory_frame == display_frame:
                    self._paint_trajectory(p, snap.rover_trajectory_xy, world_to_px)

            if (not is_2027) or snap.odometry.frame_id == display_frame:
                rx = snap.odometry.x_m or 0.0
                ry = snap.odometry.y_m or 0.0
                yaw = snap.odometry.yaw_rad or 0.0
                self._paint_rover_marker(p, rx, ry, yaw, world_to_px)
        else:
            p.setPen(QColor(PALETTE["text_muted"]))
            p.setFont(QFont("DejaVu Sans", 10))
            msg = (
                "ROVER POSE STALE"
                if (snap and snap.odometry.status == DataStatus.STALE)
                else "ROVER POSE UNAVAILABLE"
            )
            p.drawText(arena_rect, Qt.AlignmentFlag.AlignCenter, msg)

        # --- Honest HUD Status Pills (SLAM coverage / Waiting-Stale / Localization Warning) ---
        if is_2027:
            pill_y = clip_rect.top() + 6.0
            p.setFont(QFont("DejaVu Sans Mono", 7, QFont.Weight.DemiBold))
            fm = p.fontMetrics()

            if slam_drawn and self._grid is not None:
                age_txt = ""
                if self._grid.timestamp is not None:
                    age_s = max(0.0, time.monotonic() - self._grid.timestamp)
                    if age_s > 15.0:
                        age_txt = f" · AGE {age_s:.0f}s"
                cov_txt = (
                    f"SLAM {self._grid.width}x{self._grid.height} @ {self._grid.resolution:.2f}m · "
                    f"COV {self._grid.explored_pct:.1f}% ({self._grid.occupied_area_m2:.1f}m² occ) · "
                    f"{self._zoom_factor:.2f}x{age_txt}"
                )
                pw = min(clip_rect.width() - 260.0, max(160.0, fm.horizontalAdvance(cov_txt) + 14.0))
                pbox = QRectF(clip_rect.left() + 8.0, pill_y, pw, 20.0)
                p.setBrush(QBrush(QColor(11, 15, 20, 220)))
                p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
                p.drawRoundedRect(pbox, 3.0, 3.0)
                p.setPen(QColor(PALETTE["text_secondary"]))
                p.drawText(
                    QRectF(pbox.left() + 7.0, pbox.top(), pbox.width() - 10.0, pbox.height()),
                    Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                    cov_txt,
                )
                pill_y = pbox.bottom() + 4.0
            elif is_live_session and self._layers.get("slam_map", True):
                wait_txt = (
                    "SLAM /map STALE — CHECK slam_toolbox"
                    if (self._grid is not None and self._grid.status == DataStatus.STALE)
                    else "WAITING FOR LIVE SLAM /map (launch with slam_map:=true)"
                )
                ww = min(clip_rect.width() - 260.0, max(200.0, fm.horizontalAdvance(wait_txt) + 16.0))
                wbox = QRectF(clip_rect.left() + 8.0, pill_y, ww, 20.0)
                p.setBrush(QBrush(QColor(45, 24, 12, 228)))
                p.setPen(QPen(QColor(PALETTE["warn"]), 1.0))
                p.drawRoundedRect(wbox, 3.0, 3.0)
                p.setPen(QColor(PALETTE["warn"]))
                p.drawText(
                    QRectF(wbox.left() + 7.0, wbox.top(), wbox.width() - 10.0, wbox.height()),
                    Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                    wait_txt,
                )
                pill_y = wbox.bottom() + 4.0

            if is_live_session and not is_localized:
                loc_warn = "LOCALIZATION UNINITIALIZED / LOST — ODOM FRAME (ARENA OVERLAY HELD)"
                lw = min(clip_rect.width() - 16.0, fm.horizontalAdvance(loc_warn) + 16.0)
                lbox = QRectF(clip_rect.left() + 8.0, pill_y, lw, 18.0)
                p.setBrush(QBrush(QColor(52, 16, 20, 232)))
                p.setPen(QPen(QColor(PALETTE["fault"]), 1.0))
                p.drawRoundedRect(lbox, 3.0, 3.0)
                p.setPen(QColor(PALETTE["fault"]))
                p.drawText(
                    QRectF(lbox.left() + 7.0, lbox.top(), lbox.width() - 10.0, lbox.height()),
                    Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                    loc_warn,
                )

            self._paint_2027_legend(
                p,
                clip_rect,
                show_global_costmap=self._layers.get("global_costmap", False),
                show_local_costmap=self._layers.get("local_costmap", False),
                show_craters=show_craters_tags,
            )

        self._paint_slam_scale_bar(p, clip_rect, scale)
        self._paint_slam_axes_triad(p, clip_rect, display_frame.upper() if is_2027 else "ARENA")
        p.restore()

        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawRect(clip_rect)

        p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Weight.Bold))
        if snap and not snap.is_mock_session and snap.odometry.status.is_active:
            p.setPen(QColor(PALETTE["ok"] if (not is_2027 or is_localized) else PALETTE["warn"]))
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
        self._no_video_mode: bool = False
        self._paint_count: int = 0

    def set_no_video_mode(self, enabled: bool) -> None:
        val = bool(enabled)
        if val != self._no_video_mode:
            self._no_video_mode = val
            if val:
                self._qimage = None
                self._frame_bytes = None
                self._frame_meta = "CAMERA · COMPETITION NO-VIDEO (DISABLED FOR SCORED RUN)"
            self._last_seq = -1
            self.update()

    @property
    def has_frame(self) -> bool:
        return self._qimage is not None and not self._qimage.isNull()

    @property
    def paint_count(self) -> int:
        return self._paint_count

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

        if self._no_video_mode:
            self._qimage = None
            self._frame_bytes = None
            self._frame_meta = "CAMERA · COMPETITION NO-VIDEO (DISABLED FOR SCORED RUN)"
        elif (
            frame.status in (DataStatus.SIMULATION_LIVE, DataStatus.LIVE)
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
            mode_tag = "PHYSICAL LIVE" if frame.status == DataStatus.LIVE else "SIMULATION LIVE"
            self._frame_meta = (
                f"CAMERA · {mode_tag} · {topic} ({frame.width}x{frame.height} · {fps_txt})"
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
        self._paint_count += 1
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
                "\n\n\nCOMPETITION NO-VIDEO ACTIVE\n/camera/image subscription disabled per scored-run rules"
                if self._no_video_mode
                else "\n\n\nOffline Mock Mode · Open Settings to connect ROS 2"
                if self._is_mock_session
                else f"\n\n\nWaiting for {self._topic_label} frames"
            )
            p.drawText(rect, Qt.AlignmentFlag.AlignCenter, sub)

        p.setPen(QPen(QColor(PALETTE["border"]), 1.0))
        p.drawRect(rect)

        p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Weight.Bold))
        color = (
            PALETTE["warn"]
            if self._no_video_mode
            else PALETTE["ok"]
            if self._frame_status.is_active and not self._is_mock_session and self._qimage is not None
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
    """Single switchable viewport (ARENA MAP default | CAMERA) with map zoom/pan/reset and bottom pose bar."""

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
        header.setSpacing(4)

        title = QLabel("OPERATIONAL VIEWPORT")
        title.setObjectName("SectionTitle")
        header.addWidget(title)
        header.addStretch()

        # Compact map zoom / reset / arena-reference controls (visible in MAP mode)
        self.zoom_out_button = QPushButton("−")
        self.zoom_out_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.zoom_out_button.setFixedSize(24, 24)
        self.zoom_out_button.setToolTip("Zoom out map (or scroll mouse wheel down)")

        self.zoom_in_button = QPushButton("+")
        self.zoom_in_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.zoom_in_button.setFixedSize(24, 24)
        self.zoom_in_button.setToolTip("Zoom in map (or scroll mouse wheel up)")

        self.reset_view_button = QPushButton("RESET")
        self.reset_view_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.reset_view_button.setFixedHeight(24)
        self.reset_view_button.setToolTip("Reset map zoom and pan to fit current map bounds")

        self.arena_ref_button = QPushButton("ARENA REF")
        self.arena_ref_button.setObjectName("ModeButton")
        self.arena_ref_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.arena_ref_button.setFixedHeight(24)
        self.arena_ref_button.setProperty("active", "true")
        self.arena_ref_button.setToolTip(
            "Toggle Competition Arena Reference schematic (clearly separated when no arena→map TF exists)"
        )

        self._map_tools: list[QPushButton] = [
            self.zoom_out_button,
            self.zoom_in_button,
            self.reset_view_button,
            self.arena_ref_button,
        ]
        for tb in self._map_tools:
            header.addWidget(tb)

        self._mode_buttons: dict[str, QPushButton] = {}
        for mode_key, label in (("camera", "CAMERA"), ("map", "ARENA MAP")):
            btn = QPushButton(label)
            btn.setObjectName("ModeButton")
            btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            btn.setFixedHeight(24)
            btn.setMinimumWidth(82)
            btn.setProperty("active", "true" if mode_key == "map" else "false")
            btn.clicked.connect(lambda _=False, m=mode_key: self.set_view_mode(m))
            self._mode_buttons[mode_key] = btn
            header.addWidget(btn)

        layout.addLayout(header)

        # Compact 2027 SLAM & overlay layer toggle bar (visible in MAP mode on 2027 profiles)
        self._layer_bar = QFrame()
        self._layer_bar.setObjectName("SubPanel")
        self._layer_bar.setFixedHeight(26)
        layer_row = QHBoxLayout(self._layer_bar)
        layer_row.setContentsMargins(6, 2, 6, 2)
        layer_row.setSpacing(4)
        layer_lbl = QLabel("LAYERS")
        layer_lbl.setObjectName("SectionMeta")
        layer_row.addWidget(layer_lbl)
        self.layer_buttons: dict[str, QPushButton] = {}
        layer_specs = (
            ("slam_map", "SLAM MAP", True, "Primary live SLAM /map occupancy grid (default ON)"),
            ("global_costmap", "GLOBAL COST", False, "Optional translucent /global_costmap/costmap overlay"),
            ("local_costmap", "LOCAL COST", False, "Optional translucent /local_costmap/costmap overlay"),
            ("arena_boundary", "BOUNDARY", True, "Thin 2027 arena perimeter & competition zone outlines"),
            ("craters_tags", "CRATERS/TAGS", True, "Real detected /crater_cells and observed AprilTag IDs"),
            ("trajectory", "TRAJECTORY", True, "Rover travelled trajectory polyline"),
        )
        for l_key, l_text, l_default, l_tip in layer_specs:
            lbtn = QPushButton(l_text)
            lbtn.setObjectName("ModeButton")
            lbtn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            lbtn.setFixedHeight(20)
            lbtn.setToolTip(l_tip)
            lbtn.setProperty("active", "true" if l_default else "false")
            lbtn.clicked.connect(lambda _=False, k=l_key: self._toggle_layer(k))
            self.layer_buttons[l_key] = lbtn
            layer_row.addWidget(lbtn)
        layer_row.addStretch()
        layout.addWidget(self._layer_bar)

        self._stack = QStackedWidget()
        self.arena_widget = ArenaMapWidget(config)
        self.camera_widget = CameraFeedWidget()
        self._apply_camera_topic(config)
        self._idx_map = self._stack.addWidget(self.arena_widget)
        self._idx_cam = self._stack.addWidget(self.camera_widget)
        self._stack.setCurrentIndex(self._idx_map)
        layout.addWidget(self._stack, 1)

        # Wire map tool controls directly to ArenaMapWidget
        self.zoom_in_button.clicked.connect(lambda: self.arena_widget.zoom_in())
        self.zoom_out_button.clicked.connect(lambda: self.arena_widget.zoom_out())
        self.reset_view_button.clicked.connect(self.arena_widget.reset_view)
        self.arena_ref_button.clicked.connect(self._toggle_arena_ref)
        self._sync_map_tools_visibility()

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

    def _toggle_arena_ref(self) -> None:
        new_val = not self.arena_widget.show_arena_reference
        self.arena_widget.set_show_arena_reference(new_val)
        active = "true" if new_val else "false"
        if self.arena_ref_button.property("active") != active:
            self.arena_ref_button.setProperty("active", active)
            self.arena_ref_button.style().unpolish(self.arena_ref_button)
            self.arena_ref_button.style().polish(self.arena_ref_button)

    def _toggle_layer(self, key: str) -> None:
        new_val = not self.arena_widget.is_layer_enabled(key)
        self.set_layer_enabled(key, new_val)

    def set_layer_enabled(self, key: str, enabled: bool) -> None:
        self.arena_widget.set_layer_enabled(key, enabled)
        btn = self.layer_buttons.get(key)
        if btn is not None:
            active = "true" if bool(enabled) else "false"
            if btn.property("active") != active:
                btn.setProperty("active", active)
                btn.style().unpolish(btn)
                btn.style().polish(btn)

    def _sync_map_tools_visibility(self) -> None:
        in_map = self._view_mode == "map"
        self.zoom_out_button.setVisible(in_map)
        self.zoom_in_button.setVisible(in_map)
        self.reset_view_button.setVisible(in_map)
        self.arena_ref_button.setVisible(in_map and self.arena_widget.is_slam_mode)
        self._layer_bar.setVisible(in_map and self._cfg.arena.layout_version == "2027_2d")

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
        self._sync_map_tools_visibility()
        for key, btn in self._mode_buttons.items():
            active = "true" if key == mode else "false"
            if btn.property("active") != active:
                btn.setProperty("active", active)
                btn.style().unpolish(btn)
                btn.style().polish(btn)
        self.view_changed.emit(mode)

    def set_no_video_mode(self, enabled: bool) -> None:
        self.camera_widget.set_no_video_mode(enabled)

    def apply_config(self, config: GcsConfig) -> None:
        self._cfg = config
        self.arena_widget.set_config(config)
        self._apply_camera_topic(config)
        self._sync_map_tools_visibility()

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
            tf_tag = "ARENA TF OK" if diag.arena_map_tf_available else "NO ARENA TF"
            if diag.lidar_cloud_points is not None:
                loc_txt = (
                    f"FRAME: {frame_tag} ({tf_tag})  |  3D LIDAR {diag.lidar_cloud_points} pts"
                )
                loc_col = PALETTE["accent"]
            else:
                loc_txt = f"FRAME: {frame_tag} ({tf_tag})  |  3D LIDAR: N/A"
                loc_col = PALETTE["text_muted"]
        elif snap.is_mock_session and odom.status.is_active:
            pts = len(snap.scan_points_xy)
            crt = len(snap.crater_points_xy)
            loc_txt = f"LOC: MOCK  |  LIDAR {pts} pts  |  CRATERS {crt}"
            loc_col = PALETTE["warn"]
        elif odom.status.is_active:
            pts = len(snap.scan_points_xy)
            crt = len(snap.crater_points_xy)
            raw_pts = diag.scan_raw_valid_points
            loc_init = diag.localization_initialized
            loc_state = "FIXED" if loc_init is True else "SEARCHING" if loc_init is False else odom.frame_id.upper()
            if raw_pts is not None:
                lidar_txt = (
                    f"LIDAR {raw_pts} raw ({pts} obst)"
                    if diag.scan_filtered_active
                    else f"LIDAR {raw_pts} raw (loc wait)"
                )
            else:
                lidar_txt = f"LIDAR {pts} pts"
            loc_txt = f"LOC: {loc_state}  |  {lidar_txt}  |  CRATERS {crt}"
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
        self,
        snap: TelemetrySnapshot,
        grid: OccupancyGridData | None = None,
        *,
        global_costmap: OccupancyGridData | None = None,
        local_costmap: OccupancyGridData | None = None,
        arena_boundary: OccupancyGridData | None = None,
    ) -> None:
        self.update_status_bar(snap)
        if self._view_mode == "map" and self.arena_widget.isVisible():
            self.arena_widget.update_snapshot(
                snap,
                grid,
                global_costmap=global_costmap,
                local_costmap=local_costmap,
                arena_boundary=arena_boundary,
            )

    def update_camera(self, frame: CameraFrameData, is_mock_session: bool) -> None:
        if self._view_mode == "camera" and self.camera_widget.isVisible():
            self.camera_widget.update_camera_frame(frame, is_mock_session)
