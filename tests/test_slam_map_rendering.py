"""Phase 2A.1 regression tests: 4-byte RGBA8888 alignment, palette, metric map, origin_yaw, and clipping."""

from __future__ import annotations

import math
import time

import numpy as np
import pytest
from PySide6.QtGui import QColor, QImage

from movis_gcs.comms.ros_codecs import (
    OCC_COLOR_FREE,
    OCC_COLOR_OCCUPIED,
    OCC_COLOR_UNKNOWN,
    decode_occupancy_grid,
)
from movis_gcs.core.config_loader import load_config
from movis_gcs.core.telemetry_models import DataStatus, OdometryTelemetry
from movis_gcs.core.telemetry_store import TelemetryStore
from movis_gcs.ui.main_window import MainWindow
from movis_gcs.ui.widgets.vision_panel import ArenaMapWidget


@pytest.mark.parametrize("width", [139, 140, 141, 142, 143])
def test_occupancy_grid_4byte_alignment_and_zero_shearing_across_widths(width: int):
    """Widths not divisible by 4 must have 32-bit aligned scanlines and zero pixel drift."""
    height = 12
    cells = np.full((height, width), -1, dtype=np.int8)
    # Paint a vertical occupied column at col = 5 across every row and a free column at col = width - 2
    cells[:, 5] = 100
    cells[:, width - 2] = 0

    grid = decode_occupancy_grid(
        data=cells.ravel().tolist(),
        width=width,
        height=height,
        resolution=0.05,
        origin_x=0.0,
        origin_y=0.0,
        origin_yaw=0.0,
        frame_id="map",
    )
    assert grid is not None
    assert grid.bytes_per_line == width * 4
    assert grid.bytes_per_line % 4 == 0
    assert grid.rgba_bytes is not None
    assert len(grid.rgba_bytes) == height * grid.bytes_per_line

    qimg = QImage(
        grid.rgba_bytes,
        grid.width,
        grid.height,
        grid.bytes_per_line,
        QImage.Format.Format_RGBA8888,
    )
    assert not qimg.isNull()
    # Every single row must keep col=5 occupied and col=width-2 free (no diagonal row shear!)
    for y_px in range(height):
        c_occ = qimg.pixelColor(5, y_px)
        assert (c_occ.red(), c_occ.green(), c_occ.blue()) == OCC_COLOR_OCCUPIED[:3]
        c_free = qimg.pixelColor(width - 2, y_px)
        assert (c_free.red(), c_free.green(), c_free.blue()) == OCC_COLOR_FREE[:3]
        c_unk = qimg.pixelColor(0, y_px)
        assert (c_unk.red(), c_unk.green(), c_unk.blue()) == OCC_COLOR_UNKNOWN[:3]


def test_occupancy_semantic_palette_intermediate_gradient_and_clamping():
    """Verify unknown, free, intermediate (1..99), occupied (100), and defensively clamped values."""
    vals = [-1, -42, 0, 25, 50, 75, 100, 127]
    grid = decode_occupancy_grid(
        data=vals,
        width=len(vals),
        height=1,
        resolution=0.05,
        origin_x=0.0,
        origin_y=0.0,
        origin_yaw=0.0,
        frame_id="map",
    )
    assert grid is not None and grid.rgba_bytes is not None
    qimg = QImage(
        grid.rgba_bytes,
        grid.width,
        grid.height,
        grid.bytes_per_line,
        QImage.Format.Format_RGBA8888,
    )

    px = [qimg.pixelColor(i, 0) for i in range(len(vals))]
    rgb = [(c.red(), c.green(), c.blue()) for c in px]

    # -1 and invalid negative (-42) -> unknown
    assert rgb[0] == OCC_COLOR_UNKNOWN[:3]
    assert rgb[1] == OCC_COLOR_UNKNOWN[:3]
    # 0 -> free
    assert rgb[2] == OCC_COLOR_FREE[:3]
    # 100 and invalid >100 (127) -> occupied (clamped)
    assert rgb[6] == OCC_COLOR_OCCUPIED[:3]
    assert rgb[7] == OCC_COLOR_OCCUPIED[:3]
    # Intermediate 25 < 50 < 75 smoothly interpolate red channel from free -> occupied
    assert OCC_COLOR_FREE[0] < rgb[3][0] < rgb[4][0] < rgb[5][0] < OCC_COLOR_OCCUPIED[0]
    # Unknown, Free, Occupied are all visually distinct
    assert len({rgb[0], rgb[2], rgb[4], rgb[6]}) == 4


def test_occupancy_grid_row_orientation_and_origin_resolution(qtbot, clock):
    """Row 0 (y=origin_y) maps to bottom of QImage; row height-1 maps to top."""
    w, h = 4, 3
    cells = np.full((h, w), -1, dtype=np.int8)
    cells[0, 0] = 100       # ROS bottom-left (origin_x, origin_y) -> occupied
    cells[h - 1, w - 1] = 0 # ROS top-right -> free

    grid = decode_occupancy_grid(
        data=cells.ravel().tolist(),
        width=w,
        height=h,
        resolution=0.10,
        origin_x=-2.0,
        origin_y=-1.0,
        origin_yaw=0.0,
        frame_id="map",
        timestamp=clock(),
    )
    assert grid is not None and grid.rgba_bytes is not None
    qimg = QImage(
        grid.rgba_bytes, grid.width, grid.height, grid.bytes_per_line, QImage.Format.Format_RGBA8888
    )
    # Screen bottom-left (col=0, y_px=h-1) == occupied
    bl = qimg.pixelColor(0, h - 1)
    assert (bl.red(), bl.green(), bl.blue()) == OCC_COLOR_OCCUPIED[:3]
    # Screen top-right (col=w-1, y_px=0) == free
    tr = qimg.pixelColor(w - 1, 0)
    assert (tr.red(), tr.green(), tr.blue()) == OCC_COLOR_FREE[:3]

    # Verify equal X/Y metric scale and non-excessive zoom on a tiny 0.4x0.3 m startup grid
    cfg = load_config("cac2026")
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False, clock=clock)
    store.update_occupancy_grid(grid)
    widget = ArenaMapWidget(cfg)
    qtbot.addWidget(widget)
    widget.resize(700, 560)
    widget.show()
    widget.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(20)

    p0 = widget.slam_map_to_px(0.0, 0.0)
    px1 = widget.slam_map_to_px(1.0, 0.0)
    py1 = widget.slam_map_to_px(0.0, 1.0)
    assert p0 is not None and px1 is not None and py1 is not None
    dx = px1.x() - p0.x()
    dy = p0.y() - py1.y()  # +Y is UP on screen
    assert dx == pytest.approx(dy, rel=1e-6)
    assert dx > 0.0
    # Must NOT blow up tiny 0.4 m grid to >1000 px/m (clamped by >= 9m x 6m minimum view)
    assert dx <= 90.0


def test_occupancy_grid_origin_yaw_pi_over_2_transform_and_render(qtbot, clock):
    """Respect origin_yaw = +pi/2 consistently in world corners, map_to_px, and rendered image."""
    w, h, res = 40, 20, 0.05  # 2.0 m along local +u, 1.0 m along local +v
    cells = np.full((h, w), 0, dtype=np.int8)  # free everywhere
    # Paint the local +u far edge (u ~ 1.8..2.0 m, v ~ 0..1.0 m) OCCUPIED
    cells[:, -6:] = 100

    origin_x, origin_y = 0.5, -0.5
    origin_yaw = math.pi / 2.0
    grid = decode_occupancy_grid(
        data=cells.ravel().tolist(),
        width=w,
        height=h,
        resolution=res,
        origin_x=origin_x,
        origin_y=origin_y,
        origin_yaw=origin_yaw,
        frame_id="map",
        timestamp=clock(),
    )
    assert grid is not None

    # Under +pi/2 CCW rotation around (0.5, -0.5):
    # local (2.0, 0.0) -> (0.5, 1.5); local (0.0, 1.0) -> (-0.5, -0.5)
    corners = ArenaMapWidget._grid_world_corners(grid)
    assert corners[0] == pytest.approx((0.5, -0.5), abs=1e-6)
    assert corners[1] == pytest.approx((0.5, 1.5), abs=1e-6)
    assert corners[2] == pytest.approx((-0.5, 1.5), abs=1e-6)
    assert corners[3] == pytest.approx((-0.5, -0.5), abs=1e-6)

    cfg = load_config("cac2026")
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False, clock=clock)
    store.update_occupancy_grid(grid)

    widget = ArenaMapWidget(cfg)
    qtbot.addWidget(widget)
    widget.resize(640, 480)
    widget.show()
    widget.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(30)

    # Grab rendered widget image and sample pixel at rotated +u occupied band:
    # local (u=1.9, v=0.5) -> map (0.0, 1.4) should be amber/coral OCCUPIED!
    # local (u=0.2, v=0.5) -> map (0.0, -0.3) should be blue-grey FREE!
    rendered = widget.grab().toImage()
    p_occ = widget.slam_map_to_px(0.0, 1.4)
    p_free = widget.slam_map_to_px(0.0, -0.3)
    assert p_occ is not None and p_free is not None

    c_occ = rendered.pixelColor(int(round(p_occ.x())), int(round(p_occ.y())))
    c_free = rendered.pixelColor(int(round(p_free.x())), int(round(p_free.y())))
    # Occupied pixel has high red (amber ~232) vs free pixel (blue-grey ~68)
    assert c_occ.red() > 180
    assert c_free.red() < 110 and c_free.blue() > c_free.red()


def test_rover_frame_matching_clipping_and_stale_buffer_replacement(qtbot, clock):
    """Rover renders only when frame matches, clips strictly inside viewport, and map updates replace buffers."""
    cfg = load_config("cac2026")
    store = TelemetryStore(arm_kind=cfg.arm.kind, is_mock_session=False, clock=clock)

    w, h, res = 40, 40, 0.05
    grid1 = decode_occupancy_grid(
        data=[0] * (w * h),  # all FREE
        width=w,
        height=h,
        resolution=res,
        origin_x=-1.0,
        origin_y=-1.0,
        origin_yaw=0.0,
        frame_id="map",
        timestamp=clock(),
    )
    assert grid1 is not None
    store.update_occupancy_grid(grid1)

    widget = ArenaMapWidget(cfg)
    qtbot.addWidget(widget)
    widget.resize(640, 480)
    widget.show()

    # 1. Mismatched frame ("odom" != "map") must NOT plot rover at (0, 0)
    store.update_odometry(
        OdometryTelemetry(
            x_m=0.0, y_m=0.0, yaw_rad=0.0, vx_mps=0.0, wz_rps=0.0,
            frame_id="odom", status=DataStatus.SIMULATION_LIVE, timestamp=clock(),
        )
    )
    widget.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(20)
    img_odom = widget.grab().toImage()

    # 2. Matching frame ("map" == "map") plots rover footprint at (0, 0)
    store.update_odometry(
        OdometryTelemetry(
            x_m=0.0, y_m=0.0, yaw_rad=0.0, vx_mps=0.0, wz_rps=0.0,
            frame_id="map", status=DataStatus.SIMULATION_LIVE, timestamp=clock(),
        )
    )
    widget.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(20)
    img_map = widget.grab().toImage()
    assert img_odom != img_map

    # 3. Out-of-bounds rover pose (x=0, y=+50m -> far above viewport) must be CLIPPED (never paints header y=0..22)
    store.update_odometry(
        OdometryTelemetry(
            x_m=0.0, y_m=50.0, yaw_rad=0.0, vx_mps=0.0, wz_rps=0.0,
            frame_id="map", status=DataStatus.SIMULATION_LIVE, timestamp=clock(),
        )
    )
    widget.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(20)
    img_oob = widget.grab().toImage()
    # Top strip right of caption (x=500..620, y=4..18) must stay clean canvas background (#0B0F14)
    bg_expected = QColor("#0B0F14")
    for x_chk in range(500, 620, 10):
        assert img_oob.pixelColor(x_chk, 10) == bg_expected

    # 4. Subsequent map update (all OCCUPIED) must replace image buffer with zero stale pixels
    grid2 = decode_occupancy_grid(
        data=[100] * (w * h),
        width=w,
        height=h,
        resolution=res,
        origin_x=-1.0,
        origin_y=-1.0,
        origin_yaw=0.0,
        frame_id="map",
        timestamp=clock(),
    )
    assert grid2 is not None
    store.update_occupancy_grid(grid2)
    widget.update_snapshot(store.snapshot(), store.get_latest_occupancy_grid())
    qtbot.wait(20)

    rendered2 = widget.grab().toImage()
    p_mid = widget.slam_map_to_px(0.3, 0.3)
    assert p_mid is not None
    c_mid = rendered2.pixelColor(int(round(p_mid.x())), int(round(p_mid.y())))
    assert c_mid.red() > 180  # Updated to amber/coral occupied (not stale blue-grey free)


def test_realistic_140x90_stationary_slam_map_renders_at_1280x720(qtbot):
    """End-to-end headless 1280x720 dashboard render of a 140x90 stationary RTAB-Map snapshot."""
    w, h, res = 140, 90, 0.05
    ox, oy = -0.525, -1.575
    cells = np.full((h, w), -1, dtype=np.int8)
    ys = oy + (np.arange(h)[:, None] + 0.5) * res
    xs = ox + (np.arange(w)[None, :] + 0.5) * res
    r = np.hypot(xs, ys)
    ang = np.arctan2(ys, xs)
    cells[(r >= 0.45) & (r <= 3.7) & (np.abs(ang) <= math.radians(28.0))] = 0
    cells[(r >= 3.55) & (r <= 3.7) & (np.abs(ang) <= math.radians(28.0))] = 100
    for bx, by in ((2.0, 0.3), (2.9, -0.5), (3.1, 0.6)):
        cells[np.hypot(xs - bx, ys - by) <= 0.20] = 100

    grid = decode_occupancy_grid(
        data=cells.ravel().tolist(),
        width=w,
        height=h,
        resolution=res,
        origin_x=ox,
        origin_y=oy,
        origin_yaw=0.0,
        frame_id="map",
        stamp_sec=15.0,
        timestamp=time.monotonic(),
    )
    assert grid is not None

    win = MainWindow(profile="cac2026", transport="mock", enable_file_logging=False)
    qtbot.addWidget(win)
    win.resize(1280, 720)
    win.show()
    win.store._is_mock = False
    win.store.update_occupancy_grid(grid)
    win.store.update_odometry(
        OdometryTelemetry(
            x_m=0.0, y_m=0.0, yaw_rad=0.0, vx_mps=0.0, wz_rps=0.0,
            frame_id="map", status=DataStatus.SIMULATION_LIVE, timestamp=time.monotonic(),
        )
    )
    win._refresh_all()
    qtbot.wait(30)

    assert win.safety.is_read_only is True
    assert "140x90 @ 0.05m" in win.vision_panel.arena_widget.map_caption
    assert "NOT ARENA-FIXED" in win.vision_panel.arena_widget.map_caption
    img = win.grab().toImage()
    assert img.width() == 1280 and img.height() == 720

    win.close()
