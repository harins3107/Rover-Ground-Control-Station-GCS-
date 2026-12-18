"""Compact bottom-right live RealSense RGB camera preview panel.

Reuses the existing off-thread camera decoding pipeline (`RosWorkerThread` /
`PhysicalRosWorkerThread` -> `TelemetryStore.get_latest_camera_frame()`):
- Zero additional ROS subscriptions or worker threads.
- Zero per-frame QPixmap reallocations or redundant image format conversions
  (wraps packed `rgb8` bytes directly in `QImage.Format_RGB888`).
- Preserves native image aspect ratio with letterboxing (no stretching).
- Honestly indicates LIVE, STALE, UNAVAILABLE, or OFFLINE MOCK states — never
  labels mock, placeholder, or stale frames as live.
- Compact minimum height so it fits 1280x720 cleanly without shrinking the main
  SLAM map or blocking STOP / drive controls.
"""

from __future__ import annotations

from collections import deque
import time
from typing import Deque, Optional

from PySide6.QtCore import QRectF, QSize, Qt, Signal
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from movis_gcs.core.config_schema import GcsConfig
from movis_gcs.core.telemetry_models import CameraFrameData, DataStatus
from movis_gcs.ui.design_system import PALETTE


class _CameraCanvas(QWidget):
    """Lightweight aspect-ratio-preserving RGB888 canvas with zero widget rebuilds."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._frame_bytes: Optional[bytes] = None
        self._qimage: Optional[QImage] = None
        self._status: DataStatus = DataStatus.UNAVAILABLE
        self._is_mock_session: bool = True
        self._no_video_mode: bool = False
        self._topic: str = "/camera/image"
        self._paint_count: int = 0
        self.setMinimumSize(140, 0)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Ignored)

    def sizeHint(self) -> QSize:  # noqa: N802
        return QSize(300, 150)

    def minimumSizeHint(self) -> QSize:  # noqa: N802
        return QSize(140, 0)

    @property
    def has_frame(self) -> bool:
        return self._qimage is not None and not self._qimage.isNull()

    @property
    def paint_count(self) -> int:
        return self._paint_count

    @property
    def image_size(self) -> tuple[int, int]:
        if self._qimage is None or self._qimage.isNull():
            return (0, 0)
        return (self._qimage.width(), self._qimage.height())

    def set_expected_topic(self, topic: str) -> None:
        self._topic = topic or "/camera/image"

    def set_frame_state(
        self,
        *,
        rgb_bytes: Optional[bytes],
        width: int,
        height: int,
        status: DataStatus,
        is_mock_session: bool,
        topic: str,
        no_video_mode: bool = False,
    ) -> None:
        self._status = status
        self._is_mock_session = is_mock_session
        self._no_video_mode = bool(no_video_mode)
        self._topic = topic or self._topic

        if (
            not self._no_video_mode
            and not is_mock_session
            and status.is_active
            and rgb_bytes is not None
            and width > 0
            and height > 0
            and len(rgb_bytes) >= width * height * 3
        ):
            self._frame_bytes = rgb_bytes
            self._qimage = QImage(
                self._frame_bytes,
                width,
                height,
                width * 3,
                QImage.Format.Format_RGB888,
            )
        elif not self._no_video_mode and not is_mock_session and status == DataStatus.STALE and self._qimage is not None:
            # Keep last received frame visible only under an explicit STALE dim overlay
            pass
        else:
            self._frame_bytes = None
            self._qimage = None

        self.update()

    def clear_frame(self) -> None:
        self._frame_bytes = None
        self._qimage = None
        self._status = DataStatus.UNAVAILABLE
        self.update()

    def target_draw_rect(self) -> QRectF:
        """Compute aspect-ratio-preserving centered destination rectangle (pure, testable)."""
        rect = QRectF(self.rect().adjusted(1, 1, -1, -1))
        if (
            self._qimage is None
            or self._qimage.isNull()
            or rect.width() <= 2.0
            or rect.height() <= 2.0
        ):
            return QRectF()
        img_w = float(self._qimage.width())
        img_h = float(self._qimage.height())
        if img_w <= 0.0 or img_h <= 0.0:
            return QRectF()
        scale = min(rect.width() / img_w, rect.height() / img_h)
        tw = img_w * scale
        th = img_h * scale
        tx = rect.left() + (rect.width() - tw) * 0.5
        ty = rect.top() + (rect.height() - th) * 0.5
        return QRectF(tx, ty, tw, th)

    def paintEvent(self, event) -> None:  # noqa: N802
        self._paint_count += 1
        p = QPainter(self)
        rect = QRectF(self.rect().adjusted(1, 1, -1, -1))
        p.fillRect(self.rect(), QColor("#0B1017"))

        if self._qimage is not None and not self._qimage.isNull() and rect.width() > 4 and rect.height() > 4:
            dst = self.target_draw_rect()
            if not dst.isEmpty():
                p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)
                p.drawImage(dst, self._qimage)
            if self._status == DataStatus.STALE:
                p.fillRect(rect, QColor(11, 16, 23, 155))
                p.setPen(QColor(PALETTE["warn"]))
                p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Weight.Bold))
                p.drawText(rect, Qt.AlignmentFlag.AlignCenter, f"STALE · AWAITING {self._topic}")
        else:
            p.setFont(QFont("DejaVu Sans Mono", 8))
            if self._no_video_mode:
                p.setPen(QColor(PALETTE["warn"]))
                msg = "COMPETITION NO-VIDEO\nCamera stream disabled (scored run)"
            elif self._is_mock_session:
                p.setPen(QColor(PALETTE["warn"]))
                msg = "OFFLINE MOCK MODE\nNo live RealSense video stream"
            elif self._status == DataStatus.STALE:
                p.setPen(QColor(PALETTE["warn"]))
                msg = f"CAMERA STALE\n{self._topic}"
            else:
                p.setPen(QColor(PALETTE["text_secondary"]))
                msg = f"CAMERA UNAVAILABLE\nWaiting for {self._topic}"
            p.drawText(rect, Qt.AlignmentFlag.AlignCenter, msg)

        border_col = (
            PALETTE["warn"]
            if self._no_video_mode
            else PALETTE["ok"]
            if (not self._is_mock_session and self._status.is_active and self._qimage is not None)
            else PALETTE["warn"]
            if (self._is_mock_session or self._status == DataStatus.STALE)
            else PALETTE["border"]
        )
        p.setPen(QPen(QColor(border_col), 1.0))
        p.drawRect(rect)
        p.end()


class CameraPreviewPanel(QFrame):
    """Compact bottom-right RealSense RGB camera preview panel."""

    expand_camera_requested = Signal()
    no_video_toggled = Signal(bool)

    def __init__(self, config: GcsConfig, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("SurfacePanel")
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Ignored)
        self.setMinimumHeight(0)

        self._cfg = config
        self._expected_topic = self._resolve_topic(config)
        self._no_video_mode: bool = False
        self._last_seq: int = -1
        self._last_status: Optional[DataStatus] = None
        self._last_mock: Optional[bool] = None
        self._last_no_video: Optional[bool] = None
        self._last_title_txt: str = ""
        self._last_title_color: str = ""
        self._last_meta_txt: str = ""
        self._live_arrival_times: Deque[float] = deque(maxlen=30)

        root = QVBoxLayout(self)
        root.setContentsMargins(8, 4, 8, 5)
        root.setSpacing(3)

        hdr = QHBoxLayout()
        hdr.setContentsMargins(0, 0, 0, 0)
        hdr.setSpacing(6)

        self.title_label = QLabel("REALSENSE RGB · UNAVAILABLE")
        self.title_label.setObjectName("SectionTitle")
        hdr.addWidget(self.title_label)

        hdr.addStretch(1)

        self.meta_label = QLabel(self._expected_topic)
        self.meta_label.setObjectName("SectionMeta")
        hdr.addWidget(self.meta_label)

        self.no_video_button = QPushButton("NO-VID")
        self.no_video_button.setObjectName("ModeButton")
        self.no_video_button.setCheckable(True)
        self.no_video_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.no_video_button.setFixedHeight(18)
        self.no_video_button.setToolTip(
            "Competition No-Video mode: unsubscribes /camera/image during scored runs (per competition rules)"
        )
        self.no_video_button.toggled.connect(self.no_video_toggled.emit)
        self.no_video_button.setVisible(self._supports_no_video(config))
        hdr.addWidget(self.no_video_button)

        self.expand_button = QPushButton("FULL CAM")
        self.expand_button.setObjectName("ModeButton")
        self.expand_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.expand_button.setFixedHeight(18)
        self.expand_button.setToolTip("Toggle main viewport between full-screen CAMERA and SLAM MAP")
        self.expand_button.clicked.connect(self.expand_camera_requested.emit)
        hdr.addWidget(self.expand_button)

        root.addLayout(hdr)

        self.canvas = _CameraCanvas()
        self.canvas.set_expected_topic(self._expected_topic)
        root.addWidget(self.canvas, 1)

    def sizeHint(self) -> QSize:  # noqa: N802
        return QSize(320, 180)

    def minimumSizeHint(self) -> QSize:  # noqa: N802
        return QSize(180, 0)

    @staticmethod
    def _resolve_topic(config: GcsConfig) -> str:
        if config.ros_simulation and "camera_image" in config.ros_simulation.subscriptions:
            return str(config.ros_simulation.subscriptions["camera_image"])
        if config.ros_physical and "camera_image" in config.ros_physical.subscriptions:
            return str(config.ros_physical.subscriptions["camera_image"])
        return "/camera/image"

    @property
    def has_frame(self) -> bool:
        return self.canvas.has_frame

    @property
    def status_title(self) -> str:
        return self.title_label.text()

    @staticmethod
    def _supports_no_video(config: GcsConfig) -> bool:
        return config.profile_name in ("cac2027_ops", "cac2027_sim")

    @property
    def no_video_mode(self) -> bool:
        return self._no_video_mode

    def set_no_video_mode(self, enabled: bool) -> None:
        val = bool(enabled)
        self._no_video_mode = val
        self.no_video_button.blockSignals(True)
        self.no_video_button.setChecked(val)
        self.no_video_button.setProperty("active", "true" if val else "false")
        self.no_video_button.style().unpolish(self.no_video_button)
        self.no_video_button.style().polish(self.no_video_button)
        self.no_video_button.blockSignals(False)
        self._last_no_video = None
        if val:
            self._live_arrival_times.clear()
            self._set_header("REALSENSE RGB · NO-VIDEO (SCORED)", PALETTE["warn"], "Stream disabled")
            self.canvas.set_frame_state(
                rgb_bytes=None,
                width=0,
                height=0,
                status=DataStatus.UNAVAILABLE,
                is_mock_session=self._last_mock is True,
                topic=self._expected_topic,
                no_video_mode=True,
            )

    def apply_config(self, config: GcsConfig) -> None:
        self._cfg = config
        self._expected_topic = self._resolve_topic(config)
        self._last_seq = -1
        self._last_status = None
        self._last_mock = None
        self._last_no_video = None
        self._live_arrival_times.clear()
        self.no_video_button.setVisible(self._supports_no_video(config))
        self.canvas.set_expected_topic(self._expected_topic)
        self.canvas.clear_frame()
        if self._no_video_mode:
            self._set_header("REALSENSE RGB · NO-VIDEO (SCORED)", PALETTE["warn"], "Stream disabled")
        else:
            self._set_header("REALSENSE RGB · UNAVAILABLE", PALETTE["text_muted"], self._expected_topic)

    def sync_main_view_mode(self, view_mode: str) -> None:
        label = "SHOW MAP" if view_mode == "camera" else "FULL CAM"
        if self.expand_button.text() != label:
            self.expand_button.setText(label)

    def _estimate_fps(self, reported_fps: Optional[float], now: float) -> Optional[float]:
        if reported_fps is not None and reported_fps > 0.05:
            return reported_fps
        cutoff = now - 6.0
        while self._live_arrival_times and self._live_arrival_times[0] < cutoff:
            self._live_arrival_times.popleft()
        if len(self._live_arrival_times) >= 2:
            span = self._live_arrival_times[-1] - self._live_arrival_times[0]
            if span > 0.05:
                return round((len(self._live_arrival_times) - 1) / span, 1)
        return None

    def _set_header(self, title: str, color: str, meta: str) -> None:
        if title != self._last_title_txt:
            self.title_label.setText(title)
            self._last_title_txt = title
        if color != self._last_title_color:
            self.title_label.setStyleSheet(
                f"color: {color}; font-size: 10px; font-weight: 700; letter-spacing: 0.4px; background: transparent;"
            )
            self._last_title_color = color
        if meta != self._last_meta_txt:
            self.meta_label.setText(meta)
            self._last_meta_txt = meta

    def update_camera_frame(self, frame: CameraFrameData, is_mock_session: bool) -> None:
        if (
            frame.seq == self._last_seq
            and frame.status == self._last_status
            and is_mock_session == self._last_mock
            and self._no_video_mode == self._last_no_video
            and (frame.seq > 0 or self._last_seq != -1)
        ):
            return

        new_frame_arrived = frame.seq != self._last_seq and frame.seq > 0
        self._last_seq = frame.seq
        self._last_status = frame.status
        self._last_mock = is_mock_session
        self._last_no_video = self._no_video_mode

        topic = frame.topic or self._expected_topic
        now = time.monotonic()

        if self._no_video_mode:
            self._live_arrival_times.clear()
            self._set_header("REALSENSE RGB · NO-VIDEO (SCORED)", PALETTE["warn"], "Stream disabled")
        elif (
            not is_mock_session
            and frame.status.is_active
            and frame.rgb_bytes is not None
            and frame.width > 0
            and frame.height > 0
        ):
            if new_frame_arrived:
                self._live_arrival_times.append(now)
            fps = self._estimate_fps(frame.fps, now)
            fps_txt = f"{fps:.1f} Hz" if fps is not None else "LIVE"
            self._set_header(
                "REALSENSE RGB · LIVE",
                PALETTE["ok"],
                f"{frame.width}×{frame.height} · {fps_txt}",
            )
        elif is_mock_session:
            self._live_arrival_times.clear()
            self._set_header("REALSENSE RGB · OFFLINE MOCK", PALETTE["warn"], "No video")
        elif frame.status == DataStatus.STALE:
            self._set_header("REALSENSE RGB · STALE", PALETTE["warn"], topic)
        else:
            self._live_arrival_times.clear()
            self._set_header("REALSENSE RGB · UNAVAILABLE", PALETTE["fault"], topic)

        self.canvas.set_frame_state(
            rgb_bytes=None if self._no_video_mode else frame.rgb_bytes,
            width=0 if self._no_video_mode else frame.width,
            height=0 if self._no_video_mode else frame.height,
            status=DataStatus.UNAVAILABLE if self._no_video_mode else frame.status,
            is_mock_session=is_mock_session,
            topic=topic,
            no_video_mode=self._no_video_mode,
        )
