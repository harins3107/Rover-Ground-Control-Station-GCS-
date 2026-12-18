"""Compact Drive Control panel: mode toggle, 3x3 hold-to-move pad, speed sliders, and CMD/MEAS velocity."""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from movis_gcs.core.config_schema import GcsConfig
from movis_gcs.core.telemetry_models import ControlMode, DataStatus, TelemetrySnapshot
from movis_gcs.ui.components.status_badge import StatusBadge, TelemetryRow
from movis_gcs.ui.design_system import PALETTE, make_icon


class DrivePanel(QFrame):
    """Compact operator drive surface preserving deadman, mode gating, and STOP interlocks."""

    mode_requested = Signal(ControlMode)
    direction_held = Signal(str, bool)
    linear_speed_changed = Signal(float)
    angular_speed_changed = Signal(float)
    software_stop_clicked = Signal()

    def __init__(self, config: GcsConfig, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("SurfacePanel")
        self._cfg = config

        root = QVBoxLayout(self)
        root.setContentsMargins(10, 5, 10, 5)
        root.setSpacing(4)

        # Header row with Deadman badge inline
        hdr = QHBoxLayout()
        hdr.setSpacing(6)
        title = QLabel("DRIVE CONTROL")
        title.setObjectName("SectionTitle")
        self._meta_lbl = QLabel("WASD / ARROWS")
        self._meta_lbl.setObjectName("SectionMeta")
        self._deadman_badge = StatusBadge("LOCKED", "muted")
        hdr.addWidget(title)
        hdr.addWidget(self._meta_lbl)
        hdr.addStretch()
        hdr.addWidget(self._deadman_badge)
        root.addLayout(hdr)

        # Mode selector row
        mode_row = QHBoxLayout()
        mode_row.setSpacing(5)
        self._mode_buttons: dict[ControlMode, QPushButton] = {}
        for mode in (ControlMode.MONITOR, ControlMode.MANUAL, ControlMode.AUTONOMOUS):
            btn = QPushButton(mode.value)
            btn.setObjectName("ModeButton")
            btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            btn.setFixedHeight(24)
            btn.setProperty("active", "true" if mode == ControlMode.MONITOR else "false")
            btn.clicked.connect(lambda _=False, m=mode: self.mode_requested.emit(m))
            self._mode_buttons[mode] = btn
            mode_row.addWidget(btn)
        root.addLayout(mode_row)

        # Horizontal body: left 3x3 hold-to-move pad | right speed sliders & vel readouts
        body = QHBoxLayout()
        body.setSpacing(10)

        pad = QGridLayout()
        pad.setSpacing(4)
        self._pad_buttons: dict[str, QPushButton] = {}

        def make_pad_btn(direction: str, text: str, icon_name: str) -> QPushButton:
            b = QPushButton(text)
            b.setObjectName("DrivePadButton")
            b.setIcon(make_icon(icon_name, PALETTE["text_primary"], 12))
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            b.setFixedSize(64, 26)
            b.pressed.connect(lambda d=direction: self.direction_held.emit(d, True))
            b.released.connect(lambda d=direction: self.direction_held.emit(d, False))
            self._pad_buttons[direction] = b
            return b

        self._pad_stop = QPushButton("STOP")
        self._pad_stop.setObjectName("SoftwareStopButton")
        self._pad_stop.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self._pad_stop.setFixedSize(64, 26)
        self._pad_stop.clicked.connect(self.software_stop_clicked.emit)

        pad.addWidget(make_pad_btn("forward", "FWD", "up"), 0, 1)
        pad.addWidget(make_pad_btn("left", "LEFT", "left"), 1, 0)
        pad.addWidget(self._pad_stop, 1, 1)
        pad.addWidget(make_pad_btn("right", "RIGHT", "right"), 1, 2)
        pad.addWidget(make_pad_btn("reverse", "REV", "down"), 2, 1)
        body.addLayout(pad)

        # Right column inside drive panel: sliders + CMD/MEAS
        right = QVBoxLayout()
        right.setSpacing(4)

        self._lin_slider, self._lin_val = self._build_slider(
            right, "Linear", config.drive.max_linear_mps, config.drive.default_linear_mps, "m/s"
        )
        self._ang_slider, self._ang_val = self._build_slider(
            right, "Angular", config.drive.max_angular_rps, config.drive.default_angular_rps, "rad/s"
        )
        self._lin_slider.valueChanged.connect(self._on_lin_slider)
        self._ang_slider.valueChanged.connect(self._on_ang_slider)

        sep = QFrame()
        sep.setObjectName("HairlineH")
        right.addWidget(sep)

        self._cmd_row = TelemetryRow("CMD Vel", "+0.00 | +0.00", compact=True)
        self._meas_row = TelemetryRow("MEAS Vel", "N/A", compact=True)
        self._arbiter_row = TelemetryRow("Arbiter", "N/A", compact=True)
        self._arbiter_row.setVisible(False)
        right.addWidget(self._cmd_row)
        right.addWidget(self._meas_row)
        right.addWidget(self._arbiter_row)
        right.addStretch()

        body.addLayout(right, 1)
        root.addLayout(body)

        self._read_only = False
        self._arbiter_mode = False
        self._allow_autonomous = True
        self._last_can_drive: bool | None = None
        self._last_mode: ControlMode | None = None

    def set_read_only(self, read_only: bool) -> None:
        self.set_control_capabilities(
            read_only=read_only,
            arbiter_mode=self._arbiter_mode if not read_only else False,
            allow_autonomous=not read_only and self._allow_autonomous,
        )

    def set_control_capabilities(
        self,
        *,
        read_only: bool,
        arbiter_mode: bool = False,
        allow_autonomous: bool = True,
    ) -> None:
        self._read_only = bool(read_only)
        self._arbiter_mode = bool(arbiter_mode) and not self._read_only
        self._allow_autonomous = bool(allow_autonomous) and not self._read_only

        for mode, btn in self._mode_buttons.items():
            if mode == ControlMode.MONITOR:
                btn.setEnabled(True)
                btn.setToolTip("Return to safe MONITOR mode (deselects teleop in CAC manual profile)")
            elif mode == ControlMode.MANUAL:
                btn.setEnabled(not self._read_only)
                btn.setToolTip(
                    "Select MANUAL teleoperation via /drive_arbiter/select_teleop (Shortcut: T)"
                    if self._arbiter_mode
                    else "Switch to MANUAL drive mode"
                )
            elif mode == ControlMode.AUTONOMOUS:
                btn.setEnabled(self._allow_autonomous)
                is_stop_only = bool(
                    self._cfg.ros_simulation is not None
                    and self._cfg.ros_simulation.mission_control_mode == "stop_only"
                )
                btn.setToolTip(
                    "Autonomous missions are disabled in Phase 3 (manual driving only)"
                    if not self._allow_autonomous and not self._read_only
                    else "Read-only observation mode — AUTONOMOUS disabled"
                    if self._read_only
                    else "Switch GCS to AUTONOMOUS supervision (releases manual teleop; does NOT start mission_state_machine — launch sim with autonomy:=true)"
                    if is_stop_only
                    else "Switch to AUTONOMOUS mode"
                )

        self._arbiter_row.setVisible(self._arbiter_mode)
        if self._arbiter_mode:
            self._meta_lbl.setText("SHIFT+KEYS · HOLD PAD · T/N")
            self._meta_lbl.setToolTip(
                "T: Select MANUAL (teleop) | N: Return to MONITOR | "
                "Hold Shift + WASD/Arrows or hold pad buttons to move | Space/Esc: STOP"
            )
        else:
            self._meta_lbl.setText("WASD / ARROWS")
            self._meta_lbl.setToolTip("")

        if self._read_only:
            for btn in self._pad_buttons.values():
                btn.setEnabled(False)
                btn.setToolTip("Read-only observation mode — drive controls disabled")
            self._lin_slider.setEnabled(False)
            self._ang_slider.setEnabled(False)
            self._lin_slider.setToolTip("Read-only observation mode — speed controls disabled")
            self._ang_slider.setToolTip("Read-only observation mode — speed controls disabled")
            self._last_can_drive = False
            self._deadman_badge.set_state("READ-ONLY · MONITOR", "accent")
        else:
            self._lin_slider.setEnabled(True)
            self._ang_slider.setEnabled(True)
            self._lin_slider.setToolTip(f"Linear speed limit (max {self._cfg.drive.max_linear_mps:.2f} m/s)")
            self._ang_slider.setToolTip(f"Angular speed limit (max {self._cfg.drive.max_angular_rps:.2f} rad/s)")
            for btn in self._pad_buttons.values():
                btn.setToolTip("Hold to drive (release immediately stops)")

    @staticmethod
    def _build_slider(
        parent_layout: QVBoxLayout, label: str, max_val: float, default_val: float, unit: str
    ) -> tuple[QSlider, QLabel]:
        top = QHBoxLayout()
        top.setSpacing(4)
        lbl = QLabel(label)
        lbl.setObjectName("MutedLabel")
        val = QLabel(f"{default_val:.2f} {unit}")
        val.setObjectName("MonoValue")
        top.addWidget(lbl)
        top.addStretch()
        top.addWidget(val)
        parent_layout.addLayout(top)

        slider = QSlider(Qt.Orientation.Horizontal)
        slider.setRange(0, int(round(max_val * 100)))
        slider.setValue(int(round(default_val * 100)))
        slider.setFixedHeight(16)
        slider.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        parent_layout.addWidget(slider)
        return slider, val

    def _on_lin_slider(self, val: int) -> None:
        mps = val / 100.0
        self._lin_val.setText(f"{mps:.2f} m/s")
        self.linear_speed_changed.emit(mps)

    def _on_ang_slider(self, val: int) -> None:
        rps = val / 100.0
        self._ang_val.setText(f"{rps:.2f} rad/s")
        self.angular_speed_changed.emit(rps)

    def apply_config(self, config: GcsConfig) -> None:
        self._cfg = config
        self._lin_slider.blockSignals(True)
        self._ang_slider.blockSignals(True)
        self._lin_slider.setRange(0, int(round(config.drive.max_linear_mps * 100)))
        self._lin_slider.setValue(int(round(config.drive.default_linear_mps * 100)))
        self._lin_val.setText(f"{config.drive.default_linear_mps:.2f} m/s")
        self._ang_slider.setRange(0, int(round(config.drive.max_angular_rps * 100)))
        self._ang_slider.setValue(int(round(config.drive.default_angular_rps * 100)))
        self._ang_val.setText(f"{config.drive.default_angular_rps:.2f} rad/s")
        self._lin_slider.blockSignals(False)
        self._ang_slider.blockSignals(False)

    def set_held_directions(self, held: set[str]) -> None:
        for d, btn in self._pad_buttons.items():
            state = "true" if d in held else "false"
            if btn.property("held") != state:
                btn.setProperty("held", state)
                btn.style().unpolish(btn)
                btn.style().polish(btn)

    def update_from_snapshot(
        self,
        snap: TelemetrySnapshot,
        can_drive: bool,
        *,
        permission_state: str | None = None,
        command_rate_hz: float | None = None,
    ) -> None:
        if snap.control_mode != self._last_mode:
            self._last_mode = snap.control_mode
            for mode, btn in self._mode_buttons.items():
                active = "true" if snap.control_mode == mode else "false"
                if btn.property("active") != active:
                    btn.setProperty("active", active)
                    btn.style().unpolish(btn)
                    btn.style().polish(btn)

        effective_can_drive = can_drive and not self._read_only
        if effective_can_drive != self._last_can_drive:
            self._last_can_drive = effective_can_drive
            for btn in self._pad_buttons.values():
                btn.setEnabled(effective_can_drive)

        if self._read_only:
            self._deadman_badge.set_state("READ-ONLY · MONITOR", "accent")
        elif self._arbiter_mode and permission_state is not None:
            if permission_state == "CONTROL ENABLED":
                if snap.deadman_active:
                    self._deadman_badge.set_state("DEADMAN: ENGAGED", "accent")
                else:
                    self._deadman_badge.set_state("SHIFT / HOLD TO DRIVE", "ok")
            elif permission_state == "MISSION ACTIVE":
                self._deadman_badge.set_state("AUTONOMOUS · RUNNING", "ok")
            elif permission_state == "MISSION READY":
                self._deadman_badge.set_state("AUTONOMOUS · READY", "accent")
            elif permission_state == "SELECTING...":
                self._deadman_badge.set_state("SELECTING TELEOP...", "accent")
            elif permission_state == "STANDBY":
                self._deadman_badge.set_state("MONITOR · LOCKED", "warn")
            elif permission_state == "STOPPED":
                self._deadman_badge.set_state("STOP LATCHED", "fault")
            elif permission_state == "STOP LATCHED":
                self._deadman_badge.set_state("STOP LATCHED", "fault")
            elif permission_state == "STOP UNCONFIRMED":
                self._deadman_badge.set_state("STOP UNCONFIRMED", "fault")
            elif permission_state == "RC OVERRIDE":
                self._deadman_badge.set_state("RC OVERRIDE", "warn")
            elif permission_state == "SENSOR HOLD":
                self._deadman_badge.set_state("SENSOR HOLD", "warn")
            elif permission_state == "DISARMED":
                self._deadman_badge.set_state("DISARMED · LOCKED", "warn")
            elif permission_state == "RE-ARMING...":
                self._deadman_badge.set_state("RE-ARMING...", "accent")
            elif permission_state == "LINK LOST":
                self._deadman_badge.set_state("LINK LOST", "fault")
            elif permission_state == "WATCHDOG FAULT":
                self._deadman_badge.set_state("WATCHDOG FAULT", "fault")
            else:
                self._deadman_badge.set_state("DISCONNECTED", "fault")
        elif snap.deadman_active:
            self._deadman_badge.set_state("DEADMAN: ENGAGED", "accent")
        elif effective_can_drive:
            self._deadman_badge.set_state("DEADMAN: READY", "ok")
        else:
            self._deadman_badge.set_state("DRIVE LOCKED", "muted")

        cmd = snap.motor_command
        if cmd.status.is_active:
            tone = "accent" if (cmd.linear_mps != 0.0 or cmd.angular_rps != 0.0) else "primary"
            self._cmd_row.set_value(f"{cmd.linear_mps:+.2f} m/s | {cmd.angular_rps:+.2f} r/s", tone)
        else:
            self._cmd_row.set_value("+0.00 m/s | +0.00 r/s", "muted")

        if snap.odometry.status.is_active and snap.odometry.vx_mps is not None:
            wz = snap.odometry.wz_rps if snap.odometry.wz_rps is not None else 0.0
            self._meas_row.set_value(f"{snap.odometry.vx_mps:+.2f} m/s | {wz:+.2f} r/s", "ok")
        elif snap.odometry.status == DataStatus.STALE:
            self._meas_row.set_value("STALE", "warn")
        else:
            self._meas_row.set_value("N/A", "muted")

        if self._arbiter_mode:
            diag = snap.ros_diagnostics
            src = (diag.arbiter_active_source or "N/A").upper()
            arb_txt = "TRIP" if diag.arbiter_watchdog_tripped else ("OK" if diag.arbiter_status_ok else "N/A")
            gz_txt = (
                "TRIP"
                if (diag.gz_watchdog_tripped or diag.gz_watchdog_require_zero)
                else ("OK" if diag.gz_watchdog_ok else "N/A")
            )
            hz_suffix = f" {command_rate_hz:.0f}Hz" if (command_rate_hz and command_rate_hz > 0.0) else ""
            if diag.arbiter_watchdog_tripped or diag.gz_watchdog_tripped or diag.gz_watchdog_require_zero:
                arb_tone = "fault"
            elif src in ("TELEOP", "MISSION") and diag.arbiter_status_ok:
                arb_tone = "ok"
            elif diag.status.is_active:
                arb_tone = "warn"
            else:
                arb_tone = "muted"
            self._arbiter_row.set_value(f"{src} | A:{arb_txt} G:{gz_txt}{hz_suffix}", arb_tone)
