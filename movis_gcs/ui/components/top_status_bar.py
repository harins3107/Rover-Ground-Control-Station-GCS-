"""Compact 44px top status bar for the single-page Jetson-optimized MOVIS GCS."""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import QComboBox, QFrame, QHBoxLayout, QLabel, QPushButton, QWidget

from movis_gcs.core.telemetry_models import (
    ConnectionState,
    ControlMode,
    SafetyState,
    TelemetrySnapshot,
)
from movis_gcs.ui.components.status_badge import StatusBadge
from movis_gcs.ui.design_system import PALETTE, make_icon


class TopStatusBar(QFrame):
    """Compact always-visible header with only essential operator status and SOFTWARE STOP."""

    software_stop_clicked = Signal()
    rearm_clicked = Signal()
    profile_changed = Signal(str)
    settings_clicked = Signal()

    def __init__(self, active_profile: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("TopStatusBar")
        self.setFixedHeight(44)

        layout = QHBoxLayout(self)
        layout.setContentsMargins(10, 5, 10, 5)
        layout.setSpacing(7)

        # MOVIS brand identity
        brand = QLabel("MOVIS // GCS")
        brand.setObjectName("BrandTitle")
        layout.addWidget(brand)

        layout.addWidget(self._divider())

        # Active profile switcher: Physical / Physical Manual / Sim M2 / CAC 2026 / Manual / Full Ops
        self.profile_combo = QComboBox()
        self.profile_combo.addItem("Physical (Mock Only)", "physical")
        self.profile_combo.addItem("Physical Manual (ROS 2)", "physical_manual")
        self.profile_combo.addItem("Sim M2 (5-DOF)", "simulation")
        self.profile_combo.addItem("CAC 2026 (3-DOF)", "cac2026")
        self.profile_combo.addItem("CAC 2026 Manual", "cac2026_manual")
        self.profile_combo.addItem("CAC 2026 Ops (Full)", "cac2026_ops")
        self.profile_combo.addItem("CAC 2027 Physical Ops", "cac2027_ops")
        self.profile_combo.addItem("CAC 2027 Nav Sim", "cac2027_sim")
        init_idx = self.profile_combo.findData(active_profile)
        self.profile_combo.setCurrentIndex(init_idx if init_idx >= 0 else 0)
        self.profile_combo.setFixedHeight(28)
        self.profile_combo.setMinimumWidth(148)
        self.profile_combo.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.profile_combo.currentIndexChanged.connect(self._on_profile_selected)
        layout.addWidget(self.profile_combo)

        # ROS 2 / transport connection & data provenance badge
        self.conn_badge = StatusBadge("MOCK · OFFLINE", "warn")
        layout.addWidget(self.conn_badge)
        # Keep alias `mock_badge` for concise test/introspection access
        self.mock_badge = self.conn_badge

        layout.addStretch()

        # Rover control mode & safety state
        self.mode_badge = StatusBadge("MONITOR", "muted")
        self.safety_badge = StatusBadge("DISARMED", "warn")
        layout.addWidget(self.mode_badge)
        layout.addWidget(self.safety_badge)

        layout.addWidget(self._divider())

        # Explicit Re-Arm control
        self.rearm_button = QPushButton("RE-ARM")
        self.rearm_button.setObjectName("RearmButton")
        self.rearm_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.rearm_button.setToolTip(
            "Explicit operator re-arm into safe MONITOR mode (requires zero drive & healthy link)."
        )
        self.rearm_button.setFixedHeight(30)
        self.rearm_button.setMinimumWidth(72)
        self.rearm_button.clicked.connect(self.rearm_clicked.emit)
        layout.addWidget(self.rearm_button)

        # Prominent, unmistakable SOFTWARE STOP button (explicitly not a physical E-stop)
        self.stop_button = QPushButton("SOFTWARE STOP")
        self.stop_button.setObjectName("SoftwareStopButton")
        self.stop_button.setIcon(make_icon("stop", "#FFFFFF", 12))
        self.stop_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.stop_button.setFixedHeight(30)
        self.stop_button.setMinimumWidth(148)
        self.stop_button.setToolTip(
            "SOFTWARE STOP (Shortcut: Space / Esc)\n"
            "Latches GCS safety state and immediately zeros drive commands.\n"
            "NOT a safety-rated physical Emergency Stop."
        )
        self.stop_button.clicked.connect(self.software_stop_clicked.emit)
        layout.addWidget(self.stop_button)

        # Subtle secondary Settings / Diagnostics trigger
        self.settings_button = QPushButton("Settings")
        self.settings_button.setIcon(make_icon("settings", PALETTE["text_secondary"], 12))
        self.settings_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.settings_button.setFixedHeight(30)
        self.settings_button.setToolTip("Transport backend, ROS 2 diagnostics, mock fault injection, and event log")
        self.settings_button.clicked.connect(self.settings_clicked.emit)
        layout.addWidget(self.settings_button)

        self._read_only = False
        self._arbiter_mode = False
        self._last_rearm_enabled: bool | None = None
        self._last_rearm_text: str | None = None
        self._last_safety_tip: str | None = None

    def set_read_only(self, read_only: bool) -> None:
        self._read_only = bool(read_only)
        if self._read_only:
            self.rearm_button.setEnabled(False)
            self._last_rearm_enabled = False

    def set_arbiter_mode(self, arbiter_mode: bool) -> None:
        self._arbiter_mode = bool(arbiter_mode)
        if self._arbiter_mode:
            self.rearm_button.setToolTip(
                "Clear Software STOP latch or arm into safe MONITOR/STANDBY (zero velocity; press MANUAL / T to drive)."
            )
        else:
            self.rearm_button.setToolTip(
                "Explicit operator re-arm into safe MONITOR mode (requires zero drive & healthy link)."
            )

    @staticmethod
    def _divider() -> QFrame:
        line = QFrame()
        line.setObjectName("HairlineV")
        line.setFixedHeight(20)
        return line

    def _on_profile_selected(self, index: int) -> None:
        key = self.profile_combo.itemData(index)
        if key:
            self.profile_changed.emit(str(key))

    def set_profile_silent(self, profile_name: str) -> None:
        self.profile_combo.blockSignals(True)
        idx = self.profile_combo.findData(profile_name)
        if idx >= 0:
            self.profile_combo.setCurrentIndex(idx)
        self.profile_combo.blockSignals(False)

    def update_from_snapshot(
        self,
        snap: TelemetrySnapshot,
        *,
        permission_state: str | None = None,
    ) -> None:
        cs = snap.link.connection_state

        # Combined concise ROS 2 / Transport status badge
        if snap.is_mock_session:
            if cs == ConnectionState.CONNECTED:
                self.conn_badge.set_state("MOCK DATA · OFFLINE", "warn")
            elif cs == ConnectionState.LOST:
                self.conn_badge.set_state("MOCK · LINK LOST", "fault")
            else:
                self.conn_badge.set_state("MOCK · DISCONNECTED", "muted")
        else:
            is_physical_ros = "Physical" in (snap.link.transport_name or "")
            if cs == ConnectionState.CONNECTED:
                self.conn_badge.set_state(
                    "ROS 2 · PHYSICAL LIVE" if is_physical_ros else "ROS 2 · SIM LIVE", "ok"
                )
            elif cs == ConnectionState.CONNECTING:
                self.conn_badge.set_state("ROS 2 · CONNECTING", "warn")
            elif cs == ConnectionState.LOST:
                self.conn_badge.set_state("ROS 2 · LINK LOST", "fault")
            else:
                self.conn_badge.set_state("ROS 2 · DISCONNECTED", "fault")

        # Control mode badge (operating mode — strictly separate from safety permission)
        mode = snap.control_mode
        mode_tone = (
            "accent"
            if mode == ControlMode.MANUAL
            else "ok"
            if mode == ControlMode.AUTONOMOUS
            else "muted"
        )
        self.mode_badge.set_state(mode.value, mode_tone)

        # Safety / control permission badge
        ss = snap.safety_state
        if self._arbiter_mode and permission_state is not None:
            perm_tones = {
                "CONTROL ENABLED": "ok",
                "MISSION ACTIVE": "ok",
                "MISSION READY": "accent",
                "STANDBY": "warn",
                "DISARMED": "warn",
                "SELECTING...": "accent",
                "RE-ARMING...": "accent",
                "SENSOR HOLD": "warn",
                "RC OVERRIDE": "warn",
                "STOPPED": "fault",
                "STOP LATCHED": "fault",
                "STOP UNCONFIRMED": "fault",
                "WATCHDOG FAULT": "fault",
                "DISCONNECTED": "fault",
                "LINK LOST": "fault",
            }
            self.safety_badge.set_state(permission_state, perm_tones.get(permission_state, "warn"))
        elif self._read_only and ss == SafetyState.DISARMED:
            self.safety_badge.set_state("READ-ONLY", "accent")
        elif ss == SafetyState.ARMED:
            self.safety_badge.set_state("ARMED", "ok")
        elif ss == SafetyState.DISARMED:
            self.safety_badge.set_state("DISARMED", "warn")
        elif ss == SafetyState.RC_OVERRIDE:
            self.safety_badge.set_state("RC OVERRIDE", "warn")
        elif ss == SafetyState.STOP_LATCHED:
            self.safety_badge.set_state("STOP LATCHED", "fault")
        elif ss == SafetyState.POWER_RAIL_LOSS:
            self.safety_badge.set_state("12V RAIL LOSS", "fault")
        else:
            self.safety_badge.set_state(ss.value, "fault")

        if snap.safety_reason != self._last_safety_tip:
            self.safety_badge.setToolTip(snap.safety_reason)
            self._last_safety_tip = snap.safety_reason

        can_try_rearm = (
            not self._read_only
            and ss != SafetyState.ARMED
            and cs == ConnectionState.CONNECTED
            and not snap.link.rc_override
            and snap.power.bus_power_present is not False
            and permission_state != "WATCHDOG FAULT"
        )
        if can_try_rearm != self._last_rearm_enabled:
            self.rearm_button.setEnabled(can_try_rearm)
            self._last_rearm_enabled = can_try_rearm
