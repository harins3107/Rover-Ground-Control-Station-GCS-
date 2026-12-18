"""Compact collapsible Actuator Control panel: Simulation 5-DOF vs. Physical 2-Servo."""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from movis_gcs.core.config_schema import (
    ArmProfileConfig,
    PhysicalTwoServoArmConfig,
    SimFiveActuatorArmConfig,
    SimThreeActuatorLoaderConfig,
)
from movis_gcs.core.telemetry_models import DataStatus, TelemetrySnapshot
from movis_gcs.ui.design_system import PALETTE


class ActuatorPanel(QFrame):
    """Collapsible compact actuator panel fitting cleanly inside 1280x720 without scrolling."""

    actuator_commanded = Signal(str, float)
    home_requested = Signal()
    action_requested = Signal(str)
    actuator_stop_requested = Signal(str)  # "" for all joints, or specific joint name

    def __init__(
        self,
        arm_cfg: ArmProfileConfig,
        parent: QWidget | None = None,
        *,
        loader_read_only: bool = True,
    ) -> None:
        super().__init__(parent)
        self.setObjectName("SurfacePanel")
        self._arm_cfg = arm_cfg
        self._loader_read_only = bool(loader_read_only)
        self._expanded = False

        self._root = QVBoxLayout(self)
        self._root.setContentsMargins(10, 4, 10, 4)
        self._root.setSpacing(3)

        # Collapsible header bar
        hdr = QHBoxLayout()
        hdr.setSpacing(6)
        self.toggle_button = QPushButton("▸  ACTUATOR CONTROL")
        self.toggle_button.setObjectName("CollapseToggle")
        self.toggle_button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.toggle_button.clicked.connect(self.toggle_expanded)
        self._meta_label = QLabel("")
        self._meta_label.setObjectName("SectionMeta")
        hdr.addWidget(self.toggle_button, 1)
        hdr.addWidget(self._meta_label)
        self._root.addLayout(hdr)

        # Body container (recreated cleanly on profile switches to avoid ghost widgets)
        self._body_host: QWidget | None = None
        self._body_layout: QVBoxLayout | None = None

        self._sliders: dict[str, QSlider] = {}
        self._cmd_labels: dict[str, QLabel] = {}
        self._meas_labels: dict[str, QLabel] = {}
        self._joint_stop_btns: dict[str, QPushButton] = {}
        self._home_btn: QPushButton | None = None
        self._excavate_btn: QPushButton | None = None
        self._dump_btn: QPushButton | None = None
        self._gate_open_btn: QPushButton | None = None
        self._gate_close_btn: QPushButton | None = None
        self._stop_all_btn: QPushButton | None = None
        self._status_label: QLabel | None = None
        self._last_can_cmd: bool | None = None
        self._last_meta_txt: str = ""
        self._last_status_txt: str = ""
        self._last_status_err: bool | None = None

        self.rebuild_for_config(arm_cfg, loader_read_only=self._loader_read_only)

    @property
    def is_expanded(self) -> bool:
        return self._expanded

    def set_expanded(self, expanded: bool) -> None:
        self._expanded = bool(expanded)
        if self._body_host is not None:
            self._body_host.setVisible(self._expanded)
        self._update_toggle_text()

    def toggle_expanded(self) -> None:
        self.set_expanded(not self._expanded)

    def _update_toggle_text(self) -> None:
        arrow = "▾" if self._expanded else "▸"
        if isinstance(self._arm_cfg, SimFiveActuatorArmConfig):
            kind_lbl = "ACTUATOR CONTROL · 5-DOF SIM M2"
        elif isinstance(self._arm_cfg, SimThreeActuatorLoaderConfig):
            kind_lbl = "ACTUATOR CONTROL · 3-DOF CAC 2026"
        else:
            kind_lbl = "ACTUATOR CONTROL · 2-SERVO PHYSICAL"
        self.toggle_button.setText(f"{arrow}  {kind_lbl}")

    def rebuild_for_config(
        self,
        arm_cfg: ArmProfileConfig,
        *,
        loader_read_only: bool | None = None,
    ) -> None:
        self._arm_cfg = arm_cfg
        if loader_read_only is not None:
            self._loader_read_only = bool(loader_read_only)
        self._sliders.clear()
        self._cmd_labels.clear()
        self._meas_labels.clear()
        self._joint_stop_btns.clear()
        self._gate_open_btn = None
        self._gate_close_btn = None
        self._stop_all_btn = None
        self._last_can_cmd = None
        self._last_meta_txt = ""
        self._last_status_txt = ""
        self._last_status_err = None

        # Detach and destroy previous container immediately so zero ghost widgets remain
        if self._body_host is not None:
            self._root.removeWidget(self._body_host)
            self._body_host.hide()
            self._body_host.setParent(None)
            self._body_host.deleteLater()

        body = QWidget()
        body.setVisible(self._expanded)
        body_layout = QVBoxLayout(body)
        body_layout.setContentsMargins(0, 2, 0, 2)
        body_layout.setSpacing(4)
        self._body_host = body
        self._body_layout = body_layout
        self._root.addWidget(body)

        self._update_toggle_text()

        sep = QFrame()
        sep.setObjectName("HairlineH")
        self._body_layout.addWidget(sep)

        if isinstance(arm_cfg, PhysicalTwoServoArmConfig):
            self._meta_label.setText("OPEN-LOOP · UNCALIBRATED" if not arm_cfg.calibrated else "OPEN-LOOP")
            note = QLabel("2 open-loop RC servos (no feedback). Placeholder 1000–2000 us until calibrated.")
            note.setStyleSheet(f"color: {PALETTE['warn']}; font-size: 10px; background: transparent;")
            note.setWordWrap(True)
            self._body_layout.addWidget(note)

            for name, spec in arm_cfg.servos.items():
                self._add_actuator_row(
                    key=name,
                    label=f"S{spec.channel} {spec.label.split()[0]}",
                    min_i=spec.min_us,
                    max_i=spec.max_us,
                    init_i=spec.neutral_us,
                    scale=1.0,
                    cmd_init=f"{spec.neutral_us}us",
                    meas_init="N/A",
                )
            home_txt = "Neutral (1500us)"
        elif isinstance(arm_cfg, SimFiveActuatorArmConfig):
            self._meta_label.setText("INTERLOCKS ACTIVE")
            inter = arm_cfg.interlocks
            note = QLabel(
                f"Interlocks: Pusher requires Gate >= {inter.gate_open_min_rad:.1f} rad; "
                f"Gate Close requires Pusher <= {inter.pusher_home_max_m:.2f} m."
            )
            note.setObjectName("SectionMeta")
            note.setWordWrap(True)
            self._body_layout.addWidget(note)

            short_labels = {
                "boom_joint": "Boom",
                "stick_joint": "Stick",
                "bucket_joint": "Bucket",
                "gate_joint": "Rear Gate",
                "push_plate_joint": "Pusher",
            }
            for name, spec in arm_cfg.actuators.items():
                self._add_actuator_row(
                    key=name,
                    label=short_labels.get(name, spec.label),
                    min_i=int(round(spec.min_val * 100)),
                    max_i=int(round(spec.max_val * 100)),
                    init_i=int(round(spec.home_val * 100)),
                    scale=100.0,
                    cmd_init=f"{spec.home_val:+.2f}{spec.unit[0]}",
                    meas_init="N/A",
                )
            home_txt = "Stow / Home"
        elif isinstance(arm_cfg, SimThreeActuatorLoaderConfig):
            is_ro = self._loader_read_only
            self._meta_label.setText("PHASE 2A · READ-ONLY" if is_ro else "3-DOF RAMPED · IDLE")
            note = QLabel(
                "CAC 2026 3-DOF loader (read-only /joint_states observation). Actuator publishing remains disabled."
                if is_ro
                else "URDF limits: Lift [-2.10,+0.50], Bucket [-1.20,+2.00], Gate [0.00,+1.70] rad (ramped)."
            )
            note.setObjectName("SectionMeta")
            note.setWordWrap(True)
            self._body_layout.addWidget(note)

            short_labels = {
                "loader_lift_joint": "Lift",
                "loader_bucket_joint": "Bucket",
                "hopper_gate_joint": "Gate",
            }
            for name, spec in arm_cfg.actuators.items():
                self._add_actuator_row(
                    key=name,
                    label=short_labels.get(name, spec.label),
                    min_i=int(round(spec.min_val * 100)),
                    max_i=int(round(spec.max_val * 100)),
                    init_i=int(round(spec.home_val * 100)),
                    scale=100.0,
                    cmd_init="C:RO" if is_ro else f"T:{spec.home_val:+.2f}r",
                    meas_init="M:N/A",
                    include_stop=not is_ro,
                )
            home_txt = "Stow (Read-Only)" if is_ro else "STOW"
        else:
            home_txt = "Home"

        # Compact action row
        ctrl = QHBoxLayout()
        ctrl.setSpacing(5)
        self._home_btn = QPushButton(home_txt)
        self._home_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self._home_btn.setFixedHeight(24)
        self._home_btn.clicked.connect(self.home_requested.emit)
        ctrl.addWidget(self._home_btn)

        if isinstance(arm_cfg, SimThreeActuatorLoaderConfig) and not self._loader_read_only:
            self._gate_open_btn = QPushButton("GATE OPEN")
            self._gate_open_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            self._gate_open_btn.setFixedHeight(24)
            self._gate_open_btn.clicked.connect(lambda: self.action_requested.emit("gate_open"))
            ctrl.addWidget(self._gate_open_btn)

            self._gate_close_btn = QPushButton("GATE CLOSE")
            self._gate_close_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            self._gate_close_btn.setFixedHeight(24)
            self._gate_close_btn.clicked.connect(lambda: self.action_requested.emit("gate_close"))
            ctrl.addWidget(self._gate_close_btn)

            self._stop_all_btn = QPushButton("STOP ALL")
            self._stop_all_btn.setObjectName("SoftwareStopButton")
            self._stop_all_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            self._stop_all_btn.setFixedHeight(24)
            self._stop_all_btn.clicked.connect(lambda: self.actuator_stop_requested.emit(""))
            ctrl.addWidget(self._stop_all_btn)
            self._excavate_btn = None
            self._dump_btn = None
        else:
            self._excavate_btn = QPushButton("EXCAVATE")
            self._excavate_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            self._excavate_btn.setFixedHeight(24)
            self._excavate_btn.setEnabled(arm_cfg.mechanisms_enabled)
            self._excavate_btn.setToolTip(arm_cfg.mechanisms_note or "Disabled until firmware supports EXCAVATE")
            self._excavate_btn.clicked.connect(lambda: self.action_requested.emit("EXCAVATE"))
            ctrl.addWidget(self._excavate_btn)

            self._dump_btn = QPushButton("DUMP")
            self._dump_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            self._dump_btn.setFixedHeight(24)
            self._dump_btn.setEnabled(arm_cfg.mechanisms_enabled)
            self._dump_btn.setToolTip(arm_cfg.mechanisms_note or "Disabled until firmware supports DUMP")
            self._dump_btn.clicked.connect(lambda: self.action_requested.emit("DUMP"))
            ctrl.addWidget(self._dump_btn)
        ctrl.addStretch()
        self._body_layout.addLayout(ctrl)

        self._status_label = QLabel("Standby (requires ARMED + MANUAL)")
        self._status_label.setObjectName("SectionMeta")
        self._body_layout.addWidget(self._status_label)

    def _add_actuator_row(
        self,
        *,
        key: str,
        label: str,
        min_i: int,
        max_i: int,
        init_i: int,
        scale: float,
        cmd_init: str,
        meas_init: str,
        include_stop: bool = False,
    ) -> None:
        row = QHBoxLayout()
        row.setSpacing(5)

        lbl = QLabel(label)
        lbl.setObjectName("MutedLabel")
        lbl.setFixedWidth(52 if include_stop else 64)

        slider = QSlider(Qt.Orientation.Horizontal)
        slider.setRange(min_i, max_i)
        slider.setValue(init_i)
        slider.setFixedHeight(16)
        slider.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        slider.sliderReleased.connect(
            lambda n=key, s=slider, sc=scale: self.actuator_commanded.emit(n, s.value() / sc)
        )

        cmd_lbl = QLabel(cmd_init)
        cmd_lbl.setObjectName("MonoValue")
        cmd_lbl.setFixedWidth(62 if include_stop else 66)
        cmd_lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)

        meas_lbl = QLabel(meas_init)
        meas_lbl.setObjectName("MonoMuted")
        meas_lbl.setFixedWidth(62 if include_stop else 68)
        meas_lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)

        row.addWidget(lbl)
        row.addWidget(slider, 1)
        row.addWidget(cmd_lbl)
        row.addWidget(meas_lbl)
        if include_stop:
            stop_btn = QPushButton("STOP")
            stop_btn.setObjectName("SoftwareStopButton")
            stop_btn.setStyleSheet("padding: 0px 4px; font-size: 10px; font-weight: 700;")
            stop_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            stop_btn.setFixedSize(46, 20)
            stop_btn.clicked.connect(lambda _=False, n=key: self.actuator_stop_requested.emit(n))
            row.addWidget(stop_btn)
            self._joint_stop_btns[key] = stop_btn
        self._body_layout.addLayout(row)

        self._sliders[key] = slider
        self._cmd_labels[key] = cmd_lbl
        self._meas_labels[key] = meas_lbl

    def set_status_message(self, message: str, is_error: bool = False) -> None:
        if self._status_label is not None:
            if message != self._last_status_txt:
                self._status_label.setText(message)
                self._last_status_txt = message
            if is_error != self._last_status_err:
                color = PALETTE["warn"] if is_error else PALETTE["text_secondary"]
                self._status_label.setStyleSheet(f"color: {color}; font-size: 10px; background: transparent;")
                self._last_status_err = is_error

    def update_from_snapshot(
        self,
        snap: TelemetrySnapshot,
        can_command: bool,
        *,
        motion_state: str | None = None,
        targets: dict[str, float] | None = None,
        fault_reason: str | None = None,
    ) -> None:
        if not self._expanded:
            return

        is_ro_loader = isinstance(self._arm_cfg, SimThreeActuatorLoaderConfig) and self._loader_read_only
        effective_can_cmd = can_command and not is_ro_loader
        if effective_can_cmd != self._last_can_cmd:
            self._last_can_cmd = effective_can_cmd
            lock_tip = (
                "Read-only observation mode — loader actuators disabled"
                if is_ro_loader
                else "Requires ARMED + MANUAL mode (and stationary rover) to command actuators"
                if not effective_can_cmd
                else "Drag and release to command ramped position within URDF limits"
            )
            for slider in self._sliders.values():
                slider.setEnabled(effective_can_cmd)
                slider.setToolTip(lock_tip)
            if self._home_btn is not None:
                self._home_btn.setEnabled(effective_can_cmd)
                self._home_btn.setToolTip(
                    "Coordinated ramped STOW (lift=-1.45, bucket=+0.90, gate=0.00 rad)"
                    if effective_can_cmd
                    else lock_tip
                )
            if self._gate_open_btn is not None:
                self._gate_open_btn.setEnabled(effective_can_cmd)
                self._gate_open_btn.setToolTip("Open rear hopper gate (+1.40 rad, ramped)" if effective_can_cmd else lock_tip)
            if self._gate_close_btn is not None:
                self._gate_close_btn.setEnabled(effective_can_cmd)
                self._gate_close_btn.setToolTip("Close rear hopper gate (0.00 rad, ramped)" if effective_can_cmd else lock_tip)

        arm = snap.arm
        if isinstance(self._arm_cfg, SimThreeActuatorLoaderConfig) and not self._loader_read_only:
            fb_tag = arm.status.short_tag
            m_tag = motion_state or "IDLE"
            meta_txt = f"3-DOF · {m_tag} · {fb_tag}"
            if meta_txt != self._last_meta_txt:
                self._meta_label.setText(meta_txt)
                self._last_meta_txt = meta_txt
            if motion_state == "FAULT" and fault_reason:
                self.set_status_message(f"ACTUATOR FAULT: {fault_reason}", is_error=True)

        if isinstance(self._arm_cfg, PhysicalTwoServoArmConfig):
            for name, spec in self._arm_cfg.servos.items():
                cmd_val = arm.commanded.get(name, float(spec.neutral_us))
                if name in self._cmd_labels:
                    txt = f"{int(round(cmd_val))} us"
                    if self._cmd_labels[name].text() != txt:
                        self._cmd_labels[name].setText(txt)
                if name in self._meas_labels:
                    if self._meas_labels[name].text() != "N/A (OL)":
                        self._meas_labels[name].setText("N/A (OL)")
        elif isinstance(self._arm_cfg, (SimFiveActuatorArmConfig, SimThreeActuatorLoaderConfig)):
            for name, spec in self._arm_cfg.actuators.items():
                cmd_val = (
                    targets.get(name, arm.commanded.get(name, spec.home_val))
                    if targets is not None
                    else arm.commanded.get(name, spec.home_val)
                )
                meas_val = arm.measured.get(name)
                unit_s = "r" if spec.unit == "rad" else spec.unit
                if name in self._cmd_labels:
                    txt = "C:RO" if is_ro_loader else f"T:{cmd_val:+.2f}{unit_s}"
                    if self._cmd_labels[name].text() != txt:
                        self._cmd_labels[name].setText(txt)
                if name in self._meas_labels:
                    if arm.status.is_active and meas_val is not None:
                        mtxt = f"M:{meas_val:+.2f}{unit_s}"
                    elif arm.status == DataStatus.STALE:
                        mtxt = "STALE"
                    else:
                        mtxt = "M:N/A"
                    if self._meas_labels[name].text() != mtxt:
                        self._meas_labels[name].setText(mtxt)
