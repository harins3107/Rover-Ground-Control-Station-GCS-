"""Compact single-panel numerical Sensor Telemetry table (no charts or decorative cards)."""

from __future__ import annotations

import math

from PySide6.QtWidgets import QFrame, QVBoxLayout, QWidget

from movis_gcs.core.telemetry_models import DataStatus, MotorId, TelemetrySnapshot
from movis_gcs.ui.components.status_badge import SectionHeader, TelemetryRow


class TelemetryPanel(QFrame):
    """High-density numerical telemetry panel covering all 7 essential rover sensor groups."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("SurfacePanel")

        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 5, 10, 5)
        layout.setSpacing(1)

        self._header = SectionHeader("Sensor Telemetry", "MOCK DATA")
        layout.addWidget(self._header)

        # All 7 required compact telemetry groups:
        # 1. IMU (Roll, Pitch, Yaw, Wz, Rate/Status)
        self.imu_att_row = TelemetryRow("IMU Attitude", "N/A", compact=True)
        self.imu_rate_row = TelemetryRow("IMU Gyro Z / Rate", "N/A", compact=True)
        # 2. LiDAR (Availability, Scan Hz, Obstacles/Craters)
        self.lidar_row = TelemetryRow("LiDAR Scan", "N/A", compact=True)
        # 3. Encoders (Left RPM, Right RPM, Availability)
        self.enc_row = TelemetryRow("Encoders (L / R)", "N/A", compact=True)
        # 4. Camera (Availability, FPS)
        self.cam_row = TelemetryRow("Camera Stream", "N/A", compact=True)
        # 5. Localization (X, Y, Heading, State)
        self.loc_row = TelemetryRow("Localization", "N/A", compact=True)
        # 6. Drive (Commanded vs Measured summary)
        self.drive_row = TelemetryRow("Drive CMD / MEAS", "N/A", compact=True)
        # 7. Battery / Power (Voltage & Status; N/A when unavailable)
        self.power_row = TelemetryRow("Battery / Power", "N/A", compact=True)

        for row in (
            self.imu_att_row,
            self.imu_rate_row,
            self.lidar_row,
            self.enc_row,
            self.cam_row,
            self.loc_row,
            self.drive_row,
            self.power_row,
        ):
            layout.addWidget(row)

    def update_from_snapshot(self, snap: TelemetrySnapshot) -> None:
        self._header.set_meta("MOCK DATA" if snap.is_mock_session else "SIMULATION LIVE")

        # 1. IMU
        imu = snap.imu
        if imu.status.is_active and imu.roll_deg is not None and imu.pitch_deg is not None:
            yaw_txt = f"{imu.yaw_deg:+.1f}°" if imu.yaw_deg is not None else "N/A"
            self.imu_att_row.set_value(
                f"R:{imu.roll_deg:+.1f}°  P:{imu.pitch_deg:+.1f}°  Y:{yaw_txt}",
                "primary",
            )
            wz_txt = f"{imu.gyro_z:+.2f} r/s" if imu.gyro_z is not None else "N/A"
            hz_txt = f"{imu.rate_hz:.0f} Hz" if imu.rate_hz is not None else "-- Hz"
            self.imu_rate_row.set_value(f"Wz {wz_txt} · {hz_txt} [{imu.status.short_tag}]", "ok")
        elif imu.status == DataStatus.STALE:
            self.imu_att_row.set_value("STALE", "warn")
            self.imu_rate_row.set_value("STALE", "warn")
        else:
            self.imu_att_row.set_value("N/A", "muted")
            self.imu_rate_row.set_value("N/A (Unavailable)", "muted")

        # 2. LiDAR
        lidar = snap.sensors.get("LiDAR")
        diag = snap.ros_diagnostics
        if diag.lidar_mode == "cloud_3d" and diag.lidar_cloud_points is not None and lidar and lidar.status.is_active:
            hz = f"{diag.lidar_cloud_rate_hz:.1f} Hz" if diag.lidar_cloud_rate_hz is not None else "-- Hz"
            self.lidar_row.set_value(
                f"3D · {hz} · {diag.lidar_cloud_points} pts (no 3D view) [{lidar.status.short_tag}]",
                "ok",
            )
        elif lidar and lidar.status.is_active:
            hz = f"{lidar.rate_hz:.1f} Hz" if lidar.rate_hz is not None else "-- Hz"
            pts = len(snap.scan_points_xy)
            crt = len(snap.crater_points_xy)
            raw_pts = diag.scan_raw_valid_points
            if raw_pts is not None and not snap.is_mock_session:
                if diag.scan_filtered_active:
                    self.lidar_row.set_value(
                        f"OK · {hz} · {raw_pts} raw / {pts} obst · {crt} crt [{lidar.status.short_tag}]", "ok"
                    )
                else:
                    self.lidar_row.set_value(
                        f"OK · {hz} · {raw_pts} raw (loc wait) · {crt} crt [{lidar.status.short_tag}]", "ok"
                    )
            else:
                self.lidar_row.set_value(
                    f"OK · {hz} · {pts} pts / {crt} crt [{lidar.status.short_tag}]", "ok"
                )
        elif lidar and lidar.status == DataStatus.STALE:
            self.lidar_row.set_value("STALE", "warn")
        else:
            self.lidar_row.set_value("N/A (Unavailable)", "muted")

        # 3. Encoders (Left vs Right wheel RPM)
        fl = snap.wheel_feedback.get(MotorId.FL)
        fr = snap.wheel_feedback.get(MotorId.FR)
        rl = snap.wheel_feedback.get(MotorId.RL)
        rr = snap.wheel_feedback.get(MotorId.RR)
        enc_states = [wf.status for wf in snap.wheel_feedback.values()]
        if (
            enc_states
            and all(s.is_active for s in enc_states)
            and fl is not None
            and fr is not None
            and fl.measured_rpm is not None
            and fr.measured_rpm is not None
        ):
            l_rpm = (
                (fl.measured_rpm + rl.measured_rpm) / 2.0
                if (rl is not None and rl.measured_rpm is not None)
                else fl.measured_rpm
            )
            r_rpm = (
                (fr.measured_rpm + rr.measured_rpm) / 2.0
                if (rr is not None and rr.measured_rpm is not None)
                else fr.measured_rpm
            )
            self.enc_row.set_value(
                f"L:{l_rpm:+5.1f}  R:{r_rpm:+5.1f} RPM [{fl.status.short_tag}]", "ok"
            )
        elif any(s == DataStatus.STALE for s in enc_states):
            self.enc_row.set_value("STALE", "warn")
        else:
            self.enc_row.set_value("N/A (Unavailable)", "muted")

        # 4. Camera
        cam = snap.sensors.get("Camera")
        if cam and cam.status.is_active:
            fps = f"{cam.rate_hz:.1f} Hz" if cam.rate_hz is not None else "-- Hz"
            self.cam_row.set_value(f"ONLINE · {fps} [{cam.status.short_tag}]", "ok")
        elif cam and cam.status == DataStatus.STALE:
            self.cam_row.set_value("STALE", "warn")
        else:
            self.cam_row.set_value("N/A (No Stream)", "muted")

        # 5. Localization
        odom = snap.odometry
        if (
            odom.status.is_active
            and odom.x_m is not None
            and odom.y_m is not None
            and odom.yaw_rad is not None
        ):
            if snap.is_mock_session:
                loc_state = "MOCK"
            elif snap.ros_diagnostics.localization_initialized is True:
                loc_state = "FIXED"
            elif snap.ros_diagnostics.localization_initialized is False:
                loc_state = "SEARCH"
            else:
                loc_state = odom.frame_id.upper()
            hdg = math.degrees(odom.yaw_rad)
            self.loc_row.set_value(
                f"X:{odom.x_m:+.2f} Y:{odom.y_m:+.2f} H:{hdg:+.0f}° [{loc_state}]",
                "ok" if loc_state in ("FIXED", "MOCK") else "accent",
            )
        elif odom.status == DataStatus.STALE:
            self.loc_row.set_value("STALE", "warn")
        else:
            self.loc_row.set_value("N/A", "muted")

        # 6. Drive Commanded vs Measured
        cmd = snap.motor_command
        if diag.read_only_mode:
            cmd_v = "RO"
        else:
            cmd_v = f"{cmd.linear_mps:+.2f}/{cmd.angular_rps:+.2f}" if cmd.status.is_active else "0.00/0.00"
        if odom.status.is_active and odom.vx_mps is not None:
            wz = odom.wz_rps if odom.wz_rps is not None else 0.0
            meas_v = f"{odom.vx_mps:+.2f}/{wz:+.2f}"
            tone = (
                "accent"
                if (not diag.read_only_mode and (cmd.linear_mps != 0.0 or cmd.angular_rps != 0.0))
                else "primary"
            )
        else:
            meas_v = "N/A"
            tone = "muted"
        self.drive_row.set_value(f"C {cmd_v} · M {meas_v}", tone)

        # 7. Battery / Power (never fabricated)
        pwr = snap.power
        if pwr.status == DataStatus.UNAVAILABLE or pwr.bus_voltage_v is None:
            self.power_row.set_value("N/A (Not Available)", "muted")
        elif pwr.bus_power_present is False:
            self.power_row.set_value(f"{pwr.bus_voltage_v:.1f}V · 12V RAIL LOSS", "fault")
        elif pwr.status == DataStatus.STALE:
            self.power_row.set_value(f"{pwr.bus_voltage_v:.2f}V (STALE)", "warn")
        else:
            curr = f"{pwr.main_current_a:.1f}A" if pwr.main_current_a is not None else "--A"
            self.power_row.set_value(
                f"{pwr.bus_voltage_v:.2f}V · {curr} [{pwr.status.short_tag}]", "ok"
            )
