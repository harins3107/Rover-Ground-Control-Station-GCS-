# MOVIS Rover Ground Control Station (GCS)

**Minimal Jetson-Optimized Single-Page GCS (`v0.3.0-jetson-ui`)**

A lightweight, standalone Python + PySide6 single-page Ground Control Station optimized for **NVIDIA Jetson Orin Nano** (`1280 × 720` primary layout without vertical scrolling, scaling cleanly to `1366 × 768` and `1920 × 1080`). Supports:
- **Offline Mock Mode (`MockTransport`)** for both `physical` and `simulation` profiles (zero ROS 2 or hardware dependencies).
- **Live ROS 2 Jazzy + Gazebo Harmonic Simulation Mode (`RosTransport`)** for the `simulation` profile only, running `rclpy` inside a dedicated `QThread` and routing manual drive strictly through `/cmd_vel_nav` → `velocity_smoother` → `collision_monitor` → `/cmd_vel`.

> **Safety Boundary:** The `physical` rover profile remains strictly **offline-only (`mock`)**. Zero physical rover, Jetson Orin Nano hardware bridge, ESP32, or serial connections are permitted or implemented. All UI views clearly distinguish **`ROS 2 · SIM LIVE`**, **`MOCK DATA · OFFLINE`**, **`DISCONNECTED`**, **`STALE`**, and **`UNAVAILABLE / N/A`**.

---

## 1. Architecture Overview

```text
main.py
 └── MainWindow (Single-Page PySide6, decoupled 20 Hz control / 10 Hz vision / 6.7 Hz telemetry)
      ├── TopStatusBar       (MOVIS brand, Profile switcher, ROS 2/Mock status, Mode, Safety, RE-ARM, SOFTWARE STOP, Settings)
      ├── VisionPanel        (Left 59% — Single switchable ARENA MAP [default] / CAMERA viewport + bottom pose bar)
      ├── DrivePanel         (Right top — Mode buttons, 3x3 hold-to-move pad, speed sliders, deadman badge, CMD vs MEAS)
      ├── TelemetryPanel     (Right middle — Single compact table: IMU, LiDAR, Encoders, Camera, Localization, Drive, Power)
      ├── ActuatorPanel      (Right bottom — Collapsible 5-DOF Sim w/ interlocks OR 2-Servo Physical open-loop)
      ├── SettingsDialog     (Lazy on-demand dialog: transport switch, mock fault injection, ROS 2 diagnostics, event log)
      ├── Controllers        (ControlModeManager, DriveController, PhysicalTwoServoController, SimFiveActuatorController)
      ├── SafetyManager      (Safe DISARMED startup, latched SOFTWARE STOP, explicit Re-Arm, link/RC/rail locks)
      ├── Core               (ConfigLoader, TelemetryStore w/ dataclasses.replace snapshots, EventLogger)
      └── Comms              (TransportInterface, MockTransport, RosTransport + RosWorker QThread + ros_codecs)
```

---

## 2. Project Folder Structure

```text
/home/lenovo/movis_rover_gui/
├── main.py                              # Application entry point (--profile physical|simulation --transport mock|ros2_sim)
├── pyproject.toml                       # Project metadata and pytest-qt configuration
├── requirements.txt                     # Minimal dependency specification
├── README.md                            # Documentation
├── .gitignore
├── config/
│   ├── default.yaml                     # Shared UI rates, staleness thresholds, logging, protected topics
│   ├── profile_physical.yaml            # 4WD skid-steer + 2 open-loop physical RC servos (offline-only)
│   └── profile_sim.yaml                 # 4WD skid-steer + 5-actuator cac_sim reference model + ROS 2 topics
├── docs/
│   └── screenshots_redesign/            # Captured 1280x720 single-page Jetson-optimized verification screenshots
├── movis_gcs/
│   ├── core/                            # config_schema, config_loader, telemetry_models, telemetry_store, event_logger
│   ├── comms/                           # base_transport, mock_transport, ros_transport, ros_worker, ros_codecs, contracts
│   ├── safety/                          # safety_manager
│   ├── controllers/                     # control_mode_manager, drive_controller, arm_base, arm_physical_2servo, arm_sim_5dof
│   └── ui/                              # design_system, main_window, components/, widgets/
└── tests/                               # 28 automated unit, safety, controller, ROS 2 codec/transport, and headless UI tests
```

---

## 3. Dependencies & Isolated Installation (Zero System / ROS Changes)

Milestone 1 uses a project-local standalone `uv` binary (`.tools/uv`) and project-local virtual environment (`.venv`). No `apt`, `sudo`, system Python, ROS 2 Jazzy, or Gazebo packages are modified.

### Verified Installed Versions (`.venv` — Aligned with ROS 2 Jazzy System NumPy)
- `Python`: `3.12.3` (system interpreter via `--system-site-packages`)
- `uv`: `0.13.12` (project-local `.tools/uv`)
- `PySide6`: `6.8.3` (`pyside6-essentials`, `pyside6-addons`, `shiboken6`)
- `pyqtgraph`: `0.14.0`
- `numpy`: `1.26.4` (inherited from `/usr/lib/python3/dist-packages/numpy` for ROS 2 Jazzy C++ ABI compatibility)
- `PyYAML`: `6.0.1`
- `pytest`: `9.2.0`
- `pytest-qt`: `4.5.0`

### Exact Setup Commands
```bash
cd /home/lenovo/movis_rover_gui

# 1. Install standalone user-space uv inside project .tools/
mkdir -p .tools
curl -LsSf -o .tools/uv.tar.gz \
  https://github.com/astral-sh/uv/releases/latest/download/uv-x86_64-unknown-linux-gnu.tar.gz
tar -xzf .tools/uv.tar.gz --strip-components=1 -C .tools
rm -f .tools/uv.tar.gz

# 2. Create project-local venv (preserving system ROS visibility for Milestone 2)
.tools/uv venv --python /usr/bin/python3 --system-site-packages .venv

# 3. Install Milestone 1 dependencies strictly inside .venv
.tools/uv pip install --python .venv/bin/python \
  "PySide6>=6.7,<6.9" "pyqtgraph>=0.13.7" "pytest-qt>=4.4"
```

---

## 4. Launching the Application

On Ubuntu 24.04 / WSLg (Wayland):
```bash
cd /home/lenovo/movis_rover_gui
.venv/bin/python main.py --profile physical
```

Or start directly with the Simulation profile:
```bash
.venv/bin/python main.py --profile simulation
```

### CAC 2026 Competition Simulator — Default Read-Only Mode (`cac2026`)
Strictly `MONITOR / READ-ONLY` (zero drive, actuator, or mission publishers):
```bash
source /opt/ros/jazzy/setup.bash
source /home/lenovo/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1

cd /home/lenovo/movis_rover_gui
.venv/bin/python main.py --profile cac2026 --transport ros2_sim
```

### CAC 2026 Competition Simulator — Phase 3 Opt-In Safe Manual Drive (`cac2026_manual`)
Unified single-window GCS with live camera, live SLAM map, telemetry, read-only 3-DOF loader feedback, and deadman-gated manual driving routed strictly through `/teleop/cmd_vel` → `drive_arbiter` (300 ms watchdog) → Gazebo `CmdVelWatchdog` (400 ms watchdog) → `DiffDrive`:
1. Terminal 1 — Launch Gazebo Harmonic competition simulation + `drive_arbiter`:
```bash
source /opt/ros/jazzy/setup.bash
source /home/lenovo/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
ros2 launch cac_sim sim.launch.py world:=competition x:=-3.5 y:=-1.5 yaw:=0 route_markers:=false
```
2. Terminal 2 — Launch RTAB-Map + EKF:
```bash
source /opt/ros/jazzy/setup.bash
source /home/lenovo/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
ros2 launch cac_sim rtabmap.launch.py viz:=false
```
3. Terminal 3 — Launch unified MOVIS GCS in opt-in manual drive mode:
```bash
source /opt/ros/jazzy/setup.bash
source /home/lenovo/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
cd /home/lenovo/movis_rover_gui
.venv/bin/python main.py --profile cac2026_manual --transport ros2_sim
```

**Phase 3 Manual Controls & Safety Boundaries:**
- Starts safely in `MONITOR` / `STANDBY` (`active_source = "none"`).
- Click **MANUAL** or press `T` to explicitly request `/drive_arbiter/select_teleop` (motion stays blocked until arbiter confirms).
- **Keyboard driving:** Hold `Shift` (deadman) + `W`/`A`/`S`/`D` or Arrow keys. Releasing `Shift` or direction key stops immediately.
- **Mouse driving:** Press and hold `FWD` / `REV` / `LEFT` / `RIGHT` buttons. Releasing inside or outside the button stops immediately.
- **Return to MONITOR:** Click **MONITOR** or press `N` (zeros velocity and calls `/drive_arbiter/select_none`).
- **Software STOP:** Click **SOFTWARE STOP** or press `Space` / `Esc` (zeros velocity, calls `/drive_arbiter/stop`, latches `STOPPED` until explicit **RE-ARM**).
- **Limits:** Initial conservative speeds `0.10 m/s` linear, `0.30 rad/s` angular; strict hard ceilings `0.35 m/s` linear, `1.50 rad/s` angular. Autonomous mode and 3-DOF loader/hopper actuators remain strictly disabled/read-only.

### CAC 2026 Competition Simulator — Phase 4 Unified Competition Console (`cac2026_ops`)
Full unified console supporting `MONITOR + MANUAL + AUTONOMOUS + 3-DOF LOADER/HOPPER CONTROL` (simulation only):
1. Terminal 1 — Gazebo Harmonic competition sim + `drive_arbiter` + Gazebo `CmdVelWatchdog`:
```bash
source /opt/ros/jazzy/setup.bash
source /home/lenovo/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
ros2 launch cac_sim sim.launch.py world:=competition x:=-3.5 y:=-1.5 yaw:=0 route_markers:=false
```
2. Terminal 2 — RTAB-Map + EKF:
```bash
source /opt/ros/jazzy/setup.bash
source /home/lenovo/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
ros2 launch cac_sim rtabmap.launch.py viz:=false
```
3. Terminal 3 — Autonomous Mission Supervisor (boots safely in `IDLE`/`READY`, zero auto-start):
```bash
source /opt/ros/jazzy/setup.bash
source /home/lenovo/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
ros2 launch cac_sim mission_controller.launch.py
```
4. Terminal 4 — Unified MOVIS GCS (`cac2026_ops`):
```bash
source /opt/ros/jazzy/setup.bash
source /home/lenovo/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
cd /home/lenovo/movis_rover_gui
.venv/bin/python main.py --profile cac2026_ops --transport ros2_sim
```
- **Authoritative Loader Interfaces:** `/arm/lift_cmd` (`[-2.10, +0.50]` rad, stowed `-1.45`), `/arm/bucket_cmd` (`[-1.20, +2.00]` rad, stowed `+0.90`), `/hopper/gate_cmd` (`[0.00, +1.70]` rad, stowed `0.00`) via `std_msgs/msg/Float64` with ramped smoothstep position control.
- **Exclusive Drive Arbitration:** Manual (`/teleop/cmd_vel`) and Autonomous (`/mission/cmd_vel`) are strictly mutually exclusive through `drive_arbiter` -> `/cmd_vel` -> Gazebo `CmdVelWatchdog` (400 ms).
- **Readiness Reports & Verification Evidence:** See [docs/phase4_autonomy_actuators/](docs/phase4_autonomy_actuators/).

### Live ROS 2 Jazzy Simulation Mode (Isolated `35ed89a` Worktree)
Terminal 1 — Launch Gazebo Harmonic + Nav2 (`cac_sim` commit `35ed89a`):
```bash
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
source /home/lenovo/cac_sim_m2_worktree/install/setup.bash
ros2 launch cac_sim cac_sim.launch.py seed:=42 autonomy:=true use_rviz:=false headless:=true
```
Terminal 2 — Launch MOVIS GCS connected to live simulation:
```bash
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
cd /home/lenovo/movis_rover_gui
.venv/bin/python main.py --profile simulation --transport ros2_sim
```

*(Note: `main.py` automatically selects `QT_QPA_PLATFORM=wayland` when `WAYLAND_DISPLAY` is present on WSLg. For headless smoke launches, pass `QT_QPA_PLATFORM=offscreen`.)*

---

## 5. Running Automated Tests

```bash
cd /home/lenovo/movis_rover_gui
QT_QPA_PLATFORM=offscreen .venv/bin/pytest -v
```

---

## 6. How `MockTransport` Works

`MockTransport` (`movis_gcs/comms/mock_transport.py`) provides a deterministic offline backend:
- Simulates connect, disconnect, and unexpected connection loss.
- Publishes clearly tagged `DataStatus.MOCK` telemetry (6-DOF IMU waveform with `yaw_deg=None` per CAC no-compass rule, mock odometry integration when armed and moving, mock power bus telemetry on physical profile only, and offline arena placeholder overlays).
- Strictly separates **Commanded** motor PWM from **Measured** encoder feedback: on the physical profile, encoders default to `UNAVAILABLE` (`N/A`) matching current ESP32 firmware reality; operators can toggle mock encoders, IMU availability, RC override (`CH5=1900`), 12 V power-rail loss, and stale-update freezing from the **Config → Mock Transport Scenarios** panel.
- Records all outbound `DRIVE`, `STOP`, `ARM`, `REARM`, and `MODE` commands in `command_log` for automated verification.

---

## 7. Safety Logic

> **Important Distinction:** The GCS **SOFTWARE STOP** is a software command-inhibition mechanism only. It is **NOT** a safety-rated physical Emergency Stop. The physical E-stop mushroom switch and relay circuit remain an independent hardware safety layer.

Enforced invariants (`SafetyManager` + `DriveController`):
1. **Safe Startup:** Always boots in `SafetyState.DISARMED` and `ControlMode.MONITOR`. All drive and actuator commands are rejected until explicitly armed and switched to `MANUAL`.
2. **Hold-to-Move Deadman:** Directional pad buttons and `WASD` / Arrow keys require continuous hold (keyboard autorepeat is filtered). Releasing all controls immediately transmits zero velocity (`GCS_RELEASE_ZERO`).
3. **Focus-Loss & App-Close Protection:** `WindowDeactivate`, `ApplicationDeactivate`, and `closeEvent` immediately clear held controls and emit zero velocity / STOP.
4. **Latched Software STOP:** Clicking **SOFTWARE STOP** or pressing `Space` / `Esc` latches `STOP_LATCHED`, forces `MONITOR` mode, and rejects motion until explicit operator **RE-ARM**.
5. **Explicit Re-Arm Gate:** Rejected unless operator confirms, link is connected, RC override is clear, 12 V rail loss is clear, and no drive control is held. Re-arming always lands in safe `MONITOR` mode (never auto-`MANUAL`).
6. **Connection Loss & Power Recovery:** Link loss, RC override, or 12 V power loss halts motion immediately. Reconnection or power restoration leaves the system `DISARMED` — motion never resumes automatically.
7. **Arbiter-Bypass Prevention:** `ConfigLoader` forbids direct `serial_port` keys and rejects teleop topics targeting protected Jetson arbiter outputs (`/cmd_vel_muxed`, `/arbiter/*`).

---

## 8. Simulation vs. Physical Rover Profiles

| Attribute | `config/profile_sim.yaml` | `config/profile_physical.yaml` |
|---|---|---|
| Drive | 4WD skid-steer (`r=0.12 m`, `track=0.66 m`) | 4WD skid-steer (`wheel_radius`, `track_width`, `encoder_cpr` = `UNKNOWN/null`) |
| Arm / Mechanism | **5 simulated actuators** (`Boom`, `Stick`, `Bucket`, `Rear Gate`, `Push Plate`) with feedback + gate/pusher interlocks | **2 physical RC servos** (open-loop `1000–2000 us`, `has_position_feedback=false`, `calibrated=false`) |
| `EXCAVATE` / `DUMP` | Disabled (Milestone 1) | Disabled (`MECHANISM_ACTIONS_ENABLED = false` in firmware spec) |
| Encoders Default | `MOCK` (expected in sim) | `UNAVAILABLE` (`N/A` — not implemented in ESP32 firmware) |
| Power Monitoring | `UNAVAILABLE` (not modelled in sim) | `MOCK` placeholder (`adc_calibrated=false`, `aux_estop_contact=false`) |
| Verification Flags | Simulation reference | `as_built_verified=false`, `firmware_verified=false` |

---

## 9. Implemented in Milestone 1 vs. Remaining for Future Milestones

### Implemented (Milestone 1)
- Standalone PySide6 + PyQtGraph GCS desktop application with minimal mission-control dark design system.
- Offline `MockTransport`, fault injection scenarios, and explicit `MOCK DATA` provenance across all screens.
- `SafetyManager`, `ControlModeManager`, hold-to-move `DriveController`, and independent `PhysicalTwoServoController` & `SimFiveActuatorController`.
- Centralized thread-safe `TelemetryStore` with strict commanded-vs-measured separation and automatic `STALE` detection.
- Rotating file logging + structured UI Event Log.
- 22 automated `pytest` + `pytest-qt` tests covering safety, controllers, config validation, transport, and headless UI.

### Remaining for Future Milestones (Do Not Start Without Approval)
- **Milestone 2:** `RosTransport` (`rclpy` worker thread using standard ROS 2 Jazzy messages) + separate Jetson Orin Nano ROS 2 hardware bridge package (`control_arbiter_node`, `esp32_bridge_node`, `jetson_imu_node`, `jetson_power_node`) + live simulation testing against `cac_sim`.
- **Milestone 3:** Coordinated ESP32 firmware v2 (PCNT encoder decoding, calibrated 2-servo PWM, `ARM`/`ESTOP`/`STAT` protocol), hardware bench verification (GPIO 12, ADS1115 I2C 3.3 V safety, USB isolator grounding, auxiliary E-stop contact), and `movis_msgs` if needed.
- **Milestone 4:** Full live camera (`D435i`), LiDAR (`RPLiDAR`), localization, Nav2 integration, and field safety acceptance tests.
