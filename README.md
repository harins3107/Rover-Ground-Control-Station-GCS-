# MOVIS Rover Ground Control Station (GCS)

A standalone **Python + PySide6** single-page desktop Ground Control Station for the **MOVIS Rover** (Caterpillar Autonomy Challenge 2026 & 2027). It provides live operational situational awareness, deadman-gated manual teleoperation, validated autonomous mission supervision, and layered safety interlocks across **offline mock mode**, **ROS 2 Jazzy + Gazebo Harmonic simulations**, and **opt-in physical rover ROS 2 integration**.

![MOVIS GCS — CAC 2027 Localized SLAM Map & Mission Ready](docs/final_integration/images/cac2027_phase5_idle_ready_to_start.png)

> **Critical Safety Notice:** The GCS **SOFTWARE STOP** (`SOFTWARE STOP` button, `Space`, or `Esc`) and **STOP MISSION** are software command-inhibition mechanisms only. They are **NOT** a safety-rated physical Emergency Stop. On physical hardware, an independent hardware E-stop switch/relay cutting motor and actuator power is mandatory, and passing software tests does **not** authorize energizing motors or operating physical hardware without completing bench hardware-readiness checks.

---

## Table of Contents

- [A. Project Overview](#a-project-overview)
- [B. Feature Overview](#b-feature-overview)
- [C. Architecture](#c-architecture)
- [D. Requirements and Dependencies](#d-requirements-and-dependencies)
- [E. Installation from a Fresh Clone](#e-installation-from-a-fresh-clone)
- [F. How to Launch Each Mode](#f-how-to-launch-each-mode)
- [G. Controls and Operator Guide](#g-controls-and-operator-guide)
- [H. ROS 2 Interfaces](#h-ros-2-interfaces)
- [I. Safety and Limitations](#i-safety-and-limitations)
- [J. Troubleshooting](#j-troubleshooting)
- [K. Development and Testing](#k-development-and-testing)
- [L. Credits and Project Context](#l-credits-and-project-context)

---

## A. Project Overview

**MOVIS GCS** is the operator console for the MOVIS autonomous excavation rover project. It is built as a lightweight, single-page **PySide6** desktop application targeting `1280 × 720` displays (zero vertical scrollbars, scaling cleanly to `1366 × 768` and `1920 × 1080`) with decoupled refresh timers (`20 Hz` control/safety loop, `10 Hz` map/camera viewport, `~6.7 Hz` numerical telemetry) and all ROS 2 / image / map decoding offloaded to background threads.

### Supported Operating Profiles & Transports

Every profile defaults to offline `mock` transport unless explicitly opted into a live ROS 2 transport via `--transport`:

| Profile (`--profile`) | Config File | Allowed Transports | Mode / Scope | Target Stack |
|---|---|---|---|---|
| `physical` *(default)* | `config/profile_physical.yaml` | `mock` **only** | Offline mock preview (strictly zero ROS / serial) | Standalone UI & safety testing |
| `physical_manual` | `config/profile_physical_manual.yaml` | `mock`, `ros2_physical` | Opt-in Phase 1 physical manual drive only (autonomy & actuators disabled) | Jetson `velocity_gate` → `esp32_bridge` (`Caterpillar_2027_Final` / `cac_rover`) |
| `cac2027_sim` | `config/profile_cac2027_sim.yaml` | `mock`, `ros2_sim` | CAC 2027 Gazebo Harmonic + Nav2 simulation (manual + validated mission `START`/`STOP` + live SLAM) | `MOVIS-VITC/Caterpillar_2027` (`navigation_simulation`, pkg `cac_sim`) |
| `cac2027_ops` | `config/profile_cac2027_ops.yaml` | `mock`, `ros2_physical` | Opt-in CAC 2027 physical competition operations (manual + `STOP`-only mission monitor + No-Video) | `MOVIS-VITC/Caterpillar_2027` (`dev` + manual gate, pkg `cac_rover`) |
| `cac2026` | `config/profile_cac2026.yaml` | `mock`, `ros2_sim` | Strictly **READ-ONLY** CAC 2026 simulation observer (zero command publishers) | `cac_sim_jazzy` (RTAB-Map + 3-DOF loader) |
| `cac2026_manual` | `config/profile_cac2026_manual.yaml` | `mock`, `ros2_sim` | CAC 2026 deadman-gated manual drive via `drive_arbiter` (actuators & autonomy disabled) | `cac_sim_jazzy` + `drive_arbiter` |
| `cac2026_ops` | `config/profile_cac2026_ops.yaml` | `mock`, `ros2_sim` | CAC 2026 unified console (manual + full 14-state mission control + ramped 3-DOF loader/hopper) | `cac_sim_jazzy` + `drive_arbiter` + `mission_controller` |
| `simulation` *(alias `sim`)* | `config/profile_sim.yaml` | `mock`, `ros2_sim` | Milestone 2 reference simulation (5-actuator excavator/container + Nav2 smoother/monitor) | Earlier `cac_sim` reference worktree |

**Intended Users:** Operators running Gazebo Harmonic autonomy/teleop validation, software developers testing safety state machines offline, and hardware-integration engineers supervising physical bench/field tests after hardware readiness sign-off.

---

## B. Feature Overview

### Implemented Dashboard Features

1. **Single-Page Operator Dashboard (`1280 × 720`, Zero Scrolling):**
   - **Top Status Bar:** Profile switcher, connection provenance badge (`ROS 2 · SIM LIVE`, `ROS 2 · PHYSICAL LIVE`, `MOCK DATA · OFFLINE`, `DISCONNECTED`, `CONNECTION LOST`), control mode badge, safety/permission badge, `RE-ARM`, high-visibility `SOFTWARE STOP`, and `Settings`.
   - **Safety Alert Banner:** Hidden during nominal operation; turns prominent red on critical alerts such as unconfirmed physical STOP (`STOP UNCONFIRMED — USE PHYSICAL E-STOP`).
2. **Primary Operational Viewport (`VisionPanel`, Left 59%):**
   - Switchable **ARENA MAP** (default) and **CAMERA** full-viewport view without disconnecting ROS 2 or interrupting mission state.
   - **Live SLAM `/map` Primary Layer:** Renders real occupancy cells (dark unknown, desaturated slate-blue free space, high-contrast orange obstacles), dynamic `odom` auto-framing before localization, and automatic snap to the `9.0 × 5.0 m` `map` frame once `map → odom` TF is valid.
   - **6 Compact Map Layer Toggles (2027 profiles):**
     - `SLAM MAP` *(default ON)* — raw live `/map` occupancy grid.
     - `GLOBAL COST` *(default OFF)* — translucent Nav2 `/global_costmap/costmap` overlay.
     - `LOCAL COST` *(default OFF)* — translucent Nav2 `/local_costmap/costmap` overlay.
     - `BOUNDARY` *(default ON)* — thin 2027 2D arena perimeter, `START`, `OBSTACLE`, `EXCAVATION`, `CONST.` zones, and berm target outline (held cleanly while unlocalized; never fills over the SLAM map).
     - `CRATERS/TAGS` *(default ON)* — real `/crater_cells` detections and detected AprilTag 36h11 markers (`T0–T4`) from `/localization/status`.
     - `TRAJECTORY` *(default ON)* — rover travelled path in the active frame.
   - **Interactive Navigation:** Metric grid, dynamic scale bar, coordinate-axis triad, legend, zoom (`+`, `-`, mouse wheel), drag pan, and `RESET` view.
3. **Compact RealSense RGB Camera Preview (`CameraPreviewPanel`, Bottom-Right):**
   - Reuses the single off-thread camera decoder (zero duplicate ROS subscriptions, aspect-ratio-preserving letterboxing, bounded latest-frame-wins queue).
   - Honest status headers: `REALSENSE RGB · LIVE`, `REALSENSE RGB · STALE`, `REALSENSE RGB · NO-VIDEO (SCORED)`, or `REALSENSE RGB · OFFLINE MOCK`.
   - Includes `FULL CAM` / `SHOW MAP` quick toggle and (on 2027 profiles) **`NO-VID` Competition No-Video toggle** that dynamically destroys the `/camera/image` ROS subscription (`0` subscribers on the ROS graph) to comply with competition scored-run no-video rules.
4. **Drive Control Panel (`DrivePanel`):**
   - Mode buttons (`MONITOR`, `MANUAL`, `AUTONOMOUS`), `3×3` hold-to-move directional pad (`FWD`, `REV`, `LEFT`, `RIGHT`, center `STOP`), conservative linear/angular speed sliders clamped to profile hard ceilings, deadman status badge, and separate `CMD Vel` vs `MEAS Vel` readouts.
5. **Autonomous Mission Panel (`MissionPanel`):**
   - Automatically adapts to the profile's real backend contract (never fabricates unsupported controls):
     - **`cac2027_sim` (`start_stop`):** Displays all 19 upstream `mission_state_machine` states, cycle/budget/bucket/hopper telemetry, localization & Nav2 status, live heartbeat age (`CTRL: LIVE` / `CTRL: IDLE` / `CTRL: WAIT` / `CTRL: STALE` / `CTRL: MISSING`), validated **`START`** (`/mission/start`, enabled **only** when every precondition passes), and high-priority **`STOP MISSION`** (`/mission/stop`). `PAUSE`, `RESUME`, `RESET`, and `CLR ERR` remain disabled with honest tooltips.
     - **`cac2027_ops` (`stop_only`):** Same 19-state monitoring and **`STOP MISSION`** (`/mission/stop`); `START`/`PAUSE`/`RESUME`/`RESET`/`CLR ERR` remain strictly disabled because `cac_rover` does not expose them.
     - **`cac2026_ops` (`full`):** Full 14-state supervisor (`START`, `PAUSE`, `RESUME`, `ABORT`, `RESET`, `CLR ERR`) with exclusive `drive_arbiter` mission ownership and per-subsystem Global STOP ACK tracking.
6. **Sensor Telemetry Table (`TelemetryPanel`):**
   - Compact 8-row live table: `IMU Attitude` (roll/pitch, yaw explicitly `N/A` per CAC no-compass rule), `IMU Gyro Z / Rate`, `LiDAR Scan` (honest raw valid beam count + filtered obstacle count + crater count, or 3D cloud stats on CAC 2026), `Encoders (L / R)` (RPM or raw wheel ticks), `Camera Stream`, `Localization`, `Drive CMD / MEAS`, and `Battery / Power` (`N/A` when unavailable — never fabricated).
7. **Collapsible Actuator Panel (`ActuatorPanel`):**
   - Collapsed by default to preserve `1280 × 720` layout height; displays read-only `/joint_states` feedback on `cac2027_sim`, `cac2026`, `cac2026_manual`; disabled on `physical_manual` and `cac2027_ops`; ramped smoothstep 3-DOF loader/hopper control on `cac2026_ops`; 5-DOF interlocked simulation controls on `simulation`.
8. **Settings & Diagnostics Dialog (`SettingsDialog`):**
   - Transport switching (`Mock` ↔ `ROS 2 Live` where permitted by profile), Competition No-Video toggle, Mock fault-injection toggles (connection loss, RC override, 12 V rail loss, encoders/IMU toggle, telemetry freeze), ROS 2 safety/watchdog diagnostics, and live ring-buffered Event Log.

### Simulation vs. Physical Capabilities Comparison

| Capability | Simulation (`cac2027_sim` / `cac2026_ops`) | Physical (`physical_manual` / `cac2027_ops`) |
|---|---|---|
| Transport | `RosTransport` (`ros2_sim`, `use_sim_time: true`) | `PhysicalRosTransport` (`ros2_physical`, `use_sim_time: false`) |
| Manual Drive Path | `/cmd_vel_nav` → Nav2 smoother/collision monitor (2027) or `/teleop/cmd_vel` → `drive_arbiter` (2026) | `/teleop/cmd_vel` → Jetson `velocity_gate` → `/cmd_vel_safe` → `esp32_bridge` |
| Mission Control | `cac2027_sim`: Validated `START` + `STOP`; `cac2026_ops`: Full `START`/`PAUSE`/`RESUME`/`ABORT`/`RESET` | `physical_manual`: Disabled; `cac2027_ops`: `STOP`-only (`/mission/stop`) |
| Actuators | `cac2027_sim`: Read-only telemetry; `cac2026_ops`: Ramped 3-DOF loader control | Strictly **disabled** from GCS (`allow_actuator_commands: false`) |
| Power / Battery ADC | `UNAVAILABLE` (not modelled in Gazebo) | `UNAVAILABLE` until calibrated ADC telemetry is verified on hardware |
| RC Override & Serial Health | N/A in Gazebo | Live `/esp32/status` (connection, boot restart, RC CH5 override, encoder staleness) |
| Physical STOP ACK Watchdog | Service ACK + state confirmation | Mandatory `1.0 s` `/velocity_gate/stop` ACK watchdog; shows `STOP UNCONFIRMED — USE PHYSICAL E-STOP` on timeout |

---

## C. Architecture

### Data & Control Flow

```text
PySide6 UI (MainWindow — 20 Hz control / 10 Hz vision / 6.7 Hz telemetry)
  ├── TopStatusBar, VisionPanel, CameraPreviewPanel, DrivePanel,
  │   MissionPanel, TelemetryPanel, ActuatorPanel, SettingsDialog
  │
  ├── Controllers & Safety (Pure Python — zero rclpy imports)
  │     ├── SafetyManager             (DISARMED startup, STOP_LATCHED, explicit RE-ARM, link/RC/rail locks)
  │     ├── DriveController           (Mock / M2 / cac2027_sim hold-to-move + focus-loss zeroing)
  │     ├── CacManualController       (CAC 2026 SafeTeleopCore + drive_arbiter ownership)
  │     ├── CacMissionController      (CAC 2026 14-state mission + Global STOP ACKs)
  │     ├── CacActuatorController     (CAC 2026 ramped 3-DOF smoothstep position control)
  │     └── PhysicalManualController  (Physical velocity_gate + ESP32 health + 1 s STOP ACK watchdog)
  │
  ├── TelemetryStore & EventLogger    (Thread-safe snapshots, strict CMD vs MEAS separation, staleness)
  │
  └── Transport Layer (Lazy rclpy imports — strictly off the Qt GUI thread)
        ├── MockTransport             (Deterministic offline simulation & fault injection)
        ├── RosTransport              + RosWorkerThread + _MediaDecodeWorker + TF thread (ros2_sim)
        └── PhysicalRosTransport      + PhysicalRosWorkerThread + _PhysicalCameraWorker (ros2_physical)
```

### Transport Differences

- **`MockTransport` (`movis_gcs/comms/mock_transport.py`):** Zero ROS 2 dependencies (`rclpy` is never imported). Synthesizes clearly tagged `DataStatus.MOCK` telemetry, supports fault injection (connection loss, RC override, power-rail loss, sensor dropouts, stale freeze), and logs all outbound commands for automated tests.
- **`RosTransport` (`movis_gcs/comms/ros_transport.py` + `ros_worker.py`):** Strictly restricted to simulation profiles (`simulation`, `cac2026`, `cac2026_manual`, `cac2026_ops`, `cac2027_sim`). Spins an isolated `rclpy.Context` in a `QThread`, runs a dedicated TF listener thread (`movis_gcs_tf`) and a bounded latest-only media decoder thread (`movis_gcs_media`) so heavy camera/map decoding never delays drive or STOP commands.
- **`PhysicalRosTransport` (`movis_gcs/comms/physical_ros_transport.py` + `physical_ros_worker.py`):** Strictly restricted to opt-in physical ROS 2 profiles (`physical_manual`, `cac2027_ops`). Contains **zero `pyserial` imports** and never opens local serial ports; communicates solely over ROS 2 DDS with Jetson `velocity_gate` and `esp32_bridge`.

### Safety & Drive Arbitration Architecture

The GCS is strictly forbidden from bypassing the robot/simulator arbitration chain. `ConfigLoader` and `validate_ros_drive_topic()` reject forbidden topics at both config load and transport initialization:

1. **CAC 2027 Navigation Simulation (`cac2027_sim`):**
   - GCS manual drive → `/cmd_vel_nav` → Nav2 `velocity_smoother` → `/cmd_vel_smoothed` → `collision_monitor` → `/cmd_vel` → Gazebo `DiffDrive`.
   - Autonomous navigation (`mission_state_machine` + Nav2) owns `/cmd_vel` and `/arm/*` / `/container/*`. Direct `/cmd_vel` publishing from GCS is blocked.
2. **CAC 2026 Simulation (`cac2026_manual`, `cac2026_ops`):**
   - GCS manual (`/teleop/cmd_vel`) and autonomous (`/mission/cmd_vel`) feed exclusive `drive_arbiter` (`300 ms` wall-clock watchdog) → `/cmd_vel` → Gazebo `cac_sim::CmdVelWatchdog` (`400 ms` steady-clock timeout) → `DiffDrive`.
3. **Physical Rover (`physical_manual`, `cac2027_ops`):**
   - GCS manual (`/teleop/cmd_vel`) and onboard autonomy (`/cmd_vel`) feed Jetson `velocity_gate` (explicit `teleop`/`auto`/`none` source ownership, `300 ms` timeout, `/estop` & STOP latch) → `/cmd_vel_safe` → `esp32_bridge` (`500 ms` timeout) → ESP32 `motor_controller_enc.ino` (independent `300 ms` MCU watchdog + RC CH5 hardware override). Direct `/cmd_vel` and `/cmd_vel_safe` publishing from GCS is blocked.

---

## D. Requirements and Dependencies

### Verified Development & Simulation Environment
- **OS:** Ubuntu 24.04 LTS (tested on x86_64 Ubuntu 24.04 WSL2 with WSLg Wayland/X11; **Jetson Orin Nano hardware has not yet been benchmarked**).
- **ROS 2 Distribution:** ROS 2 Jazzy Jalisco (`/opt/ros/jazzy`, required for `ros2_sim` and `ros2_physical`; not required for offline `mock` mode).
- **Python:** Python `3.12+` (`pyproject.toml` specifies `requires-python = ">=3.12"`).
- **Gazebo (Simulation modes only):** Gazebo Harmonic (`gz-sim 8`) with `ros_gz_sim` and `ros_gz_bridge`.

### Python Dependencies (`requirements.txt` / `pyproject.toml`)
- `PySide6>=6.7,<6.9` (tested with `6.8.3`)
- `pyqtgraph>=0.13.7`
- `numpy>=1.26` *(use system NumPy via `--system-site-packages` when pairing with ROS 2 Jazzy to preserve C++ ABI compatibility)*
- `PyYAML>=6.0`
- Test/dev dependencies: `pytest>=7.4`, `pytest-qt>=4.4`

### ROS 2 Packages (for live `ros2_sim` / `ros2_physical`)
- Core: `rclpy`, `std_msgs`, `std_srvs`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `tf2_ros`, `rosgraph_msgs`
- Nav2 diagnostics (optional, lazy-imported only when `enable_nav2_diagnostics: true`): `nav2_msgs`, `lifecycle_msgs`
- Workspace build tools (for companion ROS 2 workspaces): `colcon-common-extensions`, `ros-jazzy-navigation2`, `ros-jazzy-slam-toolbox`, `ros-jazzy-robot-localization`, `ros-jazzy-rtabmap-ros` (CAC 2026)

---

## E. Installation from a Fresh Clone

### 1. Clone the GCS Repository
```bash
git clone -b GUI https://github.com/MOVIS-VITC/Caterpillar_2027.git ~/movis_rover_gui
cd ~/movis_rover_gui
```

### 2. Create the Python Virtual Environment
Use `--system-site-packages` so the virtual environment inherits ROS 2 Jazzy's system `rclpy` and ABI-matched `numpy` without modifying system Python:
```bash
python3 -m venv --system-site-packages .venv
```
*(Alternatively, if using `uv`: `uv venv --python /usr/bin/python3 --system-site-packages .venv`.)*

### 3. Install Python Dependencies
```bash
.venv/bin/pip install --upgrade pip
.venv/bin/pip install -r requirements.txt
```
> **NumPy ABI Note (ROS 2 Jazzy):** If `pip` upgrades `numpy` to `2.x` inside `.venv`, ROS 2 Jazzy's `rclpy` / `cv_bridge` may fail to import. Keep system `numpy 1.26.x` (e.g., install with `--no-deps` or pin `numpy<2` if needed).

### 4. Source ROS 2 Jazzy (Skip for Offline Mock Mode)
```bash
source /opt/ros/jazzy/setup.bash
```

### 5. Build the Required Companion ROS 2 Workspace (When Using Simulation or Physical Modes)
- **CAC 2027 Navigation Simulation (`cac_sim` from `MOVIS-VITC/Caterpillar_2027`, branch `navigation_simulation`):**
  ```bash
  cd ~/Caterpillar_2027_nav_sim
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select cac_sim --symlink-install
  source install/setup.bash
  ```
- **CAC 2026 Competition Simulation (`cac_sim_jazzy`):**
  ```bash
  cd ~/cac_sim_jazzy
  source /opt/ros/jazzy/setup.bash
  colcon build --symlink-install
  source install/setup.bash
  ```
- **Physical Rover Jetson Stack (`cac_rover` / `Caterpillar_2027_Final`):** Build on the Jetson workspace per `docs/physical_integration/PHASE1_IMPLEMENTATION_PLAN.md` and `docs/final_integration/PHASE2_GCS_NAVIGATION_INTEGRATION_REPORT.md`.

### 6. Quick Offline Smoke Launch
```bash
cd ~/movis_rover_gui
.venv/bin/python main.py --profile physical
```
For headless environments (CI / SSH without display):
```bash
QT_QPA_PLATFORM=offscreen .venv/bin/python -m pytest tests/ -q
```

---

## F. How to Launch Each Mode

> **Launching with ROS 2 Jazzy + `.venv` PySide6:** When running live ROS 2 modes (`--transport ros2_sim` or `--transport ros2_physical`), invoke `/usr/bin/python3` with `PYTHONPATH` including `~/movis_rover_gui` and `.venv/lib/python3.12/site-packages` (or `.venv/bin/python` if `.venv` was created with `--system-site-packages` and system NumPy `1.26.x`). Both forms work; the explicit `PYTHONPATH` form below guarantees exact ROS 2 Jazzy Python ABI alignment.

### 1. Offline / Mock GCS (No ROS 2, No Hardware)
- **Mode:** Offline mock (`MockTransport`), zero ROS 2 or serial activity.
- **Command:**
  ```bash
  cd ~/movis_rover_gui
  .venv/bin/python main.py --profile physical
  ```
  You can preview any profile offline by passing `--profile <name> --transport mock` (e.g., `--profile cac2027_sim --transport mock`).

### 2. CAC 2026 Gazebo Simulation (`cac_sim_jazzy`)
- **Workspace:** `~/cac_sim_jazzy` (built with `colcon build --symlink-install`).
- **Environment:** `source /opt/ros/jazzy/setup.bash && source ~/cac_sim_jazzy/install/setup.bash`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `GZ_IP=127.0.0.1`.
- **Modes Available:**
  - `cac2026`: Strictly **read-only** observer.
  - `cac2026_manual`: **Manual drive** via `drive_arbiter` (actuators & autonomy disabled).
  - `cac2026_ops`: **Full ops** (manual + autonomous mission supervisor + ramped 3-DOF loader/hopper).

**Terminal 1 — Gazebo Harmonic + `drive_arbiter`:**
```bash
source /opt/ros/jazzy/setup.bash
source ~/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
ros2 launch cac_sim sim.launch.py world:=competition x:=-3.5 y:=-1.5 yaw:=0 route_markers:=false
```

**Terminal 2 — RTAB-Map SLAM + EKF:**
```bash
source /opt/ros/jazzy/setup.bash
source ~/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
ros2 launch cac_sim rtabmap.launch.py viz:=false
```

**Terminal 3 — Mission Supervisor *(required for `cac2026_ops` only)*:**
```bash
source /opt/ros/jazzy/setup.bash
source ~/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
ros2 launch cac_sim mission_controller.launch.py
```

**Terminal 4 — MOVIS GCS:**
```bash
source /opt/ros/jazzy/setup.bash
source ~/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
# Optional if cac_sim_jazzy is not at ~/cac_sim_jazzy:
# export CAC_SAFE_TELEOP_CORE_PATH=/path/to/cac_sim_jazzy/scripts/safe_teleop_core.py
cd ~/movis_rover_gui
.venv/bin/python main.py --profile cac2026_ops --transport ros2_sim
# Or read-only: --profile cac2026 --transport ros2_sim
# Or manual-only: --profile cac2026_manual --transport ros2_sim
```

### 3. CAC 2027 Navigation Simulation (`cac2027_sim`)
- **Workspace:** `~/Caterpillar_2027_nav_sim` (`origin/navigation_simulation` + Phase 4/5 SLAM projector & `/mission/start`, package `cac_sim`).
- **Environment:** `ROS_DOMAIN_ID=27`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `GZ_IP=127.0.0.1`, `GZ_PARTITION=cac2027_sim`.
- **Mode:** Manual (`/cmd_vel_nav` → Nav2) + live SLAM `/map` + validated autonomous mission **`START`** (`/mission/start`) and **`STOP MISSION`** (`/mission/stop`). Actuators are read-only.

**Terminal 1 — Launch Gazebo Harmonic + Nav2 + Read-Only Live SLAM in Safe IDLE Standby (`autonomy:=false`):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/Caterpillar_2027_nav_sim/install/setup.bash
export ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 GZ_PARTITION=cac2027_sim
ros2 launch cac_sim cac_sim.launch.py seed:=42 autonomy:=false slam_map:=true use_rviz:=false
# Add headless:=true to run without the Gazebo GUI window
```

**Terminal 2 — Launch MOVIS GCS:**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
SITE_PKGS=$(echo ~/movis_rover_gui/.venv/lib/python*/site-packages)
PYTHONPATH=~/movis_rover_gui:$SITE_PKGS:${PYTHONPATH:-} \
  /usr/bin/python3 ~/movis_rover_gui/main.py --profile cac2027_sim --transport ros2_sim
```

**Terminal 3 — Establish Start-Zone AprilTag Localization (so `map → odom` locks and Nav2 becomes `ACTIVE`):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/Caterpillar_2027_nav_sim/install/setup.bash
export ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
ros2 run cac_sim marker_search --ros-args \
  --params-file ~/Caterpillar_2027_nav_sim/src/cac_sim/config/arena_params.yaml \
  -p use_sim_time:=true
```
Once localized and Nav2 reports `ACTIVE`, the GCS Mission Panel transitions to **`READY TO START (/mission/start) — all preconditions verified`** and enables the **`START`** button.

- **Restarting a mission after latched `STOPPED` without restarting Gazebo:**
  ```bash
  pkill -f "[m]ission_state_machine"
  ros2 run cac_sim mission_state_machine --ros-args \
    --params-file ~/Caterpillar_2027_nav_sim/src/cac_sim/config/arm_params.yaml \
    --params-file ~/Caterpillar_2027_nav_sim/src/cac_sim/config/arena_params.yaml \
    -p autonomy:=false -p use_sim_time:=true
  ```
- **Direct launch with immediate autonomy:** Replace `autonomy:=false` with `autonomy:=true` in Terminal 1.

### 4. CAC 2027 Physical Operations (`cac2027_ops`)

> **Hardware Readiness Warning:** Launching physical profiles is **NOT** permission to energize motor drivers or run an unverified rover. Before connecting to physical hardware, complete the bench hardware checklist in [docs/combined_validation_campaign/PHYSICAL_ROVER_READINESS.md](docs/combined_validation_campaign/PHYSICAL_ROVER_READINESS.md) and [docs/physical_integration/PHASE1_GCS_INTEGRATION_REPORT.md](docs/physical_integration/PHASE1_GCS_INTEGRATION_REPORT.md) (wheels elevated on blocks, hardware E-stop relay tested, GPIO 12/5 boot safety verified, 3.3 V encoder voltage verified, USB ground loop audited).

- **Workspace (Jetson):** `cac_rover` (`origin/dev` + Phase 2 manual gate extensions).
- **Mode:** Manual (`/teleop/cmd_vel` → `velocity_gate`) + autonomous ownership handoff (`/velocity_gate/select_auto`) + **`STOP`-only** mission supervision (`/mission/stop`). Actuators disabled.
- **Environment:** Matching `ROS_DOMAIN_ID` on Jetson and operator laptop (same LAN/Wi-Fi subnet; `localhost_only_expected: false`).

**Jetson (after hardware preflight):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/cac_rover_ws/install/setup.bash
export ROS_DOMAIN_ID=<ROVER_DOMAIN_ID>
# Run preflight first, then full stack per cac_rover deploy/run.sh
./deploy/run.sh preflight
./deploy/run.sh markers
```

**Operator Laptop — MOVIS GCS:**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=<ROVER_DOMAIN_ID>
SITE_PKGS=$(echo ~/movis_rover_gui/.venv/lib/python*/site-packages)
PYTHONPATH=~/movis_rover_gui:$SITE_PKGS:${PYTHONPATH:-} \
  /usr/bin/python3 ~/movis_rover_gui/main.py --profile cac2027_ops --transport ros2_physical
```

### 5. Physical Manual-Control Mode (`physical_manual`)

> **Hardware Readiness Warning:** Same mandatory bench safety prerequisites as Mode 4 (wheels off ground, independent hardware E-stop tested, RC transmitter override verified).

- **Workspace (Jetson):** `Caterpillar_2027_Final` (`feat/manual-teleop-gate`) or `cac_rover` (`feat/dev-manual-teleop-gate`).
- **Mode:** Drive-only manual control (`allow_autonomous_mode: false`, `allow_actuator_commands: false`).

**Jetson — Start Drive-Only Manual Stack & Run Manual Preflight:**
```bash
source /opt/ros/jazzy/setup.bash
source ~/Caterpillar_2027_Final/install/setup.bash
export ROS_DOMAIN_ID=<ROVER_DOMAIN_ID>
# Start drive-only manual gate + esp32_bridge (starts STOPPED):
./scripts/start_rover.sh --manual          # Caterpillar_2027_Final
# Or on cac_rover (origin/dev integration):
./deploy/run.sh manual
./deploy/run.sh preflight-manual
```

**Operator Laptop — MOVIS GCS:**
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=<ROVER_DOMAIN_ID>
SITE_PKGS=$(echo ~/movis_rover_gui/.venv/lib/python*/site-packages)
PYTHONPATH=~/movis_rover_gui:$SITE_PKGS:${PYTHONPATH:-} \
  /usr/bin/python3 ~/movis_rover_gui/main.py --profile physical_manual --transport ros2_physical
```

### 6. Competition No-Video Mode (Scored Runs)
Unsubscribes `/camera/image` so zero camera video is streamed off the robot (`node.count_subscribers("/camera/image") == 0`):
- **At launch (any 2027 profile):**
  ```bash
  PYTHONPATH=~/movis_rover_gui:$SITE_PKGS:${PYTHONPATH:-} \
    /usr/bin/python3 ~/movis_rover_gui/main.py --profile cac2027_ops --transport ros2_physical --no-video
  ```
- **At runtime:** Click the **`NO-VID`** button in the bottom-right camera preview header or toggle **Competition No-Video Mode** in **Settings**.

*(Legacy Milestone 2 Reference Simulation: launch `cac_sim_m2_worktree` and run `.venv/bin/python main.py --profile simulation --transport ros2_sim`.)*

---

## G. Controls and Operator Guide

### Operating Modes
- **`MONITOR` (Safe Default):** Every session starts in `MONITOR` + `DISARMED`. All manual drive and actuator outputs are zeroed/blocked. Shortcut: **`N`** (on arbiter/physical manual profiles).
- **`MANUAL`:** Enables deadman-gated manual teleoperation. On `physical_manual`, `cac2027_ops`, `cac2026_manual`, and `cac2026_ops`, selecting `MANUAL` (or pressing **`T`**) requests explicit backend ownership (`/velocity_gate/select_teleop` or `/drive_arbiter/select_teleop`) and keeps motion blocked until confirmed.
- **`AUTONOMOUS`:** Disabled on `physical_manual`, `cac2026`, and `cac2026_manual`. On `cac2026_ops`, requests `/drive_arbiter/select_mission` before enabling `START`. On `cac2027_ops`, requests `/velocity_gate/select_auto`. On `cac2027_sim`, selecting `AUTONOMOUS` releases manual drive (it does **not** automatically start the mission — press **`START`** once preconditions are verified).

### Explicit Arming (`RE-ARM`)
- Click **`RE-ARM`** in the top bar to arm from `DISARMED` or clear `STOP_LATCHED`.
- `RE-ARM` is rejected if disconnected, RC override is active, 12 V rail loss is active, or a drive control is held.
- `RE-ARM` **always** lands in safe `MONITOR` mode with zero velocity — it never auto-enters `MANUAL` or auto-starts a mission.

### Keyboard & Mouse Hold-to-Drive Deadman
- **Keyboard:**
  - On `physical_manual`, `cac2027_ops`, `cac2026_manual`, `cac2026_ops`: hold **`Shift`** (deadman) **+** **`W`/`A`/`S`/`D`** or **Arrow keys**. Pressing direction keys without `Shift` produces zero velocity.
  - On `physical` (mock), `simulation`, `cac2027_sim`: hold **`W`/`A`/`S`/`D`** or **Arrow keys** (autorepeat filtered; releasing all keys emits immediate zero).
- **Mouse:** Press and hold **`FWD`**, **`REV`**, **`LEFT`**, or **`RIGHT`**. Releasing the mouse button anywhere (inside or outside the widget) emits immediate zero.
- **Window Focus Loss:** Switching windows (`WindowDeactivate` / `ApplicationDeactivate`) immediately clears all held inputs and sends `(0.0, 0.0)`.
- **Speed Sliders:** Adjust linear (`m/s`) and angular (`rad/s`) setpoints up to each profile's configured hard ceiling (e.g., `0.25 m/s` / `0.50 rad/s` on `physical_manual`, `0.35 m/s` / `1.50 rad/s` on `cac2026_ops`, `0.48 m/s` / `0.60 rad/s` on `cac2027_sim`).

### STOP Controls & Recovery
- **Global Software STOP (`SOFTWARE STOP` button, Drive Pad `STOP`, or `Space` / `Esc`):**
  - Highest priority; works in every mode.
  - Immediately zeroes manual drive, latches `SafetyState.STOP_LATCHED`, forces `MONITOR`, sends `/estop` + `/velocity_gate/stop` (physical) or `/drive_arbiter/stop` + `/mission/stop` (CAC 2026) or `/cmd_vel_nav` zero + `/mission/stop` (CAC 2027 sim).
  - **Physical STOP ACK Timeout (`1.0 s`):** On `physical_manual` and `cac2027_ops`, if `/velocity_gate/stop` does not acknowledge within `1.0 s`, the red top banner displays **`STOP UNCONFIRMED — USE PHYSICAL E-STOP`** and `STOP_LATCHED` stays enforced.
- **Mission STOP (`STOP MISSION` / `ABORT` in Mission Panel):**
  - Sends `/mission/stop` (`Empty` topic + `Trigger` service on 2027 stacks) and displays honest `CONFIRMED` / `UNCONFIRMED` ACK status.
  - On CAC 2027 stacks, `/mission/stop` is **permanently latched** per competition rulebook Construction Protocol 12; `START` remains blocked while `STOPPED` is latched.
- **Software STOP vs. Physical E-Stop:** Software STOP cannot cut motor power if the laptop, Wi-Fi, Jetson, or ESP32 freezes. **Always keep a physical hardware E-stop within immediate reach on physical hardware.**

### Viewport, Camera, Map & Status Indicators
- **Camera / Map Switch:** Click **`CAMERA`** / **`ARENA MAP`** in the viewport header or **`FULL CAM`** / **`SHOW MAP`** in the bottom-right preview panel.
- **Map Zoom & Pan:** Use `+` / `-` buttons, mouse wheel, click-drag pan, and **`RESET`** to restore auto-framing.
- **Layer Toggles (2027 profiles):** Toggle `SLAM MAP`, `GLOBAL COST`, `LOCAL COST`, `BOUNDARY`, `CRATERS/TAGS`, and `TRAJECTORY` independently without obscuring the primary SLAM map.
- **Sensor Provenance Tags:** `[LIVE]` (physical ROS 2), `[SIM]` (Gazebo ROS 2), `[MOCK]` (offline synthetic), `STALE` (exceeded freshness timeout), `N/A` (unavailable — never substituted with zeros).
- **Connection Loss:** Immediately zeroes drive, halts active motion, clears stale camera frames, displays `CONNECTION LOST` / `LINK LOST`, and leaves the rover `DISARMED` + `MONITOR` upon reconnect (never auto-arms or auto-restarts missions).

---

## H. ROS 2 Interfaces

Every topic and service below is verified directly against `config/profile_*.yaml`, `movis_gcs/comms/ros_worker.py`, `movis_gcs/comms/physical_ros_worker.py`, and `movis_gcs/comms/ros_codecs.py`. The GCS **never** subscribes to `/ground_truth/pose`.

### 1. GCS Subscriptions

| Topic | Message Type | QoS | Profiles | Purpose |
|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Best-Effort / Volatile | All `ros2_sim` | Simulation time & liveness |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | Reliable / Volatile | All live profiles | Primary EKF rover pose & velocity |
| `/odom_raw` / `/odom` | `nav_msgs/msg/Odometry` | Best-Effort / Volatile | Fallback on `cac2026*`, `cac2027_sim`; primary/fallback on physical | Raw wheel odometry fallback |
| `/imu` | `sensor_msgs/msg/Imu` | Best-Effort / Volatile | All live profiles | Roll, pitch, gyro Z, rate (yaw excluded) |
| `/scan` | `sensor_msgs/msg/LaserScan` | Best-Effort / Volatile | All live profiles | Raw 2D LiDAR beam count & rate |
| `/scan_filtered` | `sensor_msgs/msg/LaserScan` | Best-Effort / Volatile | `simulation`, `cac2027_sim`, `cac2027_ops` | Wall/ground-stripped obstacle points |
| `/lidar/points` | `sensor_msgs/msg/PointCloud2` | Best-Effort / Volatile | `cac2026`, `cac2026_manual`, `cac2026_ops` | 3D LiDAR diagnostics (points, frame, Hz) |
| `/crater_cells` | `sensor_msgs/msg/PointCloud2` | Best-Effort / Volatile | `simulation`, `cac2027_sim`, `cac2027_ops` | Confirmed crater `(x, y)` map cells |
| `/camera/image` or `/rgbd/image` | `sensor_msgs/msg/Image` | Best-Effort / Volatile (depth 2) | All live profiles (unsubscribed in No-Video) | Off-thread RGB preview & camera viewport |
| `/camera/depth_image` or `/rgbd/depth_image` | `sensor_msgs/msg/Image` | Best-Effort / Volatile (depth 2) | `cac2026*`, `cac2027_sim`, `cac2027_ops` | Throttled depth diagnostics (`32FC1`/`16UC1`) |
| `/camera/camera_info` or `/rgbd/camera_info` | `sensor_msgs/msg/CameraInfo` | Best-Effort / Volatile | `cac2026*`, `cac2027_sim`, `cac2027_ops` | Camera intrinsics calibration summary |
| `/joint_states` | `sensor_msgs/msg/JointState` | Best-Effort / Volatile | All `ros2_sim` | Wheel RPM & arm/loader joint feedback |
| `/wheel_ticks` | `std_msgs/msg/Int32MultiArray` | Best-Effort / Volatile | `physical_manual`, `cac2027_ops` | Physical 4-channel wheel ticks `[FL, RL, FR, RR]` |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Reliable / **Transient Local** | `cac2026*`, `cac2027_sim`, `cac2027_ops` | Primary live SLAM occupancy grid |
| `/global_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | Reliable / **Transient Local** | `cac2027_sim`, `cac2027_ops` | Optional Nav2 global costmap overlay |
| `/local_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | Reliable / Volatile | `cac2027_sim` | Optional Nav2 local costmap overlay |
| `/arena_boundary` | `nav_msgs/msg/OccupancyGrid` | Reliable / **Transient Local** | `cac2027_sim`, `cac2027_ops` | A-priori arena keepout boundary layer |
| `/localization/status` | `std_msgs/msg/String` (JSON) | Reliable / Volatile | `simulation`, `cac2027_sim`, `cac2027_ops` | AprilTag init, fix count, age, detected IDs |
| `/mission_state`, `/mission_status` | `std_msgs/msg/String` (JSON) | Reliable / Volatile | `simulation`, `cac2027_sim`, `cac2027_ops` | 19-state mission telemetry, `startable`, blockers |
| `/payload_level`, `/container_level` | `std_msgs/msg/Float32` | Reliable / Volatile | `cac2027_sim`, `cac2027_ops` | Simulated bucket & hopper volume estimates (L) |
| `/mission/status` | `std_msgs/msg/String` (JSON) | Reliable / Volatile | `cac2026_ops` | CAC 2026 14-state mission supervisor JSON |
| `/drive_arbiter/status`, `/gz_watchdog/status` | `std_msgs/msg/String` (JSON) | Reliable / Volatile | `cac2026_manual`, `cac2026_ops` | Arbiter source & Gazebo watchdog health |
| `/collision_monitor_state` | `nav2_msgs/msg/CollisionMonitorState` | Reliable / Volatile | `simulation`, `cac2027_sim`, `cac2027_ops` | Nav2 collision monitor action & polygon |
| `/velocity_gate/status`, `/velocity_gate/hold` | `std_msgs/msg/String` | Reliable / Volatile | `physical_manual`, `cac2027_ops` | Gate source, stop latch, stale sensors, hold reason |
| `/esp32/status` | `std_msgs/msg/String` (JSON) | Reliable / Volatile | `physical_manual`, `cac2027_ops` | ESP32 serial link, boot count, RC CH5, enc staleness |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | TF2 standard | All `ros2_sim` | `map → odom → base_footprint`, sensor frames |

### 2. GCS Publishers

| Topic | Message Type | Profiles | Notes |
|---|---|---|---|
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | `simulation`, `cac2027_sim` | Routed through Nav2 `velocity_smoother` → `collision_monitor` |
| `/teleop/cmd_vel` | `geometry_msgs/msg/Twist` | `cac2026_manual`, `cac2026_ops`, `physical_manual`, `cac2027_ops` | 20 Hz deadman-gated manual velocity to arbiter / gate |
| `/estop` | `std_msgs/msg/Empty` | `physical_manual`, `cac2027_ops` | Published alongside `/velocity_gate/stop` on Software STOP |
| `/mission/stop` | `std_msgs/msg/Empty` | `simulation`, `cac2027_sim`, `cac2027_ops` | Redundant topic trigger alongside `/mission/stop` service |
| `/arm/lift_cmd`, `/arm/bucket_cmd`, `/hopper/gate_cmd` | `std_msgs/msg/Float64` | `cac2026_ops` **only** | Ramped smoothstep 3-DOF loader/hopper setpoints |
| `/arm/{boom,stick,bucket}_joint/cmd`, `/container/{gate,pusher}_joint/cmd` | `std_msgs/msg/Float64` | `simulation` (M2) **only** | 5-DOF simulation setpoints with gate/pusher interlocks |

> **Strictly Forbidden GCS Publishers:** `/cmd_vel`, `/cmd_vel_safe`, `/cmd_vel_smoothed`, `/cmd_vel_muxed`, `/arbiter/cmd_vel`, `/arbiter/arm_cmd`, `/cac_rover/arbited_cmd_vel`, `/cac_rover/diff_drive_cmd_vel`. Zero publishers are created in `cac2026` (`read_only_mode: true`).

### 3. GCS Service Clients

| Service | Service Type | Profiles | Purpose |
|---|---|---|---|
| `/mission/start` | `std_srvs/srv/Trigger` | `cac2027_sim`, `cac2026_ops` | Validated mission start (never auto-called) |
| `/mission/stop` | `std_srvs/srv/Trigger` | `simulation`, `cac2027_sim`, `cac2027_ops`, `cac2026_ops` | Latched mission stop with ACK |
| `/mission/{pause,resume,abort,reset}` | `std_srvs/srv/Trigger` | `cac2026_ops` **only** | CAC 2026 mission supervisor controls |
| `/bt_navigator/get_state` | `lifecycle_msgs/srv/GetState` | `simulation`, `cac2027_sim`, `cac2027_ops` | 0.5 Hz Nav2 lifecycle state polling |
| `/drive_arbiter/{select_teleop,select_none,stop}` | `std_srvs/srv/Trigger` | `cac2026_manual`, `cac2026_ops` | CAC 2026 drive arbiter source & stop |
| `/drive_arbiter/select_mission` | `std_srvs/srv/Trigger` | `cac2026_ops` | CAC 2026 exclusive mission drive ownership |
| `/velocity_gate/{stop,resume,select_teleop,select_none}` | `std_srvs/srv/Trigger` | `physical_manual`, `cac2027_ops` | Physical Jetson velocity gate control |
| `/velocity_gate/select_auto` | `std_srvs/srv/Trigger` | `cac2027_ops` | Physical autonomous drive ownership handoff |

### 4. Companion Simulator & Physical Rover Interfaces (External Stacks)
- **CAC 2027 Simulation (`cac_sim`):** `slam_scan_projector` (`/scan` → `/slam_scan` in `base_footprint`) + read-only `slam_toolbox` (`/map` in `odom`, `transform_publish_period: 0.0`), `marker_localizer` (sole `map → odom` TF publisher), `robot_localization` EKF (`odom → base_footprint`), `wall_filter`, `crater_detector`, `arena_boundary_publisher`, Nav2 (`bt_navigator`, `planner_server`, `controller_server`, `velocity_smoother`, `collision_monitor`), and `mission_state_machine` (`/mission/start`, `/mission/stop`, `/mission_status`).
- **Physical Rover (`cac_rover` / `Caterpillar_2027_Final`):** Jetson `velocity_gate` (sole publisher of `/cmd_vel_safe`), `esp32_bridge` (owns USB serial to ESP32 `motor_controller_enc.ino`, publishes `/odom_raw`, `/wheel_ticks`, `/esp32/status`), and `preflight` (`--manual` drive-only preflight verifying `/odom_raw >= 10 Hz`, `/cmd_vel_safe` subscriber, and `/esp32/status connected=true`).

---

## I. Safety and Limitations

### Enforced Software Safety Invariants
1. **Safe Startup:** Always boots in `MONITOR` + `DISARMED` with zero outbound motion.
2. **Explicit Arming & Ownership:** Requires explicit operator `RE-ARM` and mode selection; never auto-arms or auto-resumes on connect, reconnect, RC-override release, or power restoration.
3. **Hold-to-Move Deadman:** Keyboard (`Shift` + direction on arbiter/physical profiles) and hold-to-drive buttons zero immediately on release or window focus loss.
4. **STOP Priority & Latch:** `SOFTWARE STOP` and `STOP MISSION` override all actions and latch until explicit recovery (and `/mission/stop` on 2027 stacks stays latched permanently until node/sim restart).
5. **Link-Loss & Stale-Sensor Protection:** Telemetry older than `1.5 s` (`4.5 s` for heartbeat-enabled 2027 mission status; `0.5 s` configurable encoder freshness on physical manual) is automatically classified `STALE`; link loss halts motion and drops to `MONITOR` / `DISARMED`.
6. **Manual / Autonomous Exclusivity:** Manual driving and autonomous mission commands never overlap (`velocity_gate` / `drive_arbiter` source ownership, plus manual `force_zero` on `cac2027_sim` mission START).
7. **START Precondition Gate (`cac2027_sim`):** Validated independently in **both** the GCS (`evaluate_cac2027_start_preconditions`) and `mission_state_machine._start_blockers()` — prevents duplicate starts, starts while `STOPPED` is latched, starts when unlocalized or Nav2 inactive or sensors unhealthy, and automatic restart after reconnect.

### Current Limitations & Unverified Hardware Items
- **Physical Hardware Blockers Still Unverified on As-Built Rover:** GPIO 12 (`RL DIR`) and GPIO 5 (`FL PWM`) boot-strapping behavior, OE-775 encoder `<= 3.3 V` signal conditioning, independent physical E-stop relay verification, USB isolator ground-loop audit, measured physical wheel radius / track width / encoder CPR (`null` in physical profiles), physical IMU model/mounting, and physical mechanism actuators (disabled in GCS).
- **Power / Battery Telemetry:** Honestly displayed as `N/A` in simulation and physical ROS 2 profiles until calibrated power ADC telemetry is implemented and verified.
- **CAC 2027 `PAUSE` / `RESUME` / `RESET`:** Intentionally disabled because upstream `mission_state_machine` does not expose pause, resume, or unlatch/reset services.
- **CAC 2027 Physical `START` (`cac2027_ops`):** Intentionally `STOP`-only until the navigation team confirms `/mission/start` support on physical `origin/dev` `cac_rover`.
- **Jetson Orin Nano Performance:** Designed for `1280 × 720` low-CPU operation, but only benchmarked so far on x86_64 Ubuntu 24.04 WSL2 — on-target Jetson benchmarking remains pending hardware access.
- **Read-Only SLAM In-Place Rotation Note (`cac2027_sim`):** With `slam_toolbox` running read-only (`use_scan_matching: False`, `transform_publish_period: 0.0`), pure zero-translation spins do not add new Karto pose-graph vertices until the rover translates by `>= 0.05 m`.

---

## J. Troubleshooting

| Symptom | Likely Cause | Fix |
|---|---|---|
| **ROS 2 topics not appearing in GCS** | Missing `source /opt/ros/jazzy/setup.bash` or mismatched DDS discovery scope | Source `/opt/ros/jazzy/setup.bash` in **both** terminals; verify `ros2 topic list` in the same shell before launching GCS. |
| **Wrong `ROS_DOMAIN_ID`** | Simulator running on `ROS_DOMAIN_ID=27` while GCS defaults to `0` (or vice versa) | Export the exact same `ROS_DOMAIN_ID` in every simulator, helper, and GCS terminal. |
| **DDS discovery / `/clock` freezes on Wi-Fi** | Multicast packet drops across Wi-Fi interfaces | For local simulations, export `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and `GZ_IP=127.0.0.1` in every terminal. For laptop ↔ Jetson LAN, ensure `ROS_AUTOMATIC_DISCOVERY_RANGE` is **not** `LOCALHOST` and UDP multicast/firewall allows DDS ports (`7400+`). |
| **Gazebo not publishing camera or LiDAR** | Headless server launched with `egl:=true` (known Ogre2 RGB-D segfault) or missing `DISPLAY` | Launch with `egl:=false` and ensure `DISPLAY` is set (WSLg provides `:0`). |
| **Camera feed `STALE` or blank** | `Competition No-Video` enabled, wrong image topic, or Gazebo camera stalled | Check if `NO-VID` is highlighted in the camera preview; verify `ros2 topic hz /camera/image` (2027) or `/rgbd/image` (2026). |
| **SLAM `/map` unavailable** | `cac_sim.launch.py` launched without `slam_map:=true` (2027) or `rtabmap.launch.py` not running (2026) | Pass `slam_map:=true` on 2027 launch, or start `rtabmap.launch.py` on CAC 2026. |
| **Localization `UNINITIALIZED` (`LOC: SEARCH`)** | On `seed:=42`, rover spawns facing away from the NW Start-Zone AprilTags | Run `ros2 run cac_sim marker_search` (in-place start-zone turn) or manually turn toward the NW corner until `map → odom` locks. |
| **Nav2 `bt_navigator` stays `INACTIVE` / `UNAVAILABLE`** | Nav2 global costmap waits for a valid `map → odom` TF from `marker_localizer` | Complete start-zone localization (`marker_search`) first; verify `ros2 service call /bt_navigator/get_state lifecycle_msgs/srv/GetState`. |
| **Mission shows `CTRL: STALE` or `STOPPED`** | `mission_state_machine` is not running, crashed, or `/mission/stop` was latched | Check `ros2 node list \| grep mission` and `ros2 topic echo --once /mission_status`. If latched `STOPPED`, restart only `mission_state_machine` (see Section F.3) or relaunch the sim. |
| **`START` button disabled (`START unavailable: ...`)** | One or more safety/readiness preconditions are unmet | Read the amber message in the Mission Panel or hover over the `START` button tooltip for the exact blocker(s): localization, Nav2 `ACTIVE`, sensors, global costmap, `STOPPED` latch, or deadman held. |
| **Physical ESP32 connection issues** | Serial device busy/wrong port, stale encoders, or MCU reset | Check `/esp32/status` JSON (`connected`, `serial_error`, `enc_stale`, `rc_override`); run `./deploy/run.sh preflight-manual` on Jetson; never open serial ports from the GCS laptop. |
| **ROS 2 workspace `colcon build` failures** | Unsourced ROS 2 environment or `.venv` active in the build shell | Deactivate `.venv`, run `source /opt/ros/jazzy/setup.bash`, then `colcon build --symlink-install`. |
| **Python `.venv` / `rclpy` import errors** | `.venv` missing `--system-site-packages` or `numpy 2.x` installed inside `.venv` | Recreate `.venv` with `python3 -m venv --system-site-packages .venv`, keep system `numpy 1.26.x`, and launch live ROS modes with `/usr/bin/python3` + `PYTHONPATH` pointing to `.venv/.../site-packages`. |

---

## K. Development and Testing

### Repository Layout

```text
movis_rover_gui/
├── main.py                              # CLI entry point (--profile, --transport, --no-video)
├── pyproject.toml                       # Project metadata & pytest-qt configuration
├── requirements.txt                     # Python package requirements
├── README.md                            # This documentation
├── .gitignore                           # Excludes .venv, caches, ROS build/install/log, local logs/secrets
├── config/
│   ├── default.yaml                     # Shared refresh rates, staleness thresholds, protected topics
│   ├── profile_physical.yaml            # Offline mock-only physical rover default
│   ├── profile_physical_manual.yaml     # Opt-in Phase 1 physical manual control (ros2_physical)
│   ├── profile_cac2027_sim.yaml         # Opt-in CAC 2027 Gazebo + Nav2 + SLAM + START/STOP (ros2_sim)
│   ├── profile_cac2027_ops.yaml         # Opt-in CAC 2027 physical competition ops (ros2_physical)
│   ├── profile_cac2026.yaml             # CAC 2026 read-only observer
│   ├── profile_cac2026_manual.yaml      # CAC 2026 manual drive via drive_arbiter
│   ├── profile_cac2026_ops.yaml         # CAC 2026 full ops (manual + autonomy + 3-DOF loader)
│   └── profile_sim.yaml                 # Milestone 2 reference 5-DOF simulation profile
├── movis_gcs/
│   ├── core/                            # config_schema, config_loader, telemetry_models, telemetry_store, event_logger
│   ├── comms/                           # base_transport, mock_transport, ros_transport, ros_worker,
│   │                                    # physical_ros_transport, physical_ros_worker, ros_codecs, contracts
│   ├── safety/                          # safety_manager
│   ├── controllers/                     # drive_controller, control_mode_manager, physical_manual_controller,
│   │                                    # cac_manual_controller, cac_mission_controller, cac_actuator_controller,
│   │                                    # arm_base, arm_physical_2servo, arm_sim_5dof
│   └── ui/                              # main_window, design_system, components/, widgets/
├── tests/                               # 97 automated unit, safety, UI, codec, and isolated ROS 2 E2E tests
└── docs/
    ├── final_integration/               # 2027 GitHub audit, Phase 2–5 reports & verified screenshots
    ├── physical_integration/            # Cross-repo audit, embedded audit, Phase 1 plan & report
    ├── combined_validation_campaign/    # Master test campaign, readiness matrix, operator & physical checklists
    ├── phase5_master_upgrade/           # SLAM/UI upgrade report & benchmarks
    ├── phase4_autonomy_actuators/       # CAC 2026 actuator & autonomous readiness reports
    ├── REPOSITORY_CLEANUP_REPORT.md     # Audit & cleanup record
    └── REPOSITORY_GITHUB_READINESS_REPORT.md
```

### Running Tests

Run the complete regression suite (headless Qt + isolated ROS 2 Jazzy E2E subprocesses on dedicated domains `92/96/97/98`):
```bash
cd ~/movis_rover_gui
QT_QPA_PLATFORM=offscreen .venv/bin/python -m pytest tests/ -v
```
- **Offline-only environments (without ROS 2 Jazzy installed):** All unit, safety, controller, codec, and headless Qt UI tests run cleanly; ROS 2 E2E subprocess tests automatically skip if `/opt/ros/jazzy/setup.bash` is absent.
- **Custom Companion Repository Paths for E2E Tests:** Override via environment variables if your sibling repositories are not under `$HOME`:
  - `MOVIS_ROVER_REPO` *(default `~/Caterpillar_2027_Final`)*
  - `MOVIS_DEV_INT_REPO` *(default `~/Caterpillar_2027_dev_integration`)*
  - `MOVIS_NAV_SIM_REPO` *(default `~/Caterpillar_2027_nav_sim`)*
  - `CAC_SAFE_TELEOP_CORE_PATH` *(default `~/cac_sim_jazzy/scripts/safe_teleop_core.py`)*

### Adding a New Profile or ROS Interface Safely
1. **Add a profile:** Create `config/profile_<name>.yaml`, register it in `PROFILE_FILES` inside `movis_gcs/core/config_loader.py`, add CLI choice in `main.py`, and add a selector entry in `movis_gcs/ui/components/top_status_bar.py`. Always keep `transport_mode: "mock"` as default and enforce `forbidden_drive_topics` (never allow `/cmd_vel` or `/cmd_vel_safe`).
2. **Add a ROS interface:** Define its pure-Python QoS spec and message decoder in `movis_gcs/comms/ros_codecs.py` (no `rclpy` or `PySide6` imports so it stays unit-testable offline), wire the subscription/service in `ros_worker.py` or `physical_ros_worker.py` strictly gated by profile config keys, and store typed fields in `TelemetryStore`.
3. **Avoid breaking other profiles:** Keep `physical` strictly `allowed_transports: ["mock"]`, never import `rclpy` at module top level in UI or offline modules, and run the full `pytest tests/` suite to confirm all 8 profiles load cleanly and fit `1280 × 720` with zero `QScrollArea`.

---

## L. Credits and Project Context

MOVIS GCS is the operator Ground Control Station component of the **MOVIS Rover** project (VIT Chennai — Caterpillar Autonomy Challenge). It interfaces with — and intentionally does not duplicate or claim ownership of — the upstream navigation, simulation, and embedded repositories maintained by the broader MOVIS team:

- **`movis_rover_gui` (this repository):** Standalone PySide6 Ground Control Station, safety state machine, multi-profile ROS 2 / mock transports, SLAM/costmap/camera visualization, and GCS regression test suite.
- **`MOVIS-VITC/Caterpillar_2027` (`dev` & `navigation_simulation` branches):** Upstream navigation-team packages (`cac_rover` physical autonomy stack and `cac_sim` Gazebo Harmonic + Nav2 + AprilTag + mission state machine).
- **`Caterpillar_2027_Final`:** Physical rover ROS 2 manual-control integration workspace (`velocity_gate`, `esp32_bridge`, manual preflight, and launch scripts).
- **`Caterpillar_2027_Embedded-Codes`:** Embedded ESP32 motor/encoder/RC-override firmware (`motor_controller_enc.ino`).
- **`cac_sim_jazzy`:** CAC 2026 Gazebo Harmonic competition simulator (RTAB-Map SLAM, `drive_arbiter`, `CmdVelWatchdog`, 3-DOF loader/hopper, and mission controller).

For deeper architectural audits and historical validation records, see:
- [docs/final_integration/GITHUB_BRANCH_AND_ARCHITECTURE_AUDIT.md](docs/final_integration/GITHUB_BRANCH_AND_ARCHITECTURE_AUDIT.md)
- [docs/final_integration/PHASE5_MISSION_START_INTEGRATION.md](docs/final_integration/PHASE5_MISSION_START_INTEGRATION.md)
- [docs/physical_integration/PHASE1_GCS_INTEGRATION_REPORT.md](docs/physical_integration/PHASE1_GCS_INTEGRATION_REPORT.md)
- [docs/combined_validation_campaign/PHYSICAL_ROVER_READINESS.md](docs/combined_validation_campaign/PHYSICAL_ROVER_READINESS.md)
