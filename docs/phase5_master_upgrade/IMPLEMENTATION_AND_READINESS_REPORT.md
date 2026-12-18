# MOVIS Rover GCS — CAC 2026 Master Upgrade Implementation, Verification & Readiness Report

**Status:** **READY FOR OPERATOR REVIEW & STAGE 3/4/6 APPROVAL (NO LIVE MOTION, ACTUATOR MOVEMENT, OR AUTONOMOUS MISSION HAS BEEN EXECUTED)**
**Workspace:** `/home/lenovo/movis_rover_gui` (Checkpoint commit `4ba81bc`, tag `checkpoint-pre-master-upgrade`)
**Competition Simulator (Read-Only Verified):** `/home/lenovo/cac_sim_jazzy` (ROS 2 Jazzy + Gazebo Harmonic; untouched)
**Isolated Repos Untouched:** `/home/lenovo/Caterpillar_2027`, `/home/lenovo/cac_sim_m2_worktree`

---

## 1. Executive Summary & Verification Matrix

This milestone upgrades the MOVIS Rover GCS across four engineering pillars while preserving all working Milestone 1–4 profiles (`physical`, `simulation`, `cac2026`, `cac2026_manual`, `cac2026_ops`) and safety boundaries:

| Area / Requirement | Status | Verification Evidence |
|---|---|---|
| **Phase A — Arena Map & Live SLAM Restoration** | **Implemented · Unit Tested · Live Simulator Tested (Passive)** | `tests/test_slam_map_rendering.py`, `tests/test_master_upgrade_validation.py`, live `/map` `140×91 @ 0.05 m` screenshots |
| **Phase A — TF `arena → map` Check & Honest Separation** | **Implemented · Unit Tested · Live Simulator Tested (Passive)** | Verified live `tf2_echo map arena` does not exist in `cac_sim_jazzy`; GCS renders unaligned Arena Reference Inset separately and auto-aligns only if real `arena→map` TF is published |
| **Phase B — GUI Performance & Non-Blocking ROS Pipeline** | **Implemented · Unit Tested · Live Simulator Tested (10-min Soak)** | 600 s live passive soak (mean jitter `1.27 ms`, p95 `5.34 ms`, 90 view switches @ `8.99 ms` avg, `41.9 ms` clean shutdown) + 12 s offline moving-rover UI benchmark |
| **Phase B — NVIDIA Jetson Orin Nano Hardware Benchmark** | **Not Tested (Hardware Unavailable)** | Tested on Ubuntu 24.04 WSL host only; Jetson hardware performance is **not** claimed verified |
| **Phase C — 14-State Competition Mission Integration & Controls** | **Implemented · Unit Tested · Live Simulator Tested (Passive `/mission/status`)** | `derive_operational_mission_state()` (`DIGGING`/`CARRYING`/`DUMPING`), duplicate `START` guard, `CLEAR ERROR` fault-clearance gating, tracked async ROS service futures |
| **Phase D — 3-DOF Loader & Hopper Controls** | **Implemented · Unit Tested · Live Simulator Tested (Passive `/joint_states`)** | Verified URDF limits (`rover.urdf.xacro`), smoothstep ramped controller, live feedback (`-1.45 / +0.90 / 0.00 rad`) |
| **Phase E — Complete Control Audit & Profile Isolation** | **Implemented · Unit Tested · Live Simulator Tested (Passive)** | All controls audited across all 5 profiles; read-only sliders & buttons locked with explanatory tooltips; dimmed disabled `ABORT` styling |
| **Phase F — Safety Architecture & Honest STOP ACKs** | **Implemented · Unit Tested · Live Simulator Tested (Passive STOP latch)** | `/cmd_vel` has strictly 1 publisher (`drive_arbiter`), 300 ms arbiter watchdog + 400 ms Gazebo `CmdVelWatchdog` active, honest `UNAVAILABLE` STOP ACK when arbiter offline |
| **Stage 3 — Live Manual Drive Tests** | **Not Tested — Awaiting Operator Approval** | Stopped per strict execution boundary; zero non-zero drive commands sent |
| **Stage 4 — Live Individual Actuator Tests** | **Not Tested — Awaiting Operator Approval** | Stopped per strict execution boundary; zero actuator commands sent |
| **Stage 5 — Mission Dry Run** | **Partially Verified (Passive State/Readiness + Unit Tests)** | Full state machine, pause/resume/abort/stop/reset verified in 40 simulator tests + 68 GCS tests; live service calls await operator approval |
| **Stage 6 — Supervised Full Competition Mission** | **Not Tested — Awaiting Operator Approval** | Stopped per strict execution boundary; zero autonomous mission started |

---

## 2. Architecture Changes

### Phase A — Arena Map & Coordinate-Frame Architecture
- **`movis_gcs/core/telemetry_models.py` & `movis_gcs/comms/ros_codecs.py`:**
  - Extended `OccupancyGridData` with exact coverage metrics computed once per grid decode (`free_cells`, `occupied_cells`, `unknown_cells`, `explored_pct`, `explored_area_m2`, `occupied_area_m2`).
  - Extended `RosDiagnosticsTelemetry` with live TF alignment discovery (`arena_map_tf_available`, `arena_map_tf_pose`, `arena_map_tf_frame`) and performance telemetry (`map_update_rate_hz`, `camera_dropped_frames`, `ros_callback_max_ms`).
- **`movis_gcs/core/telemetry_store.py`:**
  - Added bounded rover trajectory ring buffer (`deque(maxlen=600)`, 4 cm spatial decimation, frame-tagged and automatically cleared on frame switch or disconnect).
  - Quantized pose-change detection (`5 mm / 0.3°`) in `update_odometry()` so 50 Hz stationary odometry never triggers phantom map repaints.
- **`movis_gcs/ui/widgets/vision_panel.py`:**
  - **Stable non-jumping viewport:** anchors SLAM view center/span on the first valid grid; subsequent map growth never recenters or shifts the display under the rover until the operator clicks `RESET`.
  - **Interactive controls:** mouse wheel cursor-anchored zoom (`0.25x`–`8.0x`), left-drag pan, double-click reset, header toolbar (`−`, `+`, `RESET`, `ARENA REF` toggle — automatically hidden in `CAMERA` view).
  - **Two-layer cached grid rendering:** renders rotated/scaled `OccupancyGrid` into an offscreen `QPixmap` keyed on `(grid.seq, viewport_size, view_center, scale)`. Rover motion and trajectory updates blit the cached pixmap with **zero** OccupancyGrid re-rasterization.
  - **Visual clarity & HUD:** distinct colors for Unknown (`#1C2532`), Free (`#445972`), Occupied (`#E8843C`), Rover footprint (`#38BDF8`), Heading arrow (`#F8FAFC`), Trajectory (`#2DD4BF`); metric grid with coordinate ticks (plus 0.5 m sub-grid at `>= 2x` zoom); dynamic scale bar (`0.25 m`–`5.0 m`); `+X/+Y` orientation triad; coverage pill; frame-mismatch warning banner if pose frame `≠` map frame; explicit `WAITING` / `STALE` banners.
  - **Honest arena reference:** queries real `arena → map` TF at 2 Hz. When valid TF exists, overlays competition zones in `map` coordinates (`TF ALIGNED TO ARENA`). When absent (current `cac_sim_jazzy`), renders the 9×5 m rulebook schematic inside a cleanly separated **`ARENA REF (9x5m) · UNALIGNED`** inset card with zero fabricated rover marker.

### Phase B — Performance & Responsiveness Architecture
Root causes identified during audit and eliminated:
1. **`MissionPanel` 20 Hz QSS reparsing freeze:** previously called `self._fault_lbl.setStyleSheet(...)` and `setText()` unconditionally at 20 Hz inside `_refresh_fast()`, forcing Qt stylesheet reparsing and layout invalidation 20×/s. **Fixed** via strict dirty-checking across all labels, styles, and button states in `MissionPanel`, `ActuatorPanel`, `SettingsDialog`, and `VisionPanel`.
2. **Blocking image / depth / map decoding on ROS executor:** previously executed `bytes(msg.data)` + NumPy image/depth/grid conversions synchronously inside `SingleThreadedExecutor` callbacks, delaying outbound 20 Hz drive heartbeats. **Fixed** by introducing `_MediaDecodeWorker` (bounded `maxsize=1` latest-only drop-oldest background thread using `memoryview`), throttling diagnostic depth stats to `<= 2 Hz`, and offloading large OccupancyGrid decodes (`> 4096` cells).
3. **Single-callback-per-loop ROS executor starvation & store lock contention:** upgraded `RosWorkerThread` to drain high-priority outbound commands (`SHUTDOWN`, `STOP`, `DRIVE`, `SELECT_*`, `MISSION_ACTION`, `ARM`) before and after batched non-blocking `spin_once` drains, and throttled high-frequency `TelemetryStore` writes (IMU `<= 30 Hz`, odom/joints `<= 25 Hz`, sensor health `<= 4 Hz`).
4. **Slow shutdown:** reduced TF spin timeout to `20 ms`, bounded shutdown joins cleanly, achieving `41.9 ms` `win.close()` time.

### Phase C & D — Competition Mission & Loader Integration
- **`movis_gcs/controllers/cac_mission_controller.py` & `movis_gcs/ui/widgets/mission_panel.py`:**
  - Honest 14-state competition state display derived from confirmed `/mission/status` (`state` + `stage`): `IDLE`, `READY`, `STARTING`, `RUNNING`, `DIGGING` (`LOWER_BUCKET` / `COLLECT_MATERIAL`), `CARRYING` (`NAVIGATE_TO_UNLOAD` / `POSITION_FOR_UNLOAD`), `DUMPING` (`UNLOAD_HOPPER` / `COMPLETE_CYCLE`), `PAUSING`, `PAUSED`, `RESUMING`, `ABORTING`, `COMPLETED`, `FAILED`, `SAFETY_STOPPED`.
  - Tracked non-blocking ROS service futures (`on_done` callbacks + timeouts) for `/mission/{start,pause,resume,abort,stop,reset}` and `/drive_arbiter/stop` so backend rejections/timeouts are immediately visible.
  - Duplicate `START` prevention (`_start_in_flight` guard with 3 s timeout).
  - **`CLEAR ERR` control:** invokes `/mission/reset` **only** when mission is `FAILED`/`SAFETY_STOPPED` AND all underlying faults (STOP latch, arbiter watchdog, Gazebo watchdog, localization, joint feedback) are verified clear.
  - Compact `MissionPanel` displays controller link badge (`CTRL: LIVE/OFF/STALE`), state badge, cycle, stage, progress `%`, live arbiter source + goal, live 3-DOF loader positions (`L/B/G`) + elapsed time, and all 6 gated buttons (`START`, `PAUSE`, `RESUME`, `ABORT`, `RESET`, `CLR ERR`) while fitting within `1280×720` with zero scrollbars.
- **`movis_gcs/controllers/cac_actuator_controller.py` & `movis_gcs/ui/widgets/actuator_panel.py`:**
  - Confirmed authoritative URDF limits from `/home/lenovo/cac_sim_jazzy/urdf/rover.urdf.xacro`:
    - `loader_lift_joint`: `[-2.10, +0.50]` rad, URDF max `1.50 rad/s`, GCS ramp `<= 0.50 rad/s`, stowed `-1.45 rad` (`/arm/lift_cmd`)
    - `loader_bucket_joint`: `[-1.20, +2.00]` rad, URDF max `2.00 rad/s`, GCS ramp `<= 0.75 rad/s`, stowed `+0.90 rad` (`/arm/bucket_cmd`)
    - `hopper_gate_joint`: `[0.00, +1.70]` rad, URDF max `1.50 rad/s`, GCS ramp `<= 0.75 rad/s`, stowed `0.00 rad` (`/hopper/gate_cmd`)
  - Surfaced actuator `FAULT` reasons directly in `ActuatorPanel` status line and added explanatory tooltips for all locked/disabled controls.

---

## 3. Visual Verification Screenshots (`1280×720`)

### Before vs. After Arena Map
- **Before (Old Fixed Schematic Mock):** [01_mock_arena_map_1280x720.png](file:///home/lenovo/movis_rover_gui/docs/screenshots_single_viewport/01_mock_arena_map_1280x720.png)
- **Before (Phase 4 Live SLAM — missing rover marker, no trajectory, no coverage, no zoom/pan/reset, no arena reference):** [live_gcs_phase4_main_dashboard_monitor.png](file:///home/lenovo/movis_rover_gui/docs/phase4_autonomy_actuators/live_gcs_phase4_main_dashboard_monitor.png)
- **After (Live SLAM Map + Rover Footprint/Heading + Coverage + Legend + Scale + Triad + Unaligned Arena Reference Inset):** [01_after_slam_map_with_arena_ref.png](file:///home/lenovo/movis_rover_gui/docs/phase5_master_upgrade/01_after_slam_map_with_arena_ref.png)
- **After (Zoomed `1.80x` Live SLAM Map with `0.5 m` Dynamic Scale Bar & Arena Ref Hidden):** [02_after_slam_map_zoomed_no_ref.png](file:///home/lenovo/movis_rover_gui/docs/phase5_master_upgrade/02_after_slam_map_zoomed_no_ref.png)

### Camera / Map Switching, Mission Panel, Expanded Actuators & Settings
- **Live Camera View (Toolbar auto-hides map tools, ROS worker uninterrupted):** [03_after_camera_view.png](file:///home/lenovo/movis_rover_gui/docs/phase5_master_upgrade/03_after_camera_view.png)
- **Full Dashboard with Mission Panel (`READY`) + Expanded 3-DOF Loader Actuators (`1280×720` fit, zero scroll):** [04_after_mission_and_expanded_actuators.png](file:///home/lenovo/movis_rover_gui/docs/phase5_master_upgrade/04_after_mission_and_expanded_actuators.png)
- **Polished `SAFETY_STOPPED` State (Dimmed disabled `ABORT`, enabled `RESET`/`CLR ERR`, live STOP ACK):** [04_after_mission_and_expanded_actuators.png](file:///home/lenovo/movis_rover_gui/docs/phase5_master_upgrade/screenshots_final/04_after_mission_and_expanded_actuators.png)
- **Settings & Diagnostics Dialog (Live Arbiter, Gazebo Watchdog, Map/Perf, Event Log):** [05_after_settings_diagnostics.png](file:///home/lenovo/movis_rover_gui/docs/phase5_master_upgrade/05_after_settings_diagnostics.png)

---

## 4. Complete GUI Control Audit Table

| Control | Expected Behaviour | Backend Operation | Feedback | Test |
|---|---|---|---|---|
| **Profile Selector (`profile_combo`)** | Halts motion, disconnects transport, switches profile safely in `DISARMED`/`MONITOR` | `MainWindow.switch_profile()` -> `force_zero()` + `disconnect()` + `load_config()` | Top bar profile text, window title, capability badges | Unit tested (`test_ui_application.py`, `test_phase4_autonomy_actuators.py`, `test_master_upgrade_validation.py`) |
| **RE-ARM (`rearm_button`)** | Explicit operator arm into safe `MONITOR` (zero motion); disabled in read-only or faulted link/watchdog | `SafetyManager.request_rearm()` -> `transport.send_rearm()` (zero vel) | Top bar safety badge (`ARMED`/`STANDBY`), button disabled when armed/RO | Unit tested (`test_safety_manager.py`, `test_phase3_cac_manual.py`) |
| **SOFTWARE STOP (`stop_button`, `Space`, `Esc`, Pad `STOP`)** | Immediately zeroes drive, stops arbiter, stops mission, halts actuators at measured pose, latches `STOP_LATCHED` | `CacMissionController.trigger_global_stop()` -> `/teleop/cmd_vel` zero burst + `/drive_arbiter/stop` + `/mission/stop` + `actuators.stop_motion()` | Top bar `STOPPED`/`STOP LATCHED`, MissionPanel per-subsystem STOP ACKs, ActuatorPanel status | Unit tested + live passive `/mission/stop` latch verified |
| **Settings (`settings_button`)** | Opens lazy on-demand Settings & Diagnostics dialog | `MainWindow.open_settings_dialog()` | Modal/secondary dialog with live ROS diagnostics & event log | Unit tested + live screenshot captured |
| **Mode: MONITOR (`N`)** | Zeroes drive, deselects arbiter source, aborts active mission if in AUTONOMOUS | `request_monitor_mode()` / `leave_autonomous_mode()` -> `/drive_arbiter/select_none` | Mode badge `MONITOR`, Arbiter `NONE`, drive pad locked | Unit tested (`test_phase3_cac_manual.py`, `test_phase4_autonomy_actuators.py`) |
| **Mode: MANUAL (`T`)** | Requests teleop ownership; motion blocked until arbiter confirms; disabled in `cac2026` RO | `CacManualController.request_manual_mode()` -> `/drive_arbiter/select_teleop` | `SELECTING...` -> `CONTROL ENABLED`, Mode `MANUAL`, Arbiter `TELEOP` | Unit tested (live motion awaits Stage 3 approval) |
| **Mode: AUTONOMOUS** | Requests mission ownership if ready & manual released; disabled in `cac2026` & `cac2026_manual` | `CacMissionController.request_autonomous_mode()` -> `/drive_arbiter/select_mission` | Mode `AUTONOMOUS`, `MISSION READY`, Arbiter `MISSION`, enables `START` | Unit tested (live autonomy awaits Stage 6 approval) |
| **Drive Pad (`FWD`/`REV`/`LEFT`/`RIGHT`)** | Hold-to-drive mouse deadman; release inside or outside button zeroes immediately; disabled unless `CONTROL ENABLED` | `CacManualController.set_mouse_direction_held()` -> 20 Hz `/teleop/cmd_vel` | Pad button highlight (`held`), `DEADMAN: ENGAGED`, `CMD Vel` | Unit tested (live motion awaits Stage 3 approval) |
| **Keyboard Drive (`Shift` + `WASD`/Arrows)** | Requires `Shift` deadman + direction; autorepeat filtered; diagonal chord (`W+A`, etc.) supported; focus-loss zeroes | `MainWindow.eventFilter()` -> `SafeTeleopCore.compute_command()` -> `/teleop/cmd_vel` | Pad highlights, `DEADMAN: ENGAGED`, `CMD Vel` | Unit tested (`test_phase3_cac_manual.py`) |
| **Speed Sliders (`Linear`, `Angular`)** | Adjust bounded velocity caps (`<= 0.35 m/s`, `<= 1.50 rad/s`); disabled in read-only `cac2026` | `drive.set_linear_speed()` / `set_angular_speed()` -> clamped in `SafeTeleopCore` | Numeric readout (`m/s`, `rad/s`) | Unit tested (`test_phase3_cac_manual.py`, `test_master_upgrade_validation.py`) |
| **Mission `START`** | Starts mission only in `AUTONOMOUS` + `READY` + `arbiter=='mission'`; blocks duplicates | `CacMissionController.start_mission()` -> `/mission/start` (tracked async future) | Confirmed state transition on `/mission/status` (`STARTING`->`RUNNING`/`DIGGING`/...) | Unit tested (live execution awaits Stage 6 approval) |
| **Mission `PAUSE`** | Pauses active mission, zeroes drive, holds actuators, releases arbiter | `CacMissionController.pause_mission()` -> `/mission/pause` | Confirmed `PAUSING` -> `PAUSED`, arbiter -> `NONE` | Unit tested |
| **Mission `RESUME`** | Resumes `PAUSED` mission only after explicit `AUTONOMOUS` ownership; blocked after `SAFETY_STOPPED` | `CacMissionController.resume_mission()` -> `/mission/resume` | Confirmed `RESUMING` -> `RUNNING` | Unit tested |
| **Mission `ABORT`** | Aborts active/paused mission and deselects arbiter; dimmed when disabled | `CacMissionController.abort_mission()` -> `/mission/abort` + `/drive_arbiter/select_none` | Confirmed `ABORTING` -> `FAILED`, arbiter `NONE` | Unit tested |
| **Mission `RESET`** | Resets terminal mission state (`COMPLETED`/`FAILED`/`SAFETY_STOPPED`) when not STOP-latched | `CacMissionController.reset_mission()` -> `/mission/reset` | Confirmed return to `IDLE`/`READY` | Unit tested |
| **Mission `CLR ERR`** | Clears `FAILED`/`SAFETY_STOPPED` **only** when STOP latch, watchdogs, localization & joints are all healthy | `CacMissionController.clear_error()` -> fault verification -> `/mission/reset` | Enabled only when clear; returns to `READY` | Unit tested (`test_master_upgrade_validation.py`) |
| **Actuator Expand Toggle** | Expands/collapses actuator panel cleanly within `1280×720` | `ActuatorPanel.toggle_expanded()` | Arrow `▸`/`▾` and body visibility | Unit tested + live screenshot |
| **Loader Sliders (`Lift`, `Bucket`, `Gate`)** | Drag-and-release bounded smoothstep ramp within URDF limits; locked in MONITOR/AUTO/RO/moving | `CacActuatorController.command_actuator()` -> 20 Hz `/arm/lift_cmd`, `/arm/bucket_cmd`, `/hopper/gate_cmd` | Target `T:` vs live `/joint_states` `M:`, state `MOVING`/`FAULT` | Unit tested (live moves await Stage 4 approval) |
| **Loader Per-Joint `STOP` & `STOP ALL`** | Cancels ramp and holds current measured joint angle | `CacActuatorController.stop_motion()` -> hold setpoint publish | State `STOPPED`, status message | Unit tested |
| **Loader `STOW` / `GATE OPEN` / `GATE CLOSE`** | Coordinated ramped return to stow (`-1.45, +0.90, 0.00`) or gate `+1.40` / `0.00 rad` | `command_neutral_or_home()` / `command_gate_open()` / `command_gate_close()` | `STOWING`->`STOWED`, live `M:` angles | Unit tested (live moves await Stage 4 approval) |
| **Legacy `EXCAVATE` / `DUMP` (non-ops profiles)** | Intentionally unsupported in physical/M2/RO profiles — disabled with explicit explanatory tooltip | `mechanisms_enabled=False` | Disabled button + tooltip (`mechanisms_note`) | Unit tested |
| **Viewport `CAMERA` / `ARENA MAP`** | Instant single-viewport toggle without restarting ROS worker or timers | `VisionPanel.set_view_mode()` -> `QStackedWidget.setCurrentIndex()` | Active tab highlight; map toolbar hides in CAMERA | Unit tested + 90 live switches benchmarked |
| **Map `−` / `+` / Mouse Wheel / Drag Pan** | Smooth zoom (`0.25x`–`8.0x`) and pan without auto-recenter jitter | `ArenaMapWidget.zoom_in/out/wheelEvent/mouseMoveEvent` | Zoom multiplier in coverage pill, dynamic scale bar | Unit tested + live zoomed screenshot |
| **Map `RESET`** | Resets zoom to `1.0x` and refits current map/arena bounds | `ArenaMapWidget.reset_view()` | View centered at `1.00x` | Unit tested |
| **Map `ARENA REF`** | Toggles unaligned Competition Arena Reference Inset (or TF-aligned overlay if TF exists) | `ArenaMapWidget.set_show_arena_reference()` | Button active highlight + inset visibility | Unit tested + live screenshots |
| **Settings: Transport Switch / Connect / Disconnect** | Switches Mock ↔ ROS 2 Sim (sim profiles only), connects/disconnects cleanly | `switch_transport()` / `transport.connect()` / `disconnect()` | Connection badge + live recovery in `MONITOR`/`DISARMED` | Unit tested + live disconnect/reconnect verified |
| **Settings: Mock Fault Toggles** | Injects link loss, RC override, 12V loss, encoders/IMU/freeze (disabled during live ROS 2) | `MockTransport` fault hooks | Immediate safety state & telemetry update | Unit tested |

---

## 5. Automated Test Results

- **MOVIS GCS Test Suite:** **`68 passed in 3.30s`** (`QT_QPA_PLATFORM=offscreen .venv/bin/pytest -v`)
  - Includes all 62 existing regression tests across `physical`, `simulation`, `cac2026`, `cac2026_manual`, `cac2026_ops` + 6 comprehensive new test suites in `tests/test_master_upgrade_validation.py`.
- **CAC 2026 Simulator Safety & Mission Suite:** **`40 passed in 1.09s`** (`pytest /home/lenovo/cac_sim_jazzy/test/test_mission_controller.py test_drive_arbiter.py test_safe_teleop.py`)
- **Total Automated Tests Passing:** **`108 / 108`** (zero failures, zero skipped).

---

## 6. Performance Benchmark Results

### A. Live 10-Minute Passive Soak Benchmark (`cac2026_ops` connected to live Gazebo + RTAB-Map + `mission_controller`)
Raw data: [stage2_passive_live_benchmark.json](file:///home/lenovo/movis_rover_gui/docs/phase5_master_upgrade/stage2_passive_live_benchmark.json)

| Metric | Measured Result |
|---|---|
| **Sustained Runtime** | **600.0 s (10.0 minutes)** |
| **Qt Main-Thread 20 Hz Tick Jitter (11,997 samples)** | Mean **`1.27 ms`** · P95 **`5.34 ms`** · Max **`26.40 ms`** (zero freezes) |
| **CAMERA ↔ MAP View Switching (90 live switches)** | Mean **`8.99 ms`** · Max **`27.01 ms`** · Timers **`3 → 3`** (zero leaks) |
| **Camera Stream FPS (headless WSL Gazebo RTF)** | Avg **`1.73 Hz`** (`848×480`), **`0`** frames dropped by GCS |
| **Map Repaint Rate (stationary robot)** | **`0.10 Hz`** (`60` paints in 600 s; **`2`** OccupancyGrid pixmap rebuilds total) |
| **ROS Callback Peak Latency** | **`11.80 ms`** |
| **RSS Memory (Steady State 30s → 420s)** | **`173.1 MB → 175.5 MB`** (`+2.4 MB` over 6.5 min; post-reconnect flat at `193.5 MB`) |
| **Process CPU (WSL x86_64 host, incl. `rclpy` + Qt offscreen)** | Avg **`77.49%`** of one core |
| **Disconnect & Recovery Check (T=450s)** | Disconnect **`442.5 ms`** (grid & camera → `UNAVAILABLE`, mode=`MONITOR`); Reconnect recovered live camera + map in **`2.89 s`** (mode stayed `MONITOR`, safety stayed `DISARMED`) |
| **Clean Shutdown (`win.close()`)** | **`41.9 ms`** (zero hang) |
| **Passive Safety Check** | `0` drive commands, `0` actuator commands, `0` mission start commands |

### B. Simulated Moving-Rover UI Benchmark (50 Hz moving odom + 15 Hz 640×480 camera + 1 Hz SLAM updates + view switches)
Raw data: [simulated_motion_benchmark.json](file:///home/lenovo/movis_rover_gui/docs/phase5_master_upgrade/simulated_motion_benchmark.json)

| Metric | Measured Result |
|---|---|
| **Duration** | `12.02 s` |
| **Average CPU** | **`15.69%`** |
| **Qt 20 Hz Tick Jitter** | Mean **`2.87 ms`** · P95 **`16.20 ms`** · Max **`35.94 ms`** |
| **Map Paints vs. Grid Pixmap Rebuilds** | **`62` repaints** (`5.16 Hz`) vs. only **`7` grid pixmap rebuilds** (**89% cache hit rate** during active rover motion!) |

> **Honest Hardware Note:** All benchmarks above were collected on Ubuntu 24.04 (WSL2 host). **NVIDIA Jetson Orin Nano performance has NOT been measured on actual Jetson hardware.**

---

## 7. Live ROS 2 Graph, Topic, Service & TF Verification

Raw capture: [ros_graph_verification.txt](file:///home/lenovo/movis_rover_gui/docs/phase5_master_upgrade/ros_graph_verification.txt)

- **Exclusive `/cmd_vel` Ownership:** Verified `ros2 topic info /cmd_vel -v` → **Publisher count = 1 (`drive_arbiter`)**, **Subscription count = 1 (`ros_gz_bridge`)**.
- **Independent Watchdogs Healthy:**
  - `/drive_arbiter/status`: `active_source="none"`, `watchdog_tripped=false`, `timeout_ms=300.0`, `output_is_zero=true`.
  - `/gz_watchdog/status`: `watchdog_tripped=false`, `require_zero_reset=false`, `timeout_ms=400.0`, `trip_count=0`, `output_is_zero=true`.
- **Mission Supervisor Ready & Legal:**
  - `/mission/status`: `state="READY"`, `ready=true`, `pose_frame="map"`, `readiness_checks`: all 6 checks `true`.
  - `ros2 node info /mission_controller`: **Zero `/ground_truth/pose` subscription**, **zero `/cmd_vel` publisher** (publishes only `/mission/cmd_vel`, `/arm/*`, `/hopper/gate_cmd`, `/mission/status`).
- **All 10 Trigger Services Live:** `/drive_arbiter/{select_none,select_teleop,select_mission,stop}` and `/mission/{start,pause,resume,abort,stop,reset}`.
- **TF Tree Verified:**
  - `map → base_footprint`: **LIVE** (`[0.000, -0.000, 0.000]`, yaw `-0.16°`).
  - `map → arena`: **Confirmed NOT published** by `cac_sim_jazzy` — validating our honest unaligned Arena Reference design.

---

## 8. Safety Verification Summary

1. **Software STOP ≠ Physical E-Stop:** Prominently documented in tooltips, logs, and UI; software STOP inhibits GCS/arbiter/mission/actuator commands and latches `STOP_LATCHED`, but never replaces a hardware E-stop relay.
2. **Arbiter Non-Bypass:** Validated at config load (`ConfigLoader`) and transport init (`RosTransport`); GCS publishes manual commands exclusively to `/teleop/cmd_vel`.
3. **Exclusive Mode Interlocks:** Boots in `DISARMED`/`MONITOR`; `MANUAL` and `AUTONOMOUS` cannot overlap; reconnect always lands in `DISARMED`/`MONITOR` with zero auto-motion.
4. **Honest Fault Reporting:** If `drive_arbiter` or `mission_controller` is offline during STOP, GCS reports `UNAVAILABLE` instead of falsely claiming `ACK`.

---

## 9. Known Limitations (Honest Scope)

1. **No `arena → map` TF in `cac_sim_jazzy`:** Because RTAB-Map anchors `map` on the rover's spawn pose and no global marker-to-arena TF publisher is launched by default, the competition arena schematic is displayed cleanly in a separate **`ARENA REF (9x5m) · UNALIGNED`** inset rather than overlaid onto the SLAM grid.
2. **Autonomous Navigation Planner Scope:** As documented in `autonomous_readiness_report.md`, `mission_controller_core.py` executes open-space/straight-segment navigation without a full Nav2/D* obstacle-avoidance planner over the live RTAB-Map grid; Stage 6 autonomous testing MUST begin with `short_segment_mode:=true` (`+0.60 m`) before attempting full-arena cycles.
3. **Headless WSL Gazebo Camera Rate:** Under WSL software rendering without GPU acceleration, headless Gazebo publishes `/rgbd/image` at ~1–3 Hz rather than 15 Hz; GCS camera decode throughput was additionally verified at 15 Hz offline.
4. **Jetson Hardware Unverified:** Benchmarks were collected on Ubuntu 24.04 WSL, not physical Jetson Orin Nano hardware.
5. **Live Motion / Actuator / Autonomous Execution Pending Approval:** Stages 3, 4, and 6 have not been executed yet per strict execution boundaries.

---

## 10. Exact Launch Commands (Simulator + GCS)

In every terminal, configure ROS 2 Jazzy + local discovery:
```bash
source /opt/ros/jazzy/setup.bash
source /home/lenovo/cac_sim_jazzy/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
```

1. **Terminal 1 — Gazebo Harmonic Competition Simulator + `drive_arbiter` + `CmdVelWatchdog`:**
   ```bash
   ros2 launch cac_sim sim.launch.py world:=competition x:=-3.5 y:=-1.5 yaw:=0 route_markers:=false
   ```
   *(Add `gui:=false` for headless runs.)*
2. **Terminal 2 — RTAB-Map SLAM + Wheel/IMU EKF:**
   ```bash
   ros2 launch cac_sim rtabmap.launch.py viz:=false
   ```
3. **Terminal 3 — Autonomous Mission Supervisor (boots safely in `IDLE`/`READY`, zero auto-start):**
   ```bash
   ros2 launch cac_sim mission_controller.launch.py short_segment_mode:=true
   ```
   *(Use `short_segment_mode:=false` only after short-segment validation passes and operator approves full-arena cycle testing.)*
4. **Terminal 4 — MOVIS Rover GCS:**
   ```bash
   cd /home/lenovo/movis_rover_gui
   # Read-only observation:
   .venv/bin/python main.py --profile cac2026 --transport ros2_sim
   # Manual drive only:
   .venv/bin/python main.py --profile cac2026_manual --transport ros2_sim
   # Full Competition Ops (Monitor + Manual + Autonomy + 3-DOF Loader):
   .venv/bin/python main.py --profile cac2026_ops --transport ros2_sim
   ```

---

## 11. Step-by-Step Operator Testing Guide (Stages 3–6 — Awaiting Explicit Approval)

### Stage 3 — Individual Manual-Control Validation (Requires Operator Approval)
1. Launch Terminals 1, 2, and 4 (`--profile cac2026_ops --transport ros2_sim`). Verify `ROS 2 · SIM LIVE`, `MONITOR`, `Arbiter: NONE | A:OK G:OK`, live `/map`, and rover marker at `map(0,0)`.
2. Keep conservative speed limits (`0.10 m/s` linear, `0.30 rad/s` angular). Click **`MANUAL`** (or press `T`) and confirm `CONTROL ENABLED` and `Arbiter: TELEOP`.
3. Hold `Shift` + `W` (or hold `FWD` button) for 1–2 s → confirm rover moves forward, trajectory polyline draws on SLAM map without viewport recentering, and releasing `Shift` or button stops immediately (`CMD Vel` = `0.00`).
4. Repeat briefly for `REV`, `LEFT`, and `RIGHT`.
5. While holding `FWD`, press `Space` (`SOFTWARE STOP`) → confirm immediate halt, `STOPPED` latch, `MONITOR` mode, `Arbiter: NONE`. Confirm `W`/pad stays blocked until explicit **`RE-ARM`**.
6. Disconnect via Settings → Disconnect, then Reconnect → confirm GCS stays `DISARMED` / `MONITOR` with zero auto-motion.

### Stage 4 — Individual 3-DOF Loader Actuator Validation (Requires Operator Approval)
1. With rover stationary (`vx=0, wz=0`), `ARMED`, and in `MANUAL`, expand **`ACTUATOR CONTROL · 3-DOF CAC 2026`**. Verify live `/joint_states`: `Lift -1.45r`, `Bucket +0.90r`, `Gate 0.00r`.
2. **Hopper Gate:** Drag Gate slider to `+0.40 rad` and release → confirm smooth ramped motion and live `M:` tracking; test **`STOP`** mid-move; click **`GATE CLOSE`** (`0.00 rad`).
3. **Bucket:** Drag Bucket slider from `+0.90` to `+0.60 rad` → verify smooth tracking; test **`STOP`**; return to `+0.90 rad`.
4. **Lift:** Drag Lift slider from `-1.45` to `-1.15 rad` (clear of ground/markers) → verify smooth tracking; test **`STOP`**; click **`STOW`** and confirm return to `(-1.45, +0.90, 0.00 rad)`.

### Stage 6 — Supervised Competition Mission Validation (Requires Operator Approval)
1. Launch Terminal 3 with `short_segment_mode:=true`. Verify `MissionPanel` shows `CTRL: LIVE`, `READY`, `Loader: L:-1.45 B:+0.90 G:0.00`.
2. Switch `MONITOR` → **`AUTONOMOUS`** and verify `Arbiter: MISSION` and **`START`** enabled.
3. Click **`START`** → confirm `STARTING` → `RUNNING` (`VALIDATE_LOCALIZATION` with `0-HB` stationary heartbeat) → short `+0.60 m` segment.
4. Exercise **`PAUSE`** → confirm `PAUSED` and `Arbiter: NONE` → click **`AUTONOMOUS`** to re-acquire mission ownership → click **`RESUME`**.
5. Exercise **`ABORT`** and Global **`SOFTWARE STOP`** (`Space`) → confirm `SAFETY_STOPPED`, `RESUME` blocked, `RE-ARM` + **`CLR ERR`** required to return to `READY`.
6. Only after Steps 1–5 pass cleanly and arena cubes/clearance are prepared, approve full-arena multi-cycle (`DIG → CARRY → DUMP → REPEAT`) validation with `short_segment_mode:=false`.

---

**Awaiting explicit operator review and approval before executing Stages 3, 4, or 6.**
