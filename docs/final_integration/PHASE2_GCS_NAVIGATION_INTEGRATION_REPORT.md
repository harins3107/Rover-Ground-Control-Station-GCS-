# MOVIS — Phase 2 GCS & 2027 Navigation Architecture Integration Report

**Date:** 2026-12-17  
**Source of Truth:** `docs/final_integration/GITHUB_BRANCH_AND_ARCHITECTURE_AUDIT.md`  
**Execution Mode:** Software-only (zero physical hardware connections, zero real serial ports, zero firmware flashing, zero physical motor/actuator motion, zero Git commits/pushes, zero destructive Git operations).

---

## 1. Executive Summary

Phase 2 successfully integrated the MOVIS Ground Control Station (`~/movis_rover_gui`) with the navigation team's authoritative 2027 ROS 2 Jazzy architecture while preserving **100% of previously completed work** (offline mock `profile_physical.yaml`, Phase 1 `physical_manual`, Phase 5 SLAM/master upgrades, bottom-right RealSense RGB preview panel, and all `cac2026*` / `cac_sim_jazzy` simulation profiles).

Key outcomes:
1. **Stage A (Protection & Isolation):** Created dedicated worktrees from `origin/dev` (`d29d548`) and `origin/navigation_simulation` (`afc65cd`) without touching `~/Caterpillar_2027_Final`, `~/cac_sim_jazzy`, or any navigation-team branch.
2. **Stage B (Physical Driver Integration on `origin/dev` `cac_rover`):** Ported the Phase 1 manual-control safety extensions (`/teleop/cmd_vel`, explicit `auto`/`teleop`/`none` ownership, `/velocity_gate/status`, STOP latch & ACK, `/esp32/status` health/RC override/restart/encoder freshness, `preflight --manual`, and `deploy/run.sh manual` + `preflight-manual`) into `~/Caterpillar_2027_dev_integration` (`feat/dev-manual-teleop-gate`). Preserved `origin/dev`'s default autonomous configuration and hardened `motor_controller_enc.ino` firmware protocol without duplicating the bridge, velocity gate, or watchdog.
3. **Stage C (GCS 2027 Physical Competition Profile — `cac2027_ops`):** Added an isolated opt-in physical operations profile connected to all real `cac_rover` topics, rendered the authoritative 2027 2D arena geometry (`9.0 × 5.0 m` with top-left Starting Zone, bottom-left Construction + Berm Target, Obstacle Zone + west gap, east Excavation Zone, 5 AprilTag 36h11 markers, and live costmap/boundary overlay), displayed all 19 real `mission_state_machine` states, wired **Mission STOP** (`/mission/stop`) and **Software STOP** (`/estop` + `/velocity_gate/stop` with 1.0 s ACK timeout warning), kept unexposed `START`/`PAUSE`/`RESUME`/`RESET` controls honestly disabled, and added a dynamic **Competition No-Video** toggle that unsubscribes `/camera/image` during scored runs.
4. **Stage D (GCS 2027 Navigation Simulation Profile — `cac2027_sim`):** Added an isolated opt-in simulation profile targeting `origin/navigation_simulation` (`cac_sim` @ `afc65cd`, Gazebo Harmonic + Nav2) routing manual drive strictly via `/cmd_vel_nav -> velocity_smoother -> collision_monitor -> /cmd_vel` (never `/cmd_vel` directly). Validated live against headless Gazebo Harmonic + Nav2 (`autonomy:=false`, stationary rover) and real `mission_state_machine` + `arena_boundary_publisher`.
5. **Stage E (Testing & Verification):**
   - `movis_rover_gui`: **85 passed in 14.45 s** (all 79 existing tests + 6 new Phase 2 unit/UI/ROS 2 E2E tests).
   - `Caterpillar_2027_dev_integration` (`cac_rover`): **187 passed in 41.78 s** (all 180 existing tests + 5 new unit/contract tests + 2 real ROS 2 + PTY fake-ESP32 loopback & `preflight --manual` tests).
   - `Caterpillar_2027_nav_sim` (`origin/navigation_simulation`, unmodified): **271 passed, 2 pre-existing upstream failures** documented in Section 7; live headless Gazebo Harmonic + Nav2 + GCS validation **passed**.

---

## 2. Branch, Worktree & Commit Inventory

| Repository / Worktree | Branch | Base Commit | Status | Role |
|---|---|---|---|---|
| `/home/lenovo/movis_rover_gui` | `feat/physical-manual-phase1` | `4ba81bc` | Dirty (uncommitted; Phase 1 + Phase 5 + Camera Preview + Phase 2 preserved) | Standalone PySide6 GCS |
| `/home/lenovo/Caterpillar_2027_dev_integration` | `feat/dev-manual-teleop-gate` | `d29d548` (`origin/dev`) | Dirty (uncommitted Stage B port only) | New 2027 physical `cac_rover` integration worktree |
| `/home/lenovo/Caterpillar_2027_nav_sim` | detached `HEAD` | `afc65cd` (`origin/navigation_simulation`) | **Clean** (0 tracked modifications; built locally in `build/`/`install/`) | Read-only 2027 Gazebo Harmonic + Nav2 simulation worktree |
| `/home/lenovo/Caterpillar_2027_Final` | `feat/manual-teleop-gate` | `34f7816` | Dirty (uncommitted Phase 1 work preserved completely untouched) | Prior Phase 1 manual integration repository |

- **Zero commits or pushes** were executed in any repository.
- **Zero navigation-team branches** (`origin/dev`, `origin/navigation_simulation`, `final-implementation`) were modified.

---

## 3. Changed & Added Files

### 3.1 Physical Driver Integration (`/home/lenovo/Caterpillar_2027_dev_integration`, package `cac_rover`)

| File | Type | Summary of Changes |
|---|---|---|
| `src/cac_rover/cac_rover/velocity_gate.py` | Modified | Ported `/teleop/cmd_vel` input, explicit `auto`/`teleop`/`none` source ownership, `~/select_teleop`, `~/select_none`, `~/select_auto`, 10 Hz `~/status` JSON, `/esp32/status` subscription (RC override revocation + disconnect/restart stop latch), `manual_mode` startup stop (`manual_startup`), and `teleop_timeout` latch. Preserved default `manual_mode=False` autonomous behavior (`active_source='auto'`, `max_v=0.35`, `max_w=0.60`). |
| `src/cac_rover/cac_rover/esp32_bridge.py` | Modified | Added pure-Python `RC_OVERRIDE_THRESHOLD`, `parse_hello_ack`, `is_esp32_boot_line`, `Esp32HealthTracker`; added 10 Hz + edge-triggered `/esp32/status` JSON publisher, restart detection (immediate `STOP` + re-`HELLO,1`), encoder staleness tracking (`enc_stale_timeout_sec`), RC-release `STOP`, and serial error reporting while retaining `cac_rover`'s reconnect loop and hardened `motor_controller_enc.ino` compatibility. |
| `src/cac_rover/cac_rover/preflight.py` | Modified | Preserved full autonomous preflight checks (including `/imu >= 25 Hz` and TF checks) and added `judge_manual(...)` + `--manual` / `--window` CLI options checking only `/odom_raw >= 10 Hz`, `/cmd_vel_safe >= 1 subscriber`, and `/esp32/status connected=true`. |
| `src/cac_rover/cac_rover/bringup.py` | Modified | Added `manual_required_sensors(odom_max_age=0.5)` and backward-compatible `manual_mode: bool = False` on `velocity_gate_node(...)`. |
| `src/cac_rover/launch/drivers.launch.py` | Modified | Added `manual_mode` and `enc_stale_timeout_sec` launch arguments; enforces `start_stopped=True` and drive-only `manual_required_sensors()` when `manual_mode:=true`. |
| `src/cac_rover/launch/rover.launch.py` | Modified | Added `manual_mode` and `enc_stale_timeout_sec` pass-through; explicitly raises `RuntimeError` if `manual_mode:=true` is combined with `navigation:=true`, `mission:=true`, or `autonomy:=true`. |
| `deploy/run.sh` | Modified | Added `manual` (drive-only `drivers.launch.py manual_mode:=true start_stopped:=true lidar:=false camera:=false imu:=false`) and `preflight-manual` (`ros2 run cac_rover preflight --manual`) modes; preserved `markers`, `slam`, `drivers`, `preflight`, and `test`. |
| `src/cac_rover/test/test_rover_scenarios.py` | Modified | Added `TestManualDriveExtensions` (5 unit & contract tests covering manual/auto `Gate`, RC/restart/disconnect interlocks, `Esp32HealthTracker`, `preflight.judge_manual`, `deploy/run.sh`, and `rover.launch.py` guard). |
| `src/cac_rover/test/test_manual_drive_loopback.py` | Added | Software-only PTY fake-ESP32 integration & fault-injection suite testing real `cac_rover.velocity_gate`, `cac_rover.esp32_bridge`, and `cac_rover.preflight --manual` (startup stop, teleop drive, auto blocked in manual mode, STOP latch, teleop timeout, hardened RC override, stale encoder, ESP32 restart, serial disconnect, and preflight GO/NO-GO). |

### 3.2 Ground Control Station (`/home/lenovo/movis_rover_gui`)

| File | Type | Summary of Changes |
|---|---|---|
| `config/profile_cac2027_ops.yaml` | Added | Isolated opt-in 2027 physical competition operations profile targeting `origin/dev` `cac_rover` (`mock` default, `allowed_transports: ["mock", "ros2_physical"]`, `use_sim_time: false`, `allow_actuator_commands: false`, `mission_control_mode: "stop_only"`, authoritative 2027 2D arena & 5 AprilTag markers). |
| `config/profile_cac2027_sim.yaml` | Added | Isolated opt-in 2027 navigation simulation profile targeting `origin/navigation_simulation` `cac_sim` (`mock` default, `allowed_transports: ["mock", "ros2_sim"]`, `use_sim_time: true`, `/cmd_vel_nav` -> `velocity_smoother` -> `collision_monitor` -> `/cmd_vel`, `allow_actuator_commands: false`, `mission_control_mode: "stop_only"`, 2027 2D arena). |
| `movis_gcs/core/config_schema.py` | Modified | Added backward-compatible 2D arena fields (`layout_version`, `zones_y`, `apriltag_markers`) and 2027 ROS fields (`mission_control_mode`, `competition_no_video_default`, `arena_boundary_topic`, `global_costmap_topic`, `payload_level_topic`, `container_level_topic`, `mission_stop_topic`, `enable_nav2_diagnostics`). |
| `movis_gcs/core/config_loader.py` | Modified | Registered `cac2027_ops` and `cac2027_sim`; kept `physical` strictly mock-only and `physical_manual` strictly `allow_autonomous_mode=False`; validated 2027 2D arena and transport/topic safety guards. |
| `movis_gcs/core/telemetry_models.py` | Modified | Added `mission_control_mode`, `stop_requests` to `MissionTelemetry`, and `competition_no_video`, `localization_last_fix_age_sec`, `costmap_summary` to `RosDiagnosticsTelemetry`. |
| `movis_gcs/comms/ros_codecs.py` | Modified | Added `CAC2027_SIM_QOS_SPECS`, extended `PHYSICAL_MANUAL_QOS_SPECS` for `cac2027_ops` (latched `TRANSIENT_LOCAL` for `/arena_boundary` and `/global_costmap/costmap`), added `CAC2027_MISSION_STAGE_ORDER` / `CAC2027_MISSION_STATES` (all 19 states), `parse_cac2027_mission_status_json`, and `parse_localization_status_json`. |
| `movis_gcs/comms/physical_ros_worker.py` | Modified | Extended to support `cac2027_ops`: added 2027 subscriptions (`/mission_state`, `/mission_status`, `/payload_level`, `/container_level`, `/localization/status`, `/arena_boundary`, `/global_costmap/costmap`, `/scan_filtered`, `/crater_cells`, `/camera/depth_image`, `/camera/camera_info`, optional Nav2 diagnostics), `SELECT_AUTO`, `MISSION_STOP`, Software STOP forwarding to `/mission/stop`, and dynamic `SET_NO_VIDEO` subscription teardown/recreation. |
| `movis_gcs/comms/physical_ros_transport.py` | Modified | Accepted `cac2027_ops`; exposed `request_select_auto`, `request_mission_stop`, and `set_competition_no_video`; preserved `physical_manual` strict autonomy/actuator blocks. |
| `movis_gcs/controllers/physical_manual_controller.py` | Modified | Added `request_autonomous_mode()` (gated strictly by `allow_autonomous_mode`) for explicit `velocity_gate/select_auto` ownership. |
| `movis_gcs/comms/ros_worker.py` | Modified | Extended to support `cac2027_sim`: added `/arena_boundary` fallback before `/global_costmap/costmap`, lazy `Float32` `/payload_level` & `/container_level`, stop-only `/mission_status` 19-state decoding, `MISSION_STOP` (`/mission/stop` `Empty` + `Trigger` ACK), and dynamic `SET_NO_VIDEO` `/camera/image` subscription control. |
| `movis_gcs/comms/ros_transport.py` | Modified | Accepted `cac2027_sim`; exposed `request_mission_stop` and `set_competition_no_video`. |
| `movis_gcs/ui/widgets/vision_panel.py` | Modified | Added 2027 2D arena diagram renderer (top-left Starting Zone, bottom-left Construction Zone + Berm Target, Obstacle Zone + west gap, east Excavation Zone, 5 AprilTag markers, live costmap/boundary occupancy overlay, `/scan_filtered`, `/crater_cells`, trajectory) and `CameraFeedWidget.set_no_video_mode`. |
| `movis_gcs/ui/widgets/camera_preview_panel.py` | Modified | Added compact `NO-VID` toggle button (visible on 2027 profiles) and honest `REALSENSE RGB · NO-VIDEO (SCORED)` status presentation without increasing minimum height (`minimumHeight=0`). |
| `movis_gcs/ui/widgets/mission_panel.py` | Modified | Added tones for all 19 `CAC 2027` states and `stop_only` mode (displays payload/container litres, localization + Nav2 status, `STOP MISSION` button with ACK feedback, and keeps `START`/`PAUSE`/`RESUME`/`RESET`/`CLR ERR` honestly disabled with explanatory tooltips). |
| `movis_gcs/ui/components/top_status_bar.py` | Modified | Added `CAC 2027 Physical Ops` (`cac2027_ops`) and `CAC 2027 Nav Sim` (`cac2027_sim`) to profile selector. |
| `movis_gcs/ui/widgets/settings_dialog.py` | Modified | Added `Competition No-Video Mode` checkbox and 2027 transport descriptions. |
| `movis_gcs/ui/main_window.py` | Modified | Wired `cac2027_ops`, `cac2027_sim`, `set_competition_no_video`, stop-only mission panel visibility & `/mission/stop` ACK handling, and `phys_manual.request_autonomous_mode`. |
| `main.py` | Modified | Added `cac2027_ops`, `cac2027_sim` CLI choices and `--no-video` flag. |
| `tests/_cac2027_e2e_runner.py` | Added | Isolated subprocess ROS 2 E2E validator testing `cac2027_ops` against real `cac_rover` + PTY fake ESP32 and `cac2027_sim` against real `origin/navigation_simulation` `mission_state_machine` + `arena_boundary_publisher`. |
| `tests/test_phase2_cac2027_integration.py` | Added | 6 Phase 2 tests covering profile isolation, 2027 codecs/QoS, 1280×720 UI fit & stop-only/no-video behavior on both 2027 profiles, and both isolated ROS 2 E2E suites. |

---

## 4. Authoritative 2027 Interface Mappings

| ROS 2 Topic / Service | Message / Service Type | QoS | Direction | `cac2027_ops` (`cac_rover`) | `cac2027_sim` (`cac_sim`) |
|---|---|---|---|---|---|
| `/teleop/cmd_vel` | `geometry_msgs/msg/Twist` | Reliable / Volatile (10) | GCS -> Rover | Active manual input to `velocity_gate` | Unused |
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | Reliable / Volatile (10) | GCS -> Nav2 | **Forbidden** | Active manual input (`velocity_smoother -> collision_monitor -> /cmd_vel`) |
| `/cmd_vel`, `/cmd_vel_safe` | `geometry_msgs/msg/Twist` | — | **FORBIDDEN** | Strictly blocked by validator | Strictly blocked by validator |
| `/estop` | `std_msgs/msg/Empty` | Reliable / Volatile (10) | GCS -> Gate | Published on Software STOP | Unused |
| `/velocity_gate/status` | `std_msgs/msg/String` (JSON) | Reliable / Volatile (10) | Gate -> GCS | 10 Hz gate ownership, stop latch, stale sensors | N/A |
| `/velocity_gate/{stop,resume,select_teleop,select_none,select_auto}` | `std_srvs/srv/Trigger` | Service | GCS -> Gate | Explicit STOP (1.0 s ACK timeout warning), RE-ARM, MANUAL, MONITOR, AUTONOMOUS | N/A |
| `/esp32/status` | `std_msgs/msg/String` (JSON) | Reliable / Volatile (10) | Bridge -> GCS | Connected, hello ACK, RC CH5 override, restart, encoder staleness | N/A |
| `/odom_raw` / `/wheel_ticks` | `nav_msgs/msg/Odometry` / `std_msgs/msg/Int32MultiArray` | Best-Effort / Volatile (10) | Bridge -> GCS | Wheel ticks `[FL, RL, FR, RR]` & fallback odom | `/odom_raw` fallback |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | Reliable / Volatile (10) | EKF -> GCS | Primary rover pose & twist | Primary rover pose & twist |
| `/mission_state` | `std_msgs/msg/String` | Reliable / Volatile (10) | Mission -> GCS | 19-state authoritative state name | 19-state authoritative state name |
| `/mission_status` | `std_msgs/msg/String` (JSON) | Reliable / Volatile (10) | Mission -> GCS | State, note, cycles, runtime/budget, material summary, fail reason, stop count | Same schema |
| `/mission/stop` | `std_msgs/msg/Empty` + `std_srvs/srv/Trigger` | Reliable / Volatile + Service | GCS -> Mission | **Only** mission control action (honest STOP-only) | **Only** mission control action (honest STOP-only) |
| `/payload_level`, `/container_level` | `std_msgs/msg/Float32` | Reliable / Volatile (10) | Mission -> GCS | Bucket & hopper volume estimates (L) | Bucket & hopper volume estimates (L) |
| `/localization/status` | `std_msgs/msg/String` (JSON) | Reliable / Volatile (10) | Localizer -> GCS | AprilTag `initialized`, `fixes`, `last_fix_age_sec`, `map_to_odom` | Same schema |
| `/arena_boundary` | `nav_msgs/msg/OccupancyGrid` | Reliable / **Transient Local** (1) | Boundary -> GCS | Latched arena boundary fallback grid | Latched arena boundary fallback grid |
| `/global_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | Reliable / **Transient Local** (1) | Nav2 -> GCS | Primary live 2D costmap overlay in `map` frame | Primary live 2D costmap overlay in `map` frame |
| `/scan_filtered` | `sensor_msgs/msg/LaserScan` | Best-Effort / Volatile (5) | Wall Filter -> GCS | Wall-stripped LiDAR obstacle points | Wall-stripped LiDAR obstacle points |
| `/crater_cells` | `sensor_msgs/msg/PointCloud2` | Best-Effort / Volatile (5) | Crater Det. -> GCS | `float32 x,y,z` (`point_step=12`) crater markers | Same schema |
| `/camera/image` | `sensor_msgs/msg/Image` | Best-Effort / Volatile (2) | Camera -> GCS | Off-thread RGB preview (unsubscribed in No-Video mode) | Off-thread RGB preview (unsubscribed in No-Video mode) |
| `/camera/depth_image`, `/camera/camera_info` | `sensor_msgs/msg/Image`, `CameraInfo` | Best-Effort / Volatile | Camera -> GCS | Depth health summary & intrinsics summary | Depth health summary & intrinsics summary |
| `/bt_navigator/get_state`, `/collision_monitor_state` | `lifecycle_msgs/srv/GetState`, `nav2_msgs/msg/CollisionMonitorState` | Service / Reliable | Nav2 -> GCS | Optional Nav2 lifecycle & collision monitor status | Active Nav2 lifecycle & collision monitor status |

**Authoritative 2027 2D Arena Geometry (`arena.layout_version: "2027_2d"`, `map == arena`):**
- Perimeter: `9.0 m × 5.0 m` (`x ∈ [-4.5, +4.5]`, `y ∈ [-2.5, +2.5]`)
- Starting Zone (top-left): `x ∈ [-4.5, -2.5]`, `y ∈ [0.5, 2.5]` with 5 AprilTag 36h11 markers (`IDs 0–4`)
- Construction Zone (bottom-left): `x ∈ [-4.5, -2.5]`, `y ∈ [-2.5, -1.0]`, Berm Target centered at `(-3.50, -1.75)` (`1.25 × 0.90 m`)
- Obstacle Zone: `x ∈ [-2.5, 3.0]`, `y ∈ [-2.5, 2.5]` plus west gap `x ∈ [-4.5, -2.5]`, `y ∈ [-1.0, 0.5]`
- Excavation Zone (east): `x ∈ [3.0, 4.5]`, `y ∈ [-2.5, 2.5]`

**Architecture Ownership Guarantee:** The GCS does **not** duplicate SLAM, AprilTag localization, Nav2 path planning, costmap generation, wall filtering, crater detection, or mission state transitions. All autonomy logic stays in `cac_rover` / `cac_sim`.

---

## 5. Competition No-Video & Honest Mission Controls

- **Competition No-Video Compliance (`origin/Documentations:CV/CV.txt`):**
  - Available via `--no-video` CLI flag, the compact `NO-VID` toggle button in `CameraPreviewPanel` (on 2027 profiles), and the `Competition No-Video Mode` checkbox in `SettingsDialog`.
  - When enabled, `PhysicalRosWorkerThread` and `RosWorkerThread` call `node.destroy_subscription(cam_sub)` so the GCS holds **zero DDS subscriptions** on `/camera/image` (verified via `node.count_subscribers("/camera/image") == 0` in both E2E suites), clears any cached frame in `TelemetryStore`, and displays `"REALSENSE RGB · NO-VIDEO (SCORED)"` honestly.
- **Honest STOP-Only Mission Control:**
  - `origin/dev` and `origin/navigation_simulation` `mission_state_machine.py` expose **only** `/mission/stop` (`Empty` topic + `Trigger` service); missions start via launch parameter `autonomy:=true`.
  - `MissionPanel` in `stop_only` mode displays all 19 real states, runtime/budget, bucket/hopper litres, localization, and Nav2 state, enables **`STOP MISSION`** with live ACK reporting, and keeps `START`, `PAUSE`, `RESUME`, `RESET`, and `CLR ERR` **strictly disabled** with tooltips noting they are not exposed by the navigation stack.

---

## 6. Test & Validation Results

### 6.1 Automated Regression & Software-Only E2E Suites

| Suite | Environment | Result | Notes |
|---|---|---|---|
| `movis_rover_gui` full suite (`pytest tests/ -v`) | `.venv` PySide6 + ROS 2 Jazzy isolated subprocesses (`ROS_DOMAIN_ID=92, 97, 98`) | **85 passed in 14.45 s** | Includes all 79 pre-existing tests (Phase 1, Phase 3, Phase 4, Phase 5, Camera Preview, 1280×720 layout) + 6 new Phase 2 tests including real `cac_rover` + PTY fake-ESP32 E2E and real `cac_sim` E2E |
| `Caterpillar_2027_dev_integration` (`cac_rover` full suite) | ROS 2 Jazzy (`ROS_DOMAIN_ID=94, 95`) | **187 passed in 41.78 s** | Includes all 180 existing `cac_rover` unit/scenario/contract tests + 5 new manual-gate unit tests + 2 real ROS 2 + PTY fake-ESP32 loopback & `preflight --manual` tests |
| `Caterpillar_2027_nav_sim` (`origin/navigation_simulation` unmodified) | ROS 2 Jazzy | **271 passed, 2 pre-existing upstream failures** in 110.43 s | Unmodified navigation-team baseline; 2 upstream failures documented in Section 7 |

### 6.2 Live Headless Gazebo Harmonic + Nav2 Validation (`cac2027_sim`)

Executed in isolated `ROS_DOMAIN_ID=96`, `ROS_LOCALHOST_ONLY=1`, `GZ_PARTITION=cac2027_val` launching `ros2 launch cac_sim cac_sim.launch.py headless:=true autonomy:=false use_rviz:=false seed:=42` (rover strictly stationary, existing `ROS_DOMAIN_ID=0` session untouched):

- **Connection & Clock:** `connected=True`, `sim_time_sec=30.2 s`
- **Stationary Invariant:** `odom_vx=0.0 m/s` (no automatic rover motion or auto-started mission)
- **Live Sensors:**
  - `/odometry/filtered`: `SIMULATION LIVE`
  - `/imu`: `SIMULATION LIVE`
  - `/scan`: live; `/scan_filtered` honestly reported awaiting initial AprilTag localization (`loc_init=False, loc_fixes=0`)
  - `/localization/status`: live (`SEARCHING (0 fixes — move/face start markers)`)
  - `/arena_boundary` OccupancyGrid: live (`192×112 @ 0.05 m`, frame `map`)
  - `/camera/image`: live `848×480` RGB8; `/camera/depth_image`: live `848×480`; `/camera/camera_info`: `848x480 fx=447.0 fy=447.0 (camera_optical_frame)`
  - `/joint_states` (read-only 3-DOF loader): `loader_lift_joint=-1.45 rad`, `loader_bucket_joint=+0.90 rad`, `hopper_gate_joint=0.00 rad`
  - Nav2 `/bt_navigator/get_state`: live lifecycle state (`INACTIVE` while awaiting localization/activation)
- **Competition No-Video Live Toggle:** cleared frame and unsubscribed `/camera/image` (`no_video_cleared_frame=True`)
- **Mission STOP Live Verification:** `/mission/stop` returned `ACK (True, "stop latched (2 request(s)); state START")` and transitioned real `mission_state_machine` from `START` -> `STOPPED`.

---

## 7. Limitations & Remaining Dependencies

### 7.1 Navigation-Team Dependencies
1. **Mission START / PAUSE / RESUME Services:** `cac_rover` and `cac_sim` `mission_state_machine.py` currently expose only `/mission/stop`. Adding remote mission start/pause/resume from GCS requires navigation-team agreement on service contracts (and safety interlocks with `velocity_gate`).
2. **Event-Driven `/mission_status` Heartbeat:** `mission_state_machine` publishes `/mission_state` and `/mission_status` only on state transitions (not periodically). During long stationary states (e.g., `START` with `autonomy:=false`), `TelemetryStore` marks the last mission message `STALE` after 1.5–3.0 s, though `STOP MISSION` remains enabled whenever the ROS link is connected. Adding a low-rate (e.g., 1 Hz) status heartbeat in `mission_state_machine` would let the GCS distinguish a silent/crashed mission node from an idle one.
3. **`cac_bot` Physical Mission Workflow:** On `origin/dev`, `config/robots.yaml` sets `cac_bot.mission: false` because the 1-DOF arm + front slide gate mechanism workflow is not yet ported from the 2-DOF simulation `rover`.
4. **Upstream `origin/navigation_simulation` (`afc65cd`) Pre-Existing Test Failures (Untouched):**
   - `test_consistency.py::test_urdf_within_competition_envelope`: documented upstream design issue (0.86 m wheel width > 0.75 m envelope).
   - `test_mission_logic.py::test_discharge_pose_margin_survives_nav2_tolerance_and_localization_error`: upstream commit `afc65cd` moved `construction_approach` Y to `-1.10` (0.15 m offset from berm center `-1.75`) while the exact-center assertion remained `< 1e-6`.
5. **Localization-Gated Simulation Topics:** In `cac_sim`, `/scan_filtered`, `/crater_cells`, and active Nav2 `/global_costmap/costmap` updates activate after the AprilTag `LOCALIZE` spin achieves a `map -> odom` fix (which does not run when `autonomy:=false` keeps the rover stationary; verified end-to-end with synthetic localization fixes in `tests/_cac2027_e2e_runner.py`).

### 7.2 Physical Hardware Blockers (Unchanged from Phase 1 Audit)
- ESP32 boot strapping pins (`GPIO 12` / `GPIO 5`), 3.3 V encoder level shifting, physical hardware E-stop relay contact wiring, measured physical `wheel_diameter` / `track_width` / `encoder_cpr` calibration, and Jetson bench verification remain **UNVERIFIED** and must be completed before energizing physical motor drivers.
