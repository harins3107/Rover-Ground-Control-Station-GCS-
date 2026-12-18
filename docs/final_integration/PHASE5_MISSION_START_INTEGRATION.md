# Phase 5: CAC 2027 Autonomous Mission START Integration Report

**Date:** 2026-12-17  
**Scope:** Gazebo simulation only (`cac_sim` / `cac2027_sim`, `ROS_DOMAIN_ID=27`). Zero physical hardware, serial ports, firmware, or physical-profile modifications. No commits or pushes.

---

## 1. Root Cause & Supported Mission Start / Restart Architecture

### Why `START` was disabled and the mission was stuck in `STOPPED`
1. **No upstream `/mission/start` service:** In upstream `origin/navigation_simulation`, `cac_sim/mission_state_machine.py` exposed only `/mission/stop` (`std_msgs/Empty` topic + `std_srvs/Trigger` service). Autonomous missions could only start when launched with `autonomy:=true`; with `autonomy:=false`, `self._enabled` stayed `False` forever.
2. **Safety-latched `/mission/stop`:** Per competition rulebook Construction Protocol 12 (`test_mission_stop.py`), `/mission/stop` is permanently latched (`self._stop_request` is never cleared) and cannot be unlatched via a service call.
3. **GCS `closeEvent()` latched `/mission/stop` on idle sessions:** Previously, closing a monitoring GCS window called `DriveController.on_app_closing()` → `transport.send_stop("Application closing")`, which sent `/mission/stop` even when the mission was idle (`autonomy:=false`), transitioning the running simulation into latched `STOPPED`.

### Correct Supported Ways to Start or Restart Without Restarting Gazebo
1. **Starting a mission from IDLE (no Gazebo restart):**
   - Launch the simulation in safe standby mode (`autonomy:=false`):
     ```bash
     ros2 launch cac_sim cac_sim.launch.py seed:=42 autonomy:=false slam_map:=true use_rviz:=false
     ```
   - Establish start-zone AprilTag localization (e.g., `ros2 run cac_sim marker_search --ros-args --params-file src/cac_sim/config/arena_params.yaml -p use_sim_time:=true`, or manual drive) until `map -> odom` TF is valid and Nav2 `bt_navigator` transitions to `ACTIVE`.
   - Click **`START`** in the MOVIS GCS (calls `/mission/start`, `std_srvs/srv/Trigger`). No Gazebo restart is needed.
2. **Restarting after latched `STOPPED` (or terminal `COMPLETE` / `FAILED`) without restarting Gazebo:**
   - Because `/mission/stop` is safety-latched and `/mission/start` strictly refuses to clear `STOPPED`, restarting a mission after STOP without restarting Gazebo is done by restarting **only** the `mission_state_machine` node (Gazebo, EKF, `marker_localizer`, Nav2, SLAM `/map`, and camera remain continuously live):
     ```bash
     pkill -f "[m]ission_state_machine"
     ros2 run cac_sim mission_state_machine --ros-args \
       --params-file ~/Caterpillar_2027_nav_sim/src/cac_sim/config/arm_params.yaml \
       --params-file ~/Caterpillar_2027_nav_sim/src/cac_sim/config/arena_params.yaml \
       -p autonomy:=false -p use_sim_time:=true
     ```
   - Note: For a scored/clean arena reset (fresh boulder layout, rover returned to Start Zone, reset material accounting), restart the full `cac_sim.launch.py` session.

---

## 2. Navigation Stack Changes (`~/Caterpillar_2027_nav_sim`, branch `feat/gcs-slam-map-and-status-hb`)

### Modified Files
- [mission_state_machine.py](file:///home/lenovo/Caterpillar_2027_nav_sim/src/cac_sim/cac_sim/mission_state_machine.py)
  - Added `/mission/start` (`std_srvs/srv/Trigger`) service backed by authoritative server-side precondition validator `_start_blockers()`.
  - Added non-blocking 1 Hz `_poll_nav2_state()` refresh in `_publish_status_heartbeat()` so `_nav_active` accurately tracks live `/bt_navigator/get_state` (`PRIMARY_STATE_ACTIVE`) even while idling (`autonomy:=false`).
  - Added `/joint_states` freshness tracking (`_last_joint_ts`, `_joints_healthy()` within `2.5 s`).
  - **Server-side `/mission/start` validation rejects unless ALL pass:**
    1. Not `STOPPED` and `_stop_request is None` (STOP latch has highest priority and is never cleared).
    2. Not terminal (`COMPLETE` / `FAILED`).
    3. Strictly idling (`self._enabled is False` and `self._state == State.START`) — prevents duplicate starts.
    4. `odom -> base_footprint` TF available (`_odom_pose() is not None`).
    5. Localization initialized (`_loc_status['initialized'] == True`) and `map -> base_footprint` TF valid (`_pose() is not None`).
    6. Nav2 `bt_navigator` lifecycle state is `ACTIVE` (`_nav_active == True`).
    7. Nav2 global costmap received (`_costmap is not None`).
    8. `/joint_states` fresh (`<= 2.5 s`).
  - Additive, backward-compatible `/mission_status` JSON fields: `start_service_available`, `startable`, `start_blockers`, `nav2_active`, `localized`.
  - Preserved default `autonomy:=true` launch behavior, `/mission/stop` latch/priority, Nav2, `collision_monitor`, and all 19 upstream mission states.
- **Added test suite:** [test_mission_start.py](file:///home/lenovo/Caterpillar_2027_nav_sim/src/cac_sim/test/test_mission_start.py)

---

## 3. MOVIS GCS Changes (`~/movis_rover_gui`, branch `feat/physical-manual-phase1`)

### Modified / Added Files
- [profile_cac2027_sim.yaml](file:///home/lenovo/movis_rover_gui/config/profile_cac2027_sim.yaml): Set `mission_control_mode: "start_stop"` and registered `mission_start_service: "/mission/start"`. Physical profile [profile_cac2027_ops.yaml](file:///home/lenovo/movis_rover_gui/config/profile_cac2027_ops.yaml), `physical`, `physical_manual`, and all `cac2026*` profiles remain untouched (`cac2027_ops` stays strictly `stop_only`).
- [config_schema.py](file:///home/lenovo/movis_rover_gui/movis_gcs/core/config_schema.py) & [config_loader.py](file:///home/lenovo/movis_rover_gui/movis_gcs/core/config_loader.py): Added and validated `"start_stop"` in `RosSimulationConfig.mission_control_mode`.
- [telemetry_models.py](file:///home/lenovo/movis_rover_gui/movis_gcs/core/telemetry_models.py) & [telemetry_store.py](file:///home/lenovo/movis_rover_gui/movis_gcs/core/telemetry_store.py): Added `start_service_available`, `startable`, and `start_blockers` to `MissionTelemetry` and applied heartbeat/transition-only freshness handling to `"start_stop"`.
- [ros_codecs.py](file:///home/lenovo/movis_rover_gui/movis_gcs/comms/ros_codecs.py): Parsed optional `start_service_available`, `startable`, and `start_blockers` in `parse_cac2027_mission_status_json()`.
- [ros_worker.py](file:///home/lenovo/movis_rover_gui/movis_gcs/comms/ros_worker.py) & [ros_transport.py](file:///home/lenovo/movis_rover_gui/movis_gcs/comms/ros_transport.py):
  - Created `/mission/start` (`std_srvs/srv/Trigger`) client ONLY in `"start_stop"` non-read-only profiles.
  - Verified real service discovery via `start_client.service_is_ready()` (never fabricates service availability).
  - Added non-blocking `request_mission_start()` / `enqueue_mission_start()` with 3.0 s future tracking.
  - Never publishes directly to `/cmd_vel` (manual drive remains routed strictly via `/cmd_vel_nav`).
- [mission_panel.py](file:///home/lenovo/movis_rover_gui/movis_gcs/ui/widgets/mission_panel.py):
  - Added pure validator `evaluate_cac2027_start_preconditions()` checking: live non-mock connection, GCS Software STOP not latched, manual deadman released, mission controller online/fresh, `/mission/start` service live on ROS graph, state == `START` with `autonomy_enabled=False` (not `STOPPED`, not terminal, not already active, no START in-flight), localization initialized + `map -> odom` TF valid, Nav2 `bt_navigator == ACTIVE`, required sensors healthy (`Odometry`, `IMU`, `LiDAR`, `Encoders/Joint states`, and `Camera` unless Competition No-Video is active), and zero server-side blockers.
  - Enabled **`START`** ONLY when all preconditions pass; kept **`PAUSE`**, **`RESUME`**, **`RESET`**, and **`CLR ERR`** honestly disabled (no upstream interfaces exist); preserved **`STOP MISSION`** priority.
  - Displays exact unmet preconditions in both the status line and the `START` button tooltip whenever START is unavailable.
- [main_window.py](file:///home/lenovo/movis_rover_gui/movis_gcs/ui/main_window.py):
  - Wired `_on_mission_start()` for `"start_stop"` mode with click-time precondition re-verification, `drive.force_zero()`, in-flight duplicate-start lock (`3.5 s` timeout), and honest ACK/rejection feedback.
  - Cleared in-flight lock on STOP, ABORT, disconnect, and reconnect — guaranteeing zero automatic restart on reconnect.
  - Prevented `closeEvent()` from latching `/mission/stop` when closing an already-idle (`MONITOR` + `START (IDLE)`) GCS session, while keeping fail-safe STOP for active runs or manual control.
- **Tests updated/added:** [test_phase2_cac2027_integration.py](file:///home/lenovo/movis_rover_gui/tests/test_phase2_cac2027_integration.py), [test_phase5_mission_start_integration.py](file:///home/lenovo/movis_rover_gui/tests/test_phase5_mission_start_integration.py), [_phase5_mission_start_e2e.py](file:///home/lenovo/movis_rover_gui/tests/_phase5_mission_start_e2e.py).

---

## 4. Verification Results

### A. Automated Unit & Real ROS 2 E2E Software Tests (Full `IDLE → START → Autonomous → STOP → Zero Velocity` Sequence)
1. **`cac_sim` Mission & Regression Suite (`pytest`):** **90 passed in 9.84 s** (0 failures), including:
   - `test_start_service_rejects_every_unmet_precondition` (missing odom, unlocalized, Nav2 inactive, missing costmap, stale `/joint_states`).
   - `test_full_idle_start_autonomous_stop_zero_velocity_sequence` (`START (IDLE)` → `/mission/start` accepted → duplicate START rejected → `LOCALIZE` → `SURVEY` → `TRAVEL_TO_EXCAVATION` → `/mission/stop` cancels Nav2 goal + publishes zero `/cmd_vel` + holds actuators → post-STOP START rejected).
   - `test_stop_while_idle_latches_and_blocks_start` and `test_start_rejected_in_terminal_complete_and_failed_states`.
   - All existing `test_mission_stop`, `test_mission_cycles`, `test_slam_scan_projector`, and `test_launch_split` tests.
2. **MOVIS GCS Full Regression Suite (`pytest tests/ -q`):** **97 passed in 22 s** (0 failures), including:
   - `test_start_precondition_gating_all_blockers_and_ready_state` (every precondition blocker + `READY TO START` + `PAUSE/RESUME/RESET/CLR ERR` disabled + No-Video camera exemption).
   - `test_duplicate_start_stopped_latch_and_no_auto_restart_on_reconnect`.
   - `test_cac2027_ops_physical_profile_keeps_start_strictly_disabled`.
   - `test_phase5_e2e_real_ros2_idle_start_autonomous_stop_zero_vel` (real `cac_sim.mission_state_machine` + real GCS `RosTransport` on isolated `ROS_DOMAIN_ID=96` executing the complete `IDLE → unready rejection → ready → START → TRAVEL_TO_EXCAVATION + NavigateToPose goal → duplicate START rejected → STOP → goal canceled + verified (0.0, 0.0) /cmd_vel → post-STOP START rejected → disconnect/reconnect zero auto-start`).
   - All existing physical, `physical_manual`, `cac2026*`, `cac2027_ops`, and `cac2027_sim` regression tests.

### B. Passive Live Gazebo Validation (`ROS_DOMAIN_ID=27`, No Autonomous Mission Started)
Verified against live `cac_sim.launch.py seed:=42 autonomy:=false slam_map:=true headless:=true use_rviz:=false`:

| Check | Unlocalized `IDLE` | Localized `IDLE` (after `marker_search`) |
| --- | --- | --- |
| Mission State / Mode | `START (IDLE)`, `autonomy_enabled=False` | `START (IDLE)`, `autonomy_enabled=False` |
| `/mission/start` Service | Present (`start_service_available=True`) | Present (`start_service_available=True`) |
| Localization (`map -> odom`) | `UNINITIALIZED` | `FIXED (10)`, `[-3.4796, +1.5390, +0.0019 rad]` |
| Nav2 `bt_navigator` | `UNAVAILABLE` | `ACTIVE` |
| GCS `START` Button | **DISABLED** | **ENABLED** |
| `PAUSE` / `RESUME` / `RESET` / `CLR ERR` | **DISABLED** | **DISABLED** |
| `STOP MISSION` Button | **ENABLED** | **ENABLED** |
| GCS Status Text | `START unavailable: Localization uninitialized (no valid map->odom fix); Nav2 bt_navigator is UNAVAILABLE (need ACTIVE)` | `READY TO START (/mission/start) · upd 0.8s ago — all preconditions verified` |
| Rover Velocity | Stationary | Stationary (`vx = 0.0`, `wz = -0.001`) — no autonomous mission started |

- **Node-only restart verified live:** After `mission_state_machine` was stopped, restarting ONLY `mission_state_machine` (`autonomy:=false`) while keeping Gazebo, `marker_localizer`, Nav2, and SLAM running immediately restored `START (IDLE)` with `startable=True` and zero Gazebo restart.

### C. Screenshots
1. **Unlocalized IDLE — START cleanly blocked with explicit reasons:**
   ![IDLE unlocalized blocked](images/cac2027_phase5_idle_blocked_unlocalized.png)
2. **Localized + Nav2 ACTIVE IDLE — START enabled (`READY TO START`), PAUSE/RESUME/RESET disabled, aligned SLAM map + live camera:**
   ![IDLE ready to start](images/cac2027_phase5_idle_ready_to_start.png)

---

## 5. Readiness & Approval Required for Live Autonomous Gazebo Run

- The live Gazebo simulation (`seed:=42 autonomy:=false slam_map:=true`) is currently running stationary in `START (IDLE)` with `map -> odom` locked, Nav2 `ACTIVE`, `/mission/start` ready, and the visible MOVIS GCS open on WSLg.
- **No autonomous mission has been started in live Gazebo.** Upon your explicit approval, you may either click **`START`** directly in the open GCS window or ask me to execute and log a live Gazebo `IDLE → START → autonomous navigation → STOP → zero velocity` validation run.
