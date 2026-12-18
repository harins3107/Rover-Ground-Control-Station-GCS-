# MOVIS — Phase 4: Live SLAM Map Restoration & Autonomous Status / Motion Diagnostic

**Date / Time (UTC):** 2026-12-17 17:26–17:50 UTC  
**GCS Repository & Branch:** `/home/lenovo/movis_rover_gui` (`feat/physical-manual-phase1` @ `4ba81bc` + preserved Phase 1/2/3/5 work + Phase 4 changes; uncommitted)  
**Navigation Simulation Worktree & Branch:** `/home/lenovo/Caterpillar_2027_nav_sim` (new isolated local branch `feat/gcs-slam-map-and-status-hb` branched from `origin/navigation_simulation` @ `afc65cd`; uncommitted; `origin/navigation_simulation` and `~/Caterpillar_2027_Final` untouched)  
**Profile & Transport:** `cac2027_sim` / `ros2_sim` (`ROS_DOMAIN_ID=27`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `GZ_IP=127.0.0.1`)  
**Safety Compliance:** Simulation only. Zero physical hardware or serial ports accessed. Zero physical profiles modified. Zero `/ground_truth/pose` subscriptions. Zero Nav2 / `velocity_smoother` / `collision_monitor` / STOP bypasses. Zero autonomous motion started without operator approval (strictly passive `autonomy:=false` validation performed).

---

## 1. Root Cause of the Flat Blue / Orange Arena Map Appearance

Inspection of the live ROS 2 graph (`ROS_DOMAIN_ID=27`), `cac_sim.launch.py`, and the GCS rendering pipeline identified three distinct causes:

1. **No live SLAM `/map` publisher in `cac_sim.launch.py`:**
   - `cac_sim.launch.py:107` hardcoded `bringup.localization_nodes(..., mode='markers')` (`ekf_node` + `marker_localizer`), never starting `slam_toolbox`. As a result, `/map` had **0 publishers**.
   - As documented in `cac_sim/maps/README.md:59-64`, `slam_toolbox` (`async_slam_toolbox_node`) can run in read-only mapping mode with `transform_publish_period: 0.0` so it builds a live 2D SLAM occupancy grid from `/scan` **without** publishing `map -> odom` (preserving `marker_localizer` TF ownership and Rulebook Autonomy Rule 3: Nav2 costmaps and mission nodes never read `/map`).
2. **Costmap fallback masquerading as primary map + single occupancy-grid slot:**
   - Because `/map` had 0 publishers, `ros_worker.py` previously fell back to `/global_costmap/costmap` (`192×112 @ 0.05 m`, `track_unknown_space: false`: `0%` unknown, `32.67%` flat grey free interior, `19.34%` inflation, `26.22%` inscribed, `21.77%` lethal perimeter keepout) and rendered it as the primary background instead of keeping `/map`, `/global_costmap/costmap`, `/local_costmap/costmap`, and `/arena_boundary` as independent toggleable layers.
   - Earlier (prior to the Phase 3 Section 8 hotfix), a Qt `QPainter` brush leak (`#38BDF8` from AprilTag rendering) also caused `drawRect(arena_rect)` to fill the entire 9×5 m arena with opaque sky-blue.
3. **Static AprilTag markers & missing layer controls:**
   - `ArenaMapWidget` previously rendered all 5 YAML AprilTag coordinates unconditionally and lacked independent layer toggles, translucent costmap overlays, and honest localization-lost / waiting-for-`/map` viewport states.

---

## 2. Restored Multi-Layer SLAM Map Design & Exact ROS Topics

| Layer Toggle (Default) | Exact ROS Topic & Type | QoS | Frame & Alignment | Rendering Behavior |
|---|---|---|---|---|
| **1. `SLAM MAP` (ON, primary)** | `/map` (`nav_msgs/msg/OccupancyGrid`) | `RELIABLE / TRANSIENT_LOCAL` | Published in `odom` by read-only `slam_toolbox` (`transform_publish_period: 0.0`); composed via real `map -> odom` TF when localized, or shown honestly in `odom` frame when uninitialized/lost | Restrained robotics SLAM palette: dark canvas `#090D14` outside map, neutral dark-slate unknown `(28,37,50)`, lighter blue-grey free `(68,89,114)`, crisp amber/coral occupied walls & obstacles `(232,132,60)`. Shows honest `"WAITING FOR LIVE SLAM /map"` or `"SLAM /map STALE"` when absent — never fabricates a map. |
| **2. `GLOBAL COST` (OFF)** | `/global_costmap/costmap` (`nav_msgs/msg/OccupancyGrid`) | `RELIABLE / TRANSIENT_LOCAL` | `map` | Translucent overlay (`costmap_overlay`: free & unknown `alpha=0` so raw SLAM `/map` is never obscured; warm translucent amber inflation + orange lethal). |
| **3. `LOCAL COST` (OFF)** | `/local_costmap/costmap` (`nav_msgs/msg/OccupancyGrid`) | `RELIABLE / VOLATILE` | `odom` (composed via `map -> odom` TF when localized) | Translucent overlay (`local_costmap_overlay`: free & unknown `alpha=0`; translucent cyan/violet inflation + magenta lethal + dashed rolling-window border). |
| **4. `BOUNDARY` (ON)** | `/arena_boundary` (`nav_msgs/msg/OccupancyGrid`) + 2027 zone geometry | `RELIABLE / TRANSIENT_LOCAL` | `map` (held/hidden when localization is uninitialized or lost — never fabricated onto `odom`) | Thin 9×5 m perimeter outline, subtle dashed competition zone borders (`START`, `CONST.`, `OBSTACLE`, `EXCAVATION`), dotted Berm target outline, and subtle translucent perimeter keepout rim. Never a solid fill. |
| **5. `CRATERS/TAGS` (ON)** | `/crater_cells` (`sensor_msgs/msg/PointCloud2`) & `/localization/status` (`std_msgs/msg/String`, `last_detection.ids`) | `BEST_EFFORT / VOLATILE` & `RELIABLE / VOLATILE` | `map` | Draws ONLY real crater detections received on `/crater_cells` and ONLY AprilTag IDs genuinely observed in live `/localization/status` detections (zero static/fabricated markers in live sessions). |
| **6. `TRAJECTORY` (ON)** | `/odometry/filtered` + TF `map -> base_footprint` (fallback `/odom_raw`) | `RELIABLE / VOLATILE` | Strictly frame-matched to active display frame (`map` or `odom`) | Bright teal travelled path polyline (`#2DD4BF`) + crisp rover footprint & heading arrow (`#38BDF8` / `#F8FAFC`). |

Additional map features verified:
- Interactive cursor-anchored wheel zoom, `−` / `+` / `RESET` buttons, left-drag pan, and double-click reset with strict 1:1 isotropic metric geometry.
- Dynamic metric scale bar (`0.5 m` / `1.0 m` / `2.0 m` / `5.0 m`), 1 m metric grid (0.5 m sub-grid at ≥ 2× zoom) with coordinate ticks, `+X/+Y` axes triad showing active frame (`MAP` / `ODOM`), coverage/resolution/zoom pill, and compact semantic legend.
- Preserves the `CAMERA` / `ARENA MAP` viewport switch and bottom-right live `REALSENSE RGB · LIVE` preview without interrupting ROS subscriptions.

---

## 3. Root Cause of `CTRL: STALE` / `UNAVAILABLE` (Task 2)

Tracing `mission_state_machine.py` → `/mission_state`, `/mission_status` → `ros_worker.py` → `TelemetryStore` → `MissionPanel` revealed **two compounding root causes**:

1. **Upstream `mission_state_machine.py` (lines 392–393, 470–509) used `VOLATILE` QoS with transition-only publishing (zero periodic heartbeat):**
   - `/mission_state` and `/mission_status` were created with default `VOLATILE` durability (`depth=10`) and published **only** inside `_set_state()` (on state transitions) and `_log_summary()` (once on terminal state).
   - **Late-joining effect:** Any GCS connecting after `mission_state_machine` settled into `START` (with `autonomy:=false`) or `STOPPED` (after a STOP test) received **0 messages** and displayed `CTRL: OFF` / `UNAVAILABLE`.
2. **GCS `TelemetryStore.snapshot()` (`telemetry_store.py:52, 406–409`) enforced a 1.5 s staleness timeout on `mission.status`:**
   - Even when the GCS connected before launch and received a valid state transition (e.g., `START`, `TRAVEL_TO_EXCAVATION`, or `STOPPED`), **1.5 seconds later** without a new transition `TelemetryStore._effective_status()` flipped `mission.status` to `DataStatus.STALE`, causing `MissionPanel` to display **`CTRL: STALE`** even while `mission_state_machine` was healthy and running!

### Proper Fix Implemented (Both Sides, Backward-Compatible)

- **In `cac_sim/cac_sim/mission_state_machine.py` (`feat/gcs-slam-map-and-status-hb`):**
  - Switched `/mission_state` and `/mission_status` publishers to `RELIABLE + TRANSIENT_LOCAL` QoS (`depth=1`) so late-joining clients immediately receive the current state.
  - Added a safe **1.0 Hz** periodic status heartbeat timer (`_publish_status_heartbeat`) republishing current `_state` and `_publish_status(self._last_note)` without altering transitions, logs, or motion.
  - Added backward-compatible optional fields `'autonomy_enabled': bool(self._enabled)` and `'stamp_sec': round(self._now_s(), 3)` to `/mission_status` JSON.
- **In `movis_rover_gui` (`ros_worker.py`, `telemetry_store.py`, `mission_panel.py`, `ros_codecs.py`):**
  - Kept GCS subscriptions `RELIABLE + VOLATILE` so they match **both** `TRANSIENT_LOCAL` (updated sim) and legacy `VOLATILE` (unmodified upstream physical rover) publishers seamlessly, receiving the 1 Hz heartbeat in ≤ 1.0 s.
  - Added ROS graph publisher presence checking (`node.count_publishers('/mission_status') > 0`) and heartbeat detection (`status_has_heartbeat`) plus dedicated `mission_stale_timeout_sec = 4.5 s`.
  - `MissionPanel` now honestly distinguishes:
    - **`CTRL: MISSING`** (0 publishers on `/mission_status`)
    - **`CTRL: WAIT`** (publisher present, awaiting first status message)
    - **`CTRL: IDLE`** + **`START (IDLE)`** (`autonomy:=false`, idling)
    - **`CTRL: LIVE`** + actual state (`LOCALIZE`, `TRAVEL_TO_EXCAVATION`, `STOPPED`, `COMPLETE`, etc.) with exact last status update age (`upd 0.8s ago`)
    - **`CTRL: STALE`** ONLY when a heartbeat genuinely stops for > 4.5 s or the controller disappears (never falsely triggered by a legacy transition-only controller that is still alive on the graph).

---

## 4. Exact Diagnosis: Why Autonomous Was Not Moving (Task 3)

Full command-chain trace verified directly on the live `ROS_DOMAIN_ID=27` graph:

```text
mission_state_machine
  ├── NavigateToPose action -> bt_navigator -> planner_server (SmacPlannerLattice)
  │     -> controller_server (RegulatedPurePursuitController) -> /cmd_vel_nav
  │     -> velocity_smoother -> /cmd_vel_smoothed
  │     -> collision_monitor -> /cmd_vel -> ros_gz_bridge -> Gazebo cac_rover
  └── direct /cmd_vel (in-place LOCALIZE spin, SURVEY turns, escape, STOP zero-hold)
```

**Verified publishers/subscribers & Nav2 lifecycle state on the running sim:**
- `/cmd_vel_nav`: publishers `controller_server`, `behavior_server` (and GCS teleop when in `MANUAL`); subscriber `velocity_smoother`.
- `/cmd_vel_smoothed`: publisher `velocity_smoother`; subscriber `collision_monitor`.
- `/cmd_vel`: publishers `collision_monitor`, `docking_server`, `mission_state_machine`; subscriber `ros_gz_bridge`. *(No `/cmd_vel_safe` exists in `origin/navigation_simulation` — that topic belongs to physical `cac_rover` `velocity_gate`.)*
- All 6 Nav2 lifecycle nodes (`controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, `collision_monitor`) were `ACTIVE [3]` during the previous `autonomy:=true` run, and `INACTIVE [2]` during the passive `autonomy:=false` run (expected: `global_costmap` waits for `map -> odom` from `LOCALIZE`).

**Exact two reasons clicking `AUTONOMOUS` in the GCS did NOT move the rover:**
1. **Upstream `mission_state_machine` exposes NO start/resume/reset service:**
   - Verified via `ros2 service list | grep mission`: the **only** mission service is **`/mission/stop`** (`std_srvs/srv/Trigger`, plus `/mission/stop` `std_msgs/msg/Empty`).
   - Autonomous execution is controlled exclusively at process launch via `autonomy:=true` (`self._enabled = bool(g('autonomy').value)` read once in `__init__`).
   - Clicking `AUTONOMOUS` in the GCS `DrivePanel` only updates GCS-side `SafetyManager.control_mode = ControlMode.AUTONOMOUS` (releasing manual teleop on `/cmd_vel_nav`); it does **not** start or un-latch `mission_state_machine`.
2. **State of the running simulation:**
   - In the prior Run 2 session, `mission_state_machine` was latched in its **terminal `STOPPED` state** following the successful Phase 3 GCS `STOP MISSION` verification (`_stop_request` is permanent for the process lifetime; `STOPPED` cancels Nav2, zeros velocity for 3 s, and never sends another goal).
   - In the passive `autonomy:=false` session, `mission_state_machine` intentionally idles in `START` and sends zero goals.

**UI Honesty Preserved (No Fake `/mission/start` Created):**
- `START`, `PAUSE`, `RESUME`, `RESET`, and `CLR ERR` remain honestly disabled in `cac2027_sim` stop-only mode.
- `DrivePanel` `AUTONOMOUS` button tooltip explicitly states: *"Switch GCS to AUTONOMOUS supervision (releases manual teleop; does NOT start mission_state_machine — launch sim with autonomy:=true)"*.
- `MissionPanel` explicitly reports `"autonomy:=false (idling) — launch sim with autonomy:=true to start"` or `"STOPPED (latched) — restart sim with autonomy:=true to run again"`.
- `STOP MISSION` remains live and confirmed against the real `/mission/stop` service and topic.

---

## 5. Files Changed and Why

### `~/Caterpillar_2027_nav_sim` (`feat/gcs-slam-map-and-status-hb`, branched from `afc65cd`)
| File | Why Changed |
|---|---|
| `src/cac_sim/cac_sim/bringup.py` | Added `slam_map_nodes()` for opt-in read-only `slam_toolbox` mapping on `/map` (`map_frame: odom`, `transform_publish_period: 0.0`, zero TF conflict with `marker_localizer`, zero Nav2/mission consumption). |
| `src/cac_sim/launch/cac_sim.launch.py` | Added opt-in `slam_map:=false|true` launch argument (defaults to `false` so default validated graph & `test_launch_split.py` remain unchanged). |
| `src/cac_sim/cac_sim/mission_state_machine.py` | Switched `/mission_state` and `/mission_status` to `TRANSIENT_LOCAL` QoS + safe 1.0 Hz periodic status heartbeat + backward-compatible `autonomy_enabled` and `stamp_sec` fields. |
| `src/cac_sim/test/test_launch_split.py` | Added `test_slam_map_companion_only_on_request_and_no_tf_conflict`. |
| `src/cac_sim/test/test_mission_stop.py` | Added `test_mission_status_uses_transient_local_and_periodic_heartbeat`. |

### `~/movis_rover_gui` (`feat/physical-manual-phase1` — physical & CAC 2026 profiles untouched)
| File | Why Changed |
|---|---|
| `config/profile_cac2027_sim.yaml` | Set `map_topic: "/map"` as primary SLAM map and added `local_costmap_topic: "/local_costmap/costmap"` alongside `global_costmap_topic` and `arena_boundary_topic`. |
| `movis_gcs/core/config_schema.py` & `movis_gcs/core/config_loader.py` | Added optional `local_costmap_topic` field to `RosSimulationConfig`. |
| `movis_gcs/core/telemetry_models.py` | Added independent overlay sequence counters (`global_costmap_seq`, `local_costmap_seq`, `arena_boundary_seq`), TF/tag fields (`map_to_odom_tf`, `detected_apriltag_ids`), and mission liveness fields (`autonomy_enabled`, `controller_present`, `status_has_heartbeat`, `last_update_age_sec`). |
| `movis_gcs/core/telemetry_store.py` | Added independent storage for `global_costmap`, `local_costmap`, and `arena_boundary` (never overwriting primary SLAM `/map`) plus `mission_stale_timeout_sec = 4.5 s` with transition-only vs heartbeat staleness logic. |
| `movis_gcs/comms/ros_codecs.py` | Added transparent-interior `costmap_overlay` and `local_costmap_overlay` palettes, `local_costmap` QoS, `autonomy_enabled`/`stamp_sec` parsing, and `last_detection.ids` AprilTag parsing. |
| `movis_gcs/comms/ros_worker.py` | Routed `/map`, `/global_costmap/costmap`, `/local_costmap/costmap`, and `/arena_boundary` to independent store layers on 2027 profiles; added live `map -> odom` TF lookup, real detected AprilTag tracking, and `/mission_status` publisher-count / heartbeat detection (keeping 2-arg `_MediaDecodeWorker` callback backward-compatibility). |
| `movis_gcs/ui/widgets/vision_panel.py` & `movis_gcs/ui/main_window.py` | Restored live SLAM `/map` as primary layer with TF alignment (`odom -> map`), added 6 compact layer toggles (`SLAM MAP`, `GLOBAL COST`, `LOCAL COST`, `BOUNDARY`, `CRATERS/TAGS`, `TRAJECTORY`), honest waiting/stale & localization-lost warnings, real topic-only AprilTag/crater rendering, zoom/pan with 1:1 metric scale, and restrained robotics styling. |
| `movis_gcs/ui/widgets/mission_panel.py` & `movis_gcs/ui/widgets/drive_panel.py` | Distinguished `CTRL: MISSING` / `WAIT` / `IDLE` / `LIVE` / `STALE`, displayed `START (IDLE)` / `STOPPED` + last status update age, and added honest `AUTONOMOUS` supervision tooltip. |
| `tests/test_phase4_slam_map_and_status.py` & `tests/_cac2027_e2e_runner.py` | Added comprehensive Phase 4 tests (raw SLAM vs overlays, palettes, zoom/pan, missing/wait/idle/live/stale/stopped status, localization loss/recovery, Nav2 active/inactive, camera/map switch stability, all profile integrity checks) and updated E2E sim assertions for independent costmap/boundary/SLAM layers. |

---

## 6. Software Validation & Test Results

### 6.1 Complete GCS Regression Suite (`~/movis_rover_gui`)
- Command: `QT_QPA_PLATFORM=offscreen ./.venv/bin/python -m pytest tests/ -v`
- Result: **`92 passed in 16.99 s`** (**0 failures**).
- Confirmed intact: `physical`, `physical_manual`, `cac2026`, `cac2026_manual`, `cac2026_ops`, `cac2027_ops`, `cac2027_sim`, and `sim` (`simulation`) profiles all load and pass every Phase 1, Phase 2, Phase 3, Phase 4, and Phase 5 regression test (including live ROS 2 subprocess E2E tests for both `cac2027_ops` and `cac2027_sim`).

### 6.2 Navigation Simulation Regression Suite (`~/Caterpillar_2027_nav_sim`)
- Focused suite (`test_mission_stop.py`, `test_launch_split.py`, `test_reference_map.py`, `test_eval_isolation.py`): **`43 passed in 5.48 s`** (0 failures).
- Full suite (`python3 -m pytest src/cac_sim/test/ -q`, `ROS_DOMAIN_ID=99`): **`273 passed, 2 failed in 143.92 s`** (up from baseline `271 passed, 2 failed`; only the 2 pre-existing upstream failures already documented in Phase 2/3 — `test_urdf_within_competition_envelope` and `test_discharge_pose_margin_survives_nav2_tolerance_and_localization_error`; **0 regressions** introduced).

### 6.3 Passive Headless Live Simulation Validation (`seed:=42 autonomy:=false slam_map:=true headless:=true`)
Executed via [phase4_passive_validate.py](file:///home/lenovo/.gemini/antigravity-cli/brain/74e826bc-2253-4019-8e9d-6ff2bee801d2/scratch/phase4_passive_validate.py) with deliberate **6-second late-join GCS connection** (rover strictly stationary; zero autonomous movement):
- **Late-join mission recovery:** `late_join_mission_ok = true` in **`1.607 s`** → `CTRL: IDLE`, `START (IDLE)`, `"autonomy:=false (idling) · upd 1.0s ago — launch sim with autonomy:=true to start"`, `status_has_heartbeat = true`.
- **Live SLAM `/map`:** `59×101 @ 0.05 m` (`frame_id: odom`), **`3,194` unknown, `2,700` free, `65` occupied (`46.4%` explored)**, zero fabrication; caption: `"2027 ARENA · SIM LIVE · LOC: UNINITIALIZED · SLAM /map 59x101 @ 0.05m (odom)"`.
- **Independent overlays:** `/local_costmap/costmap` (`100×100`, `odom`) and `/arena_boundary` (`192×112`, `map`) received independently without overwriting `/map`; raw SLAM map remained crisp when `LOCAL COST` was toggled ON/OFF.
- **Honest localization & Nav2 status:** `localization_initialized = false`, `bt_navigator = INACTIVE`, red `"LOCALIZATION UNINITIALIZED / LOST — ODOM FRAME (ARENA OVERLAY HELD)"` pill displayed honestly.
- **Live camera & view switching:** `/camera/image` (`848×480 rgb8`) streaming live; switching `ARENA MAP → CAMERA → ARENA MAP` preserved ROS connection (`is_connected = true`) and mission state (`START`).
- **Live STOP verification:** Clicking `STOP MISSION` transitioned `START → STOPPED` in **`0.121 s`** with `"Mission STOP CONFIRMED (stop latched (2 request(s)); state START)"`, velocity `vx = 0.000 m/s, wz = 0.001 rad/s`, and remained **`CTRL: LIVE`** + **`STOPPED`** (`upd 0.8s ago`) for > 3 s afterward (never falsely `CTRL: STALE`).

---

## 7. Restored Live SLAM Map Screenshots

1. **Primary Live SLAM `/map` View (Default Layers: `SLAM MAP` ON, Costmaps OFF, `CTRL: IDLE` / `START (IDLE)`):**
   ![Restored Live SLAM Map Primary View](images/cac2027_phase4_slam_map_primary.png)
2. **Live SLAM `/map` + Translucent `LOCAL COST` Overlay & 1.25× Zoom (Dynamic 0.5 m Scale Bar):**
   ![Live SLAM Map with Local Costmap Overlay and Zoom](images/cac2027_phase4_slam_with_overlays.png)
3. **After GCS `STOP MISSION` (`CTRL: LIVE` + `STOPPED`, Zero Velocity, Confirmed ACK):**
   ![GCS After STOP Mission Confirmed](images/cac2027_phase4_after_stop.png)

---

## 8. Working Launch Commands (2027 Simulation + Live SLAM Map + GCS)

### Terminal 1 — Passive Stationary Simulation (Safe Inspection / Manual Teleop)
```bash
source /opt/ros/jazzy/setup.bash
source ~/Caterpillar_2027_nav_sim/install/setup.bash
export ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 GZ_PARTITION=cac2027_sim
ros2 launch cac_sim cac_sim.launch.py seed:=42 autonomy:=false slam_map:=true use_rviz:=false
```

### Terminal 1 (Alternative) — Active Autonomous Mission Simulation *(Only With Explicit Operator Approval)*
```bash
source /opt/ros/jazzy/setup.bash
source ~/Caterpillar_2027_nav_sim/install/setup.bash
export ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 GZ_PARTITION=cac2027_sim
ros2 launch cac_sim cac_sim.launch.py seed:=42 autonomy:=true slam_map:=true use_rviz:=false
```

### Terminal 2 — MOVIS GCS (`cac2027_sim` Profile)
```bash
source /opt/ros/jazzy/setup.bash
SITE_PKGS=$(echo ~/movis_rover_gui/.venv/lib/python*/site-packages)
export ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
export PYTHONPATH=~/movis_rover_gui:$SITE_PKGS:${PYTHONPATH:-}
/usr/bin/python3 ~/movis_rover_gui/main.py --profile cac2027_sim --transport ros2_sim
```

---

## 9. Remaining Limitations & Proposed Active Movement Test (Awaiting Operator Approval)

### Remaining Limitations
1. **No runtime `/mission/start` service in upstream `cac_sim`:** Starting an autonomous mission still requires launching `cac_sim.launch.py` with `autonomy:=true` (and restarting after a latched `STOPPED` state). Adding a runtime `/mission/start` service requires navigation-team coordination.
2. **Pre-existing upstream `cac_sim` test failures (unchanged):** `test_urdf_within_competition_envelope` (0.87 m wheel width > 0.75 m envelope) and `test_discharge_pose_margin_survives_nav2_tolerance_and_localization_error` remain upstream navigation-team defects.
3. **Passive `seed:=42` spawn orientation:** Because `seed:=42` spawns facing East away from the NW AprilTags, `map -> odom` TF does not appear in passive `autonomy:=false` mode until the rover rotates to see the markers (`LOCALIZE` step in `autonomy:=true`, or manual rotation). During that unlocalized period, `/map` and `/local_costmap/costmap` are displayed accurately in `odom` frame while arena-frame overlays are honestly held.

### Proposed Next Validation (NOT Started — Requires Explicit Approval)
If you would like to verify live SLAM `/map` expansion + `map -> odom` TF alignment of `/map` inside the 9×5 m arena boundary + live `GLOBAL COST` / `LOCAL COST` / `CRATERS/TAGS` / `TRAJECTORY` overlays during active autonomous motion:
- **Proposed command:** `ros2 launch cac_sim cac_sim.launch.py seed:=42 autonomy:=true slam_map:=true use_rviz:=false` on `ROS_DOMAIN_ID=27` (Gazebo simulation only, zero physical hardware).
- **Proposed checks:** (1) `LOCALIZE` establishes `map -> odom` and aligns live SLAM `/map` inside the 2027 arena outline with detected AprilTag markers (`T0–T4`); (2) Nav2 activates (`ACTIVE`) and drives across the obstacle zone while `/map` grows live; (3) `CTRL: LIVE` + live mission state + update age stay healthy throughout; (4) live GCS `STOP MISSION` halts active motion to zero velocity.

---

## 10. Urgent SLAM Map Alignment, LiDAR Telemetry & Stationary Localized Verification

Following the initial Phase 4 restoration, stationary inspection revealed four distinct root causes behind the vertically clipped SLAM strip (`59×101` in `odom`), offset rover position, `LiDAR 0 pts` telemetry, and `LOC: UNINITIALIZED` state at `t = 0`. All four were diagnosed mathematically and empirically from live ROS 2 topics, TF trees, and URDF geometry — **without using `/ground_truth/pose` or competing TF broadcasters** — and verified in a stationary localized Gazebo run with `mission_state_machine` latched **`STOPPED`** throughout.

### 10.1 Root Causes Proven

1. **17°-downward-pitched mast LiDAR fed directly into 2D `slam_toolbox` (`+0.61 m` offset + flat-sand floor speckles):**
   - In `src/cac_sim/urdf/rover.urdf.xacro`, `lidar_link` is mounted on the front-right sensor mast at `(+0.61, -0.42, +0.90) m` pitched **downward 17.0°** (`+0.2967 rad`) as a terrain/crater profiler.
   - Forward raw `/scan` beams intersect flat arena sand at `0.90 / tan(17°) = 2.94 m` (`x_odom = 0.61 + 2.94 = 3.55 m`, ~161/374 beams hitting flat floor), while rear beams point upward into open sky (`+inf`). Passing raw `/scan` directly to 2D `slam_toolbox` produced the `+0.61 m` empty gap ahead of `base_footprint`, speckled floor false-obstacles, and vertical aspect ratio.
2. **Hardcoded 9×5 m arena viewport clipped `odom`-frame SLAM maps:**
   - Before `map -> odom` TF is available, `ArenaMapWidget._paint_fixed_arena()` still centered the camera on `(0, 0)` with a fixed 9×5 m span, clipping `odom` SLAM cells below `y = -2.5 m` off the bottom edge and leaving a huge empty left margin.
3. **Why `marker_localizer` was `UNINITIALIZED` at `t = 0` (`seed:=42`):**
   - `arena_params.yaml` sets `robot.spawn_arm_reach = 1.75 m`. In the 2×2 m NW Starting Zone, `arena_layout._start_region()` returns `None` for `yaw = +90°` and `180°`, so every spawn faces East (`0°`) or South (`-90°`) with all 5 NW AprilTags (`x = -4.499 m`, `y = +2.499 m`) completely behind the forward-facing camera (`0` candidates while stationary at `t = 0`).
   - Running the upstream start-zone localization helper (`ros2 run cac_sim marker_search`, pure in-place rotation inside the Start Zone while `mission_state_machine` stayed latched `STOPPED`) locked multi-marker PnP in `5.7 s` (`9` fixes, tags `2` & `3`) and stopped cleanly.
4. **Why GCS displayed `LiDAR 0 pts` despite ~9.3 Hz `/scan`:**
   - `wall_filter` intentionally suppresses `/scan_filtered` until `map -> odom` TF exists, and after localization filters out perimeter walls, self-body, and ground beams (leaving `0` obstacle beams when facing the NW corner). The GCS previously counted only filtered points from `/scan_filtered`, masking the hundreds of genuine live raw `/scan` beams (`375` at spawn, `218` facing the NW corner).

### 10.2 Code Changes Made

#### Navigation Simulation Worktree (`~/Caterpillar_2027_nav_sim`, branch `feat/gcs-slam-map-and-status-hb`)
- **Added `src/cac_sim/cac_sim/slam_scan_projector.py`:** Projects raw 17°-pitched `/scan` (`lidar_link`) into a ground-leveled 360° 2D `LaserScan` on `/slam_scan` (`frame_id='base_footprint'`) using live static TF `base_footprint <- lidar_link`, strips rover chassis/arm/bucket self-hits via `cac_sim.arm_geometry.RobotGeometry.inside_robot()` (`/robot_description` + `/joint_states`), rejects flat-sand floor hits (`bz < 0.08 m`), and preserves exact horizontal range to real above-ground walls and boulders (`bz >= 0.08 m`).
- **Updated `src/cac_sim/setup.py`:** Registered the `slam_scan_projector` console entry point.
- **Updated `src/cac_sim/cac_sim/bringup.py` (`slam_map_nodes()`):** Launches `slam_scan_projector` alongside read-only `slam_toolbox` (`scan_topic: '/slam_scan'`, `map_frame: 'odom'`, `odom_frame: 'odom'`, `base_frame: 'base_footprint'`, `transform_publish_period: 0.0`, `use_scan_matching: False`, `min_pass_through: 1`, `occupancy_threshold: 0.1`, `minimum_travel_distance: 0.05`, `minimum_travel_heading: 0.08`, `map_update_interval: 0.5`). Preserves `marker_localizer` as sole `map -> odom` TF publisher and leaves default `slam_map:=false` untouched.
- **Added `src/cac_sim/test/test_slam_scan_projector.py`** and updated `src/cac_sim/test/test_launch_split.py`.

#### GCS Repository (`~/movis_rover_gui`, branch `feat/physical-manual-phase1`)
- **Updated `movis_gcs/core/telemetry_models.py`:** Added `scan_raw_valid_points`, `scan_raw_total_beams`, and `scan_filtered_valid_points` to `RosDiagnosticsTelemetry`.
- **Updated `movis_gcs/comms/ros_worker.py`:** Counts valid finite beams in `on_scan_raw()` and filtered obstacle points in `on_scan_filtered()`, reporting both honestly in diagnostics and `SensorHealthEntry("LiDAR", ...)`.
- **Updated `movis_gcs/ui/widgets/telemetry_panel.py` & `movis_gcs/ui/widgets/vision_panel.py`:**
  - Displays honest raw + filtered LiDAR counts (`375 raw (loc wait)` before localization; `218 raw / 0 obst` after localization).
  - Added `_compute_2027_view_box()`, dynamic metric grid `_paint_slam_metric_grid()`, and `_current_px_per_m()` in `ArenaMapWidget`: dynamically centers/fits `odom`-frame SLAM `/map` around rover + discovered cells with zero bottom clipping, then smoothly transitions to the metric 9.5×5.5 m `map` viewport once `map -> odom` TF is valid while preserving zoom and pan.
- **Updated `tests/test_phase4_slam_map_and_status.py`:** Added `test_raw_lidar_count_reported_honestly_and_odom_view_centers_without_clipping`.

### 10.3 Stationary Localized Validation Results (`ROS_DOMAIN_ID=27`, `mission=STOPPED`)

Executed against `ros2 launch cac_sim cac_sim.launch.py seed:=42 autonomy:=false slam_map:=true headless:=true use_rviz:=false` with `mission_state_machine` latched **`STOPPED`** throughout (zero autonomous movement):

| Metric | Pre-Localization (`odom` frame) | Post-Localization (`map` frame, after `marker_search`) |
| --- | --- | --- |
| Mission State / Controller | `STOPPED` / `CTRL: LIVE` | `STOPPED` / `CTRL: LIVE` (age `1.0 s`) |
| `map -> odom` TF | Unavailable (`LOC: UNINITIALIZED`) | **`[-3.4959 m, +1.5457 m, +0.18°]`** |
| Localization Status | `UNINITIALIZED` (`0` fixes) | **`LOC: FIXED (9)`**, detected AprilTags **`[2, 3]`** |
| Nav2 `bt_navigator` | Waiting on `map -> odom` | **`ACTIVE`** |
| Rover Pose & Velocity | `odom (0.000, 0.000, 0.0°)` | **`map (-3.495 m, +1.546 m, HDG +141.4°)`**, stationary (`vx = 0.000`, `wz = 0.001`) |
| SLAM `/map` | `65×100 @ 0.05 m (odom)`, `origin=(0.000, -4.055)`, `free=707`, `occ=32`, `unk=5761` (`11.4%`) | Composed via `map -> odom` to **`x ∈ [-3.499, -0.233]`**, **`y ∈ [-2.509, +2.501]`** |
| Wall Alignment Accuracy | Rover at scan origin `(0, 0)`, no `+0.61 m` gap, no floor speckles | South wall **`-2.509 m`** vs `-2.500 m` (**9 mm error**); North wall **`+2.501 m`** vs `+2.500 m` (**1 mm error**) |
| LiDAR Telemetry | `OK · 9.3 Hz · 375 raw (loc wait) · 0 crt [SIM]` | `OK · 9.2 Hz · 218 raw / 0 obst · 0 crt [SIM]` (`/scan_filtered` active) |
| Costmaps & Boundary | `local_costmap: 100×100 (odom)`; arena overlay `HELD` | `global_costmap: 192×112 (map)`, `local_costmap: 100×100 (odom)`, `arena_boundary: 192×112 (map)` |
| RealSense RGB Camera | `848×480` live (`1.6 Hz`) | `848×480` live (`1.6 Hz`), showing NW AprilTags in camera panel |

### 10.4 Verification Screenshots

1. **Unlocalized stationary `odom` view** (centered viewport, rover at scan origin, crisp ground-projected SLAM rays, arena overlay honestly `HELD`, `375 raw (loc wait)`):
   ![Unlocalized odom SLAM map](images/cac2027_phase4_unlocalized_odom_clean.png)
2. **Localized stationary `map` view** (`LOC: FIXED (9)`, `map -> odom` aligned to 1–9 mm against the 9×5 m arena outline, `T2`/`T3` AprilTag markers in NW corner, rover in `START` zone, live camera showing AprilTags):
   ![Localized aligned SLAM map](images/cac2027_phase4_localized_slam_aligned.png)
3. **Localized `map` view with optional `GLOBAL COST` + `LOCAL COST` translucent overlays enabled** (raw SLAM map remains cleanly visible underneath):
   ![Localized SLAM map with costmap overlays](images/cac2027_phase4_localized_slam_plus_costmap.png)

### 10.5 Test Results & Honest Limitations

- **GCS Full Regression Suite:** `QT_QPA_PLATFORM=offscreen ./.venv/bin/python -m pytest tests/ -q` → **93 passed in 14 s** (0 failures; all physical, CAC 2026, and CAC 2027 tests pass).
- **Navigation Simulation Focused Suite:** `pytest src/cac_sim/test/test_slam_scan_projector.py src/cac_sim/test/test_launch_split.py src/cac_sim/test/test_eval_isolation.py src/cac_sim/test/test_reference_map.py src/cac_sim/test/test_mission_stop.py` → **44 passed in 2.48 s** (0 failures; rebuilt via `colcon build --packages-select cac_sim --symlink-install`).
- **Honest limitation to note:** Because read-only `slam_toolbox` runs with `use_scan_matching: False` and `transform_publish_period: 0.0` (so it never fights `marker_localizer`), pure zero-translation in-place rotation (`dx = 0, dy = 0`) during `marker_search` does not add new Karto pose-graph vertices until the rover translates by `>= minimum_travel_distance` (`0.05 m`). Once autonomous or manual driving translates the rover, `/map` expands continuously from `/slam_scan`.

### 10.6 Readiness Status

Stationary localization, `map -> odom` TF accuracy (1–9 mm wall alignment), ground-leveled SLAM projection, live LiDAR/camera telemetry, Nav2 `ACTIVE` readiness, and `STOPPED` mission interlock have **all passed**. No autonomous movement has been started; the stationary localized simulation and GCS remain open for operator inspection pending explicit approval to run an active `autonomy:=true` test.
