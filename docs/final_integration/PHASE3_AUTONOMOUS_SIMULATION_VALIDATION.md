# MOVIS — Phase 3: 2027 Autonomous Simulation Validation Report

**Date / Time (UTC):** 2026-12-17 16:43–17:20 UTC  
**GCS Repository & Profile:** `/home/lenovo/movis_rover_gui` (`feat/physical-manual-phase1` @ `4ba81bc` + uncommitted Phase 2 & Arena Visualization fixes), profile `cac2027_sim`, transport `ros2_sim`  
**Simulation Worktree & Branch:** `/home/lenovo/Caterpillar_2027_nav_sim` (detached `HEAD` @ `afc65cd`, unmodified `origin/navigation_simulation`, package `cac_sim`)  
**Runtime Stack:** ROS 2 Jazzy + Gazebo Harmonic (`gz-sim 8`), isolated `ROS_DOMAIN_ID=27`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `GZ_IP=127.0.0.1`, `GZ_PARTITION=cac2027_sim`  
**Validation Scope:** **All Stages 1–12 Complete** (Passive Stationary Validation + Operator-Approved Full Autonomous Cycle Run 1 + Live Active-Motion GCS Mission STOP Run 2) + **Post-Run Arena Visualization Diagnosis & Fix** (Section 8). Zero physical hardware or serial ports accessed; zero simulator/Nav2/SLAM/mission files modified; zero commits or pushes.

---

## 1. Execution Timeline & Logs

| Timestamp (UTC) | Stage | Run / Action | Result |
|---|---|---|---|
| 16:43:47 – 16:45:10 | Stages 1–8 | **Passive Stationary Run** (`seed:=42 autonomy:=false`) + MOVIS GCS (`cac2027_sim`) | Verified 33 ROS nodes, live sensors (`/clock`, `/odometry/filtered`, `/imu`, `/scan`, `/camera/*`, `/joint_states`, `/arena_boundary`, `/local_costmap/costmap`, `/localization/status`), rover stationary (`vx=0.0`), GCS safely connected in `DISARMED/MONITOR` |
| 16:53:01 – 17:00:06 | Stages 10–11 | **Active Run 1 (Full Autonomous Cycle)** (`seed:=42 autonomy:=true`, GCS connected before transitions) | **`COMPLETE`** in **235.7 s run time** (`sim=244.2 s` total, `6m 31s` wall time); `cycles_ok: 1/1`, `0.3395 L` delivered in berm target (`0.43 m` inside target), `0.000 L` spilled/outside, `0` failed actions |
| 17:01:48 – 17:03:03 | Stage 12 | **Active Run 2 (GCS Mission STOP During Motion)** (`seed:=42 autonomy:=true`, real GCS `MainWindow` `STOP MISSION` click) | **`PASSED`**: clicked during `TRAVEL_TO_EXCAVATION` at `vx=0.151 m/s`; `STOPPED` in **`0.224 s`** wall time, velocity zeroed in **`0.328 s`** (`vx=0.000 m/s`, `wz=-0.001 rad/s`), `Mission STOP CONFIRMED` ACK displayed |

**Artifact & Log Paths:**
- Passive ROS launch log: `/home/lenovo/.ros/log/2026-12-17-16-43-47-776624-DESKTOP-D6DMPEV-14070`
- Run 1 full transition & telemetry JSON: [phase3_run1_log.json](file:///home/lenovo/.gemini/antigravity-cli/brain/74e826bc-2253-4019-8e9d-6ff2bee801d2/scratch/phase3_run1_log.json)
- Run 2 GCS active-motion STOP JSON: [phase3_run2_stop_log.json](file:///home/lenovo/.gemini/antigravity-cli/brain/74e826bc-2253-4019-8e9d-6ff2bee801d2/scratch/phase3_run2_stop_log.json)
- GCS runtime log: `/home/lenovo/Caterpillar_2027_Final/logs/movis_gcs.log`
- Generated arena world (`seed:=42`): `/tmp/cac_sim_runs/seed_42`

---

## 2. What Was Tested Successfully

### 2.1 Passive / Stationary Validation (Stages 1–8)
- Launched Gazebo Harmonic + 2027 9.0 × 5.0 m arena (`seed:=42`, `autonomy:=false`): 6 obstacle boulders, 2 obstacle craters, 2 excavation boulders, 1 excavation crater, 5 start-zone AprilTag 36h11 markers (`IDs 0–4`).
- Verified live sensor & map telemetry: `/clock` (`661 Hz`), `/odometry/filtered` (`22 Hz`), `/odom_raw` (`34.5 Hz`), `/imu` (`68.7 Hz`, `az=9.801 m/s²`), `/scan` (`6.7 Hz`, 800 beams), `/camera/image` (`848×480 rgb8`, live changing frames), `/camera/depth_image` (`848×480 32FC1`), `/camera/camera_info` (`fx=447.0`), `/joint_states` (`662 Hz`), `/arena_boundary` (`192×112 @ 0.05 m`, `map`), `/local_costmap/costmap` (`100×100 @ 0.05 m`, `odom`), `/localization/status`.
- Verified `/movis_gcs_sim_node` subscribed to all 19 2027 topics and published **only** to `/cmd_vel_nav` (`Twist`) and `/mission/stop` (`Empty`), with `/cmd_vel` owned exclusively by `collision_monitor`, `docking_server`, and `mission_state_machine`.

### 2.2 Run 1 — Complete Autonomous Mission Cycle & Obstacle Avoidance (Stages 10–11)

1. **AprilTag Localization & `map -> odom` TF:**
   - `TF map -> odom` became active at `16:54:01Z` (`sim=27.55 s`, translation `[-3.501, 1.504, 0.0]`).
   - `/localization/status` reported `initialized: true` at `16:54:01Z` (`sim=28.0 s`, **`40` AprilTag fixes**, `map_to_odom=[-3.4997, 1.5032, -0.0003]` vs true spawn `(-3.55, 1.53, 0°)`).
2. **Nav2 Lifecycle Readiness:**
   - All 6 Nav2 lifecycle nodes (`controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, `collision_monitor`) transitioned cleanly to **`ACTIVE`** at `16:54:04Z` (`sim=30.14 s`).
3. **Obstacle-Populated Map, Costmap & Perception:**
   - `/global_costmap/costmap` (`192×112 @ 0.05 m`, frame `map`): expanded from `12,715` to **`17,759` occupied cells (`13,469` lethal)** as boulders and craters were sensed.
   - `wall_filter` (`/scan_filtered`): **`2,227` scans** processed (`683,477` wall beams, `99,023` ground beams, `246,611` self beams stripped).
   - `crater_detector` (`/crater_cells`): **`344` confirmed crater cells** (`0` TF failures across `624` depth clouds, peak `312` published points in a cloud).
4. **Autonomous Obstacle Avoidance Verification:**
   - Rover navigated cleanly across the obstacle zone (`6` boulders + `2` craters) from `(-3.50, 1.51)` to excavation, peak speed `0.487 m/s`.
   - When the primary excavation goal `(2.7, 0.0, 0.0)` was blocked (`GOAL_OCCUPIED`, attempt 1/5 near `crater_1 (+2.42, -0.92)`), Nav2 + `mission_state_machine` executed funnel escape (`"back -0.45 m then turn +74 deg toward alternate goal"`) and routed safely to alternate excavation pose `(2.50, 1.29, -2°)` with zero collisions or failed actions.
   - Navigated back across the obstacle zone to Construction Zone `(-3.35, -1.17, 92°)` and then north to Starting Zone `(-3.32, 1.54, -165°)`.
5. **Complete 16-Transition Autonomous Mission Timeline (`seed:=42`):**

   | UTC | Sim (s) | Mission State | Verified Milestone / Result |
   |---|---|---|---|
   | 16:53:33Z | 8.6 | `LOCALIZE` | Initial arm stow completed (5.0 s); start AprilTag spin |
   | 16:54:01Z | 28.1 | `SURVEY` | AprilTag localized (`40` fixes, `map->odom` live); start-zone obstacle survey |
   | 16:54:17Z | 36.5 | `TRAVEL_TO_EXCAVATION` | All 6 Nav2 nodes `ACTIVE`; navigating to `(2.7, 0.0, 0.0)` |
   | 16:56:32Z | 117.3 | `POSITION_ARM` | Arrived `(2.50, 1.29, -2°)` after `GOAL_OCCUPIED` alternate-goal escape |
   | 16:56:32Z | 117.4 | `EXCAVATE` | Scooped **`0.350 L`** (lip at `(4.146, 1.225, 0.012)` in excavation zone) |
   | 16:56:46Z | 126.2 | `VERIFY_BUCKET_PAYLOAD` | Verified **`0.350 L`** held in bucket (`/payload_level` peaked `0.35 L`) |
   | 16:56:49Z | 128.0 | `MOVE_TO_TRANSFER` | Level-carry lift to hopper transfer pose |
   | 16:57:01Z | 134.9 | `RELEASE_TO_CONTAINER` | Poured sand from bucket into onboard hopper |
   | 16:57:15Z | 141.5 | `VERIFY_TRANSFER` | Verified **`0.350 L` in container, `0.000 L` spilled, `0.000 L` left in bucket** |
   | 16:57:15Z | 141.5 | `STOW_ARM` | Arm stowed cleanly for travel |
   | 16:57:19Z | 143.7 | `TRAVEL_TO_CONSTRUCTION` | Navigating across obstacle zone to `(-3.50, -1.10, +90°)` |
   | 16:58:43Z | 193.7 | `POSITION_FOR_DISCHARGE` | Arrived `(-3.35, -1.17, 92°)`; drop point `(-3.33, -1.77)`, **`0.43 m` inside berm target** |
   | 16:58:43Z | 193.8 | `DISCHARGE` | Gravity hopper rear gate opened over berm target |
   | 16:58:53Z | 198.9 | `VERIFY_DELIVERY` | Delivered **`0.3395 L` (`0.340 L`) in berm target, `0.000 L` outside, `0.0105 L` residue** (`conservation_ok: true`) |
   | 16:58:53Z | 198.9 | `RETURN` | `1/1 cycles done`; navigating back to Starting Zone `(-3.5, 1.5, 180°)` |
   | 17:00:04Z | 244.2 | **`COMPLETE`** | Arrived `(-3.32, 1.54, -165°)`; `run_time: 235.7 s / 600 s`, `cycles_ok: 1/1`, `BCP-mass: 1.666`, **`failed_actions: 0`** |

### 2.3 Run 2 — Live GCS Telemetry & Active-Movement Mission STOP Verification (Stage 12)
Tested with a live `MainWindow(profile="cac2027_sim", transport="ros2_sim")` connected to `ROS_DOMAIN_ID=27` alongside the visible WSLg GCS window:
- **Live GCS Telemetry Confirmed Before STOP (`17:03:01Z`, `sim=37.0 s`):**
  - Captured every transition from startup: `START -> LOCALIZE -> SURVEY -> TRAVEL_TO_EXCAVATION`.
  - `ArenaMapWidget` caption: `"2027 ARENA (MAP) · SIM LIVE · LOC: FIXED (49) · 192x112 @ 0.05m (map)"`.
  - `CameraPreviewPanel` title: `"REALSENSE RGB · LIVE"` (`848×480`).
  - `bt_navigator` lifecycle readout: `"ACTIVE"`.
  - `MissionPanel` button states: `START=False`, `PAUSE=False`, `RESUME=False` (honestly disabled), `STOP MISSION=True`.
  - Active rover velocity confirmed: `vx = 0.151 m/s`, `wz = -0.093 rad/s`.
- **Live GCS `STOP MISSION` Click (`win.mission_panel.btn_abort.click()` at `17:03:01Z`):**
  - Transitioned `mission_state_machine` from `TRAVEL_TO_EXCAVATION` -> **`STOPPED`** in **`0.224 s`** wall time.
  - Cancelled Nav2 and brought rover velocity to zero (`vx = 0.000 m/s`, `wz = -0.001 rad/s`) in **`0.328 s`** wall time.
  - Held measured loader/hopper joints safely (`lift=-2.002 rad`, `bucket=-1.101 rad`, `gate=0.000 rad`).
  - Displayed confirmed ACK in GCS `MissionPanel`: `"Mission STOP CONFIRMED (stop latched (2 request(s)); state TRAVEL_TO_EXCAVATION)"`.

---

## 3. What Was Tested But Failed / Minor Integration Defects Observed

**No mission, localization, Nav2, obstacle-avoidance, or STOP failures occurred.** Three minor non-blocking integration/behavior findings were identified and recorded honestly (no source code was altered during validation):

1. **GCS Codec Material Key Mismatch (`movis_gcs/comms/ros_codecs.py`, non-blocking minor defect — RESOLVED in Section 8):**
   - `parse_cac2027_mission_status_json()` originally read `summary.material.bucket_l`, `container_l`, and `berm_target_l`/`delivered_l`, whereas `origin/navigation_simulation` `mission_state_machine.py` publishes `in_bucket_l`, `in_container_l`, and `deposited_in_target_l`.
   - Resolution: Added alias support for `in_bucket_l`, `in_container_l`, and `deposited_in_target_l` in `parse_cac2027_mission_status_json()` with unit test coverage.
2. **Volatile `/mission_state` & `/mission_status` QoS on Late-Joining GCS (upstream behavior):**
   - In `mission_state_machine.py:392-393`, both topics use `VOLATILE` QoS and publish only on transitions. A GCS started *after* `mission_state_machine` settles into idle `START` (`autonomy:=false`) shows `Awaiting /mission_status` until the next transition; a GCS connected *before* launch (as in Run 1 and Run 2) receives every state from `START` onward.
3. **Stationary Passive Mode (`autonomy:=false`) Nav2 Hold (expected upstream design):**
   - When `seed:=42` spawns facing away from the NW AprilTags with `autonomy:=false`, `planner_server` / `bt_navigator` / `collision_monitor` wait in `INACTIVE` until `LOCALIZE` establishes `map -> odom`. Confirmed resolved immediately once `autonomy:=true` ran `LOCALIZE`.

---

## 4. What Has Not Yet Been Tested

1. **Multi-Cycle Endurance Run (`num_cycles > 1`):** `arena_params.yaml` defaults to `num_cycles: 1`, `scoops_per_trip: 1`; multi-cycle behavior was not altered or tested.
2. **Randomized Multi-Seed Sweep:** Only the canonical documented `seed:=42` was executed in this validation pass.
3. **`localization:=slam_toolbox` Mode:** `cac_sim.launch.py` hardcodes `mode='markers'`; `slam_toolbox` mode is only exposed on `cac_hardware.launch.py` and was not tested in simulation.
4. **Physical Rover Integration (`cac2027_ops` on real Jetson / ESP32 / BNO085 / RPLIDAR / RealSense):** Strictly out of scope for simulation-only validation.

---

## 5. Missing Mission Controls

Confirmed directly from `src/cac_sim/cac_sim/mission_state_machine.py`:
- **Available:** `/mission/stop` (`std_srvs/srv/Trigger` service + `std_msgs/msg/Empty` topic) and launch-time `autonomy:=true|false` parameter.
- **Missing (kept honestly disabled in GCS):** `/mission/start`, `/mission/pause`, `/mission/resume`, `/mission/reset`, and runtime parameter toggling of `autonomy`.

---

## 6. Navigation-Team Dependencies

1. Switch `/mission_state` and `/mission_status` publishers (`mission_state_machine.py:392-393`) to `TRANSIENT_LOCAL` QoS and add a 1 Hz status heartbeat so late-joining GCS sessions immediately show current state and liveness.
2. Coordinate on a `/mission/start` (and optionally `pause`/`resume`/`reset`) service contract if starting missions from the GCS UI is required.
3. Align `/mission_status` material key naming (`in_bucket_l`/`in_container_l`/`deposited_in_target_l` — also easily supported with a 3-line alias fix in GCS `ros_codecs.py` once approved).
4. Expose `localization:=markers|slam_toolbox` on `cac_sim.launch.py` if simulation testing of `slam_toolbox` is needed.
5. Resolve upstream `origin/navigation_simulation` (`afc65cd`) unit test failures (`test_urdf_within_competition_envelope` and `test_discharge_pose_margin_survives_nav2_tolerance_and_localization_error`) and port `cac_bot` 1-DOF arm/slide-gate mission support (`robots.yaml` `cac_bot.mission: false`).

---

## 7. Remaining Physical Hardware Requirements

(Strictly out of scope for simulation validation; unchanged from Phase 1 / Phase 2 audits):
1. Resolve ESP32 boot-strapping pin conflict (`GPIO 12` / `GPIO 5`).
2. Verify 3.3 V encoder level shifting prior to connecting encoders to ESP32.
3. Verify physical hardware E-stop relay contact and independent motor-power cutoff.
4. Measure and calibrate actual physical `wheel_diameter`, `track_width`, and `encoder_cpr` in `deploy/rover.env`.
5. Run Jetson bench validation (`./deploy/run.sh manual` + `./deploy/run.sh preflight-manual`) before energizing physical motor drivers.

---

## 8. Arena Visualization Diagnosis, Fix & Verification

Following Run 2 (`STOPPED` stationary pose at `x=-2.702 m, y=+1.290 m, HDG=+84.2°`), the CAC 2027 GCS arena viewport displayed a solid sky-blue rectangle over the entire 9×5 m arena with `0` LiDAR points, `0` craters, and a grey camera preview. Live ROS topics (`ROS_DOMAIN_ID=27`) and the GCS rendering pipeline were diagnosed end-to-end before any rendering changes were made.

### 8.1 Stage 1 — Live ROS Topic & Data Diagnostics (Stationary `STOPPED` Pose)

| Topic | Type / Publishers | Dimensions / Origin / Frame | Live Cell / Data Breakdown | Diagnosis |
|---|---|---|---|---|
| `/map` | `OccupancyGrid` (`0` publishers) | N/A | None | Expected: `cac_sim.launch.py` runs AprilTag localization (`mode='markers'`), not `slam_toolbox`. GCS now subscribes to `/map` automatically whenever `slam_toolbox` is active (e.g., `cac2027_ops` with `localization:=slam_toolbox`). |
| `/arena_boundary` | `OccupancyGrid` (`1` pub, `TRANSIENT_LOCAL`) | `192×112 @ 0.05 m`, origin `(-4.80, -2.80)`, `map` | `0.00%` unknown, `78.57%` free (`0`), `21.43%` lethal (`100`, perimeter keepout frame only) | Clean perimeter keepout mask — **not** responsible for the solid blue interior. |
| `/global_costmap/costmap` | `OccupancyGrid` (`1` pub, `TRANSIENT_LOCAL`) | `192×112 @ 0.05 m`, origin `(-4.80, -2.80)`, `map` | `0.00%` unknown (`-1`), `32.67%` free (`0`), `19.34%` inflation (`1–98`), `26.22%` inscribed (`99`), `21.77%` lethal (`100`) | **Authoritative live obstacle map** in `cac_sim`: contains real perimeter keepout + live sensed `seed:=42` boulders (`boulder_0`, `boulder_3`, `boulder_4`) and Nav2 inflation halos. |
| `/local_costmap/costmap` | `OccupancyGrid` (`1` pub) | `100×100 @ 0.05 m`, `odom` | Rolling local costmap centered on rover | Healthy. |
| `/scan` vs `/scan_filtered` | `LaserScan` (`~7.3 Hz` / `~4.6 Hz`, `800` beams) | `lidar_link` (17° downward-pitched mast) | `/scan`: `494/800` finite beams (walls + flat ground); `/scan_filtered`: **`0/800` finite beams** at stopped pose | **Genuine empty filtered scan at this pose** (not a GCS bug): rover is parked `1.2 m` facing the blank North perimeter wall (`y=+2.50 m`); `wall_filter` intentionally strips wall, flat-ground, and self-body returns, and no boulder lies in the pitched scan ring from `(-2.70, +1.29, +84.2°)`. |
| `/crater_cells` | `PointCloud2` (`crater_detector`) | `map` | **`0` points** at stopped pose (`344` confirmed cells during Run 1 traversal) | **Genuine zero detections at this pose**: rover stopped `> 4.5 m` from `crater_0 (+1.63, -0.28)` and `crater_1 (+2.42, -0.92)` (depth camera range `~2.2 m`). |
| `/camera/image` | `Image` (`848×480 rgb8`) | `camera_color_optical_frame` | `mean=[121.7, 121.7, 120.5]`, `std=42.06`, `min=99`, `max=218`; top half `139.2`, bottom half `103.5` | **Genuine Gazebo camera image** (zero decoding bug): camera faces the grey 0.80 m Gazebo North wall (`y=+2.50 m`) below the light-grey Gazebo sky. |

### 8.2 Root Causes Identified

1. **Primary Cause of Solid Blue Arena — Qt Painter Brush-Leak Bug (`movis_gcs/ui/widgets/vision_panel.py`):**
   - In `ArenaMapWidget._paint_fixed_arena()`, rendering the 5 AprilTag markers called `p.setBrush(QBrush(QColor("#38BDF8")))` and never restored `Qt.BrushStyle.NoBrush`.
   - The immediately following `p.drawRect(arena_rect)` (intended as the thin 9×5 m arena perimeter border) therefore **filled the entire 9×5 m arena with opaque solid `#38BDF8` sky-blue**, completely covering the live occupancy/costmap image, 1 m metric grid, zone fills, berm target, and overlays underneath (leaving only the outer `-4.8..+4.8` keepout border visible around the edges).
2. **Secondary Map Readability & Precedence Issues (`ros_codecs.py`, `ros_worker.py`, `physical_ros_worker.py`):**
   - Nav2 `/global_costmap/costmap` (where `1..98` is soft inflation, `99` is inscribed, and `100` is lethal) was previously decoded with the binary SLAM palette (`OCC_COLOR_FREE = (68, 89, 114)` blue-grey linearly blended to orange), washing out true boulder locations inside the `0.85 m` Nav2 inflation halo.
   - `/map` (from `slam_toolbox` when active) was not wired into the 2027 profile map hierarchy, and `/arena_boundary` was rendered opaque rather than as a transparent-interior perimeter overlay.
3. **Pitched LiDAR Projection Accuracy (`ros_codecs.py`, `ros_worker.py`):**
   - `on_scan_filtered` previously projected `/scan_filtered` using 2D base pose with `stride=2`, which dropped half of sparse boulder returns and ignored the 17° downward pitch of `lidar_link`.

### 8.3 Changes Implemented (GCS Only — Zero Simulator/Nav2/SLAM Changes)

| File | Summary of Change |
|---|---|
| `movis_gcs/ui/widgets/vision_panel.py` | Fixed `#38BDF8` brush leak in `ArenaMapWidget._paint_fixed_arena()` via `p.save()`/`p.restore()` around AprilTag rendering and explicit `Qt.BrushStyle.NoBrush` before berm target and `arena_rect` perimeter outline; added 1 m metric coordinate ticks (`-4..+4`, `-2..+2`), semantic 2027 legend (`UNK`, `FREE`, `INFL`, `OBST`, `CRT`, `ROVER`, `PATH`), crisp `#FACC15` crater cell dots, crisp `#38BDF8` filtered LiDAR obstacle dots, translucent zone fills (`alpha=16`), and honest map source tag (`SLAM` / `COSTMAP` / `BOUNDARY`). |
| `movis_gcs/comms/ros_codecs.py` | Added `palette_mode` (`"slam"` default, `"costmap"`, `"boundary"`) to `decode_occupancy_grid()`: `"costmap"` renders dark unknown `(18,24,34)`, dark slate-grey free `(40,50,64)`, subtle amber inflation `1..98`, inscribed `99`, and bright orange lethal `100` `(244,138,46)`; `"boundary"` keeps interior free cells transparent `(0,0,0,0)` so `/arena_boundary` never occludes the map. Added `scan_to_world_xy_3d()` for full 3D TF projection (`lidar_link -> map`), `"slam_map"` QoS spec, and `/mission_status` material key aliases (`in_bucket_l`, `in_container_l`, `deposited_in_target_l`). |
| `movis_gcs/comms/ros_worker.py` & `movis_gcs/comms/physical_ros_worker.py` | Implemented strict 3-tier map source precedence: **1) SLAM `/map` (`slam`) -> 2) `/global_costmap/costmap` (`costmap`) -> 3) `/arena_boundary` (`boundary`)**. Upgraded `on_scan_filtered` to `stride=1` with live 3D TF lookup (`tf_buffer.lookup_transform("map", scan_frame)`) via `scan_to_world_xy_3d()`, falling back cleanly to 2D pose if TF is unavailable. |
| `movis_gcs/core/config_schema.py`, `movis_gcs/core/config_loader.py`, `config/profile_cac2027_sim.yaml`, `config/profile_cac2027_ops.yaml` | Added optional `slam_map_topic: "/map"` to 2027 profiles so authoritative SLAM occupancy grids are automatically prioritized when `slam_toolbox` is running. |
| `tests/test_phase2_cac2027_integration.py` | Added `test_cac2027_costmap_boundary_palettes_3d_scan_and_no_blue_fill_regression` verifying costmap/boundary palettes, 17°-pitched `scan_to_world_xy_3d`, material key aliases, and pixel-level rendering (confirming lethal obstacles render bright orange and free interior renders dark slate-grey — never `#38BDF8`). |

### 8.4 Test Results & Live Verification

- **Full GCS Regression Suite:** `QT_QPA_PLATFORM=offscreen ./.venv/bin/python -m pytest tests/ -v` -> **`86 passed in 17.79 s`** (0 failures; all Phase 1, Phase 2, Phase 5, camera preview, and new map-rendering regression tests passing).
- **Live Gazebo Visual Verification (`ROS_DOMAIN_ID=27`, stationary `STOPPED` pose):**
  - Caption reads: `2027 ARENA (MAP) · SIM LIVE · LOC: FIXED (49) · COSTMAP 192x112 @ 0.05m (map)`.
  - Free space renders dark slate-grey; perimeter keepout and live sensed `seed:=42` boulders (`boulder_0`, `boulder_3`, `boulder_4`) render bright orange at exact metric world coordinates with subtle dark-amber Nav2 inflation halos.
  - Arena perimeter, `START`, `CONST.` (with dashed magenta Berm Target), `OBSTACLE`, and `EXCAVATION` zones render as crisp thin outlines with 1 m coordinate ticks and 5 AprilTag markers (`T0–T4`).
  - Rover footprint and heading arrow render accurately at `(-2.70, +1.29, +84.2°)` aligned with the costmap frame.
  - Live `848×480` RealSense RGB preview continues streaming cleanly in the bottom-right panel; `0` LiDAR points and `0` craters are reported honestly for the stationary North-wall pose without fabricating data.

### 8.5 Visual Evidence (Before, After & Raw Camera)

- **Before Fix (Solid `#38BDF8` Brush-Leak Bug):** `docs/final_integration/images/cac2027_gcs_before_fix.png`
  ![Before Fix — Solid Blue Arena Brush-Leak](images/cac2027_gcs_before_fix.png)
- **After Fix (Live 2027 Costmap, Boulders, Zones, Ticks & Legend):** `docs/final_integration/images/cac2027_gcs_after_fix.png`
  ![After Fix — Live CAC 2027 Arena Map Visualization](images/cac2027_gcs_after_fix.png)
- **Raw `/camera/image` Frame (Genuine Grey Gazebo North Wall + Sky):** `docs/final_integration/images/cac2027_camera_raw_north_wall.png`
  ![Raw Gazebo RGB Camera Frame Facing North Wall](images/cac2027_camera_raw_north_wall.png)
