# MOVIS Rover — GitHub Update, Full Branch & Architecture Integration Audit

- **Audit Date:** 2026-12-17
- **Scope:** Safe `git fetch --all --prune` across all 5 existing local repositories, full remote branch inventory (`MOVIS-VITC/Caterpillar_2027` and `Krypticr23/cac_sim_jazzy`), documentation extraction, 13-subsystem architecture mapping, and MOVIS GCS integration gap analysis.
- **Safety & Preservation Guarantee:** Zero destructive Git operations (`reset`, `clean`, `restore`, force checkout, or branch switches in dirty trees). Zero merges, commits, or pushes. Zero source-code edits. Zero physical hardware, serial port, firmware flashing, or motor/actuator interactions. All existing Phase 1, Phase 5, and live simulation processes were preserved untouched.

---

## 1. Updated Repositories and Local Working-Tree State

| # | Repository Path | Configured Remote(s) | Current Branch & HEAD | Tracking / Upstream Status | Local Uncommitted Modifications & Untracked Files (Preserved) |
|---|---|---|---|---|---|
| 1 | `/home/lenovo/movis_rover_gui` | *(none — local repo only)* | `feat/physical-manual-phase1` @ `4ba81bc` (`master`, tag `checkpoint-pre-master-upgrade`) | Local only | **19 modified tracked files** (Phase 5 master upgrade + Phase 1C/1D physical manual + STOP ACK warning + bottom-right camera preview) + **12 untracked items** (`config/profile_physical_manual.yaml`, `docs/{combined_validation_campaign,phase5_master_upgrade,physical_integration}/`, `movis_gcs/comms/physical_ros_{transport,worker}.py`, `movis_gcs/controllers/physical_manual_controller.py`, `movis_gcs/ui/widgets/camera_preview_panel.py`, `tests/{_physical_e2e_runner,test_camera_preview_panel,test_master_upgrade_validation,test_physical_manual_phase1}.py`). |
| 2 | `/home/lenovo/Caterpillar_2027_Final` | `origin` → `https://github.com/MOVIS-VITC/Caterpillar_2027.git` *(refspec expanded to `+refs/heads/*:refs/remotes/origin/*` to fetch all branches)* | `feat/manual-teleop-gate` @ `34f7816` (`final-implementation`) | `origin/final-implementation` up to date (`34f7816`); **`origin/dev` (`d29d548`) & `origin/navigation_simulation` (`afc65cd`) have major new upstream commits (2026-12-17)** | **9 modified tracked files** (Phase 1A/1B + drive-only manual preflight: `deploy/start_rover.sh`, `bringup.py`, `esp32_bridge.py`, `preflight.py`, `velocity_gate.py`, `cac_drivers.launch.py`, `cac_hardware.launch.py`, `test_hardware_support.py`, plus pre-existing CRLF/LF delta `controller_ros1.yaml`) + **3 untracked items** (`docs/physical_integration/`, `logs/`, `src/cac_sim/test/test_manual_drive_loopback.py`). |
| 3 | `/home/lenovo/Caterpillar_2027_Embedded-Codes` | `origin` → `https://github.com/MOVIS-VITC/Caterpillar_2027.git` | `Embedded-Codes` @ `6bf9085` | Up to date with `origin/Embedded-Codes` (`6bf9085`) | Clean working tree. *(Note: `origin/dev` contains a newer hardened `firmware/motor_esp32/motor_controller_enc.ino` fixing an ISR lock order and RC-override release latch.)* |
| 4 | `/home/lenovo/cac_sim_jazzy` | `origin` → `https://github.com/Krypticr23/cac_sim_jazzy.git` | `main` @ `3591fae` | `origin/main` up to date (`3591fae`); **new upstream branch `origin/real-rover-bringup` (`0c8cf56`, 11 commits ahead)** | **8 modified tracked files** (`CMakeLists.txt`, `package.xml`, `launch/{marker_nav,sim}.launch.py`, `scripts/{loader_mission,mapping_tour,marker_mission}.py`, `urdf/rover.urdf.xacro`) + **11 untracked items** (`env-hooks/`, `launch/{drive_arbiter,mission_controller}.launch.py`, `reports/`, `scripts/{drive_arbiter,drive_arbiter_core,mission_controller,mission_controller_core,safe_teleop,safe_teleop_core}.py`, `src/` (`CmdVelWatchdog`), `test/`). |
| 5 | `/home/lenovo/cac_sim_m2_worktree` | `origin` → `https://github.com/MOVIS-VITC/Caterpillar_2027.git` *(worktree of `/home/lenovo/Caterpillar_2027`)* | Detached `HEAD` @ `35ed89a` (`navigation_simulation` at `34031ab`) | **`origin/navigation_simulation` (`afc65cd`) is 10 commits ahead of `35ed89a`** | **3 modified tracked files** (`src/cac_sim/cac_sim/arena_layout.py`, `src/cac_sim/test/test_arena_layout.py`, `src/cac_sim/worlds/cac_arena.sdf`). |

---

## 2. Latest Upstream Commits Discovered (Not Present Locally)

### 2.1 `MOVIS-VITC/Caterpillar_2027` — `origin/dev` (`d29d548`, 2026-12-17) — **15 commits diverged from `final-implementation`**
The team's **newest physical-rover production branch** (consolidated into a single `src/cac_rover` ROS 2 Jazzy package):
- `d29d548` (2026-12-17) — *Tune preflight /imu minimum rate to 25 Hz for real I2C BNO085 on Jetson*
- `2d443ac` — *Harden hardware pipeline, fix build/runtime bugs, and expand regression tests*
- `a7135ef` — *Add hardware bridges, firmware, deploy scripts, bug fixes, and scenario test suite*
- `f6b1d14` — *Consolidate into single `cac_rover` package and clean up all leftover folders/duplicates*
- `6b6f1e0` — *Restructure dev for physical rover: remove sim, YOLO, and 3D map; configure AprilTag + 2D SLAM + RealSense obstacle detection*
- `ccbe902` / `929a544` / `ae511cf` — *Merged `origin/slam` + `navigation_simulation` and refactored workspace*
- `6b6aa31`, `bcf3429`, `1dbcdd9`, `7c8d3f4`, `f158c81`, `d5f09eb` — *CAC 2027 2D arena, unified `arena_params.yaml`, updated URDF, SLAM reference map*

### 2.2 `MOVIS-VITC/Caterpillar_2027` — `origin/navigation_simulation` (`afc65cd`, 2026-12-17) — **10 commits ahead of `cac_sim_m2_worktree` (`35ed89a`)**
The team's **newest Gazebo Harmonic + Nav2 simulation branch** (`src/cac_sim`):
- `afc65cd` (2026-12-17) — *Tune 1-cycle ~5 min runtime, AprilTag startup, crater escape recovery, and remove `cac_vision` (YOLO)*
- `a709d86` / `6b6aa31` / `bcf3429` / `1dbcdd9` / `7c8d3f4` / `f158c81` / `d5f09eb` / `bea66fb` / `34031ab` — *CAC 2027 2D arena, anisotropic wheel friction, AprilTag 36h11 markers, crater-gap funnel retraction & escape recovery, verified `COMPLETE` in 235 s sim / 328.5 s wall time (`cycles_ok: 1/1`, `0.340 L`, `0` crater/wall contacts, `loc_mean: 0.051 m`)*

### 2.3 `Krypticr23/cac_sim_jazzy` — `origin/real-rover-bringup` (`0c8cf56`, 2026-12-14) — **11 commits ahead of `origin/main` (`3591fae`)**
An **independent companion branch** implementing both Gazebo simulation and an alternative Jetson Humble/Jazzy real-rover bringup:
- `0c8cf56` (2026-12-14) — *Two start-zone tags (ArUco or AprilTag); two cycles inside 600 s*
- `9686ec4` — *Own-sim full autonomy stack + real-rover autonomy launch, measured on ground truth*
- `587b075` / `2a610b8` — *Move competition replica to 2027 rulebook layout (`cac_bot`)*
- `0b82ffb` / `4c98b72` / `7cc5e12` / `686fc04` / `5b897e1` / `733ebd5` / `dfb95ca` — *Real-rover `rover_real.launch.py`, `rover_autonomy.launch.py`, `slam_toolbox` lifecycle, and an **incompatible** `firmware/rover_base/rover_base.ino` (`"V <L> <R>"` protocol)*

### 2.4 Unchanged / Frozen Branches
- `origin/final-implementation` (`34f7816`, 2026-12-08): No new upstream commits since our local checkout (`feat/manual-teleop-gate` is based here).
- `origin/Embedded-Codes` (`6bf9085`, 2026-12-07): No new upstream commits.
- `origin/bot-code` (`0049746`, 2026-12-07), `origin/slam` (`fef40c2`, 2026-12-06), `origin/Documentations` (`35f01f8`, 2026-12-01), `origin/CV` (`36f112c`, 2026-11-12), `origin/main` (`e158ea0`, 2026-10-04): Unchanged historical/subsystem branches.

---

## 3. Complete Inventory of Retrieved Branches

| Repository / Branch | HEAD | Date | Package / Contents | Role / Verdict |
|---|---|---|---|---|
| `Caterpillar_2027` `origin/dev` | `d29d548` | 2026-12-17 | `src/cac_rover`, `firmware/motor_esp32/motor_controller_enc.ino`, `deploy/{build,deploy,run}.sh` | **AUTHORITATIVE physical Jetson autonomy & driver stack** (2D map only, AprilTag 36h11 + STVL + Nav2 + ESP32 + BNO085 25 Hz; no sim/YOLO/3D map). **Missing Phase 1 manual teleop gate & mechanism bridge.** |
| `Caterpillar_2027` `origin/navigation_simulation` | `afc65cd` | 2026-12-17 | `src/cac_sim` (Gazebo Harmonic + Nav2 + AprilTag 36h11 + `mission_state_machine`) | **AUTHORITATIVE CAC 2027 Gazebo + Nav2 autonomy simulation** (verified 1-cycle ~5 min run, no YOLO). |
| `Caterpillar_2027` `origin/final-implementation` | `34f7816` | 2026-12-08 | `src/cac_sim` + `Rover_Esp32/` + `firmware/mechanism_esp32/` + `deploy/start_rover.sh` | **PREVIOUS consolidated hardware+sim branch** (contains `field_mission.py`, `mechanism_bridge.py`, `calibrate.py`, `start_rover.sh`, and our uncommitted Phase 1 manual teleop work on `feat/manual-teleop-gate`; uses older ArUco `DICT_4X4_50` and lacks `dev`'s `cac_rover` restructure & firmware RC-latch fix). |
| `Caterpillar_2027` `origin/Embedded-Codes` | `6bf9085` | 2026-12-07 | `Rover_Esp32/`, `Rover_Jetson/` | **Reference embedded sketches** (superseded on `motor_controller_enc.ino` by `origin/dev`'s ISR & RC-override fix). |
| `Caterpillar_2027` `origin/bot-code` | `0049746` | 2026-12-07 | `Bot_Code/` + `Rover_Esp32/` + `Rover_Jetson/` | Superset of `Embedded-Codes` adding bench `Bot_Code.ino` (10 Hz, 8 cm wheel, no `ZERO_ENC`). Outdated for ROS 2. |
| `Caterpillar_2027` `origin/slam` | `fef40c2` | 2026-12-06 | `ros2_ws/src/slam` (`lidar`, `realsense`, `rtabmap`, `slam_toolbox`, `stvl`) | **Merged into `origin/dev`** (sensor configs & STVL live in `cac_rover`). |
| `Caterpillar_2027` `origin/Documentations` | `35f01f8` | 2026-12-01 | Planning notes (`CV/CV.txt`, `SLAM/slam_architecture_v2.md`, `Navigation/`, `ROS 2/GUI-ideas.txt`) | **Design notes / rules context** (documents camera-stream scoring ruling and no-video-off-robot / no-wall rules). |
| `Caterpillar_2027` `origin/CV` | `36f112c` | 2026-11-12 | `calibrate_webcam2.py`, `tag_pose2.py`, `webcam_calib.json` | Standalone OpenCV AprilTag/webcam test scripts (superseded by `marker_localizer.py`). |
| `Caterpillar_2027` `origin/main` | `e158ea0` | 2026-10-04 | `README.md` only | Empty root placeholder. |
| `cac_sim_jazzy` `origin/main` (local) | `3591fae` | 2026-10-20 | Gazebo Harmonic + RTAB-Map + local `drive_arbiter` + `mission_controller` | **Current GCS simulation sandbox** (`cac2026_ops` connects here; uses 2026 layout & ground-truth mission, NOT Nav2). |
| `cac_sim_jazzy` `origin/real-rover-bringup` | `0c8cf56` | 2026-12-14 | Alternative Nav2 + RTAB-Map + `rover_base.ino` (`"V <L> <R>"`) + `rover_autonomy.launch.py` | **Parallel/competing stack from Krishna** — valuable engineering reference (2027 arena, 2 cycles/600 s, `swap_sides=true` from 2026-11-29 laptop bench test), but **protocol-incompatible** with `MOVIS-VITC` `motor_controller_enc.ino` and `cac_rover`. |

---

## 4. Competition Requirements Extracted from Documentation

All items below are quoted directly from repository configs and docs — zero requirements invented.

### 4.1 Arena Layout & Start / Finish / Berm Locations
- **Authoritative Source:** `origin/dev:src/cac_rover/config/arena_params.yaml` (lines 28–58) & `origin/navigation_simulation:src/cac_sim/config/arena_params.yaml` (matches `origin/final-implementation:src/cac_sim/config/arena_diagram.yaml`):
  - **Total Arena:** `9.0 m` (X: `[-4.5, +4.5]`) × `5.0 m` (Y: `[-2.5, +2.5]`), sand depth `0.30 m`. Coordinate frame: ROS `map` == arena frame (`Z = 0` at top of sand bed).
  - **Starting Zone (top-left):** `2.0 m × 2.0 m` — `x ∈ [-4.5, -2.5]`, `y ∈ [0.5, 2.5]`. Judges randomize initial position & heading inside this zone (`cac_sim_jazzy/launch/sim.launch.py:24-27`).
  - **Construction Zone (bottom-left):** `2.0 m × 1.5 m` — `x ∈ [-4.5, -2.5]`, `y ∈ [-2.5, -1.0]`.
  - **Berm Target (inside Construction Zone):** center `(-3.50, -1.75)`, size `1.25 m × 0.90 m`.
  - **Obstacle Zone (center + west gap):** `x ∈ [-2.5, 3.0], y ∈ [-2.5, 2.5]` plus west gap `x ∈ [-4.5, -2.5], y ∈ [-1.0, 0.5]`. Contains randomized rocks (`~28–36 cm`, 6 boulders) and craters (`~42–50 cm` diameter, `5–15 cm` depth, 2 craters).
  - **Excavation Zone (far right / east):** `1.5 m × 5.0 m` — `x ∈ [3.0, 4.5]`, `y ∈ [-2.5, 2.5]` (also contains ~2 rocks & ~1 crater).
  - **Approach & Return Targets (`arena_params.yaml`):**
    - Excavation approach: `[2.70, 0.0, 0.0]`
    - Construction approach: `[-3.50, -1.10, +π/2]` (`navigation_simulation` `afc65cd`, shifted 15 cm north so rear gate clears south wall `y = -2.50` while drop lands at `y = -1.72` on the `-1.75` berm center)
    - Return approach (finish inside Starting Zone): `[-3.50, 1.50, π]`

### 4.2 Rulebook Constraints Documented Across Repos
- **No Walls for Navigation (Autonomy Rule 3):** Walls may NOT be used for mapping/localization/navigation (`origin/dev:src/cac_rover/config/arena_params.yaml:228-232`, `origin/navigation_simulation:README.md`, `origin/Documentations:CV/CV.txt`). Enforced by `wall_filter.py` stripping returns within `0.30 m` of walls (`wall_filter_band: 0.30`) and `arena_boundary_publisher.py` publishing only the a-priori `0.11 m` keepout band (`/arena_boundary`).
- **No Magnetometer / Compass:** Banned by rules (`origin/dev:docs/hardware_interfaces.md`, `origin/Documentations:CV/CV.txt`). BNO085 uses magnetometer-free `BNO_REPORT_GAME_ROTATION_VECTOR` (`bno085_node.py`); EKF never fuses yaw (`ekf.yaml`).
- **Start-Zone Fiducial Markers:** Max `5` markers on Starting Zone perimeter, `board_size <= 0.25 m`, top `<= 0.60 m` high (`origin/dev:src/cac_rover/config/arena_params.yaml:234-245`). Authoritative config: 5 × **`DICT_APRILTAG_36h11`** (`size: 0.145 m`, `board_size: 0.18 m`, IDs `[0, 1, 2, 3, 4]`). *(Note: `origin/final-implementation` used `DICT_4X4_50` ArUco; `origin/dev` and `origin/navigation_simulation` standardized on `DICT_APRILTAG_36h11`.)*
- **Time Budget & Cycles:**
  - Prelims: **`600 s` (10 min)** (`arena_params.yaml:207`); Finale: **`900 s` (15 min)** (`cac_hardware.launch.py:138`).
  - **Cycle strategy (`arena_params.yaml:195-204`, `origin/navigation_simulation:README.md`):** Configurable via `num_cycles` and `scoops_per_trip`. Currently tuned to **`num_cycles: 1`, `scoops_per_trip: 1`** on `origin/navigation_simulation` (completing in `~235 s` sim / `~328 s` wall time) and `num_cycles: 1, scoops_per_trip: 2` on `origin/dev`, with `min_cycles: 1` and `return_reserve_sec: 60.0` before final return to Starting Zone. `cac_sim_jazzy` `origin/real-rover-bringup` targets `2` cycles inside `600 s`.
- **Camera Data-Stream Scoring & Off-Robot Video Rule (`origin/Documentations:CV/CV.txt`):**
  - Organizers ruled each active D435i data stream (RGB, Depth) counts as a camera (`120 pts` for 0 cameras, `60 pts` for 1, `0 pts` for 2; D435i RGB+Depth = 2 streams = 0 camera points, full autonomy).
  - **IMPORTANT SCORED-RUN RULE:** *"The camera feed never leaves the robot — it is wired to the onboard computer and no video is streamed to the control room during a scored run."* (So GCS live camera streaming is for bench/practice/manual testing and MUST be toggleable/disabled during scored competition runs!)
- **Mission Stop & Judges' Drive Rule (`origin/dev:mission_state_machine.py:16`, `velocity_gate.py:10-12`):**
  - Rulebook Construction Protocol 12 requires `/mission/stop` to halt the autonomous mission permanently (`STOPPED`), while `velocity_gate` pauses drive for `3.0 s` and then releases so judges can manually move the rover if required.
- **Missing / Unconfirmed Competition Details (Reported Honestly):**
  - Exact official competition PDF rulebook is not committed as text in any repository (all rules above are extracted from code comments and docs).
  - Physical rover excavation/dump mechanism design is **still unresolved** (`origin/dev:src/cac_rover/config/robots.yaml` explicitly blocks `mission:=true` for `cac_bot` with `mission_note`: *"CAC_Bot has a 1-DOF arm and a front slide gate. Porting the mission needs mechanical-team input"*; `final-implementation` separately drafted a 4-servo teach-and-replay `mechanism_esp32.ino` with `LIMITS_CONFIRMED=false`).

---

## 5. Authoritative Architecture Map (13 Subsystems) & Duplicate / Outdated Audit

| # | Subsystem | Authoritative Implementation (Branch & File) | Key ROS 2 Interfaces | Duplicate / Outdated / Incompatible Implementations |
|---|---|---|---|---|
| 1 | **SLAM & Map Generation** | **2D:** `origin/dev:src/cac_rover/launch/slam.launch.py` (`slam_toolbox` `online_async`, `config/slam_toolbox.yaml`, `map_frame: map_slam`)<br>**3D (Sim only):** `cac_sim_jazzy/launch/rtabmap.launch.py` | Publishes `/map` (`OccupancyGrid`), `map_slam -> odom` TF (dev) or `map -> odom` (sim) | `origin/slam` (`ros2_ws/src/slam` — already merged into `dev`; 3D RTAB-Map dropped from physical `dev` to save Jetson CPU/RAM). |
| 2 | **Localization** | `origin/dev:src/cac_rover/cac_rover/marker_localizer.py` + `config/ekf.yaml` (`robot_localization` `ekf_node`) | Subs: `/camera/image`, `/camera/camera_info`, `/odom_raw`, `/imu`<br>Pubs: `/odometry/filtered`, `/localization/status`, `/localization/reinitialized`, TF `map -> odom -> base_footprint` | `origin/CV/tag_pose2.py` (standalone prototype); `final-implementation` `marker_localizer.py` (older ArUco `DICT_4X4_50` vs `dev`/`navigation_simulation` `DICT_APRILTAG_36h11`); `cac_sim_jazzy/scripts/marker_localizer.py` (2-tag ArUco variant). |
| 3 | **Nav2 & Path Planning** | `origin/dev:src/cac_rover/config/nav2_params.yaml` + `origin/navigation_simulation:src/cac_sim/config/nav2_params.yaml` (`SmacPlannerLattice` / `GridBased` + `RegulatedPurePursuitController`, `navigate_to_pose_no_spin.xml`) | Action: `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)<br>Subs: `/odometry/filtered`, `/arena_boundary`, `/scan_filtered`, `/crater_cells`, `/camera/points`<br>Pubs: `/cmd_vel`, `/global_costmap/costmap`, `/local_costmap/costmap` | `cac_sim_jazzy` `origin/main` (NO Nav2 at all); `cac_sim_jazzy` `origin/real-rover-bringup/config/nav2_rover.yaml` (separate parallel Nav2 config). |
| 4 | **Dynamic Obstacle Avoidance** | `origin/dev`: `wall_filter.py` (`/scan` → `/scan_filtered`), `crater_detector.py` (`/camera/points` → `/crater_cells`), `arena_boundary_publisher.py` (`/arena_boundary`), + **STVL** (`SpatioTemporalVoxelLayer` in `local_costmap`, `bringup.py`) | `/scan_filtered` (`LaserScan`), `/crater_cells` (`PointCloud2`), `/arena_boundary` (`OccupancyGrid`), `/camera/points` (`PointCloud2`) | `cac_vision` / YOLO (`origin/navigation_simulation` `afc65cd` & `origin/dev` `6b6f1e0` **explicitly removed YOLO**); `cac_sim_jazzy/scripts/yolo_obstacles.py` (legacy). |
| 5 | **Waypoint Navigation** | Handled by `mission_state_machine.py` invoking Nav2 `NavigateToPose` action (`arena_params.yaml` zone approaches + `mission_logic.py` escape/retraction) | Action client: `navigate_to_pose` | `cac_sim_jazzy/origin/real-rover-bringup/scripts/waypoints.py` + `nav_goal.py` (parallel script). |
| 6 | **Autonomous Mission State Machine** | `origin/dev` & `origin/navigation_simulation`: `mission_state_machine.py` + `mission_logic.py` (18 states: `START` → `LOCALIZE` → `SURVEY` → `TRAVEL_TO_EXCAVATION` → `POSITION_ARM` → `EXCAVATE` → `VERIFY_BUCKET_PAYLOAD` → `MOVE_TO_TRANSFER` → `RELEASE_TO_CONTAINER` → `VERIFY_TRANSFER` → `STOW_ARM` → `TRAVEL_TO_CONSTRUCTION` → `POSITION_FOR_DISCHARGE` → `DISCHARGE` → `VERIFY_DELIVERY` → `RETURN` → `COMPLETE`/`FAILED`/`STOPPED`) | Pubs: `/mission_state`, `/mission_status` (JSON), `/payload_level`, `/container_level`, `/cmd_vel`, `/arm/<j>/cmd`, `/container/<j>/cmd`<br>Stop: `/mission/stop` (`Empty` + `Trigger`)<br>Param: `autonomy:=false\|true` | `cac_sim_jazzy/scripts/mission_controller.py` (our local sim test wrapper for GCS Phase 4 — **NOT** the nav team's Nav2 state machine); `final-implementation` `field_mission.py` (4-DOF teach-and-replay variant); `cac_sim_jazzy/scripts/competition_mission.py` (ground-truth evaluation harness). |
| 7 | **Digging & Sand Collection** | Sim: `mission_state_machine.py` + `arm_geometry.py` + `material_model.py` (`rover` 2-DOF loader).<br>Physical: **NOT finalized** (`cac_bot` has `mission: false` on `origin/dev`; `final-implementation` drafted `field_mission.py` + `mechanism_bridge.py` on `/mechanism/command`). | Sim: `/arm/loader_lift_joint/cmd`, `/arm/loader_bucket_joint/cmd`<br>Draft hardware (`final-implementation`): `/mechanism/command` (`DIG`), `/mechanism/status` | `cac_sim_jazzy/scripts/loader_mission.py` & `sand_gripper.py` (sim-only scripts). |
| 8 | **Loader & Hopper Control** | Sim (`rover`): `Float64` position targets on `/arm/loader_lift_joint/cmd`, `/arm/loader_bucket_joint/cmd`, `/container/hopper_gate_joint/cmd` (`robots.yaml` maps to Gazebo `/arm/lift_cmd`, `/arm/bucket_cmd`, `/hopper/gate_cmd`).<br>Physical: **Deferred / unconfirmed** (`cac_bot` URDF has 1-DOF arm + slide gate; `final-implementation` has 4-servo `mechanism_esp32.ino` locked with `LIMITS_CONFIRMED=false`). | `/joint_states` (`JointState`), `/arm/<j>/cmd`, `/container/<j>/cmd` | 4 incompatible actuator models across branches (`sim_5dof`, `sim_3dof_loader`, `cac_bot` 1-DOF+slide, `physical_2servo`, `mechanism_esp32` 4-servo). |
| 9 | **Return & Unloading** | `origin/navigation_simulation` `afc65cd` (`mission_state_machine.py`: `TRAVEL_TO_CONSTRUCTION` → `POSITION_FOR_DISCHARGE` at `[-3.50, -1.10, π/2]` → `DISCHARGE` → `VERIFY_DELIVERY` → `RETURN` to `[-3.50, 1.50, π]`) | Same as Subsystem 6 | `cac_sim_jazzy/scripts/competition_mission.py` (two-strip reverse unload on ground truth). |
| 10 | **ESP32 Motor Bridge** | **Base (`origin/dev`):** `src/cac_rover/cac_rover/esp32_bridge.py` + `firmware/motor_esp32/motor_controller_enc.ino` (115200 baud ASCII `HELLO,1`/`ZERO_ENC`/`DRIVE,seq,L,R`/`STOP,seq`, 20 Hz `ENC`+`RC`, 300 ms watchdog, **RC-release host-clear fix in firmware!**)<br>**Phase 1 GCS Extensions (`feat/manual-teleop-gate`):** adds `/esp32/status` JSON, restart detection, serial-error handling, encoder staleness | Sub: `/cmd_vel_safe`<br>Pubs: `/odom_raw`, `/wheel_ticks` (+ `/esp32/status` on `feat/manual-teleop-gate`) | `Rover_Esp32/to_test_encoders/esp32_rover_bridge.py` (older standalone copy with steering deadband bug); `Bot_Code/bot_bridge.py` (non-ROS); `cac_sim_jazzy/origin/real-rover-bringup/firmware/rover_base/rover_base.ino` + `rover_bridge.py` (**INCOMPATIBLE** `"V <L> <R>"` protocol). |
| 11 | **Jetson ROS 2 Hardware Integration** | `origin/dev`: `deploy/{build.sh,deploy.sh,run.sh,rover.env.example,99-cac-serial.rules}`, `launch/{rover,drivers,lidar,realsense,slam}.launch.py`, `bno085_node.py`, `preflight.py` (25 Hz IMU) | `drivers`, `markers`, `slam`, `preflight`, `test` modes | `final-implementation` `deploy/{setup_jetson,start_rover,record_run}.sh` + `calibrate.py` (useful tools missing from `dev`, including our `--manual` preflight on `feat/manual-teleop-gate`); `cac_sim_jazzy/origin/real-rover-bringup/launch/rover_real.launch.py` (Humble/RTAB-Map parallel stack). |
| 12 | **Safety Watchdog & Drive Arbitration** | **Hardware (`origin/dev` + `feat/manual-teleop-gate`):** `velocity_gate.py` (`/cmd_vel` + `/teleop/cmd_vel` → `/cmd_vel_safe`, 300 ms timeout, `/estop`, `~/stop`, `~/resume`, `~/select_{teleop,none,auto}`, `~/status`, sensor-silence hold) + `esp32_bridge` (500 ms timeout) + ESP32 `300 ms` `HOST_DRIVE_TIMEOUT_MS` + physical E-stop.<br>**Sim (`cac_sim_jazzy`):** `drive_arbiter.py` (300 ms) + Gazebo `CmdVelWatchdog` (400 ms). | `/teleop/cmd_vel`, `/cmd_vel`, `/cmd_vel_safe`, `/estop`, `/velocity_gate/{status,hold,stop,resume,select_teleop,select_none,select_auto}` | `origin/dev` `velocity_gate.py` currently lacks Phase 1's `/teleop/cmd_vel`, source ownership, and `/velocity_gate/status` JSON — must port `feat/manual-teleop-gate` cleanly onto `dev`. |
| 13 | **Camera & Computer Vision** | `origin/dev`: `realsense.launch.py` (`config/realsense.yaml`, D435i `640x480x15`, aligned depth, internal IMU disabled in favor of BNO085) → `marker_localizer.py` (AprilTag 36h11) + `crater_detector.py` (`/camera/points` → `/crater_cells`) + STVL. | `/camera/image`, `/camera/depth_image`, `/camera/camera_info`, `/camera/points` | `origin/CV/` (standalone OpenCV scripts); `cac_vision`/YOLO (removed on both `dev` and `navigation_simulation`); `vlm_advisor.py` on `final-implementation` (measured zero localization gain per `docs/VLM.md`). |

---

## 6. Hardware Integration Instructions & Firmware Compatibility

### 6.1 Jetson Deployment (`origin/dev:README.md`, `deploy/`)
1. **Configure measured geometry:** Copy `deploy/rover.env.example` → `deploy/rover.env` and set **measured** `CAC_WHEEL_DIAMETER`, `CAC_TRACK_WIDTH`, `CAC_ESP32_PORT=/dev/cac_esp32`, `CAC_LIDAR_PORT=/dev/cac_lidar`, `CAC_MAX_PWM=120`, `CAC_MIN_PWM=80`, `ROS_DOMAIN_ID=27`.
2. **Build & deploy:** `./deploy/build.sh --install-deps` on Jetson (or `./deploy/deploy.sh user@jetson-ip --build` from laptop); install udev rules from `deploy/99-cac-serial.rules`.
3. **Run modes (`origin/dev:deploy/run.sh`):**
   - `./deploy/run.sh drivers` — ESP32 + `velocity_gate` + RPLIDAR A3M1 + RealSense D435i + BNO085 IMU.
   - `./deploy/run.sh markers` — AprilTag 36h11 localization + EKF + 2D Nav2 + STVL + `crater_detector`.
   - `./deploy/run.sh slam` — 2D `slam_toolbox` + EKF + 2D Nav2 + STVL.
   - `./deploy/run.sh preflight` — Read-only GO/NO-GO check (`/scan >= 5 Hz`, `/imu >= 25 Hz`, `/odom_raw >= 10 Hz`, `/camera/image >= 10 Hz`, `/camera/camera_info >= 1 Hz`, `/camera/points >= 5 Hz`, TFs, gravity, parked speed, `/cmd_vel_safe` subscriber).
4. **Hardware Bring-Up Blockers Still Unverified Physically:**
   - **GPIO 12 (`RL DIR`) & GPIO 5 (`FL PWM`)** ESP32 strapping pins (boot voltage / power-on twitch check; `rover_base.ino` explicitly recommends `10 kΩ` pull-downs on PWM lines).
   - **OE-775 encoder voltage (`<= 3.3 V`) & external pull-ups** on ESP32 input-only GPIOs `34, 35, 36, 39`.
   - **Physical mushroom E-stop relay** cutting motor power independently + USB isolator / GND-loop audit.
   - **Motor polarity (`MOTOR_INVERT[4]` / `swap_sides`)** on blocks (`origin/real-rover-bringup` noted `swap_sides=true` was needed on the 2026-11-29 laptop test).
   - **Measured `CAC_WHEEL_DIAMETER`, `CAC_TRACK_WIDTH`, and camera/LiDAR/IMU URDF extrinsics.**

### 6.2 Firmware Compatibility Verdict
- **Recommended Firmware:** **`origin/dev:firmware/motor_esp32/motor_controller_enc.ino`** (ESP32-WROOM-32, 115200 baud, 4× ISR quadrature encoders at 20 Hz, optional FlySky CH5 > 1500 override, 300 ms `HOST_DRIVE_TIMEOUT_MS`).
- **Why `origin/dev`'s copy is superior to `origin/Embedded-Codes`:** `diff` verified it is protocol-identical (`HELLO,1`, `ZERO_ENC`, `DRIVE,seq,L,R`, `STOP,seq`, `ENC,...`, `RC,...`) **plus two safety bug fixes**:
  1. Moves `portENTER_CRITICAL_ISR(&encMux)` before `fastReadGpio` in `updateEncoderISR` (eliminating a race condition).
  2. Clears `hostLeft = 0; hostRight = 0; hostDriveReceived = false;` while `receiverCH5 > 1500` so releasing FlySky RC override can **never** replay a stale host command.
- **Incompatible Firmware (DO NOT MIX):** `cac_sim_jazzy/origin/real-rover-bringup/firmware/rover_base/rover_base.ino` uses `"V <left_mps> <right_mps>"` / `"S"` / `"E <L> <R>"` — completely incompatible with `cac_rover`/`cac_sim` `esp32_bridge.py`.

---

## 7. Existing MOVIS GCS Integration Status (`~/movis_rover_gui`)

### 7.1 Reusable Components (Zero Rewrite Needed)
- **Safety & Mode Interlocks:** `SafetyManager`, `ControlModeManager`, `STOP_LATCHED` + 1.0 s unconfirmed-STOP banner (`"STOP UNCONFIRMED — USE PHYSICAL E-STOP"`), explicit two-step `RE-ARM` → `MANUAL`, Shift/hold deadman, focus-loss zeroing, RC override lockout.
- **Physical ROS 2 Transport (Phase 1C/1D):** `PhysicalRosTransport`, `PhysicalRosWorkerThread`, `PhysicalManualController`, `config/profile_physical_manual.yaml` — 100% isolated from `cac_sim_jazzy`, zero `pyserial`, talks directly to `velocity_gate` (`/teleop/cmd_vel`, `/estop`, `/velocity_gate/{status,hold,stop,resume,select_teleop,select_none}`) and `esp32_bridge` (`/esp32/status`, `/odom_raw`, `/wheel_ticks`) plus optional `/odometry/filtered`, `/imu`, `/scan`, `/camera/image`.
- **Single-Page Dashboard UI:** `MainWindow`, `TopStatusBar`, `DrivePanel`, `VisionPanel` (zoom/pan cached SLAM map + camera), `CameraPreviewPanel` (bottom-right live RGB preview with honest `LIVE`/`STALE`/`UNAVAILABLE`/`OFFLINE MOCK` states), `TelemetryPanel`, `MissionPanel`, `ActuatorPanel`, `SettingsDialog`.
- **No Navigation Duplication:** Verified that `movis_rover_gui` contains **zero** SLAM, Nav2 path planning, costmap, or obstacle-avoidance implementations.

### 7.2 Can Current GCS Control the Authoritative Navigation Mission Today?
**NO — not yet.** Concrete mismatches found by direct source comparison:

| Interface Aspect | Current GCS (`cac2026_ops` / `CacMissionController`) | Authoritative Stack (`origin/dev` `cac_rover` & `origin/navigation_simulation` `cac_sim`) |
|---|---|---|
| **Drive Gate / Arbiter** | `/drive_arbiter/{status,select_teleop,select_mission,select_none,stop}` + `/gz_watchdog/status` | `/velocity_gate/{status,hold,stop,resume,select_teleop,select_none,select_auto}` + `/esp32/status` *(Phase 1 extensions currently only on `feat/manual-teleop-gate`, not yet on `origin/dev`)* |
| **Mission Telemetry** | Subscribes `/mission/status` (JSON with `stage`, `operational_state`, `controller_ready`) | Publishes `/mission_status` (JSON, **underscore!**) + `/mission_state` (`String`, 18 states) + `/payload_level` + `/container_level` |
| **Mission Control Services** | Calls `/mission/{start,pause,resume,abort,stop,reset}` (`Trigger`) | Exposes **ONLY `/mission/stop`** (`Empty` + `Trigger`); starts solely via launch arg `autonomy:=true` (no `/mission/start` / `pause` / `resume` / `reset` services exist yet) |
| **Localization & Obstacles** | Subscribes `/map`, `/odometry/filtered`, `/scan`, `/lidar/points` | Publishes `/localization/status`, `/arena_boundary`, `/global_costmap/costmap`, `/scan_filtered`, `/crater_cells` (+ `/map` only when `localization:=slam_toolbox`) |
| **Camera Topic & Rules** | Subscribes `/rgbd/image` (`cac2026_ops`) or `/camera/image` (`physical_manual`) | Publishes `/camera/image`, `/camera/depth_image`, `/camera/camera_info`, `/camera/points`. **Scored runs forbid off-robot camera streaming** — GCS needs an explicit "Competition No-Video" / disable-camera toggle. |
| **Arena Geometry** | 2026 layout (`starting: [-4.5,-2.7]`, `excavation: [2.0,3.5]`, `berm: (3.2,1.7)` or `(4.0,0.0)`) | **2027 2D diagram layout** (`starting: x[-4.5,-2.5], y[0.5,2.5]`, `construction: x[-4.5,-2.5], y[-2.5,-1.0]`, `berm: (-3.50,-1.75) [1.25×0.90]`, `excavation: x[3.0,4.5]`) |
| **Nav2 Monitoring** | `enable_nav2_diagnostics: false` on `cac2026_ops`; `profile_sim.yaml` has old M2 Nav2 hooks | Full Nav2 (`controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, `collision_monitor`) running in `cac_rover` / `cac_sim` |

---

## 8. Exact Missing Integration Work

1. **Unify `Caterpillar_2027` hardware base (`origin/dev` `cac_rover` + Phase 1 manual-gate extensions):**
   - Port our verified Phase 1 `feat/manual-teleop-gate` changes (`velocity_gate` `/teleop/cmd_vel` + `select_teleop`/`select_none`/`select_auto` + `/velocity_gate/status`; `esp32_bridge` `/esp32/status` + restart/serial-error tracking; `preflight --manual`; `deploy/run.sh manual`) cleanly onto `origin/dev` (`cac_rover`), keeping all navigation-team defaults (`manual_mode:=false`, `autonomy:=false`) 100% backward-compatible.
   - Adopt `origin/dev`'s hardened `firmware/motor_esp32/motor_controller_enc.ino` as the single drive firmware.
2. **Add Read-Only Autonomy / Navigation Telemetry & Stop Wiring to GCS Physical Stack (`movis_rover_gui`):**
   - Add an opt-in competition operations profile (or extend `physical_manual` cleanly while keeping `profile_physical.yaml` mock-only) that:
     - Uses the **authoritative 2027 2D arena geometry** (`arena_params.yaml`) in `VisionPanel`.
     - Subscribes to `/localization/status`, `/mission_state`, `/mission_status`, `/payload_level`, `/container_level`, `/arena_boundary`, `/global_costmap/costmap`, `/scan_filtered`, `/crater_cells`, and Nav2 lifecycle/status topics.
     - Displays the 18-state `mission_state_machine` progress honestly in `MissionPanel` and wires **`STOP MISSION` (`/mission/stop`)** + **`SOFTWARE STOP` (`/estop` + `/velocity_gate/stop`)**.
     - Adds an explicit **Competition Camera-Off toggle** (unsubscribing/suppressing `/camera/image` during scored runs per `CV/CV.txt`).
     - Keeps `START` / `PAUSE` / `RESUME` buttons honestly disabled/advisory unless and until the navigation team adds `/mission/start` (etc.) services to `mission_state_machine.py` (never duplicating mission logic in GCS!).
3. **Sync Simulation Validation Target:**
   - Optionally add a GCS profile for `origin/navigation_simulation` (`cac_sim`, 2027 arena + Nav2 + `mission_state_machine`) alongside existing `cac2026_ops` (without breaking `cac2026_ops` / `cac_sim_jazzy`).
4. **Git Hygiene (After Explicit Approval):**
   - Create clean, separate commits/checkpoints for Phase 5 and Phase 1 in `movis_rover_gui` (and configure a GitHub remote if desired), and clean commits on feature branches before merging into `origin/dev`.

---

## 9. Conflicts, Risks & Incompatible Implementations

| Severity | Conflict / Risk | Evidence | Mitigation |
|---|---|---|---|
| **CRITICAL** | **Branch Split (`origin/dev` `cac_rover` vs `origin/final-implementation` `cac_sim`)** | `dev` renamed the package `cac_sim` → `cac_rover`, removed simulation/YOLO/3D map, and updated preflight IMU to 25 Hz + hardened firmware, while `feat/manual-teleop-gate` sits on older `final-implementation` (`34f7816`). Blind merge will conflict heavily. | Do **not** blindly merge `final-implementation` into `dev`. Cherry-pick / port ONLY the surgical Phase 1 manual-gate & `/esp32/status` changes onto a fresh branch off `origin/dev`. |
| **CRITICAL** | **Incompatible ESP32 Firmware Protocols** | `MOVIS-VITC` uses `motor_controller_enc.ino` (`DRIVE,seq,L,R` / `ENC,...`); `cac_sim_jazzy/origin/real-rover-bringup` uses `rover_base.ino` (`V <L> <R>` / `E <L> <R>`). | Standardize strictly on `origin/dev:firmware/motor_esp32/motor_controller_enc.ino` (includes RC-override release fix). |
| **HIGH** | **Mission Control Interface Mismatch** | GCS `CacMissionController` expects `/mission/status` + 6 Trigger services (`cac_sim_jazzy`); authoritative `mission_state_machine.py` uses `/mission_status` + `/mission_state` + `/mission/stop` only (launch-param `autonomy:=true`). | Map GCS to the real `mission_state_machine.py` topics (`/mission_state`, `/mission_status`, `/mission/stop`); coordinate with nav team before adding `/mission/start` service. |
| **HIGH** | **2026 vs 2027 Arena Geometry Mismatch in GCS** | All current `movis_rover_gui/config/profile_*.yaml` still encode 2026 arena coordinates, while `dev`, `navigation_simulation`, `final-implementation`, and `real-rover-bringup` all moved to the 2027 2D diagram layout. | Update competition/physical GCS arena config to match `origin/dev:src/cac_rover/config/arena_params.yaml` verbatim. |
| **HIGH** | **Actuator Hardware Unresolved (`cac_bot` `mission: false`)** | `origin/dev` blocks `mission:=true` on `cac_bot` (1-DOF + slide gate); `final-implementation` has unconfirmed 4-servo `mechanism_esp32.ino`; GCS has `physical_2servo` & `sim_3dof_loader`. | Keep all physical actuators **LOCKED / DISABLED** in GCS until mechanical & embedded teams freeze as-built hardware. |
| **HIGH** | **Unverified Physical Hardware Blockers (`H-1`–`H-5`)** | GPIO 12/5 strapping pins, OE-775 `<= 3.3 V` + pull-ups on `34–39`, physical E-stop relay, USB ground loop, motor polarity (`swap_sides`), measured wheel diameter & track width. | Complete Stage 2 power-OFF electrical checklist before connecting Jetson to ESP32 or energizing drivers. |
| **MEDIUM** | **Scored-Run Camera Streaming Rule** | `origin/Documentations:CV/CV.txt` states no video may leave the robot during a scored run. | Provide an explicit GCS "Scored Run (No Video)" mode that disables `/camera/image` subscription. |
| **MEDIUM** | **Dirty Working Trees Across 4 of 5 Repos** | `movis_rover_gui` mixes uncommitted Phase 5 + Phase 1 + Camera Preview; `cac_sim_jazzy` has uncommitted local arbiter/mission/watchdog code; `Caterpillar_2027_Final` has uncommitted Phase 1; `cac_sim_m2_worktree` has 3 uncommitted edits. | Preserve all uncommitted work; create clean checkpoints/branches before any integration merges. |

---

## 10. Recommended Implementation Order

1. **Step 1 — Clean Git Checkpoints (Zero Code Risk):**
   - Review and cleanly commit existing verified work on its current feature branches (`movis_rover_gui` `feat/physical-manual-phase1`, `Caterpillar_2027_Final` `feat/manual-teleop-gate`) so nothing can be lost.
2. **Step 2 — Align on `origin/dev` (`cac_rover`) as the Single Physical-Rover Target:**
   - Create a new integration branch from `origin/dev` (`d29d548`) in a separate worktree and port ONLY the verified Phase 1 manual-teleop extensions (`velocity_gate.py`, `esp32_bridge.py`, `preflight.py --manual`, `deploy/run.sh manual`) + full pytest regression suite.
   - Verify software-only PTY loopback & GCS `physical_manual` E2E against `cac_rover` (`origin/dev`).
3. **Step 3 — Update MOVIS GCS for Authoritative 2027 Competition Telemetry & Supervision:**
   - Add 2027 arena geometry (`arena_params.yaml`), `/localization/status`, `/mission_state`, `/mission_status`, `/arena_boundary`, `/global_costmap/costmap`, `/scan_filtered`, `/crater_cells`, `/mission/stop`, and a "Competition No-Video" camera toggle — reusing `PhysicalRosTransport` / `PhysicalRosWorkerThread` and zero duplicated navigation logic.
   - Coordinate with the navigation team on whether `mission_state_machine.py` should expose `/mission/start` (and `select_auto` handoff via `velocity_gate`) or remain operator-launched with GCS monitoring + `/mission/stop` + `/estop`.
4. **Step 4 — Validate Against `origin/navigation_simulation` (`afc65cd`) in Software:**
   - Run the updated GCS against `origin/navigation_simulation` (Gazebo Harmonic + Nav2 + AprilTag 36h11 + `mission_state_machine`) in a separate worktree to verify live Nav2 costmap, AprilTag localization, mission state tracking, `/mission/stop`, and manual/auto handoff end-to-end.
5. **Step 5 — Physical Bench & Wheels-Raised Bring-Up (Only After Hardware-Team Sign-Off):**
   - Complete electrical checks (`H-1`–`H-5`), flash `origin/dev:firmware/motor_esp32/motor_controller_enc.ino`, fill measured `deploy/rover.env`, run `./deploy/run.sh manual` + `preflight --manual` (Stage 2 power-OFF → Stage 3 wheels-raised → Stage 4 low-speed floor) before handing over to navigation-team autonomy trials.
