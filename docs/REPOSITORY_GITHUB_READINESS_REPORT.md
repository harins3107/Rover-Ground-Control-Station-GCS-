# MOVIS GCS — GitHub Readiness Report

**Date:** 2026-12-18  
**Repository:** `movis_rover_gui`  
**Branch:** `feat/physical-manual-phase1` (base `4ba81bc`, uncommitted — zero commits or pushes performed)

---

## 1. Root `README.md` Sections Completed

Replaced the outdated Milestone 1/2 `README.md` with a comprehensive, code-verified root [README.md](../README.md) covering all 12 required sections:

- **A. Project Overview:** Purpose, Python/PySide6 desktop architecture, ROS 2 Jazzy, Gazebo Harmonic, physical rover scope, intended users, and full table of all 8 profiles.
- **B. Feature Overview:** Single-page `1280 × 720` dashboard, switchable Arena Map / Camera viewport, live SLAM `/map` + 6 layer toggles, 2027 2D arena geometry, bottom-right RealSense RGB preview + Competition No-Video mode, manual drive & deadman, mission status/controls (`start_stop` / `stop_only` / `full`), STOP & latch behavior, 8-row sensor telemetry, collapsible actuators, Settings & Diagnostics, and explicit Simulation vs. Physical capability matrix.
- **C. Architecture:** UI → Controllers → `SafetyManager` → Transport → ROS 2 data flow; differences between `MockTransport`, `RosTransport`, and `PhysicalRosTransport`; full drive arbitration & watchdog chains (Nav2 smoother/collision monitor, `drive_arbiter` + `CmdVelWatchdog`, Jetson `velocity_gate` + `esp32_bridge` + ESP32 watchdog) with explicit anti-bypass guarantees.
- **D. Requirements & Dependencies:** Ubuntu 24.04, ROS 2 Jazzy, Python `3.12+`, Gazebo Harmonic, exact `requirements.txt`/`pyproject.toml` versions, ROS 2 packages, and explicit note that Jetson Orin Nano hardware has not yet been benchmarked.
- **E. Installation from a Fresh Clone:** Exact clone, `venv --system-site-packages`, `pip install -r requirements.txt` (with NumPy ABI note), ROS 2 sourcing, companion workspace `colcon build`, and smoke launch commands.
- **F. How to Launch Each Mode:** Copy-paste-ready commands for (1) Offline/Mock, (2) CAC 2026 (`cac2026`, `cac2026_manual`, `cac2026_ops`), (3) CAC 2027 Nav Sim (`cac2027_sim`, including passive `autonomy:=false`, `marker_search`, GCS `START`, and node-only restart after `STOPPED`), (4) CAC 2027 Physical Ops (`cac2027_ops`), (5) Physical Manual (`physical_manual`), and (6) Competition No-Video mode (`--no-video`), with mandatory physical hardware readiness warnings.
- **G. Controls & Operator Guide:** `MONITOR`/`MANUAL`/`AUTONOMOUS`, `RE-ARM`, keyboard (`Shift`+`WASD`/Arrows, `T`, `N`, `Space`/`Esc`) & mouse hold-to-drive, speed sliders, Software STOP vs. Mission STOP, 1.0 s unconfirmed physical STOP warning, STOP latch & recovery, viewport switching, zoom/pan, layer toggles, provenance badges, connection-loss handling, and explicit warning that Software STOP is **not** a physical E-stop.
- **H. ROS 2 Interfaces:** Verified tables separating GCS Subscriptions, GCS Publishers (plus strictly forbidden topics), GCS Service Clients, and external Simulator / Physical Rover interfaces.
- **I. Safety & Limitations:** Safe startup, arming, deadman, STOP priority/latch, link-loss & staleness, source exclusivity, START precondition gating, remaining physical hardware blockers, and honestly disabled features (`PAUSE`/`RESUME`/`RESET` on 2027, physical power ADC, physical actuators).
- **J. Troubleshooting:** All 13 common ROS 2, DDS, `ROS_DOMAIN_ID`, Gazebo, camera, SLAM, localization, Nav2, mission, `START`, ESP32, `colcon`, and `.venv` issues with verified remedies.
- **K. Development & Testing:** Exact repository tree, running `pytest` + companion env vars, and safe workflow for adding profiles/interfaces without regressions.
- **L. Credits & Project Context:** Accurate attribution of `movis_rover_gui` alongside companion MOVIS repositories without claiming ownership of upstream navigation or embedded code.

---

## 2. Profiles, Transports & Launch Commands Verified

All 8 profiles loaded and validated via `movis_gcs.core.config_loader.load_config()`:

| Profile | Transports Verified | Mission Mode | Actuators |
|---|---|---|---|
| `physical` | `('mock',)` | `none` | Open-loop 2-servo (mock only) |
| `physical_manual` | `('mock', 'ros2_physical')` | `none` | Disabled |
| `cac2027_sim` | `('mock', 'ros2_sim')` | `start_stop` (`/mission/start`, `/mission/stop`) | Read-only `/joint_states` |
| `cac2027_ops` | `('mock', 'ros2_physical')` | `stop_only` (`/mission/stop`) | Disabled |
| `cac2026` | `('mock', 'ros2_sim')` | `none` (read-only) | Read-only `/joint_states` |
| `cac2026_manual` | `('mock', 'ros2_sim')` | `none` | Read-only `/joint_states` |
| `cac2026_ops` | `('mock', 'ros2_sim')` | `full` (6 services) | Ramped 3-DOF loader/hopper |
| `simulation` (`sim`) | `('mock', 'ros2_sim')` | `none` (M2 reference) | 5-DOF sim with interlocks |

---

## 3. Cleanup & Portability Summary

Full file-by-file record is in [docs/REPOSITORY_CLEANUP_REPORT.md](REPOSITORY_CLEANUP_REPORT.md):
- **Deleted:** Generated `.pytest_cache/`, all `__pycache__/` bytecode folders, local `logs/movis_gcs.log`, 5 unreferenced duplicate files under `docs/phase5_master_upgrade/screenshots_final/`, and 21 superseded unreferenced pre-redesign PNGs (`docs/screenshots/`, `docs/screenshots_m2/`, `docs/screenshots_phase2a1/`, `docs/screenshots_redesign/`, and 3 unreferenced PNGs in `docs/screenshots_single_viewport/`).
- **Hardcoded paths removed:** Zero `/home/lenovo` literals remain in `main.py`, `movis_gcs/`, `config/`, or `tests/` (replaced with `Path.home()` + optional environment variables).
- **`.gitignore` updated:** Covers `.venv/`, `.tools/`, caches, ROS `build/`/`install/`/`log/`, Gazebo/runtime logs, local `.env`/keys (excluding `.env.example`), and temporary debug files.
- **Secret scan:** Zero credentials, tokens, or real serial port configs found.

---

## 4. Validation & Test Results

| Check | Command | Result |
|---|---|---|
| **Full GCS Regression Suite** | `PYTHONDONTWRITEBYTECODE=1 QT_QPA_PLATFORM=offscreen .venv/bin/python -m pytest tests/ -o cache_dir=/tmp/movis_pytest_cache -q` | **97 passed in 30 s** (0 failed, 0 skipped; includes real ROS 2 Jazzy E2E tests for `physical_manual`, `cac2027_ops`, `cac2027_sim`, and Phase 5 `IDLE → START → autonomous → STOP → zero velocity`) |
| **Static Syntax Check (`py_compile`)** | All `66` Python files (`main.py`, `movis_gcs/**/*.py`, `tests/**/*.py`) | **PASS (`66/66` compiled cleanly)** |
| **Profile Config Validation** | `load_config(p, enforce_offline_milestone1=False)` across all 8 profiles | **PASS (`8/8` loaded)** |
| **Headless Mock Startup Check** | `MainWindow(profile="physical", transport="mock")` show → tick → close | **PASS (`MOCK_STARTUP_OK`)** |
| **Hardcoded Local Path Check** | `grep -rn "/home/lenovo" main.py movis_gcs config tests` | **PASS (`0` matches)** |
| **Residual Cache Check** | `find . ... -name "__pycache__" -o -name ".pytest_cache" -o -name "*.pyc"` | **PASS (`0` files)** |

---

## 5. Git Status Snapshot (Before vs. After Cleanup)

- **Current Branch:** `feat/physical-manual-phase1` (at `4ba81bc`, zero commits/pushes, zero resets, zero branch switches).
- **Before Cleanup:** 19 modified tracked files (`M`), 20 untracked entries (`??`) covering Phase 1, Phase 2–5 CAC 2027 integration, camera preview, and docs.
- **After Cleanup:**
  - All existing Phase 1, Phase 2–5, and camera-preview working-tree changes preserved intact.
  - Additional tracked modifications: `.gitignore`, `README.md`, `config/profile_cac2026*.yaml`, `movis_gcs/controllers/cac_actuator_controller.py`, `movis_gcs/controllers/cac_manual_controller.py` (portability cleanup only).
  - Tracked deletions (`D`): 21 superseded pre-redesign unreferenced PNG screenshots listed in `docs/REPOSITORY_CLEANUP_REPORT.md`.
  - New untracked reports: `docs/REPOSITORY_CLEANUP_REPORT.md`, `docs/REPOSITORY_GITHUB_READINESS_REPORT.md`.

---

## 6. Remaining Manual Checks Before Public / Team GitHub Push

1. **Configure Git remote & review diff:** `git remote -v` currently shows no remote configured in `~/movis_rover_gui`. Add the target GitHub remote (`git remote add origin <URL>`), inspect `git status` / `git diff`, and stage/commit intentionally when ready.
2. **Replace `<YOUR_GITHUB_REPO_URL>` in `README.md` Section E.1** with the final repository clone URL once published.
3. **Optional historical cleanup:** `docs/phase3_manual_control/*.png` and `docs/phase4_autonomy_actuators/*.png` (~4.8 MB of committed CAC 2026 Phase 3/4 screenshots) were deliberately preserved; remove them only if you want a smaller Git history.
4. **Hardware & on-target validation:** Jetson Orin Nano CPU/FPS benchmarking and physical rover bench verification (GPIO 12/5, 3.3 V encoders, hardware E-stop relay, USB ground loop, measured wheel geometry) remain required before operating physical hardware.
