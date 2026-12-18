# MOVIS GCS — Repository Cleanup Report

**Date:** 2026-12-18  
**Repository:** `movis_rover_gui`  
**Branch:** `feat/physical-manual-phase1` (base `4ba81bc`)  
**Policy:** Remove only proven generated caches, runtime logs, duplicate unreferenced captures, and superseded pre-redesign screenshots. Zero commits, pushes, resets, or functional code rewrites.

---

## 1. Repository File Audit Classification

| Category | Scope | Action |
|---|---|---|
| **Essential source & configuration** | `main.py`, `pyproject.toml`, `requirements.txt`, `config/default.yaml`, all 8 `config/profile_*.yaml`, all 35 `movis_gcs/**/*.py` modules | **Preserved** (minor hardcoded `/home/lenovo/...` path portability cleanup only) |
| **Essential tests** | All 18 test suites + `conftest.py` + 3 isolated ROS 2 E2E runners in `tests/` | **Preserved** (companion-repo paths upgraded to `Path.home()` + env var overrides) |
| **Essential documentation & active reports** | Root `README.md`, `docs/final_integration/*` (Phase 2–5 & GitHub audit), `docs/physical_integration/*`, `docs/combined_validation_campaign/*`, `docs/phase5_master_upgrade/IMPLEMENTATION_AND_READINESS_REPORT.md`, `docs/phase4_autonomy_actuators/*.md` | **Preserved** (`README.md` rewritten comprehensively to reflect current implementation) |
| **Referenced verification artifacts** | `docs/final_integration/images/*.png` (11), `docs/phase5_master_upgrade/01..05*.png` + `screenshots_final/04_after_mission_and_expanded_actuators.png` + `ros_graph_verification.txt` + benchmark JSONs, `docs/phase3_manual_control/phase3_live_verification.json`, `docs/phase4_autonomy_actuators/live_gcs_phase4_main_dashboard_monitor.png`, `docs/screenshots_single_viewport/01_mock_arena_map_1280x720.png` | **Preserved** |
| **Historical Phase 3 / Phase 4 CAC 2026 evidence** | `docs/phase3_manual_control/*.png`, `docs/phase4_autonomy_actuators/*.png` & `*.json` | **Deliberately preserved** (committed baseline verification evidence) |
| **Generated caches & runtime logs** | `.pytest_cache/`, `**/__pycache__/*.pyc`, `logs/movis_gcs.log` | **Deleted** & covered by `.gitignore` |
| **Duplicate unreferenced captures** | 5 duplicate files in `docs/phase5_master_upgrade/screenshots_final/` | **Deleted** |
| **Superseded pre-redesign unreferenced screenshots** | `docs/screenshots/`, `docs/screenshots_m2/`, `docs/screenshots_phase2a1/`, `docs/screenshots_redesign/`, and 3 unreferenced PNGs in `docs/screenshots_single_viewport/` | **Deleted** |

---

## 2. Exact Deleted Files & Reasons

### A. Generated Caches & Local Runtime Logs (Ignored by `.gitignore`)
- `.pytest_cache/` (`.gitignore`, `CACHEDIR.TAG`, `README.md`, `v/cache/lastfailed`, `v/cache/nodeids`, `v/cache/stepwise`) — Generated pytest runtime cache; automatically recreated when running tests.
- `__pycache__/`, `movis_gcs/**/__pycache__/`, `tests/__pycache__/` (including stale `pytest-7.4.4.pyc` alongside `pytest-9.2.0.pyc`) — Generated Python bytecode caches; automatically recreated by Python.
- `logs/movis_gcs.log` (`174.7 KB`) — Local session runtime log; automatically created under ignored `logs/`.

### B. Duplicate Unreferenced Files in `docs/phase5_master_upgrade/screenshots_final/` (5 files)
These were unreferenced duplicates of the primary copies already present in `docs/phase5_master_upgrade/` (`IMPLEMENTATION_AND_READINESS_REPORT.md` links only to `screenshots_final/04_after_mission_and_expanded_actuators.png`, which was **preserved**):
1. `docs/phase5_master_upgrade/screenshots_final/01_after_slam_map_with_arena_ref.png`
2. `docs/phase5_master_upgrade/screenshots_final/02_after_slam_map_zoomed_no_ref.png`
3. `docs/phase5_master_upgrade/screenshots_final/03_after_camera_view.png`
4. `docs/phase5_master_upgrade/screenshots_final/05_after_settings_diagnostics.png`
5. `docs/phase5_master_upgrade/screenshots_final/stage2_passive_live_benchmark.json`

### C. Superseded Pre-Redesign Unreferenced Screenshots (21 PNGs, ~2.5 MB)
Verified by full-repository grep to have **zero references** in any code, test, or retained documentation report (superseded by the single-page dashboard and current Phase 4/5 verified screenshots):
- **Milestone 1 pre-redesign multi-tab UI (`docs/screenshots/`, 6 files):**
  - `docs/screenshots/01_operations_dashboard.png`
  - `docs/screenshots/02_sensors_imu_motors.png`
  - `docs/screenshots/03_actuators_physical_2servo.png`
  - `docs/screenshots/04_config_mock_scenarios.png`
  - `docs/screenshots/05_diagnostics_stop_latched.png`
  - `docs/screenshots/06_actuators_sim_5dof.png`
- **Milestone 2 pre-redesign multi-tab UI (`docs/screenshots_m2/`, 5 files):**
  - `docs/screenshots_m2/m2_01_operations_live_map.png`
  - `docs/screenshots_m2/m2_02_operations_live_camera.png`
  - `docs/screenshots_m2/m2_03_sensors_live_imu_motors.png`
  - `docs/screenshots_m2/m2_04_actuators_live_5dof.png`
  - `docs/screenshots_m2/m2_05_diagnostics_live_ros2.png`
- **Intermediate Phase 2A.1 captures (`docs/screenshots_phase2a1/`, 2 files):**
  - `docs/screenshots_phase2a1/01_before_slam_map_1280x720.png`
  - `docs/screenshots_phase2a1/02_after_slam_map_1280x720.png`
- **Superseded early redesign captures (`docs/screenshots_redesign/`, 5 files):**
  - `docs/screenshots_redesign/01_dashboard_1280x720_split.png`
  - `docs/screenshots_redesign/02_dashboard_1280x720_sim_actuators.png`
  - `docs/screenshots_redesign/03_dashboard_1280x720_physical_stop.png`
  - `docs/screenshots_redesign/04_settings_dialog.png`
  - `docs/screenshots_redesign/05_live_ros2_gazebo_1280x720.png`
- **Unreferenced captures in `docs/screenshots_single_viewport/` (3 files; `01_mock_arena_map_1280x720.png` preserved because referenced by Phase 5 report):**
  - `docs/screenshots_single_viewport/02_mock_camera_1280x720.png`
  - `docs/screenshots_single_viewport/03_live_ros2_arena_map_1280x720.png`
  - `docs/screenshots_single_viewport/04_live_ros2_camera_1280x720.png`

---

## 3. Preserved Categories & Deliberately Untouched Files

- **All 97 automated tests (`tests/`):** Every unit, safety, controller, codec, UI layout, and isolated ROS 2 E2E test was preserved intact.
- **All 8 profile configs + `default.yaml` (`config/`):** All simulation, CAC 2026, CAC 2027, physical mock, and physical manual profiles were preserved intact.
- **All safety, physical integration, and Phase 1–5 reports (`docs/`):** Preserved intact across `docs/final_integration/`, `docs/physical_integration/`, `docs/combined_validation_campaign/`, `docs/phase5_master_upgrade/`, and `docs/phase4_autonomy_actuators/`.
- **Deliberately left untouched (uncertain/reference value):**
  - `movis_gcs/comms/hardware_interface.py` (`47` lines): Abstract Milestone 1 reference contract (`Esp32ProtocolSpec`, `HardwareBridgeHealth`, `HardwareBridgeContract`). Currently has zero runtime imports (superseded by `physical_ros_transport.py` / `ros_codecs.py`), but kept untouched as a harmless tracked architectural reference.
  - `docs/phase3_manual_control/*.png` & `docs/phase4_autonomy_actuators/*.png` / `*.json`: Tracked historical CAC 2026 Phase 3 & Phase 4 verification evidence; kept untouched to avoid removing committed phase verification artifacts.
  - `.venv/` & `.tools/`: Local developer virtual environment and standalone `uv` binary; left intact on disk so the local environment remains immediately usable, and strictly excluded from Git via `.gitignore`.

---

## 4. Portability & `.gitignore` Hardening

- **Removed hardcoded `/home/lenovo/...` paths** across all code, configs, and tests (`movis_gcs/controllers/cac_manual_controller.py`, `movis_gcs/controllers/cac_actuator_controller.py`, `movis_gcs/comms/ros_codecs.py`, `movis_gcs/ui/widgets/settings_dialog.py`, `config/profile_cac2026*.yaml`, `tests/test_physical_manual_phase1.py`, `tests/_physical_e2e_runner.py`, `tests/_cac2027_e2e_runner.py`, `tests/_phase5_mission_start_e2e.py`) in favor of `Path.home()` + optional environment variables (`CAC_SAFE_TELEOP_CORE_PATH`, `MOVIS_ROVER_REPO`, `MOVIS_DEV_INT_REPO`, `MOVIS_NAV_SIM_REPO`).
- **Hardened `.gitignore`** to exclude `.venv/`, `venv/`, `.tools/`, `__pycache__/`, `*.py[cod]`, `.pytest_cache/`, `.mypy_cache/`, `.ruff_cache/`, `.coverage`, `htmlcov/`, `*.egg-info/`, `dist/`, ROS `build/`/`install/`/`log/`, `logs/`, `*.log`, `.gz/`, `gz_logs/`, `.env`, `.env.local`, `*.local.yaml`, `*.pem`, `*.key`, temporary debug captures (`tmp_*.png`, `debug_*.png`, `debug_*.json`, `*.tmp`), and OS/editor artifacts while permitting legitimate templates like `.env.example`.
- **Secret scan:** Confirmed zero API keys, tokens, credentials, or real serial configurations in code or configs.
