#!/usr/bin/env python3
"""Entry point for the MOVIS Rover Ground Control Station (Milestone 1: Offline-Only)."""

from __future__ import annotations

import argparse
import os
import sys

from PySide6.QtWidgets import QApplication

from movis_gcs.ui.main_window import MainWindow


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="MOVIS Rover Ground Control Station — Milestone 2 (Offline Mock & ROS 2 Simulation)"
    )
    parser.add_argument(
        "--profile",
        choices=(
            "physical",
            "physical_manual",
            "simulation",
            "cac2026",
            "cac2026_manual",
            "cac2026_ops",
            "cac2027_ops",
            "cac2027_sim",
        ),
        default="physical",
        help="Initial rover configuration profile (default: physical mock-only)",
    )
    parser.add_argument(
        "--transport",
        choices=("mock", "ros2_sim", "ros2_physical"),
        default="mock",
        help="Transport backend: 'mock' (offline), 'ros2_sim' (simulation profiles), or 'ros2_physical' (physical_manual / cac2027_ops)",
    )
    parser.add_argument(
        "--no-video",
        action="store_true",
        default=False,
        help="Enable Competition No-Video mode (disables /camera/image subscription for scored runs)",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)

    # Prefer native Wayland on WSLg if WAYLAND_DISPLAY is available and QT_QPA_PLATFORM not overridden
    if "QT_QPA_PLATFORM" not in os.environ and os.environ.get("WAYLAND_DISPLAY"):
        os.environ["QT_QPA_PLATFORM"] = "wayland"

    app = QApplication(sys.argv)
    app.setApplicationName("MOVIS Rover GCS")
    app.setOrganizationName("MOVIS")

    window = MainWindow(
        profile=args.profile,
        transport=args.transport,
        competition_no_video=bool(args.no_video),
    )
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
