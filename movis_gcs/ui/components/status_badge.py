"""Reusable minimal status pills, section headers, and aligned telemetry rows with change caching."""

from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout, QWidget

from movis_gcs.ui.design_system import PALETTE

TONE_STYLES = {
    "ok": (PALETTE["ok"], PALETTE["ok_dim"], PALETTE["ok"]),
    "accent": (PALETTE["accent"], PALETTE["accent_dim"], PALETTE["accent"]),
    "warn": (PALETTE["warn"], PALETTE["warn_dim"], PALETTE["warn"]),
    "fault": (PALETTE["fault"], PALETTE["fault_dim"], "#F07070"),
    "muted": (PALETTE["text_muted"], PALETTE["bg_elevated"], PALETTE["text_secondary"]),
}

VALUE_TONE_COLORS = {
    "primary": PALETTE["text_primary"],
    "accent": PALETTE["accent"],
    "ok": PALETTE["ok"],
    "warn": PALETTE["warn"],
    "fault": PALETTE["fault"],
    "muted": PALETTE["text_muted"],
}


class StatusBadge(QFrame):
    """Compact semantic badge with a subtle status dot and uppercase text (cached repaints)."""

    def __init__(self, text: str = "N/A", tone: str = "muted", parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("StatusBadge")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(6, 2, 7, 2)
        layout.setSpacing(5)

        self._dot = QFrame()
        self._dot.setFixedSize(6, 6)
        self._label = QLabel(text)
        layout.addWidget(self._dot)
        layout.addWidget(self._label)

        self._last_text: str | None = None
        self._last_tone: str | None = None
        self.set_state(text, tone)

    def text(self) -> str:
        return self._label.text()

    def set_state(self, text: str, tone: str) -> None:
        if text != self._last_text:
            self._label.setText(text)
            self._last_text = text
        if tone != self._last_tone:
            dot_color, bg_color, fg_color = TONE_STYLES.get(tone, TONE_STYLES["muted"])
            self._dot.setStyleSheet(f"background-color: {dot_color}; border-radius: 3px;")
            self._label.setStyleSheet(
                f"color: {fg_color}; font-size: 10px; font-weight: 700; letter-spacing: 0.6px; background: transparent;"
            )
            self.setStyleSheet(
                f"QFrame#StatusBadge {{ background-color: {bg_color}; border: 1px solid {dot_color}; border-radius: 3px; }}"
            )
            self._last_tone = tone


class SectionHeader(QWidget):
    """Minimal uppercase section title with optional right-aligned metadata and hairline rule."""

    def __init__(self, title: str, meta: str = "", parent: QWidget | None = None) -> None:
        super().__init__(parent)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 3)
        outer.setSpacing(3)

        row = QHBoxLayout()
        row.setContentsMargins(0, 0, 0, 0)
        self._title = QLabel(title.upper())
        self._title.setObjectName("SectionTitle")
        self._meta = QLabel(meta)
        self._meta.setObjectName("SectionMeta")
        row.addWidget(self._title)
        row.addStretch()
        row.addWidget(self._meta)

        rule = QFrame()
        rule.setObjectName("HairlineH")

        outer.addLayout(row)
        outer.addWidget(rule)
        self._last_meta: str = meta

    def set_meta(self, meta: str) -> None:
        if meta != self._last_meta:
            self._meta.setText(meta)
            self._last_meta = meta


class TelemetryRow(QWidget):
    """Aligned key-value telemetry row with tabular monospace readout and change caching."""

    def __init__(
        self,
        label: str,
        initial: str = "N/A",
        compact: bool = False,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        layout = QHBoxLayout(self)
        v_pad = 1 if compact else 2
        layout.setContentsMargins(0, v_pad, 0, v_pad)
        layout.setSpacing(6)

        self._compact = compact
        self._label = QLabel(label)
        self._label.setObjectName("MutedLabel")
        self._value = QLabel(initial)
        self._value.setObjectName("MonoValue")
        self._value.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)

        layout.addWidget(self._label)
        layout.addStretch()
        layout.addWidget(self._value)

        self._last_text: str | None = None
        self._last_tone: str | None = None
        self.set_value(initial, "primary")

    def set_value(self, text: str, tone: str = "primary") -> None:
        if text != self._last_text:
            self._value.setText(text)
            self._last_text = text
        if tone != self._last_tone:
            color = VALUE_TONE_COLORS.get(tone, PALETTE["text_primary"])
            fsize = 11 if self._compact else 12
            self._value.setStyleSheet(
                f"font-family: 'JetBrains Mono', 'DejaVu Sans Mono', monospace; "
                f"font-size: {fsize}px; font-weight: 600; color: {color}; background: transparent;"
            )
            self._last_tone = tone
