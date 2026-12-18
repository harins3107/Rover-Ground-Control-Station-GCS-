"""Minimal, high-contrast aerospace/robotics visual design system optimized for Jetson 1280x720."""

from __future__ import annotations

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QIcon, QPainter, QPen, QPixmap

# Restrained matte dark palette — purposeful semantic color only
PALETTE = {
    "bg_canvas": "#0B0F14",
    "bg_surface": "#111720",
    "bg_elevated": "#171F2A",
    "bg_control": "#1C2634",
    "bg_control_hover": "#243143",
    "bg_control_pressed": "#2B3A50",
    "border": "#263345",
    "border_subtle": "#1A2331",
    "text_primary": "#E7EDF5",
    "text_secondary": "#8E9DB0",
    "text_muted": "#5E6D80",
    "accent": "#38A3C7",
    "accent_dim": "#1B4657",
    "ok": "#2FA87A",
    "ok_dim": "#16382D",
    "warn": "#D4962A",
    "warn_dim": "#3A2B13",
    "fault": "#D64545",
    "fault_hover": "#E25252",
    "fault_pressed": "#B73636",
    "fault_dim": "#3B1A1E",
}

FONT_SANS = '"Inter", "DejaVu Sans", "Liberation Sans", sans-serif'
FONT_MONO = '"JetBrains Mono", "DejaVu Sans Mono", "Liberation Mono", monospace'


def build_stylesheet() -> str:
    p = PALETTE
    return f"""
    QMainWindow, QDialog, QWidget {{
        background-color: {p['bg_canvas']};
        color: {p['text_primary']};
        font-family: {FONT_SANS};
        font-size: 11px;
    }}

    QFrame#TopStatusBar {{
        background-color: {p['bg_surface']};
        border-bottom: 1px solid {p['border']};
    }}

    QFrame#SurfacePanel {{
        background-color: {p['bg_surface']};
        border: 1px solid {p['border_subtle']};
        border-radius: 3px;
    }}

    QFrame#SubPanel {{
        background-color: {p['bg_elevated']};
        border: 1px solid {p['border_subtle']};
        border-radius: 3px;
    }}

    QFrame#HairlineV {{
        background-color: {p['border']};
        max-width: 1px;
        min-width: 1px;
    }}

    QFrame#HairlineH {{
        background-color: {p['border_subtle']};
        max-height: 1px;
        min-height: 1px;
    }}

    QLabel#BrandTitle {{
        font-size: 12px;
        font-weight: 700;
        letter-spacing: 2px;
        color: {p['text_primary']};
        background: transparent;
    }}

    QLabel#SectionTitle {{
        font-size: 10px;
        font-weight: 700;
        letter-spacing: 1.2px;
        color: {p['text_secondary']};
        background: transparent;
    }}

    QLabel#SectionMeta {{
        font-size: 9px;
        font-weight: 600;
        letter-spacing: 0.7px;
        color: {p['text_muted']};
        background: transparent;
    }}

    QLabel#MutedLabel {{
        color: {p['text_secondary']};
        font-size: 11px;
        background: transparent;
    }}

    QLabel#MonoValue {{
        font-family: {FONT_MONO};
        font-size: 11px;
        font-weight: 600;
        color: {p['text_primary']};
        background: transparent;
    }}

    QLabel#MonoMuted {{
        font-family: {FONT_MONO};
        font-size: 10px;
        color: {p['text_muted']};
        background: transparent;
    }}

    QPushButton {{
        background-color: {p['bg_control']};
        color: {p['text_primary']};
        border: 1px solid {p['border']};
        border-radius: 3px;
        padding: 4px 9px;
        font-weight: 600;
        font-size: 10px;
    }}
    QPushButton:hover {{
        background-color: {p['bg_control_hover']};
        border-color: #34465E;
    }}
    QPushButton:pressed {{
        background-color: {p['bg_control_pressed']};
    }}
    QPushButton:disabled {{
        background-color: {p['bg_elevated']};
        color: {p['text_muted']};
        border-color: {p['border_subtle']};
    }}

    QPushButton#ModeButton {{
        background-color: {p['bg_elevated']};
        border: 1px solid {p['border']};
        color: {p['text_secondary']};
        padding: 4px 8px;
        font-size: 10px;
        letter-spacing: 0.5px;
    }}
    QPushButton#ModeButton:hover {{
        color: {p['text_primary']};
        border-color: #34465E;
    }}
    QPushButton#ModeButton[active="true"] {{
        background-color: {p['accent_dim']};
        border-color: {p['accent']};
        color: {p['text_primary']};
    }}

    QPushButton#CollapseToggle {{
        background-color: transparent;
        border: none;
        color: {p['text_secondary']};
        text-align: left;
        padding: 2px 4px;
        font-size: 10px;
        font-weight: 700;
        letter-spacing: 1.1px;
    }}
    QPushButton#CollapseToggle:hover {{
        color: {p['text_primary']};
    }}

    QPushButton#DrivePadButton {{
        background-color: {p['bg_control']};
        border: 1px solid {p['border']};
        border-radius: 3px;
        min-height: 30px;
        padding: 2px 6px;
        font-size: 10px;
        font-weight: 600;
        letter-spacing: 0.5px;
    }}
    QPushButton#DrivePadButton:hover {{
        background-color: {p['bg_control_hover']};
        border-color: {p['accent']};
    }}
    QPushButton#DrivePadButton[held="true"], QPushButton#DrivePadButton:pressed {{
        background-color: {p['accent_dim']};
        border-color: {p['accent']};
        color: #FFFFFF;
    }}

    QPushButton#SoftwareStopButton {{
        background-color: {p['fault']};
        color: #FFFFFF;
        border: 1px solid #EE6B6B;
        border-radius: 3px;
        padding: 4px 12px;
        font-size: 11px;
        font-weight: 700;
        letter-spacing: 1.0px;
    }}
    QPushButton#SoftwareStopButton:hover {{
        background-color: {p['fault_hover']};
    }}
    QPushButton#SoftwareStopButton:pressed {{
        background-color: {p['fault_pressed']};
    }}
    QPushButton#SoftwareStopButton:disabled {{
        background-color: {p['fault_dim']};
        color: {p['text_muted']};
        border-color: {p['border_subtle']};
    }}

    QPushButton#RearmButton {{
        background-color: {p['bg_control']};
        color: {p['text_primary']};
        border: 1px solid {p['ok']};
        border-radius: 3px;
        padding: 4px 10px;
        font-size: 10px;
        font-weight: 700;
        letter-spacing: 0.7px;
    }}
    QPushButton#RearmButton:hover {{
        background-color: {p['ok_dim']};
    }}
    QPushButton#RearmButton:disabled {{
        border-color: {p['border_subtle']};
        color: {p['text_muted']};
        background-color: {p['bg_elevated']};
    }}

    QComboBox {{
        background-color: {p['bg_control']};
        color: {p['text_primary']};
        border: 1px solid {p['border']};
        border-radius: 3px;
        padding: 3px 8px;
        font-size: 10px;
        font-weight: 600;
    }}
    QComboBox::drop-down {{
        border: none;
        width: 16px;
    }}
    QComboBox QAbstractItemView {{
        background-color: {p['bg_elevated']};
        color: {p['text_primary']};
        border: 1px solid {p['border']};
        selection-background-color: {p['accent_dim']};
    }}

    QSlider::groove:horizontal {{
        height: 4px;
        background: {p['border']};
        border-radius: 2px;
    }}
    QSlider::sub-page:horizontal {{
        background: {p['accent']};
        border-radius: 2px;
    }}
    QSlider::handle:horizontal {{
        background: {p['text_primary']};
        border: 1px solid {p['accent']};
        width: 10px;
        height: 10px;
        margin: -3px 0;
        border-radius: 5px;
    }}
    QSlider::handle:horizontal:disabled {{
        background: {p['text_muted']};
        border-color: {p['border']};
    }}

    QPlainTextEdit {{
        background-color: {p['bg_canvas']};
        color: {p['text_primary']};
        border: 1px solid {p['border_subtle']};
        border-radius: 3px;
        font-family: {FONT_MONO};
        font-size: 10px;
        padding: 5px;
    }}

    QCheckBox {{
        color: {p['text_primary']};
        spacing: 6px;
        padding: 2px 2px;
        background: transparent;
    }}
    QCheckBox::indicator {{
        width: 13px;
        height: 13px;
        border: 1px solid {p['border']};
        border-radius: 2px;
        background-color: {p['bg_canvas']};
    }}
    QCheckBox::indicator:hover {{
        border-color: {p['accent']};
    }}
    QCheckBox::indicator:checked {{
        background-color: {p['accent']};
        border-color: {p['accent']};
    }}

    QScrollBar:vertical {{
        background: {p['bg_canvas']};
        width: 7px;
        margin: 0px;
    }}
    QScrollBar::handle:vertical {{
        background: {p['border']};
        border-radius: 3px;
        min-height: 20px;
    }}
    QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
        height: 0px;
    }}
    """


def make_icon(kind: str, color: str = "#8E9DB0", size: int = 14) -> QIcon:
    """Create crisp geometric vector icons via QPainter (zero emoji icons)."""
    pm = QPixmap(size, size)
    pm.fill(Qt.GlobalColor.transparent)
    painter = QPainter(pm)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    pen = QPen(
        QColor(color),
        1.5,
        Qt.PenStyle.SolidLine,
        Qt.PenCapStyle.RoundCap,
        Qt.PenJoinStyle.RoundJoin,
    )
    painter.setPen(pen)

    m = size * 0.2
    c = size * 0.5
    s = size - 2 * m

    if kind == "up":
        painter.drawLine(QPointF(c, size - m), QPointF(c, m))
        painter.drawLine(QPointF(c - s * 0.32, m + s * 0.34), QPointF(c, m))
        painter.drawLine(QPointF(c + s * 0.32, m + s * 0.34), QPointF(c, m))
    elif kind == "down":
        painter.drawLine(QPointF(c, m), QPointF(c, size - m))
        painter.drawLine(QPointF(c - s * 0.32, size - m - s * 0.34), QPointF(c, size - m))
        painter.drawLine(QPointF(c + s * 0.32, size - m - s * 0.34), QPointF(c, size - m))
    elif kind == "left":
        painter.drawLine(QPointF(size - m, c), QPointF(m, c))
        painter.drawLine(QPointF(m + s * 0.34, c - s * 0.32), QPointF(m, c))
        painter.drawLine(QPointF(m + s * 0.34, c + s * 0.32), QPointF(m, c))
    elif kind == "right":
        painter.drawLine(QPointF(m, c), QPointF(size - m, c))
        painter.drawLine(QPointF(size - m - s * 0.34, c - s * 0.32), QPointF(size - m, c))
        painter.drawLine(QPointF(size - m - s * 0.34, c + s * 0.32), QPointF(size - m, c))
    elif kind == "stop":
        painter.drawRect(QRectF(m + 1, m + 1, s - 2, s - 2))
    elif kind == "settings":
        for y in (m + s * 0.2, c, size - m - s * 0.2):
            painter.drawLine(QPointF(m, y), QPointF(size - m, y))
        painter.drawEllipse(QPointF(m + s * 0.3, m + s * 0.2), 1.6, 1.6)
        painter.drawEllipse(QPointF(m + s * 0.7, c), 1.6, 1.6)
        painter.drawEllipse(QPointF(m + s * 0.45, size - m - s * 0.2), 1.6, 1.6)

    painter.end()
    return QIcon(pm)
