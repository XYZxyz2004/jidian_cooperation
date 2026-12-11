"""深色工业数控风格 QSS 样式表。"""
from __future__ import annotations

from ..config import FONT_UI, ThemeColors as TC


def build_stylesheet() -> str:
    return f"""
    QMainWindow, QWidget {{
        background-color: {TC.BG_DARK};
        color: {TC.TEXT};
        font-family: "{FONT_UI}", "Segoe UI", sans-serif;
        font-size: 12px;
    }}
    QGroupBox {{
        background-color: {TC.PANEL};
        border: 1px solid {TC.BORDER};
        border-radius: 7px;
        margin-top: 9px;
        padding: 10px 8px 8px 8px;
        font-weight: 600;
    }}
    QGroupBox::title {{
        subcontrol-origin: margin;
        left: 10px;
        padding: 0 5px;
        color: #b8c7dc;
    }}
    QPushButton {{
        background-color: {TC.PANEL_ALT};
        color: {TC.TEXT};
        border: 1px solid {TC.BORDER};
        border-radius: 5px;
        padding: 5px 10px;
        font-weight: 500;
    }}
    QPushButton:hover {{
        border-color: {TC.PRIMARY};
        background-color: #233044;
    }}
    QPushButton:pressed {{
        background-color: #182232;
    }}
    QPushButton:disabled {{
        color: #556274;
        background-color: #121720;
        border-color: #1e2634;
    }}
    QPushButton#PrimaryBtn {{
        background-color: {TC.PRIMARY};
        border-color: #4dabf7;
        color: #ffffff;
        font-weight: 600;
    }}
    QPushButton#PrimaryBtn:hover {{
        background-color: #1c7ed6;
    }}
    QPushButton#SuccessBtn {{
        background-color: {TC.SUCCESS};
        border-color: #38d9a9;
        color: #ffffff;
        font-weight: 600;
    }}
    QPushButton#SuccessBtn:hover {{
        background-color: #0ca678;
    }}
    QPushButton#DangerBtn {{
        background-color: {TC.DANGER};
        border-color: #ff6b6b;
        color: #ffffff;
        font-weight: 700;
    }}
    QPushButton#DangerBtn:hover {{
        background-color: #c92a2a;
    }}
    QPushButton#ModeTabBtn {{
        background-color: {TC.PANEL};
        border: 1px solid {TC.BORDER};
        border-radius: 6px;
        padding: 6px 12px;
        font-weight: 600;
        color: {TC.TEXT_MUTED};
    }}
    QPushButton#ModeTabBtn:checked {{
        background-color: {TC.PRIMARY};
        border-color: #74c0fc;
        color: #ffffff;
    }}
    QComboBox, QDoubleSpinBox, QSpinBox, QLineEdit, QPlainTextEdit, QListWidget {{
        background-color: #0f151e;
        color: {TC.TEXT};
        border: 1px solid {TC.BORDER};
        border-radius: 4px;
        padding: 3px 6px;
    }}
    QListWidget::item:selected {{
        background-color: {TC.PRIMARY};
        color: #ffffff;
    }}
    QTabWidget::pane {{
        border: 1px solid {TC.BORDER};
        border-radius: 5px;
        background-color: {TC.PANEL};
    }}
    QTabBar::tab {{
        background-color: #101620;
        color: {TC.TEXT_MUTED};
        border: 1px solid {TC.BORDER};
        padding: 5px 10px;
        border-top-left-radius: 4px;
        border-top-right-radius: 4px;
    }}
    QTabBar::tab:selected {{
        background-color: {TC.PANEL_ALT};
        color: #ffffff;
        border-bottom-color: {TC.PRIMARY};
    }}
    QProgressBar {{
        border: 1px solid {TC.BORDER};
        border-radius: 4px;
        text-align: center;
        background-color: #0f151e;
        height: 16px;
    }}
    QProgressBar::chunk {{
        background-color: {TC.SUCCESS};
        border-radius: 3px;
    }}
    QScrollArea {{
        border: none;
        background-color: transparent;
    }}
    QScrollBar:vertical {{
        background: #0d121a;
        width: 8px;
        margin: 0px;
        border-radius: 4px;
    }}
    QScrollBar::handle:vertical {{
        background: #2b3a4f;
        min-height: 24px;
        border-radius: 4px;
    }}
    QScrollBar::handle:vertical:hover {{
        background: #3d5270;
    }}
    QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
        height: 0px;
    }}
    QScrollBar:horizontal {{
        background: #0d121a;
        height: 8px;
        margin: 0px;
        border-radius: 4px;
    }}
    QScrollBar::handle:horizontal {{
        background: #2b3a4f;
        min-width: 24px;
        border-radius: 4px;
    }}
    QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal {{
        width: 0px;
    }}
    QCheckBox {{
        spacing: 6px;
        padding: 2px 0px;
    }}
    QCheckBox::indicator {{
        width: 14px;
        height: 14px;
        border: 1px solid #3c4f6b;
        border-radius: 3px;
        background-color: #0f151e;
    }}
    QCheckBox::indicator:checked {{
        background-color: {TC.PRIMARY};
        border-color: #74c0fc;
    }}
    QSlider::groove:horizontal {{
        height: 5px;
        background: #232e3f;
        border-radius: 2px;
    }}
    QSlider::handle:horizontal {{
        background: {TC.PRIMARY};
        border: 1px solid #74c0fc;
        width: 13px;
        margin: -4px 0;
        border-radius: 6px;
    }}
    QLabel#MutedHint {{
        color: {TC.TEXT_MUTED};
        font-size: 11px;
    }}
    """
