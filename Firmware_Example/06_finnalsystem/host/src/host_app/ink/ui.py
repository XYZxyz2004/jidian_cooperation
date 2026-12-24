"""Shared Qt styling and compact, keyboard-accessible tools."""

from functools import lru_cache
from pathlib import Path

from PySide6.QtCore import QSize, Qt
from PySide6.QtGui import QIcon, QPainter, QPixmap
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QPushButton, QVBoxLayout

ICONS = Path(__file__).parent / "icons"
BLUE = "#2359dc"
INK = "#202b3e"
MUTED = "#66758a"


@lru_cache(maxsize=96)
def icon(name, color=INK):
    svg = (ICONS / f"{name}.svg").read_bytes().replace(b"currentColor", color.encode())
    pix = QPixmap(64, 64)
    pix.fill(Qt.transparent)
    p = QPainter(pix)
    QSvgRenderer(svg).render(p)
    p.end()
    return QIcon(pix)


def label(text="", style=""):
    w = QLabel(text)
    w.setObjectName(style)
    w.setTextFormat(Qt.PlainText)
    return w


def glyph(name, color=MUTED, size=18):
    w = QLabel()
    w.setPixmap(icon(name, color).pixmap(size * 2, size * 2))
    w.setFixedSize(size, size)
    w.setScaledContents(True)
    return w


def button(text, name, callback, style="", tip="", color=INK):
    w = QPushButton(text)
    w.setObjectName(style)
    w.setIcon(icon(name, color))
    w.setIconSize(QSize(16, 16))
    w.setCursor(Qt.PointingHandCursor)
    w.setToolTip(tip or text)
    w.setAccessibleName(text or tip)
    w.clicked.connect(callback)
    if not text:
        w.setFixedSize(32, 32)
    return w


def band(style="", vertical=False, margins=(0, 0, 0, 0), gap=8):
    frame = QFrame()
    frame.setObjectName(style)
    layout = (QVBoxLayout if vertical else QHBoxLayout)(frame)
    layout.setContentsMargins(*margins)
    layout.setSpacing(gap)
    return frame, layout


def rule():
    w = QFrame()
    w.setFixedHeight(1)
    w.setStyleSheet("background:#dfe5ec; border:0")
    return w


STYLE = """
QMainWindow, QDialog, QWidget#root {background:#fff;}
QWidget {color:#202b3e; font-family:"Microsoft YaHei UI"; font-size:13px;}
QLabel {background:transparent; border:0;}
QFrame#header {background:#192232;}
QLabel#brand {color:#ffffff; font-size:18px; font-weight:700;}
QLabel#device {color:#b8c5d8; font:13px "Consolas";}
QLabel#section {font-size:15px; font-weight:700;}
QLabel#minor {font-size:12px; color:#66758a;}
QLabel#caption {color:#52637b;}
QLabel#number {font: bold 15px "Consolas";color:#18263b;}
QLabel#result {font-size:22px; font-weight:700; color:#204db7;}
QLabel#groupTitle {color:#40516b; font-weight:600; border-top:1px solid #e5eaf0; padding-top:5px;}
QLabel#axis {font-size:11px;color:#697a92;}
QLabel#reading {font:15px "Consolas";color:#162743;}
QLabel#aux {color:#44566c; background:#f3f6fa; padding:8px;border-radius:5px;}
QLabel#legend {background:#fff; color:#354966;padding:8px 16px;}
QFrame#toolbar {background:#fff;border-bottom:1px solid #dbe2ec;}
QFrame#side {background:#fff;border-left:1px solid #dbe2ec;}
QFrame#footer {background:#f6f8fb;border-top:1px solid #dbe2ec;}
QFrame#paper {background:#f4f7fb;}
QPushButton,QComboBox {background:white; border:1px solid #d2dae5; border-radius:5px;
    padding:5px 11px; color:#263852;}
QComboBox {min-height:20px;}
QPushButton:hover,QComboBox:hover {border-color:#8397ba;background:#f4f7fe;}
QPushButton:pressed {background:#dfe9ff;}
QPushButton:focus,QComboBox:focus {border-color:#4b7af0;}
QPushButton:disabled,QComboBox:disabled {color:#8a99ad;background:#f2f5f9;border-color:#e2e7ee;}
QPushButton#tool {padding:4px;}
QPushButton#flat {padding:5px 8px; border:1px solid transparent;background:transparent;}
QPushButton#flat:hover {background:#e8eef8;}
QPushButton#nav {background:transparent; border:none; border-radius:0; border-bottom:3px solid transparent;
    color:#bdc9da; padding:3px 18px 0;font-size:14px;}
QPushButton#nav:checked {color:white;background:#253246;border-bottom-color:#75a7ff;font-weight:600;}
QPushButton#nav:hover {color:white;background:#2d3b50;}
QPushButton#primary:enabled {background:#2359dc;border-color:#2359dc;color:#fff;font-weight:600;}
QPushButton#primary:hover {background:#194bc4;}
QPushButton#primary:pressed {background:#143ea0;}
QPushButton#danger:enabled {background:#c23f36;border-color:#c23f36;color:white;font-weight:600;}
QPushButton#danger:hover {background:#ab3129;}
QPushButton#send:enabled {background:#24334a;color:#fff;border-color:#24334a;font-weight:600;}
QPushButton#send:hover {background:#344d70;}
QComboBox {padding:5px 29px 5px 10px;}
QComboBox::drop-down {border:none;width:27px;}
QComboBox::down-arrow {image:url("ARROW");width:14px;height:14px;}
QComboBox QAbstractItemView,QMenu {background:#fff;color:#263852;selection-background-color:#e6efff;
    selection-color:#164fbf; outline:none; border:1px solid #cdd7e5;padding:4px;}
QCheckBox {spacing:7px;color:#50617a;}
QCheckBox:disabled {color:#8a98ab;}
QCheckBox::indicator {width:14px;height:14px;border:1px solid #b1bfd3;border-radius:3px;background:white;}
QCheckBox::indicator:checked {background:#2359dc;border-color:#2359dc;image:url("CHECK");}
QPlainTextEdit {background:#182333; color:#c7e0f8; border:0; padding:12px;font:14px "Consolas","Microsoft YaHei UI";}
QToolTip {color:#fff;background:#192232;border:none;padding:5px;}
QProgressBar {border:none;background:#e7edf6;}
QProgressBar::chunk {background:#3267e5;}
QScrollArea {border:0;background:white;}
QScrollBar:vertical {width:8px; background:#f5f7fa;}
QScrollBar::handle:vertical {background:#c4d0e0;min-height:25px;border-radius:4px;}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical {height:0;}
""".replace("ARROW", (ICONS / "chevron-down.svg").as_posix()).replace(
    "CHECK", (ICONS / "check.svg").as_posix()
)
