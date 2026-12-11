"""基础版 XY 工作台 PySide6 上位机启动入口。

运行方式：
    python -m basic_xy_host.main
    或双击根目录 启动基础上位机.bat
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

from basic_xy_host.main_window import BasicXYMainWindow, build_basic_stylesheet


def main() -> int:
    QApplication.setHighDpiScaleFactorRoundingPolicy(
        Qt.HighDpiScaleFactorRoundingPolicy.PassThrough
    )
    app = QApplication(sys.argv)
    app.setApplicationName("XY 平台基础运动控制上位机 (PySide6)")
    app.setStyleSheet(build_basic_stylesheet())

    win = BasicXYMainWindow()
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
