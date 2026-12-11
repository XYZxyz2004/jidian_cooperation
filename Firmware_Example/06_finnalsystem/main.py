"""06_finnalsystem 上位机系统统一启动入口。

运行方式：
    python main.py
"""
from __future__ import annotations

import sys

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

from host_app.config import APP_TITLE
from host_app.ui.main_window import MainWindow
from host_app.ui.theme import build_stylesheet


def main() -> int:
    QApplication.setHighDpiScaleFactorRoundingPolicy(
        Qt.HighDpiScaleFactorRoundingPolicy.PassThrough
    )
    app = QApplication(sys.argv)
    app.setApplicationName(APP_TITLE)
    app.setStyleSheet(build_stylesheet())

    win = MainWindow(auto_start_sim=True)
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
