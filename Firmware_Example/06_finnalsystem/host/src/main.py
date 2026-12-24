"""XY 工作台笔迹识别与平台控制。"""
from __future__ import annotations

import os
import sys

from PySide6.QtCore import QLocale, QTimer, Qt
from PySide6.QtGui import QFont
from PySide6.QtWidgets import QApplication


def main() -> int:
    self_test = "--self-test" in sys.argv
    if self_test:
        os.environ["QT_QPA_PLATFORM"] = "offscreen"
    QApplication.setHighDpiScaleFactorRoundingPolicy(
        Qt.HighDpiScaleFactorRoundingPolicy.PassThrough
    )
    app = QApplication(sys.argv)
    from host_app.ui.fusion_window import FusionWindow

    app.setApplicationName("XY 工作台")
    app.setStyle("Fusion")
    app.setFont(QFont("Microsoft YaHei UI", 10))
    QLocale.setDefault(QLocale(QLocale.Chinese, QLocale.China))
    win = FusionWindow()
    size = app.primaryScreen().availableGeometry().size()
    win.resize(min(win.width(), size.width() - 28), min(win.height(), size.height() - 50))
    win.show()
    if self_test:
        # Exercise the bundled SVGs, NumPy and the three workspace columns without opening a port.
        from basic_xy_host.protocol import pack_frame, unpack_frame
        from host_app.ink.shape_review import ShapeReview
        from host_app.ink.shape_packet import ShapePacket
        from host_app.ink.xy_data import demo

        win.timer.stop()
        win.reset_source("demo", "模拟输入")
        rows = demo(circle=True)
        win.feed(rows[:500])
        win.update_ui()
        win.shape_mark.click()
        win.feed(rows[500:900])
        win.update_ui()
        drawn = win.path.data.copy()
        recording = win.shapes.drawing and not win.shapes.completed
        win.shape_mark.click()
        win.finish_source("模拟输入结束")
        win.workspace._on_preview_arc()
        # A home receipt is followed by a position sample. Unsolicited move ACKs are ignored.
        for raw in (
            pack_frame(0xF2, bytes([0x01, 0])),
            bytes.fromhex("AA F1 16 00 00 20 41 00 00 A0 41 00 00 00 00 00 00 00 00 00 00 00 01 00 20 46 FF"),
        ):
            win.workspace._on_frame_received(*unpack_frame(raw), raw)
        # Extend both sides to a missing corner, preserving the measured rows.
        review = ShapeReview([(0, 26, 0), (1, 100, 0), (2, 100, 100), (3, 0, 100), (4, 0, 25)], win)
        predicted = review.selection()
        outline = ShapePacket.from_result(predicted.result).path
        review.start_extension.setValue(60)
        review.extension.setValue(80)
        adjusted = review.selection()
        review.start_extension.setValue(100)
        review.extension.setValue(100)
        review.sliders[1].setValue(2000)
        partial = review.selection()
        review.reset_range()
        # The simulated stroke starts below the circle center. The preview, positioning
        # record and completed full turn must agree on this same point.
        circle_path = win.drawing.preview_packet.path if win.drawing.preview_packet else None
        monitor = win.workspace.monitor
        valid = (
            predicted.result.kind == "rectangle" and predicted.predicted_points
            and outline.segments == ((2, 50, 50), (4, 150, 50), (4, 150, 150),
                                     (4, 50, 150), (4, 50, 50))
            and review.preview.outline == predicted.outline
            and win.round_path.outline is not None
            and win.shape_preview.outline is win.round_path.outline
            and len(adjusted.predicted_start_points) == 60 and len(adjusted.predicted_points) == 80
            and predicted.predicted_start_points and len(predicted.points) == 5 and not partial.has_prediction
            and review.predict.isChecked() and review.selection() == predicted
            and recording and win.shapes.completed and win.shapes.result.kind == "circle"
            and win.path is win.round_path and win.path.data is win.shapes.completed.plot_rows
            and len(drawn) == 401 and (win.path.data == drawn).all()
            and (win.shape_preview.data == drawn[:, 1:]).all()
            and win.workspace.motion_tabs.tabText(4) == "平台设置"
            and win.workspace.advanced.selector.count() == 2
            and not win.drawing.queue
            and circle_path is not None and [seg[0] for seg in circle_path.segments] == [2, 5]
            and circle_path.segments[0][1:] == circle_path.endpoint
            and -95 < circle_path.segments[1][4] == circle_path.segments[1][5] < -85
            and win.round_path.outline.platform_points_mm == (tuple(round(v, 2) for v in circle_path.endpoint),)
            and win.ink_column.isVisible() and win.workspace.isVisible()
            and win.feedback_column.isVisible() and win.drawing.isVisible()
            and win.workspace.queue_buttons[2].text() == "加入队列"
            and not win.drawing.busy and not win.workspace.busy
            and len(win.workspace.canvas.preview_pts) > 2
            and monitor.isVisible() and monitor.x.text() == "10.00" and monitor.y.text() == "20.00"
            and monitor.home.text() == "已回零" and "已受理" in monitor.ack.text()
        )
        QTimer.singleShot(0, win.close)
        return app.exec() or int(not valid)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
