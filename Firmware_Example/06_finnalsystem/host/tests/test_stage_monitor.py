"""Drive the platform monitor with simulated J18 responses, without hardware."""
import os
import struct
import time
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QPoint, QRect, Qt
from PySide6.QtWidgets import QApplication, QScrollArea

from basic_xy_host.protocol import CommandBuilder, pack_frame, unpack_frame
from host_app.ui.fusion_window import FusionWindow
from .test_stage_extended import BASIC, extended, feedback


class StageMonitorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.enterContext(patch("serial.tools.list_ports.comports", return_value=[]))
        self.enterContext(patch("serial.Serial", side_effect=AssertionError("unexpected port open")))
        self.win = FusionWindow()
        self.addCleanup(self.win.close)
        self.win.timer.stop()
        self.win.setAttribute(Qt.WA_DontShowOnScreen)
        self.win.resize(980, 640)
        self.win.show()
        self.app.processEvents()
        self.page = page = self.win.workspace
        self.mon = page.monitor
        self.worker = page._worker = Mock(port="FAKE")
        self.worker.is_connected.return_value = True
        self.worker.send_bytes.return_value = True
        self.addCleanup(setattr, page, "_worker", None)
        page._on_connection_changed(True, "FAKE")
        page._poll_timer.stop()  # Only the explicit samples below should arrive.

    def receive(self, raw, at=None):
        stamp = time.monotonic() if at is None else at
        self.page._on_received_at(stamp, *unpack_frame(raw), raw)

    def assert_no_extended_fields(self):
        m = self.mon
        for field in (m.vx, m.vy, m.home, m.queue, m.fence, *m.limits):
            self.assertIn("—", field.text())
        self.assertLess(m.meter.value(), m.meter.minimum())

    def test_three_columns_and_both_device_controls_share_the_work_area(self):
        w, page = self.win, self.page
        for width, height in ((1080, 660), (1340, 836)):
            w.resize(width, height)
            for index in range(5):
                with self.subTest(size=(width, height), editor=index):
                    page.motion_tabs.setCurrentIndex(index)
                    self.app.processEvents()

                    def rect(widget):
                        self.assertTrue(widget.isVisible())
                        bounds = QRect(widget.mapTo(w, QPoint()), widget.size())
                        self.assertTrue(w.rect().contains(bounds))
                        return bounds

                    ink, center, right = map(rect, (w.ink_column, page, w.feedback_column))
                    self.assertLess(ink.right(), center.left())
                    self.assertLess(center.right(), right.left())
                    for link in (w.port, w.connect, page.cmb_port, page.btn_connect, w.stop_all):
                        self.assertLess(rect(link).bottom(), ink.top())
                    self.assertLess(rect(w.drawing).bottom(), rect(page.canvas).top())
                    self.assertLess(rect(page.canvas).bottom(), rect(page.monitor).top())
                    self.assertTrue(ink.contains(rect(w.path)))
                    self.assertFalse(w.trace.isVisible())
                    visible = [b for b in page.queue_buttons if b.isVisible()]
                    if index < 4:
                        self.assertEqual(visible, [page.queue_buttons[index]])
                        self.assertTrue(center.contains(rect(visible[0])))
                    else:
                        self.assertFalse(visible)
                        self.assertTrue(page.advanced.isVisible())
                        self.assertEqual(page.motion_tabs.tabText(index), "平台设置")

    def test_monitor_remains_visible_when_controls_scroll_at_minimum_size(self):
        m = self.mon
        self.receive(extended(x=123.25, y=165.5, vx=-15, vy=12.5, status=2, flags=9, used=3))
        self.app.processEvents()
        bounds = QRect(m.mapTo(self.win, QPoint()), m.size())
        self.assertTrue(self.win.rect().contains(bounds))
        for scroll in self.page.findChildren(QScrollArea):
            self.assertFalse(scroll.isAncestorOf(m))
            bar = scroll.verticalScrollBar()
            bar.setValue(bar.maximum())
        self.app.processEvents()
        self.assertEqual(QRect(m.mapTo(self.win, QPoint()), m.size()), bounds)
        for field in (m.x, m.y, m.vx, m.vy, m.home, m.queue, m.meter, m.fence,
                      m.state, m.error, m.connection, m.source, m.rate, m.ack, *m.limits):
            self.assertTrue(field.isVisible())
            self.assertTrue(m.rect().contains(QRect(field.mapTo(m, QPoint()), field.size())))

    def test_basic_and_extended_updates_never_mix_unavailable_fields_with_zero(self):
        m = self.mon
        self.assert_no_extended_fields()
        self.receive(BASIC)
        self.assertIn("F0", m.source.text())
        self.assertEqual((m.x.text(), m.y.text()), ("10.00", "20.00"))
        self.assert_no_extended_fields()
        self.receive(extended(x=125.75, y=80.5, vx=-12.25, vy=5.5, status=2, flags=9, used=3))
        self.assertIn("F1", m.source.text())
        self.assertEqual((m.x.text(), m.y.text()), ("125.75", "80.50"))
        self.assertIn("插补", m.state.text())
        self.assertIn("-12.25", m.vx.text())
        self.assertIn("5.50", m.vy.text())
        self.assertEqual(m.home.text(), "已回零")
        self.assertEqual(m.queue.text().replace(" ", ""), "3/32")
        self.assertEqual((m.meter.value(), m.meter.maximum()), (3, 32))
        self.receive(extended())
        self.assertIn("0.00", m.vx.text())
        self.assertIn("0.00", m.vy.text())
        self.assertEqual(m.queue.text().replace(" ", ""), "0/32")
        self.receive(BASIC)
        self.assertIn("F0", m.source.text())
        self.assert_no_extended_fields()
        self.worker.send_bytes.assert_called_once_with(CommandBuilder.query_status())

    def test_limits_fault_and_reserved_flags_are_independent(self):
        m = self.mon
        self.assertEqual(len(m.limits), 4)
        for bit, name in enumerate(("X−", "X+", "Y−", "Y+")):
            with self.subTest(name=name):
                self.receive(extended(status=255, error=bit + 1, limits=1 << bit, flags=0))
                self.assertIn("故障", m.state.text())
                self.assertIn("限位", m.error.text())
                self.assertEqual(m.home.text(), "未回零")
                self.assertIn(name, m.limits[bit].text())
                for i, limit in enumerate(m.limits):
                    self.assertIn("触发" if i == bit else "正常", limit.text())
        self.receive(extended(status=3, vx=5, flags=5))
        self.assertIn("未就绪", m.state.text())
        self.assertEqual(m.vx.text(), "5.00")
        self.assertFalse(hasattr(m, "velocity_mode"))
        self.assertEqual(m.fence.text(), "正常")
        self.receive(extended(status=4, error=5, limits=0b1001, flags=3))
        self.assertIn("拦截", m.fence.text())
        self.assertEqual(["触发" in field.text() for field in m.limits], [True, False, False, True])
        self.receive(extended())
        self.assertIn("正常", m.error.text())
        self.assertIn("正常", m.fence.text())
        self.assertTrue(all("正常" in field.text() for field in m.limits))

    def test_homing_faults_identify_axis_and_reason_in_compact_monitor(self):
        reasons = (
            "正负限位同时触发", "退出超程，负限位未释放", "快寻超程，未找到负限位",
            "退让超程，负限位未释放", "慢寻超程，未找到负限位", "工作零点负限位仍触发",
            "初始退出超时", "快寻超时", "退让超时", "慢寻超时", "工作零点偏移超时",
        )
        self.win.resize(1080, 660)
        for axis, base in (("X", 0x20), ("Y", 0x30)):
            for code, reason in enumerate(reasons, base):
                with self.subTest(code=hex(code)):
                    expected = f"0x{code:02X} {axis}轴{reason}"
                    self.receive(pack_frame(0xF0, struct.pack("<ffBB", 0, 0, 255, code)))
                    self.assertIn(expected, self.mon.error.text())
                    self.assert_no_extended_fields()
                    self.receive(extended(status=255, error=code, flags=0))
                    self.assertIn(expected, self.mon.error.text())
                    self.assertTrue(all("正常" in item.text() for item in self.mon.limits))
                    self.receive(pack_frame(0xF2, bytes((1, code))))
                    self.assertIn(expected, self.mon.ack.text())
                    self.assertIn("回零", self.mon.ack.text())
                    self.assertIn("0x01", self.mon.ack.toolTip())
                    self.app.processEvents()
                    for item in (self.mon.error, self.mon.ack, self.page.feedback):
                        self.assertTrue(item.isVisible())
                        self.assertLessEqual(item.fontMetrics().horizontalAdvance(item.text()),
                                             item.contentsRect().width(), item.text())
        for code in (0x2B, 0x3B):
            self.receive(extended(status=255, error=code, flags=0))
            self.assertIn("未知错误", self.mon.error.text())

    def test_home_refusal_pauses_queue_before_first_fault_report(self):
        page = self.page
        page._on_auto_poll_tick()
        self.receive(feedback(next(iter(page.control.queries)), 1))
        self.receive(extended(flags=0))
        queue = self.win.drawing
        queue.enqueue_move(45, 35, 10)
        page.cmd_home()
        self.worker.send_bytes.assert_called_with(CommandBuilder.home())
        page._on_frame_written(CommandBuilder.home())
        self.receive(pack_frame(0xF2, b"\x01\x30"))
        self.assertTrue(queue.paused)
        self.assertEqual(queue.waiting_count, 1)
        self.assertIn("Y轴正负限位同时触发", self.mon.ack.text())
        self.assertIn("回零拒收 0x30", page.feedback.text())
        self.assertFalse(page.btn_home.isEnabled())
        self.receive(extended(status=255, error=0x30, limits=12, flags=0))
        self.assertIn("Y轴正负限位同时触发", self.mon.error.text())
        self.assertEqual(["触发" in item.text() for item in self.mon.limits],
                         [False, False, True, True])

    def test_accepted_home_can_fault_later_and_recovery_does_not_resume_fifo(self):
        page, queue = self.page, self.win.drawing

        def poll(seq, platform, axes):
            page.control.next_poll = 0
            page._on_auto_poll_tick()
            self.receive(feedback(next(reversed(page.control.queries)), seq,
                                  platform=platform, axes=axes))

        poll(1, 0, (0, 0))
        self.receive(extended(flags=0))
        queue.enqueue_move(45, 35, 10)
        page.btn_home.click()
        page._on_frame_written(CommandBuilder.home())
        self.receive(pack_frame(0xF2, b"\x01\x00"))
        poll(2, 3, (1, 1))
        self.receive(extended(status=1, flags=0, vx=-10, vy=-10))
        self.assertFalse(queue.paused)
        self.receive(extended(status=255, error=0x22, flags=0))
        self.assertIn("已受理", self.mon.ack.text())
        self.assertIn("X轴快寻超程", self.mon.error.text())
        self.assertIn("回零故障 0x22", page.feedback.text())
        self.assertTrue(queue.paused)
        self.assertTrue(page.move_block_reason())
        self.assertFalse(page.btn_home.isEnabled())
        poll(3, 7, (3, 3))
        self.receive(extended(status=255, error=0x22, flags=0))
        self.assertEqual(page.txt_log.toPlainText().count("回零故障 0x22"), 1)
        page.btn_clear.click()
        self.worker.send_bytes.assert_called_with(CommandBuilder.clear_error())
        page._on_frame_written(CommandBuilder.clear_error())
        self.receive(pack_frame(0xF2, b"\x0B\x00"))
        poll(4, 0, (0, 0))
        self.receive(extended(flags=0))
        self.assertEqual(self.mon.error.text(), "正常")
        self.assertFalse(queue.resume_button.isEnabled())
        page.btn_home.click()
        self.worker.send_bytes.assert_called_with(CommandBuilder.home())
        page._on_frame_written(CommandBuilder.home())
        self.receive(pack_frame(0xF2, b"\x01\x00"))
        self.receive(extended(0, 0))
        self.assertTrue(queue.paused)
        self.assertEqual(queue.waiting_count, 1)
        self.assertTrue(queue.resume_button.isEnabled())
        self.assertIsNone(page.active_task)

    def test_queue_flag_and_count_disagreement_is_visible(self):
        for flags, used in ((9, 0), (1, 2)):
            self.receive(extended(flags=flags, used=used))
            self.assertIn("标志不符", self.mon.queue.text())
            self.assertFalse(self.page.stage_status.ready)
        self.receive(extended(status=2, flags=9, used=32))
        self.assertEqual(self.mon.queue.text(), "32 / 32")
        self.assertEqual(self.mon.meter.value(), 32)

    def test_rate_tracks_received_samples_and_clears_on_timeout(self):
        now = time.monotonic()
        for i in range(11):
            stamp = now - (10 - i) / 10
            self.receive(extended(), at=stamp)
            self.receive(pack_frame(0xF2, b"\x02\x00"), at=stamp)
        self.assertEqual(self.mon.rate.text(), "10.0 Hz")
        self.page._status_timer.timeout.emit()
        self.assertIn("无响应", self.mon.connection.text())
        self.assertIn("—", self.mon.rate.text())
        self.assertEqual(self.mon.x.text(), "—")
        self.assert_no_extended_fields()
        self.receive(extended())
        self.assertIn("—", self.mon.rate.text())
        self.assertIn("在线", self.mon.connection.text())

    def test_stale_or_invalid_telemetry_drops_extensions_and_ready_label(self):
        for frame, age in ((extended(vx=float("nan")), 0), (extended(used=33), 0),
                           (extended(vx=90), 2)):
            with self.subTest(frame=frame):
                self.receive(extended())
                self.receive(frame, at=time.monotonic() - age)
                self.assertNotEqual("已回零", self.mon.home.text())
                self.assert_no_extended_fields()
        self.receive(extended())
        self.assertEqual("已回零", self.mon.home.text())
        self.page._ext_timer.timeout.emit()
        self.assertNotEqual("已回零", self.mon.home.text())
        self.assert_no_extended_fields()

    def test_manual_replies_keep_the_whole_page_in_snapshot_mode(self):
        m, page = self.mon, self.page
        self.receive(extended(x=15))
        page.chk_auto_poll.setChecked(False)
        for reply, x in ((None, "15.00"), (extended(x=27.5), "27.50"), (BASIC, "10.00")):
            with self.subTest(reply=reply):
                if reply is not None:
                    self.receive(reply)
                self.assertEqual(m.x.text(), x)
                self.assertIn("快照", m.connection.text())
                self.assertIn("快照", self.win.stage_link.text())
                self.assertNotEqual("已回零", m.home.text())
                self.assertEqual(m.rate.text(), "—")
                self.assert_no_extended_fields()
                self.assertIsNone(page.stage_status)
                self.assertFalse(page.online)
                self.assertTrue(page.canvas.snapshot)
                self.assertFalse(page.btn_use_curr.isEnabled())
        page.chk_auto_poll.setChecked(True)
        self.assertFalse(page.online)
        self.receive(extended())
        self.assertTrue(page.online)
        self.assertTrue(page.btn_use_curr.isEnabled())
        self.assertIn("空闲", m.state.text())

    def test_stop_ack_does_not_imply_ready_and_disconnect_clears_monitor(self):
        m, page = self.mon, self.page
        self.receive(extended(status=2, vx=30, flags=9, used=1))
        page.cmd_stop()
        self.worker.send_bytes.assert_called_with(CommandBuilder.stop())
        self.assert_no_extended_fields()
        self.receive(extended(vx=30))  # Response to a poll sent before STOP was written.
        self.assert_no_extended_fields()
        page._on_frame_written(CommandBuilder.stop())
        self.receive(pack_frame(0xF2, b"\x06\x00"))
        self.assertIn("急停", m.ack.text())
        self.assertIn("已受理", m.ack.text())
        self.assertIsNone(page.stage_status)
        self.assert_no_extended_fields()
        self.receive(extended(flags=0))
        self.assertEqual(m.home.text(), "未回零")
        self.assertIn("急停", m.ack.text())
        page._on_connection_changed(False, "断开")
        self.assertIn("离线", m.connection.text())
        self.assertNotIn("急停", m.ack.text())
        self.assert_no_extended_fields()

    def test_path_receipt_cannot_be_overwritten_by_duplicate(self):
        self.page._on_auto_poll_tick()
        self.receive(feedback(next(iter(self.page.control.queries)), 1))
        self.receive(extended())
        self.page.cmd_arc_interp()
        task = self.page.active_task
        self.page._on_frame_written(task.frame)
        self.receive(feedback(task.request_id, 2, cmd=17, result=9))
        result = self.mon.ack.text()
        self.assertIn("0x11", result)
        self.assertIn("参数", result)
        self.receive(feedback(task.request_id, 3, cmd=17, state=1, task_id=1))
        self.assertEqual(self.mon.ack.text(), result)
        self.assertEqual(task.state, "拒收")

    def test_feedback_shows_positioning_then_interpolation_for_the_same_task(self):
        page, monitor = self.page, self.mon
        page._on_auto_poll_tick()
        self.receive(feedback(next(iter(page.control.queries)), 1))
        self.receive(extended())
        page.cmd_line_interp()
        task = page.active_task
        page._on_frame_written(task.frame)
        self.receive(feedback(task.request_id, 2, cmd=17, state=1, task_id=task.task_id, platform=1))
        self.receive(extended(12, 20, status=3, vx=5, flags=9, used=1))
        self.assertIn("点位", monitor.state.text())
        self.assertIn("点位到起点", page.control_bar.detail.text())
        self.assertIn("1/2", page.control_bar.detail.text())
        self.assertIn("0x11", monitor.ack.text())
        self.assertFalse(page.arc_preview.isEnabled())
        page.control.next_poll = 0
        page._on_auto_poll_tick()
        self.receive(feedback(next(reversed(page.control.queries)), 3, state=1,
                              task_id=task.task_id, platform=4, segment=2))
        self.receive(extended(22, 22, status=2, vx=5, vy=5))
        self.assertIn("插补", monitor.state.text())
        self.assertIn("直线插补", page.control_bar.detail.text())
        self.assertIn("2/2", page.control_bar.detail.text())
        self.assertIs(page.active_task, task)

    def test_legacy_interpolation_start_rejection_is_explained(self):
        for cmd in (4, 5):
            with self.subTest(cmd=cmd):
                self.receive(pack_frame(0xF2, bytes((cmd, 12))))
                self.assertIn("0x0C", self.mon.ack.text())
                self.assertIn("插补起点不符", self.mon.ack.text())
