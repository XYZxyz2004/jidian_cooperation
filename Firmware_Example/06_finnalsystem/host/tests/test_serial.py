"""Offline serial stress and GUI lifetime tests. Never opens a hardware port."""

import os
import struct
import threading
import time
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication

from basic_xy_host.main_window import BasicXYMainWindow
from basic_xy_host.protocol import CommandBuilder, MotionPath, pack_frame, unpack_frame
from basic_xy_host.serial_comm import SerialWorker
from .test_stage_extended import feedback

STATUS = bytes.fromhex("AA F0 0A 00 00 20 41 00 00 A0 41 00 00 7A FF")
PATH = MotionPath.arc(100, 100, 50, 0, 0, True, 10)
FRAME = CommandBuilder.submit_task(3, 4, 5, PATH)
READY = pack_frame(0xF1, struct.pack("<ffff6B", 10, 20, 0, 0, 0, 0, 0, 1, 0, 32))


class SerialLifecycleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.port = Mock(is_open=True, in_waiting=0)
        self.port.write.side_effect = len
        self.port.read.side_effect = self.read_empty
        self.open_port = self.enterContext(
            patch("serial.Serial", return_value=self.port)
        )
        self.scan = self.enterContext(
            patch("basic_xy_host.main_window.list_serial_ports", return_value=[])
        )
        self.win = BasicXYMainWindow()
        self.win.show()
        self.app.processEvents()

    @staticmethod
    def read_empty(_):
        time.sleep(0.003)
        return b""

    def tearDown(self):
        self.win.close()
        self.wait_until(lambda: self.win._worker is None and not self.win.isVisible())

    def wait_until(self, condition, timeout=3):
        end = time.monotonic() + timeout
        while not condition():
            self.app.processEvents()
            time.sleep(0.001)
            self.assertLess(time.monotonic(), end)

    def connect(self):
        self.win._connect_serial("FAKE")
        self.wait_until(lambda: self.port.write.called)

    def receive(self, raw):
        self.win._on_frame_received(*unpack_frame(raw), raw)

    def prepare_path(self):
        self.win._on_auto_poll_tick()
        self.receive(feedback(next(iter(self.win.control.queries)), 1))
        self.receive(READY)
        completed = Mock()
        self.win.task_changed.connect(completed)
        return completed

    def test_unsolicited_late_or_duplicate_ack_does_not_change_the_result(self):
        w = self.win
        self.connect()
        completed = self.prepare_path()
        unsolicited = feedback(2, 2, task_id=1, state=1, cmd=17)
        self.receive(unsolicited)
        completed.assert_not_called()
        w._task_timer.setInterval(15)
        task = w.submit_path(PATH, "任务")
        receipt = feedback(task.request_id, 2, task_id=1, state=1, cmd=17)
        self.receive(receipt)  # Queued but not yet written.
        completed.assert_not_called()
        self.wait_until(lambda: completed.called)
        completed.assert_called_once_with(task)
        self.assertIs(task, w.unresolved)
        self.assertEqual(task.state, "待核实")
        self.receive(receipt)
        completed.assert_called_once_with(task)
        self.assertIsNone(w.submit_path(PATH, "禁止重发"))
        w.control.next_poll = 0
        w._on_auto_poll_tick()
        self.receive(feedback(next(reversed(w.control.queries)), 3, task_id=1, state=3))
        self.assertEqual(task.state, "已中断")
        self.assertIsNone(w.unresolved)
        completed.reset_mock()
        w._task_timer.setInterval(1500)
        self.receive(READY)
        second = w.submit_path(PATH, "任务")
        self.wait_until(w._task_timer.isActive)
        self.receive(receipt)
        completed.assert_not_called()
        rejected = feedback(second.request_id, 4, task_id=1, state=3, cmd=17, result=5)
        self.receive(rejected)
        self.receive(rejected)
        completed.assert_called_once_with(second)
        self.assertEqual(second.state, "拒收")
        self.assertIsNone(w.active_task)

    def test_bad_status_does_not_refresh_stale_position_or_reset_watchdog(self):
        w = self.win
        self.assertEqual(w.lbl_x_val.text(), "—")
        self.connect()
        self.assertNotIn("在线", w.lbl_conn_badge.text())
        w._status_timer.setInterval(30)
        self.receive(STATUS)
        self.assertEqual(w.lbl_x_val.text(), "10.00")
        self.assertTrue(w.btn_use_curr.isEnabled())
        w._on_frame_received(0xF0, b"\xff" * 10, b"")
        self.wait_until(lambda: "无响应" in w.lbl_conn_badge.text())
        self.assertEqual(w.lbl_x_val.text(), "—")
        self.assertFalse(w.canvas.has_position)
        self.assertFalse(w.btn_use_curr.isEnabled())
        self.assertTrue(w._poll_timer.isActive())
        self.receive(STATUS)
        self.assertIn("在线", w.lbl_conn_badge.text())
        w.chk_auto_poll.setChecked(False)
        self.wait_until(lambda: "快照" in w.lbl_conn_badge.text())
        self.assertTrue(w.canvas.snapshot)
        self.assertFalse(w.btn_use_curr.isEnabled())
        w.cmd_query_status()
        w.cmd_move_rel()
        self.assertIsNone(w.canvas.target_pt)
        w._disconnect_serial()
        self.wait_until(lambda: w._worker is None)
        self.assertEqual(w.lbl_x_val.text(), "—")
        self.assertIn("未连接", w.lbl_state_badge.text())
        self.assertFalse(w.canvas.has_position)

    def test_real_worker_parses_split_noise_and_confirms_only_after_write(self):
        replies = []
        tx_threads = []

        def write(frame):
            tx_threads.append(threading.get_ident())
            if frame[1] == 17:
                request = struct.unpack_from("<I", frame, 7)[0]
                ack = feedback(request, 2, task_id=1, state=1, cmd=17, platform=1)
                replies.extend([b"\xaa\xf2\x30" + STATUS[:4], STATUS[4:] + ack[:3], ack[3:]])
            return len(frame)

        def read(size):
            return replies.pop(0) if replies else self.read_empty(size)

        self.port.read.side_effect = read
        self.port.write.side_effect = write
        self.connect()
        completed = self.prepare_path()
        task = self.win.submit_path(PATH, "任务")
        self.assertIsNotNone(task)
        self.assertIsNone(self.win.submit_path(PATH, "重复"))
        self.wait_until(lambda: completed.called)
        self.assertEqual(task.state, "执行中")
        self.assertIs(self.win.active_task, task)
        self.assertEqual((task.frame[17], task.frame[26]), (2, 5))
        self.assertIn("点位到起点", task.detail)
        self.assertNotIn(2, [c.args[0][1] for c in self.port.write.call_args_list])
        self.assertEqual(self.win.lbl_x_val.text(), "10.00")
        self.assertEqual(
            sum(c.args[0][1] == 17 for c in self.port.write.call_args_list), 1
        )
        self.assertNotIn(threading.get_ident(), tx_threads)
        self.port.flush.assert_not_called()

    def test_cancel_during_open_then_close_keeps_window_alive_until_worker_exits(self):
        opening, release = threading.Event(), threading.Event()

        def slow_open(**kwargs):
            opening.set()
            release.wait(2)
            return self.port

        self.open_port.side_effect = slow_open
        w = self.win
        w._connect_serial("FAKE")
        self.wait_until(opening.is_set)
        try:
            w._on_toggle_connect()
            w._connect_serial("SECOND")
            self.assertEqual(self.open_port.call_count, 1)
            w.close()
            self.assertTrue(w.isVisible())
        finally:
            release.set()
        self.wait_until(lambda: w._worker is None and not w.isVisible())
        self.port.write.assert_not_called()
        self.port.close.assert_called_once()

    def test_initialization_failure_releases_handle_and_allows_retry(self):
        self.port.reset_input_buffer.side_effect = OSError("reset failed")
        self.win._connect_serial("FAKE")
        self.wait_until(lambda: self.win._worker is None)
        self.port.close.assert_called_once()
        self.assertTrue(self.win.cmb_port.isEnabled())
        self.assertTrue(self.win.btn_refresh.isEnabled())
        self.assertIn("reset failed", self.win.txt_log.toPlainText())
        self.port.reset_input_buffer.side_effect = None
        self.connect()
        self.assertEqual(self.open_port.call_count, 2)

    def test_short_write_disconnects_without_retries_or_false_ack(self):
        self.port.write.side_effect = lambda frame: 1 if frame[1] == 17 else len(frame)
        self.connect()
        completed = self.prepare_path()
        task = self.win.submit_path(PATH, "任务")
        self.wait_until(lambda: self.win._worker is None)
        self.assertIn(f"1/{len(task.frame)}", self.win.txt_log.toPlainText())
        self.assertFalse(self.win._task_timer.isActive())
        completed.assert_called_once_with(task)
        self.assertIs(task, self.win.unresolved)
        self.assertIn("断开", task.detail)
        self.port.close.assert_called_once()
        self.assertEqual(
            sum(c.args[0][1] == 17 for c in self.port.write.call_args_list), 1
        )
        self.port.flush.assert_not_called()

    def test_poll_coalescing_and_emergency_stop_preempts_unsent_motion(self):
        worker = SerialWorker("FAKE")
        worker._online = True
        for _ in range(20):
            self.assertTrue(worker.send_bytes(CommandBuilder.query_status()))
        self.assertTrue(worker.send_bytes(CommandBuilder.home()))
        self.assertTrue(worker.send_bytes(FRAME))
        self.assertTrue(worker.send_bytes(CommandBuilder.move_abs(1, 2, 3)))
        self.assertTrue(worker.send_bytes(CommandBuilder.stop()))
        self.assertEqual([data[1] for data in worker._pending], [6, 7])
        worker.stop_worker()
        self.assertFalse(worker.send_bytes(CommandBuilder.home()))
        self.assertFalse(worker._pending)

    def test_stop_cancels_unwritten_task_but_preserves_queries(self):
        for task in (FRAME, CommandBuilder.move_abs(1, 2, 3), CommandBuilder.move_rel(2, -1, 3)):
            with self.subTest(command=task[1]):
                worker = SerialWorker("FAKE")
                worker._online = True
                discarded = Mock()
                worker.task_discarded.connect(discarded)
                query = CommandBuilder.query_control(1)
                for frame in (query, query, task, CommandBuilder.query_ext_status()):
                    self.assertTrue(worker.send_bytes(frame))
                self.assertTrue(worker.send_bytes(CommandBuilder.stop()))
                discarded.assert_called_once_with()
                self.assertEqual(list(worker._pending),
                                 [CommandBuilder.stop(), query, CommandBuilder.query_ext_status()])

    def test_retired_frames_never_enter_queue_or_displace_emergency_stop(self):
        worker = SerialWorker("FAKE")
        worker._online = True
        worker.send_bytes(CommandBuilder.query_ext_status())
        old = pack_frame(0x08, struct.pack("<ff", 5, -1))
        self.assertFalse(worker.send_bytes(old))
        self.assertEqual(list(worker._pending), [CommandBuilder.query_ext_status()])
        worker.send_bytes(CommandBuilder.stop())
        self.assertFalse(worker.send_bytes(pack_frame(0x08, bytes(8))))
        self.assertEqual(list(worker._pending), [CommandBuilder.stop(), CommandBuilder.query_ext_status()])

    def test_stop_cancels_unwritten_path_and_releases_ack_slot(self):
        reading, release = threading.Event(), threading.Event()

        def blocked_read(_):
            reading.set()
            release.wait(2)
            return b""

        self.port.read.side_effect = blocked_read
        self.win._connect_serial("FAKE")
        try:
            self.wait_until(lambda: reading.is_set() and self.win._poll_timer.isActive())
            completed = self.prepare_path()
            task = self.win.submit_path(PATH, "任务")
            self.assertIsNotNone(self.win.active_task)
            self.win.cmd_stop()
            completed.assert_called_once_with(task)
            self.assertIn("未发送", task.detail)
            self.assertIsNone(self.win.active_task)
            self.assertIsNone(self.win.unresolved)
            self.assertFalse(self.win._task_timer.isActive())
        finally:
            self.port.read.side_effect = self.read_empty
            release.set()
        self.wait_until(lambda: any(
            c.args[0] == CommandBuilder.stop() for c in self.port.write.call_args_list
        ))
        self.assertNotIn(17, [c.args[0][1] for c in self.port.write.call_args_list])

    def test_port_selector_does_not_silently_switch_the_active_device(self):
        w = self.win
        self.scan.return_value = [("A", "A"), ("B", "B")]
        w._refresh_ports()
        w.cmb_port.setCurrentIndex(1)
        self.scan.return_value = [("C", "C"), ("A", "A"), ("B", "B")]
        w._refresh_ports()
        self.assertEqual(w.cmb_port.currentData(), "B")
        self.scan.return_value = [("C", "C")]
        w._refresh_ports()
        self.assertIsNone(w.cmb_port.currentData())
        w.cmb_port.setCurrentIndex(0)
        self.connect()
        self.assertFalse(w.cmb_port.isEnabled())
        self.assertFalse(w.btn_refresh.isEnabled())
