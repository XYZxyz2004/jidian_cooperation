"""Offline tests for one platform FIFO and its interaction with the J18 scheduler."""

import os
import struct
import time
import unittest
from dataclasses import replace
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QObject, Signal
from PySide6.QtWidgets import QApplication, QMessageBox

from basic_xy_host.control import MotionTask, move_endpoint
from basic_xy_host.protocol import (
    CommandBuilder, ExtendedPlatformStatus, MotionPath, pack_frame, unpack_frame,
)
from host_app.ink.drawing_panel import DrawingPanel
from host_app.ink.shape_packet import ShapePacket
from host_app.ink.shapes import Recognition, recognize
from host_app.ui.fusion_window import PlatformPage


CIRCLE = Recognition("circle", "", size_a_mm=50, clockwise=True)
LINE = MotionPath.line(10, 10, 100, 30, 5)


class Stage(QObject):
    """A memory-only scheduler which also exercises nested Qt notifications."""

    task_changed = Signal(object)
    stage_status_changed = Signal()
    control_changed = Signal()
    disarm_requested = Signal()
    stop_requested = Signal()
    link_changed = Signal()
    online = True
    port = "COM3"
    blocker = ""
    active_task = None
    unresolved = None
    queue_pending = False
    stage_status = ExtendedPlatformStatus(0, 0, 0, 0, 0, 0, 0, 1, 0, 32)

    def __init__(self):
        super().__init__()
        self.sent = []
        self.sources = []

    def set_queue_pending(self, pending):
        self.queue_pending = pending

    def path_block_reason(self):
        if not self.online:
            return "平台离线"
        if self.active_task or self.unresolved:
            return "等待当前任务"
        return self.blocker

    def move_block_reason(self, relative=False):
        return self.path_block_reason()

    def _submit(self, task, source):
        if self.path_block_reason():
            raise AssertionError("Submission bypassed the platform scheduler")
        self.active_task = task
        self.sent.append(task)
        self.sources.append(source)
        self.control_changed.emit()
        return task

    def submit_path(self, path, source):
        task_id = 31 + len(self.sent)
        frame = CommandBuilder.submit_task(100, 99, task_id, path)
        return self._submit(MotionTask(100, 99, task_id, path, frame), source)

    def submit_move(self, x, y, speed, *, relative, desc):
        try:
            endpoint = move_endpoint(self.stage_status, x, y, speed, relative=relative)
        except ValueError:
            return None
        frame = (CommandBuilder.move_rel if relative else CommandBuilder.move_abs)(x, y, speed)
        return self._submit(MotionTask(100, None, None, None, frame, move_target=endpoint), desc)

    def transition(self, state, detail=""):
        task = self.active_task or self.unresolved
        task.state, task.detail = state, detail
        if state == "待核实":
            self.active_task = None
            self.unresolved = task
        elif state != "执行中":
            self.active_task = self.unresolved = None
            if state == "已完成":
                x, y = task.endpoint
                self.stage_status = replace(self.stage_status, x=x, y=y)
        self.task_changed.emit(task)
        self.control_changed.emit()


class DrawingQueueTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.stage = Stage()
        self.panel = DrawingPanel(self.stage)
        self.addCleanup(self.panel.deleteLater)
        self.panel.set_source("serial", "COM2")

    def resume(self, answer=QMessageBox.Yes):
        with patch.object(QMessageBox, "question", return_value=answer) as prompt:
            self.panel.resume_button.click()
        prompt.assert_called_once()

    def test_mixed_fifo_accepts_busy_input_and_resolves_relative_target_at_dispatch(self):
        first = self.panel.enqueue_move(80, 50, 12)
        second = self.panel.enqueue(CIRCLE, round_id=1, source="分段复核")
        third = self.panel.enqueue_path(LINE, "手动直线")
        last = self.panel.enqueue_move(-50, 70, 7, relative=True)
        self.assertIs(self.panel.pending, first)
        self.assertEqual(self.stage.sent, [first.task])
        self.assertEqual(self.panel.waiting_count, 3)
        self.assertTrue(self.panel.interlocked)
        self.assertIsNone(last.task)
        for job in (first, second, third, last):
            self.assertIs(self.panel.pending, job)
            self.stage.stage_status_changed.emit()
            self.stage.transition("执行中", "第 1/2 段" if job.path else "点位运动")
            self.assertIsNotNone(job.accepted)
            self.stage.transition("已完成")
            self.assertIsNotNone(job.ended)
        self.assertEqual([t.frame[1] for t in self.stage.sent], [2, 17, 17, 3])
        self.assertIsNone(first.task_id)
        self.assertEqual(last.task.endpoint, (50, 100))
        self.assertEqual(last.task_frame, CommandBuilder.move_rel(-50, 70, 7))
        self.assertEqual(self.stage.sources,
                         ["手动点位 #001", "分段复核 #002", "手动直线 #003", "手动点位 #004"])
        self.assertFalse(self.panel.busy or self.panel.interlocked or self.stage.queue_pending)
        self.assertEqual(self.panel.waiting_count, 0)

    def test_first_connection_and_homing_release_saved_queue_without_confirmation(self):
        self.stage.online = False
        panel = DrawingPanel(self.stage)
        self.addCleanup(panel.deleteLater)
        changes = []
        panel.changed.connect(lambda: changes.append((panel.waiting_count, self.stage.queue_pending)))
        job = panel.enqueue_path(LINE)
        self.assertEqual(changes, [(1, True)])
        self.assertFalse(panel.paused)
        self.stage.online = True
        self.stage.blocker = "请先机械回零"
        self.stage.link_changed.emit()
        self.assertFalse(self.stage.sent)
        self.assertFalse(panel.paused)
        self.stage.blocker = ""
        self.stage.stage_status_changed.emit()
        self.assertEqual(self.stage.sent, [job.task])
        self.assertEqual(changes[-1], (0, False))

    def test_reconnect_requires_a_fresh_confirmation_even_if_no_command_was_sent(self):
        self.stage.blocker = "平台忙"
        job = self.panel.enqueue_path(LINE)
        self.stage.online = False
        self.stage.link_changed.emit()
        self.assertTrue(self.panel.paused)
        self.assertFalse(self.panel.resume_button.isEnabled())
        self.stage.blocker = ""
        self.stage.online = True
        self.stage.link_changed.emit()
        self.assertFalse(self.stage.sent)
        self.resume(QMessageBox.No)
        self.assertFalse(self.stage.sent)
        self.resume()
        self.assertEqual(self.stage.sent, [job.task])

    def test_imu_disconnect_and_replay_do_not_cancel_platform_work(self):
        first = self.panel.enqueue(CIRCLE)
        result = recognize([(0, 0), (80, 0), (80, -80), (0, -80), (0, 0)])
        second = self.panel.enqueue(ShapePacket.from_result(result))
        for mode in ("", "demo", "csv"):
            self.panel.set_source(mode, "source")
            self.assertIsNone(self.panel.enqueue(CIRCLE))
            self.panel.preview(CIRCLE)
            self.assertIn("路径预览", self.panel.command.text())
            self.assertFalse(self.panel.paused)
        third = self.panel.enqueue_path(LINE)
        self.assertEqual(self.panel.queue, [first, second, third])
        self.stage.transition("已完成")
        self.assertIs(self.panel.pending, second)
        self.stage.transition("已完成")
        self.assertIs(self.panel.pending, third)
        self.assertIn("仅预览", self.panel.history.toPlainText())

    def test_deleting_only_waiting_jobs_preserves_active_task_and_fifo(self):
        first, second, third = [self.panel.enqueue(CIRCLE) for _ in range(3)]
        self.panel.queue_list.setCurrentRow(0)
        self.assertFalse(self.panel.delete_button.isEnabled())
        self.panel._delete()
        self.panel.queue_list.setCurrentRow(1)
        self.panel.delete_button.click()
        self.assertEqual(self.panel.queue, [first, third])
        self.stage.transition("已完成")
        self.assertIs(self.panel.pending, third)
        self.panel.clear_button.click()
        self.assertEqual(self.panel.queue, [third])
        self.assertFalse(self.stage.queue_pending)
        self.assertIn("已完成", self.panel.history.toPlainText())

    def test_rejection_interruption_and_fault_hold_following_work_until_confirmed(self):
        for outcome in ("拒收", "已中断", "故障"):
            with self.subTest(outcome=outcome):
                first = self.panel.enqueue(CIRCLE)
                second = self.panel.enqueue_move(0, 0, 7)
                self.stage.transition(outcome, "任务反馈")
                self.stage.stage_status_changed.emit()
                self.assertTrue(self.panel.paused)
                self.assertFalse(self.panel.busy)
                self.assertIs(first.task, self.stage.sent[-1])
                self.assertEqual(second.state, "待发送")
                self.resume()
                self.assertIs(self.panel.pending, second)
                self.stage.transition("已完成")
                self.assertEqual(first.state, outcome)

    def test_disarm_while_confirming_recovery_invalidates_the_confirmation(self):
        self.stage.disarm_requested.emit()
        job = self.panel.enqueue(CIRCLE)

        def in_dialog(*args):
            self.stage.stage_status_changed.emit()
            self.assertFalse(self.stage.sent)
            self.assertFalse(self.panel.resume_button.isEnabled())
            self.stage.stop_requested.emit()
            return QMessageBox.Yes

        with patch.object(QMessageBox, "question", side_effect=in_dialog):
            self.panel.resume_button.click()
        self.assertFalse(self.stage.sent)
        self.assertTrue(self.panel.paused)
        self.resume()
        self.assertIs(self.panel.pending, job)

    def test_stop_intent_holds_following_work_even_if_current_was_already_complete(self):
        first = self.panel.enqueue_move(10, 30, 8)
        next_job = self.panel.enqueue_path(LINE)
        self.stage.transition("执行中")
        self.stage.stop_requested.emit()
        self.assertIs(self.panel.pending, first)
        self.assertFalse(self.panel.resume_button.isEnabled())
        self.stage.transition("已完成")
        self.assertTrue(self.panel.paused)
        self.assertEqual(self.stage.sent, [first.task])
        self.assertEqual(next_job.state, "待发送")

    def test_invalid_input_and_shared_port_cannot_start_motion(self):
        rectangle = recognize([(0, 0), (60, 0), (60, 30), (0, 30), (0, 0)])
        for invalid in (
            Recognition("unknown", ""),
            replace(rectangle, vertices_mm=()),
            replace(CIRCLE, clockwise=None),
            replace(CIRCLE, size_a_mm=100.01),
            replace(CIRCLE, size_a_mm=float("nan")),
        ):
            self.assertIsNone(self.panel.enqueue(invalid))
        for x, y, speed, relative in (
            (201, 100, 10, False), (10, -1, 5, False), (10, -201, 5, True),
            (False, 0, 1, True), (10, 10, 0, True), (0, 0, 101, False),
            (5, 5, 2.5, False), (float("nan"), 0, 5, False), (1, 1, 1, 1),
        ):
            self.assertIsNone(self.panel.enqueue_move(x, y, speed, relative=relative))
        self.assertIsNone(self.panel.enqueue_path(None))
        self.assertFalse(self.panel.queue)
        self.panel.set_source("serial", "com3")
        self.panel.enqueue(CIRCLE)
        self.assertFalse(self.stage.sent)
        self.assertIn("同一串口", self.panel.status.text())

    def test_relative_overtravel_detected_only_at_execution_cannot_skip_ahead(self):
        first = self.panel.enqueue_path(LINE)
        second = self.panel.enqueue_move(110, 0, 10, relative=True)
        third = self.panel.enqueue(CIRCLE)
        self.stage.transition("已完成")
        self.assertTrue(self.panel.paused)
        self.assertIn("超出", second.detail)
        self.assertEqual(self.stage.sent, [first.task])
        self.panel.queue_list.setCurrentRow(1)
        self.panel.delete_button.click()
        self.assertEqual(third.state, "待发送")
        self.resume()
        self.assertIs(self.panel.pending, third)

    def test_failed_local_submission_cannot_auto_retry(self):
        with patch.object(self.stage, "submit_path", return_value=None) as submit:
            job = self.panel.enqueue(CIRCLE)
            self.stage.stage_status_changed.emit()
            self.stage.control_changed.emit()
            submit.assert_called_once()
        self.assertEqual(job.state, "待发送")
        self.assertTrue(self.panel.paused)
        self.resume()
        self.assertEqual(self.stage.sent, [job.task])

    def test_round_identity_survives_deletion_and_distinguishes_repeated_shapes(self):
        self.stage.blocker = "平台忙"
        first = self.panel.enqueue(CIRCLE, round_id=4, source="分段复核")
        self.assertEqual((first.round_id, first.source), (4, "分段复核"))
        self.panel.clear_button.click()
        self.assertIsNone(self.panel.enqueue(CIRCLE, round_id=4))
        self.assertIsNone(self.panel.enqueue(CIRCLE, round_id=3))
        second = self.panel.enqueue(CIRCLE, round_id=5)
        self.assertEqual((second.number, second.round_id), (2, 5))
        self.assertFalse(self.stage.sent)

    def test_polygon_positioning_and_edges_share_one_queue_entry(self):
        points = [(2, 5), (2, 105), (102, 105), (102, 5), (2, 5)]
        square = self.panel.enqueue(recognize(points))
        self.assertEqual(len(self.panel.queue), 1)
        self.assertEqual(square.packet.kind, "rectangle")
        self.assertIn("02→04 × 4", square.summary)
        self.assertIn("起点 (50.00, 50.00)", square.parameters)
        self.assertIn("终点 (50.00, 50.00)", square.parameters)
        self.assertEqual(self.stage.sent, [square.task])
        expected = ((2, 50, 50), (4, 50, 150), (4, 150, 150), (4, 150, 50), (4, 50, 50))
        self.assertEqual(tuple(struct.iter_unpack("<Bff", square.task_frame[17:-2])), expected)

    def test_overtravel_is_rejected_before_rounding_or_reserving_a_queue_slot(self):
        first = self.panel.enqueue(CIRCLE)
        # After centering, the Y extrema of this rotated rectangle would round to 0 and 200 mm.
        outside = recognize([(0, 0), (90, 120), (-16.672, 200.004), (-106.672, 80.004), (0, 0)])
        self.assertEqual(outside.kind, "rectangle")
        self.assertAlmostEqual(outside.platform_vertices_mm[0][1], -0.002)
        self.assertAlmostEqual(outside.platform_vertices_mm[2][1], 200.002)
        self.assertIsNone(self.panel.enqueue(outside, round_id=2))
        self.assertEqual(self.panel.queue, [first])
        self.assertEqual(self.panel.waiting_count, 0)
        points = [(5, 10), (85, -5), (-15, 55), (5, 10)]
        second = self.panel.enqueue(recognize(points), round_id=2)
        self.assertEqual((second.number, second.state), (2, "待发送"))
        self.assertEqual(self.stage.sent, [first.task])
        self.stage.transition("已完成")
        self.assertIs(self.panel.pending, second)
        self.assertEqual(self.stage.sent, [first.task, second.task])
        expected = ((2, 80, 90), (4, 160, 75), (4, 60, 135), (4, 80, 90))
        self.assertEqual(tuple(struct.iter_unpack("<Bff", second.task_frame[17:-2])), expected)

    def test_preview_frames_progress_and_history_are_attributed_to_the_right_job(self):
        self.stage.blocker = "等待停稳"
        job = self.panel.enqueue(CIRCLE, round_id=1, source="分段复核")
        self.assertEqual(self.panel.command_hex, job.path.payload().hex(" ").upper())
        self.assertIn("路径预览", self.panel.command.text())
        self.stage.blocker = ""
        self.stage.stage_status_changed.emit()
        self.assertEqual((job.session_id, job.task_id), (100, 31))
        self.assertEqual(self.panel.command_hex, job.task_frame.hex(" ").upper())
        self.assertIn("任务报文", self.panel.command.text())
        self.stage.transition("执行中", "第 1/2 段 · 点位到起点")
        self.assertTrue(self.panel.queue_list.item(0).text().endswith("执行中 1/2"))
        self.assertIn("点位到起点", self.panel.status.text())
        self.stage.transition("执行中", "第 2/2 段 · 圆弧插补")
        self.assertIn("起点 (150.00, 100.00)", job.parameters)
        for part in ("#001", "T31", "2/2", "分段复核", "02→05"):
            self.assertIn(part, self.panel.queue_list.item(0).text())
        self.assertIn("第 2/2 段", self.panel.status.text())
        self.assertIn(self.panel.command_hex, self.panel.history.toPlainText())
        self.panel.enqueue_move(3, 0, 3, relative=True)
        self.assertIn("点位预览", self.panel.command.text())
        self.assertEqual(self.panel.command_hex, CommandBuilder.move_rel(3, 0, 3).hex(" ").upper())
        self.stage.transition("已完成")
        self.assertIn("任务报文", self.panel.command.text())

    def test_duplicate_progress_and_unrelated_tasks_do_not_advance_queue(self):
        first, second = self.panel.enqueue(CIRCLE), self.panel.enqueue(CIRCLE)
        self.stage.transition("执行中", "第 1/2 段")
        history = self.panel.history.toPlainText()
        self.stage.task_changed.emit(replace(first.task, state="已完成"))
        self.stage.task_changed.emit(first.task)
        self.assertEqual(history, self.panel.history.toPlainText())
        self.assertIs(self.panel.pending, first)
        self.assertEqual(second.state, "待发送")
        self.stage.transition("已完成")
        self.stage.task_changed.emit(first.task)
        self.assertIs(self.panel.pending, second)

    def test_transient_occupancy_waits_for_next_status_and_does_not_pause(self):
        first = self.panel.enqueue_move(0, 0, 5)
        second = self.panel.enqueue(CIRCLE)
        self.stage.blocker = "等待停稳"
        self.stage.transition("已完成")
        self.assertFalse(self.panel.busy or self.panel.paused)
        self.assertEqual((first.state, second.state), ("已完成", "待发送"))
        self.stage.blocker = ""
        self.stage.control_changed.emit()
        self.assertIs(self.panel.pending, second)

    def test_unresolved_task_is_protected_and_never_automatically_retried(self):
        first, second = self.panel.enqueue(CIRCLE), self.panel.enqueue(CIRCLE)
        self.stage.transition("待核实", "链路中断")
        self.panel.queue_list.setCurrentRow(0)
        self.assertFalse(self.panel.delete_button.isEnabled())
        self.assertFalse(self.panel.resume_button.isEnabled())
        self.assertTrue(self.panel.interlocked)
        self.panel._delete()
        self.assertEqual(self.panel.queue, [first, second])
        self.panel.clear_button.click()
        self.assertEqual(self.panel.queue, [first])
        later = self.panel.enqueue_move(0, 0, 5)
        self.stage.task_changed.emit(replace(first.task, state="人工已核实"))
        self.assertIs(self.panel.unresolved, first)
        self.stage.transition("人工已核实", "现场已确认")
        self.assertIsNone(self.panel.unresolved)
        self.assertIn("人工已核实", self.panel.history.toPlainText())
        self.assertEqual(later.state, "待发送")
        self.assertEqual(self.stage.sent, [first.task])
        self.resume()
        self.assertIs(self.panel.pending, later)

    def test_automatic_reconciliation_does_not_rearm(self):
        first, second = self.panel.enqueue(CIRCLE), self.panel.enqueue(CIRCLE)
        self.stage.transition("待核实", "回执超时")
        self.assertIs(self.panel.unresolved, first)
        self.stage.transition("已完成", "终态已核实")
        self.assertIsNone(self.panel.unresolved)
        self.assertTrue(self.panel.paused)
        self.assertEqual((first.state, second.state), ("已完成", "待发送"))
        self.assertEqual(self.stage.sent, [first.task])


class PlatformQueueTests(unittest.TestCase):
    """Exercise true page signals, ACK matching and freshness, with no serial device."""

    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.page = PlatformPage()
        self.addCleanup(self.page.close)
        self.page._worker = Mock(port="TEST")
        self.addCleanup(setattr, self.page, "_worker", None)
        self.page._worker.is_connected.return_value = True
        self.page._worker.send_bytes.return_value = True
        self.panel = DrawingPanel(self.page)
        self.addCleanup(self.panel.deleteLater)
        self.addCleanup(self.panel.emergency_stop)
        self.page._on_connection_changed(True, "TEST")
        self.page._poll_timer.stop()
        self.panel.set_source("serial", "SIMULATED_IMU")

    def receive(self, frame, at=None):
        self.page._on_received_at(at or time.monotonic(), *unpack_frame(frame), frame)

    def f1(self, status=0, at=None, *, x=150, y=100, flags=1, limit=0, error=0):
        self.receive(pack_frame(0xF1, struct.pack(
            "<ffff6B", x, y, 0, 0, status, error, limit, flags, 0, 32,
        )), at)

    def f2(self, command, result=0):
        self.receive(pack_frame(0xF2, bytes([command, result])))

    def f3(self, sequence, state=0, *, submit=False, task_id=1, session=42, result=0, error=0):
        if submit:
            task = self.page.active_task
            self.page._on_frame_written(task.frame)
            request = task.request_id
        else:
            request = self.page.control.next_id()
            self.page.control.poll_sent(request, time.monotonic())
        self.receive(pack_frame(0xF3, struct.pack(
            "<BBIIII9B", 2, 0x11 if submit else 0x0E, request, session, task_id if state else 0,
            sequence, result, state, error, 2 if state else 0, 2 if state else 0,
            5 if state == 1 else 0, 0, 0, 0,
        )))

    def start_queue(self):
        self.f3(1)
        self.f1()
        first, second = self.panel.enqueue(CIRCLE), self.panel.enqueue(CIRCLE)
        self.assertIs(self.page.active_task, first.task)
        self.assertEqual(self.page.last_task_frame[1], 0x11)
        return first, second

    def test_initial_homing_allows_auto_start_only_after_a_fresh_ready_f1(self):
        job = self.panel.enqueue(CIRCLE)
        self.f3(1)
        self.f1(flags=0)
        self.assertFalse(self.page._motion_block(1))
        self.assertTrue(self.page._motion_block(8))
        self.assertTrue(self.page._motion_block(9))
        self.page.cmd_home()
        self.page._on_frame_written(CommandBuilder.home())
        self.f2(1)
        self.f1(status=1, flags=0, limit=1)
        self.assertFalse(self.panel.paused)
        self.assertIsNone(job.task)
        self.f1(x=0, y=0)
        self.assertIs(self.panel.pending, job)
        self.assertEqual(job.task_frame[1], 0x11)

    def test_path_and_point_moves_share_one_inflight_slot_and_require_distinct_receipts(self):
        self.f3(1)
        self.f1()
        circle = self.panel.enqueue(CIRCLE)
        relative = self.panel.enqueue_move(10, 20, 5, relative=True)
        absolute = self.panel.enqueue_move(30, 40, 10)
        line = self.panel.enqueue_path(LINE)
        self.f3(2, 2, submit=True)
        self.assertIs(self.panel.pending, circle)
        self.f1()
        self.assertIs(self.panel.pending, relative)
        self.assertEqual(relative.task.endpoint, (160, 120))
        self.assertIsNone(relative.task_id)
        self.f2(3)  # Prior to the worker's write notification.
        self.page._on_frame_written(relative.task_frame)
        self.f2(2)  # Wrong command.
        self.f3(3, 2)  # The previous path's F3 does not complete a point move.
        self.f1(x=160, y=120)
        self.assertEqual(relative.state, "等待回执")
        self.f2(3)
        self.assertEqual(relative.state, "执行中")
        self.assertIsNone(absolute.task)
        self.f1(x=160, y=120)
        self.assertIs(self.panel.pending, absolute)
        self.page._on_frame_written(absolute.task_frame)
        self.f2(2)
        self.f1(x=30, y=40)
        self.assertIs(self.panel.pending, line)
        self.assertEqual(line.task_id, 2)
        self.assertFalse(self.panel.paused)
        self.assertEqual([job.task_frame[1] for job in self.panel.queue], [0x11, 3, 2, 0x11])

    def test_move_timeout_cannot_be_resolved_by_last_path_or_trigger_retransmission(self):
        self.f3(1)
        self.f1()
        move = self.panel.enqueue_move(0, 0, 10, relative=True)
        circle = self.panel.enqueue(CIRCLE)
        self.page._on_frame_written(move.task_frame)
        self.page._on_task_timeout()
        self.f2(3)
        self.f3(2, 2)
        self.f1()
        self.assertIs(self.panel.unresolved, move)
        self.assertFalse(self.panel.resume_button.isEnabled())
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
            self.page.manual_reconcile()
        self.assertEqual((move.state, circle.state), ("人工已核实", "待发送"))
        self.assertTrue(self.panel.paused)
        self.assertEqual([c.args[0] for c in self.page._worker.send_bytes.call_args_list
                          if c.args[0][1] == 3], [move.task_frame])
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
            self.panel.resume_button.click()
        self.assertIs(self.panel.pending, circle)

    def test_fault_while_idle_blocks_waiting_entries_even_after_fresh_ready_report(self):
        self.f3(1)
        self.f1(status=255, error=7)
        job = self.panel.enqueue_path(LINE)
        self.f1()
        self.assertTrue(self.panel.paused)
        self.assertIsNone(job.task)
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
            self.panel.resume_button.click()
        self.assertIs(self.panel.pending, job)

    def test_real_f3_must_precede_terminal_f1_before_next_task(self):
        # Windows can give adjacent frames the same monotonic timestamp.
        now = time.monotonic()
        self.enterContext(patch.object(time, "monotonic", return_value=now))
        first, second = self.start_queue()
        self.f3(2, 1, submit=True)
        self.f1()
        self.f3(3, 2)
        self.assertIs(self.panel.pending, first)
        self.f1(at=now - 0.02)
        self.assertIs(self.panel.pending, first)
        self.assertIsNone(second.task_id)
        self.f1()
        self.assertEqual(first.state, "已完成")
        self.assertIs(self.panel.pending, second)
        self.assertEqual(second.task_id, 2)

    def test_complete_in_submission_reply_still_requires_fresh_endpoint(self):
        first, second = self.start_queue()
        self.f3(2, 2, submit=True)
        self.assertIs(self.panel.pending, first)
        self.assertIsNone(second.task_id)
        self.f1()
        self.assertEqual(first.state, "已完成")
        self.assertIs(self.panel.pending, second)

    def test_rejection_referencing_previous_task_never_finishes_next_job(self):
        first, second = self.start_queue()
        self.f3(2, 2, submit=True)
        self.f1()
        self.f3(3, 2, submit=True, task_id=first.task_id, result=9)
        self.assertEqual((first.state, second.state), ("已完成", "拒收"))
        self.assertIsNone(self.panel.unresolved)
        self.assertTrue(self.panel.paused)

    def test_different_task_number_on_success_holds_queue_for_review(self):
        first, second = self.start_queue()
        self.f3(2, 1, submit=True, task_id=5)
        self.f1()
        self.assertIs(self.page.unresolved, first.task)
        self.assertEqual((first.state, second.state), ("待核实", "待发送"))
        self.assertTrue(self.panel.paused)

    def test_real_fault_feedback_disarms_queue_without_losing_unsent_job(self):
        first, second = self.start_queue()
        self.f3(2, 1, submit=True)
        self.f3(3, 4, error=10)
        self.f1()
        self.assertEqual(first.state, "故障")
        self.assertIn("0x0A", first.detail)
        self.assertEqual(second.state, "待发送")
        self.assertTrue(self.panel.paused)

    def test_manual_reconciliation_rechecks_after_dialog_and_never_resumes(self):
        first, second = self.start_queue()
        self.f3(2, 1, submit=True)
        self.page._lose_control()
        self.f3(3, 1)
        self.f1(status=2)
        with patch.object(QMessageBox, "warning") as warning:
            self.page.manual_reconcile()
        warning.assert_called_once()
        self.assertIs(self.panel.unresolved, first)
        self.f3(4, session=43)
        self.f1()

        def in_motion(*args):
            self.f1(status=2)
            return QMessageBox.Yes

        with patch.object(QMessageBox, "question", side_effect=in_motion):
            self.page.manual_reconcile()
        self.assertIs(self.panel.unresolved, first)
        self.f1()
        with patch.object(QMessageBox, "question", return_value=QMessageBox.No):
            self.page.manual_reconcile()
        self.assertIs(self.panel.unresolved, first)
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
            self.page.manual_reconcile()
        self.assertEqual([first.state, second.state], ["人工已核实", "待发送"])
        self.assertTrue(self.panel.paused)
        self.assertIsNone(self.page.unresolved)
