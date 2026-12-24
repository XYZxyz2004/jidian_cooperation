"""Offline checks for J18 extended status, direct control and recognition interlocks."""

import os
import struct
import time
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QMessageBox

from basic_xy_host.protocol import (
    CommandBuilder, MotionPath, pack_frame, parse_ext_status_payload, unpack_frame,
)
from basic_xy_host.control import MotionState
from basic_xy_host.main_window import BasicXYMainWindow


def extended(x=10, y=20, vx=0, vy=0, status=0, error=0, limits=0, flags=1, used=0, cap=32):
    return pack_frame(0xF1, struct.pack("<ffff6B", x, y, vx, vy, status, error, limits, flags, used, cap))


BASIC = pack_frame(0xF0, struct.pack("<ffBB", 10, 20, 0, 0))
PATH = MotionPath.arc(100, 100, 50, 0, 0, True, 10)


def feedback(request, seq, *, session=21, task_id=0, state=0, segment=1, segments=2,
             result=0, error=0, platform=0, axes=(2, 2), cmd=0x0E):
    return pack_frame(0xF3, struct.pack(
        "<BBIIII9B", 2, cmd, request, session, task_id, seq, result, state, error,
        segment if state else 0, segments if state else 0, platform, *axes, 0,
    ))


class StageExtendedTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        with patch("basic_xy_host.main_window.list_serial_ports", return_value=[]):
            self.page = page = BasicXYMainWindow()
        self.worker = page._worker = Mock(port="FAKE")
        self.worker.is_connected.return_value = True
        self.worker.send_bytes.return_value = True
        self.addCleanup(page.close)
        self.addCleanup(setattr, page, "_worker", None)
        page._on_connection_changed(True, "FAKE")
        page._poll_timer.stop()  # Explicit ticks make the fallback test deterministic.

    def receive(self, raw, age=0):
        self.page._on_received_at(time.monotonic() - age, *unpack_frame(raw), raw)

    def poll(self, seq=1, **values):
        page = self.page
        page.control.next_poll = 0
        page._on_auto_poll_tick()
        self.receive(feedback(next(reversed(page.control.queries)), seq, **values))

    def ready(self):
        self.poll()
        self.receive(extended())
        self.assertEqual(self.page.motion_state, MotionState.IDLE)
        self.worker.send_bytes.reset_mock()

    def accept(self):
        self.ready()
        task = self.page.submit_path(PATH, "测试")
        self.page._on_frame_written(task.frame)
        self.receive(feedback(task.request_id, 2, cmd=17, state=1, task_id=task.task_id, platform=1))
        self.assertEqual(self.page.motion_state, MotionState.RUNNING)
        return task

    def wait_for_move(self):
        """Emulate one waiting FIFO entry using the public scheduler hooks."""
        page = self.page
        sent, disarm = [], Mock()

        def dispatch():
            if not sent and not disarm.called and not page.move_block_reason():
                sent.append(page.submit_move(30, 50, 10))

        page.disarm_requested.connect(disarm)
        page.control_changed.connect(dispatch)
        page.stage_status_changed.connect(dispatch)
        page.set_queue_pending(True)
        dispatch()
        return sent, disarm

    def test_basic_or_old_firmware_cannot_authorize_motion(self):
        page, send = self.page, self.worker.send_bytes
        send.assert_called_once_with(CommandBuilder.query_status())
        self.receive(BASIC)
        self.assertTrue(page.online)
        self.assertIsNone(page.stage_status)
        page._on_auto_poll_tick()
        self.assertEqual(send.call_args_list[-2].args[0][1], 0x0E)
        send.assert_called_with(CommandBuilder.query_ext_status())
        self.receive(pack_frame(0xF2, bytes([14, 9])))
        page._on_auto_poll_tick()
        send.assert_called_with(CommandBuilder.query_status())
        self.receive(extended())
        rid = next(iter(page.control.queries))
        self.receive(pack_frame(0xF3, struct.pack("<BBIIII10B", 1, 14, rid, 21, 0, 1, *[0]*10)))
        self.assertIsNone(page.control_status)
        send.reset_mock()
        page.cmd_home()
        page.cmd_line_interp()
        self.assertIsNone(page.submit_path(PATH, "测试"))
        send.assert_not_called()
        self.assertFalse(hasattr(page, "request_mode"))
        self.receive(feedback(rid, 1))
        self.assertTrue(page.path_block_reason())
        self.receive(extended())
        self.assertFalse(page.path_block_reason())
        self.assertEqual((page.stage_status.x, page.stage_status.y), (10, 20))
        self.assertEqual(page.stage_status.queue_cap, 32)

    def test_every_interlock_blocks_a_buffered_command(self):
        self.ready()
        for fields in (
            dict(flags=0), dict(flags=3), dict(flags=5), dict(flags=9), dict(used=1),
            dict(limits=8), dict(status=1), dict(status=2), dict(status=255), dict(error=1),
            dict(vx=0.0001), dict(vy=-1),
        ):
            with self.subTest(fields):
                self.receive(extended(**fields))
                self.assertFalse(self.page.stage_status.ready)
                self.assertIsNone(self.page.submit_path(PATH, "测试"))
        self.worker.send_bytes.assert_not_called()

    def test_invalid_and_delayed_status_cannot_grant_permission(self):
        with self.assertRaises(ValueError):
            parse_ext_status_payload(b"\x00" * 21)
        for raw in (extended(x=float("nan")), extended(vy=float("inf")),
                    extended(cap=0), extended(used=33)):
            self.receive(extended())
            self.receive(raw)
            self.assertIsNone(self.page.stage_status)
        self.receive(extended(), age=2.0)
        self.assertIsNone(self.page.stage_status)
        self.receive(extended())
        self.receive(pack_frame(0xF0, struct.pack("<ffBB", 10, 20, 2, 0)))
        self.assertIsNone(self.page.stage_status)

    def test_extended_watchdog_is_independent_of_basic_status(self):
        page = self.page
        self.ready()
        updates = []
        page.stage_status_changed.connect(lambda: updates.append(page.stage_status))
        self.receive(extended())
        self.receive(extended())
        page._ext_timer.start(1)
        self.receive(BASIC)
        QTest.qWait(45)
        self.assertTrue(page.online)
        self.assertEqual(len(updates), 3)
        self.assertIsNone(updates[-1])
        self.assertIsNone(page.submit_path(PATH, "测试"))
        self.receive(extended())
        page.chk_auto_poll.setChecked(False)
        self.receive(extended())
        self.assertIsNone(page.stage_status)
        page.chk_auto_poll.setChecked(True)
        self.assertIsNone(page.stage_status)
        self.receive(extended())
        page._disconnect_serial()
        self.assertIsNone(page.stage_status)
        self.assertIsNone(updates[-1])

    def test_manual_line_uses_same_numbered_path_and_waits_for_fresh_endpoint(self):
        page = self.page
        self.ready()
        self.assertFalse(hasattr(page, "cmd_report_shape"))
        page.spn_line_x1.setValue(10)
        page.spn_line_y1.setValue(20)
        page.spn_line_x2.setValue(30)
        page.spn_line_y2.setValue(40)
        page._on_preview_line()
        self.assertFalse(page.canvas.has_approach)
        self.assertEqual(page.canvas.preview_pts, [(10, 20), (30, 40)])
        page.cmd_line_interp()
        task = page.active_task
        self.assertEqual(task.frame[1], 17)
        self.assertEqual(task.frame[15:-2], MotionPath.line(10, 20, 30, 40, 10).payload())
        self.assertEqual(page.motion_state, MotionState.WAIT_ACK)
        self.assertIsNone(page.submit_path(PATH, "识别"))
        self.assertEqual((task.frame[17], task.frame[26]), (2, 4))
        receipt = feedback(task.request_id, 2, cmd=17, task_id=1, state=2, segments=1)
        self.receive(receipt)  # 未写出不能受理
        self.assertEqual(task.state, "等待回执")
        page._on_frame_written(task.frame)
        self.receive(pack_frame(0xF2, bytes([17, 0])))
        self.receive(feedback(task.request_id + 1, 2, cmd=17, task_id=1, state=1))
        self.assertEqual(task.state, "等待回执")
        self.receive(extended(x=30, y=40))
        self.receive(receipt)
        self.assertEqual(task.state, "执行中")
        self.assertTrue(page.path_block_reason())
        self.receive(extended(x=30, y=40))
        self.assertEqual(task.state, "已完成")
        self.assertEqual(page.motion_state, MotionState.IDLE)
        self.assertEqual(page.submit_path(PATH, "识别").task_id, 2)

    def test_direct_arc_matches_circle_and_old_standalone_frames_cannot_bypass(self):
        self.ready()
        page = self.page
        self.assertFalse(page._send_frame(CommandBuilder.line_interp(1, 2, 3, 4, 5), "旧帧"))
        self.assertFalse(page._send_frame(CommandBuilder.submit_task(21, 2, 1, PATH), "绕过"))
        page.spn_arc_r.setValue(50)
        page.spn_arc_a1.setValue(0)
        page.cmb_arc_dir.setCurrentIndex(1)
        page._on_preview_arc()
        points = page.canvas.preview_pts.copy()
        self.assertTrue(page.canvas.has_approach)
        self.assertEqual(points[:2], [(10, 20), (150, 100)])
        self.assertEqual(points[-1], (150, 100))
        self.worker.send_bytes.assert_not_called()
        page.cmd_arc_interp()
        self.assertEqual(page.active_task.path, PATH)
        self.assertEqual(page.canvas.preview_pts, points)
        self.worker.send_bytes.assert_called_once_with(page.active_task.frame)

    def test_circle_approach_and_contour_share_one_task_until_terminal_f3_and_f1(self):
        task = self.accept()
        page = self.page
        sent, disarm = self.wait_for_move()
        original = page.canvas.preview_pts.copy()
        self.assertFalse(task.is_move)
        self.assertIn("点位到起点", task.detail)
        self.assertIn("1/2", task.detail)
        self.receive(extended(30, 40, status=3, vx=10, flags=9, used=1))
        self.assertIn("点位", page.monitor.state.text())
        self.receive(pack_frame(0xF2, bytes([2, 0])))  # 未单独发过 02，不能据此放行。
        self.receive(extended(*task.endpoint))  # 起点与整圆终点重合。
        page._on_preview_line()
        page.cmd_home()
        page.cmd_move_abs()
        self.assertIs(page.active_task, task)
        self.assertEqual(page.canvas.preview_pts, original)
        self.worker.send_bytes.assert_called_once_with(task.frame)
        self.poll(3, task_id=task.task_id, state=1, segment=2, platform=5)
        self.assertIn("圆弧插补", task.detail)
        self.assertIn("2/2", task.detail)
        self.receive(extended(*task.endpoint))
        self.poll(4, task_id=task.task_id, state=2, segment=2)
        self.assertIs(page.active_task, task)
        self.assertFalse(sent)
        self.receive(extended(*task.endpoint))
        disarm.assert_not_called()
        self.assertEqual(task.state, "已完成")
        self.assertEqual(sent, [page.active_task])
        self.assertEqual([call.args[0][1] for call in self.worker.send_bytes.call_args_list
                          if call.args[0][1] not in (7, 12, 14)], [17, 2])

    def test_progress_uses_executed_segments_when_already_at_approach(self):
        self.ready()
        page = self.page
        path = MotionPath.polyline([(10, 20), (60, 20), (40, 50), (10, 20)], 10)
        task = page.submit_path(path, "三角形")
        page._on_frame_written(task.frame)
        self.receive(feedback(task.request_id, 2, cmd=17, task_id=1, state=1, segments=3, platform=4))
        self.assertEqual(task.detail, "第 1/3 段 · 直线插补")
        self.assertIn("直线插补", page.control_bar.detail.text())
        self.poll(3, task_id=1, state=1, segments=3, platform=0)
        self.assertEqual(task.detail, "第 1/3 段 · 直线插补")
        self.receive(extended(10, 20))
        self.assertIs(page.active_task, task)
        self.poll(4, task_id=1, state=2, segment=3, segments=3)
        self.receive(extended(10, 20))
        self.assertEqual(task.state, "已完成")

    def test_legacy_preview_and_start_mismatch_do_not_invent_an_approach(self):
        self.ready()
        page = self.page
        page.canvas.set_path(MotionPath(10, ((4, 50, 75),)))
        self.assertEqual(page.canvas.preview_pts, [(10, 20), (50, 75)])
        self.assertFalse(page.canvas.has_approach)
        task = page.submit_path(MotionPath(10, PATH.segments[1:]), "旧式首弧")
        self.assertFalse(page.canvas.has_approach)
        self.assertEqual(page.canvas.preview_pts[0], (150, 100))
        page._on_frame_written(task.frame)
        sent, disarm = self.wait_for_move()
        self.receive(feedback(task.request_id, 2, cmd=17, result=12))
        self.assertEqual(task.state, "拒收")
        self.assertIn("插补起点不符", task.detail)
        self.assertIn("0x0C", page.monitor.ack.text())
        self.assertIn("插补起点不符", page.monitor.ack.text())
        self.assertIsNone(page.active_task)
        self.assertIsNone(page.unresolved)
        self.assertFalse(page.canvas.preview_pts)
        self.assertTrue(page.path_block_reason())
        self.receive(extended())
        disarm.assert_called()
        self.assertFalse(sent)
        self.worker.send_bytes.assert_called_once_with(task.frame)

    def test_mismatch_while_switching_segments_reports_fault_and_disarms(self):
        task = self.accept()
        page = self.page
        sent, disarm = self.wait_for_move()
        self.poll(3, task_id=task.task_id, segment=2, state=4, error=12, platform=7, axes=(3, 3))
        self.receive(extended(status=255, error=12, flags=0))
        self.assertEqual(task.state, "故障")
        self.assertIn("插补起点不符", task.detail)
        self.assertIn("插补起点不符", page.monitor.error.text())
        self.assertIsNone(page.active_task)
        self.assertFalse(page.canvas.has_approach)
        disarm.assert_called()
        self.assertFalse(sent)

    def test_direct_motion_requires_write_receipt_and_later_f1(self):
        page = self.page
        self.ready()
        for command in (page.cmd_home, page.cmd_move_abs, page.cmd_move_rel, page.cmd_clear_error):
            with self.subTest(command=command.__name__):
                self.assertTrue(page.stage_status.ready)
                command()
                self.assertIsNone(page.stage_status)
                raw = self.worker.send_bytes.call_args.args[0]
                self.receive(extended())
                self.assertIsNone(page.stage_status)
                page._on_frame_written(raw)
                self.receive(extended(), age=0.1)
                self.assertIsNone(page.stage_status)
                self.receive(extended())
                self.assertTrue(page.path_block_reason())
                self.receive(pack_frame(0xF2, bytes([raw[1], 0])))
                self.assertTrue(page.path_block_reason())
                target = page.active_task.endpoint if page.active_task else (10, 20)
                self.receive(extended(*target))
                self.assertFalse(page.path_block_reason())
        self.worker.send_bytes.reset_mock()
        page.cmd_move_abs()
        page.cmd_move_rel()
        self.assertEqual(page.active_task.frame[1], 2)
        self.worker.send_bytes.assert_called_once_with(page.active_task.frame)
        page.cmd_stop()
        page._on_frame_written(CommandBuilder.stop())
        self.receive(extended(flags=0))
        self.assertFalse(page.stage_status.homed)

    def test_lock_keeps_motion_exclusive_and_stop_and_queries_available(self):
        task = self.accept()
        page, send = self.page, self.worker.send_bytes
        self.assertTrue(all(not button.isEnabled() for button in page._motion_buttons))
        send.reset_mock()
        page.cmd_home()
        page.cmd_move_abs()
        page.cmd_move_rel()
        page.cmd_line_interp()
        page.cmd_arc_interp()
        page.cmd_clear_error()
        send.assert_not_called()
        page.cmd_query_status()
        send.assert_called_with(CommandBuilder.query_status())
        page.cmd_stop()
        send.assert_called_with(CommandBuilder.stop())
        self.assertIsNone(page.stage_status)
        self.assertEqual(task.state, "待核实")
        page._on_frame_written(CommandBuilder.stop())
        self.receive(pack_frame(0xF2, bytes([6, 0])))
        self.poll(3, task_id=1, state=3)
        self.assertEqual(task.state, "已中断")
        self.receive(extended(flags=0))
        self.assertTrue(page.path_block_reason())
        page.cmd_home()
        send.assert_called_with(CommandBuilder.home())

    def test_move_waits_for_matching_f2_and_later_stopped_endpoint(self):
        self.ready()
        page, send = self.page, self.worker.send_bytes
        self.receive(extended(31, 27))
        updates = []
        page.task_changed.connect(lambda t: updates.append((t, t.state)))
        task = page.submit_move(-5, 3, 8, relative=True, desc="相对点位")
        self.assertEqual(task.frame, CommandBuilder.move_rel(-5, 3, 8))
        self.assertEqual(task.endpoint, (26, 30))
        self.assertIsNone(task.task_id)
        self.assertEqual(page.canvas.target_pt, task.endpoint)
        ack = pack_frame(0xF2, bytes([3, 0]))
        self.receive(ack)  # 未写出
        page._on_written_at(time.monotonic(), task.frame)
        self.receive(ack, age=0.2)
        self.receive(pack_frame(0xF2, bytes([2, 0])))
        self.receive(extended(*task.endpoint))
        self.assertEqual(task.state, "等待回执")
        self.assertIsNone(page.submit_move(1, 2, 10))
        self.assertIsNone(page.submit_path(PATH, "插队"))
        self.assertFalse(page._send_frame(CommandBuilder.move_rel(1, 2, 3), "绕过"))
        self.assertFalse(page._send_frame(CommandBuilder.set_outer_limit(0, 180, 0, 180), "外框"))
        page.cmd_clear_error()
        page.cmd_home()
        send.assert_called_once_with(task.frame)
        self.receive(ack)
        self.receive(pack_frame(0xF2, bytes([3, 11])))  # 重复 ACK
        self.receive(extended(*task.endpoint), age=0.2)
        self.receive(extended(*task.endpoint, status=3))
        self.receive(extended(*task.endpoint, vx=0.1))
        self.assertEqual(task.state, "执行中")
        self.poll(2, platform=1)
        self.receive(extended(*task.endpoint))
        self.poll(3)
        self.assertEqual(task.state, "执行中")
        self.receive(extended(25.96, 30.04))
        self.assertEqual(updates, [(task, "执行中"), (task, "已完成")])
        self.assertIsNone(page.active_task)
        self.assertIsNone(page.unresolved)
        self.assertEqual(page.submit_path(PATH, "下一个").task_id, 1)

    def test_next_relative_move_uses_new_position_during_completion_signal(self):
        page = self.page
        self.poll(task_id=3, state=2, segment=2)
        self.receive(extended())
        page.set_queue_pending(True)
        task = page.submit_move(25, 30, 15)
        next_moves = []
        page.task_changed.connect(lambda t: next_moves.append(
            page.submit_move(1, -1, 10, relative=True)
        ) if t.state == "已完成" else None)
        page._on_frame_written(task.frame)
        self.receive(pack_frame(0xF2, bytes([2, 0])))
        self.poll(2, task_id=3, state=2, segment=2)
        self.assertEqual(task.state, "执行中")
        self.receive(extended(25.03, 30))
        self.assertEqual(len(next_moves), 1)
        self.assertIs(page.active_task, next_moves[0])
        self.assertAlmostEqual(page.active_task.endpoint[0], 26.03, places=4)
        self.assertEqual(page.active_task.endpoint[1], 29)
        self.assertTrue(page.path_block_reason())

    def test_move_rejects_nonfinite_or_out_of_bounds_before_writing(self):
        self.ready()
        for x, y, speed, relative in (
            (-11, 0, 10, True), (0, 181, 10, True), (-1, 10, 10, False),
            (float("nan"), 0, 10, True), (1, True, 1, True), (1, 2, 101, False),
            (1, 2, 3.5, True), (1, 2, 3, 1),
        ):
            with self.subTest(x=x, y=y, speed=speed):
                self.assertIsNone(self.page.submit_move(x, y, speed, relative=relative))
        self.worker.send_bytes.assert_not_called()
        self.assertIsNone(self.page.active_task)

    def test_point_interruption_requires_manual_review_and_never_replays(self):
        page, send = self.page, self.worker.send_bytes
        for reason in ("late_ack", "stalled", "fault", "basic_fault", "axis_fault",
                       "session", "disconnect", "stop", "wrong_endpoint", "clip", "keepout"):
            with self.subTest(reason):
                page._on_connection_changed(True, "FAKE")
                page._poll_timer.stop()
                self.ready()
                task = page.submit_move(25, 30, 15)
                page._on_frame_written(task.frame)
                if reason == "late_ack":
                    page._on_task_timeout()
                code = {"clip": 5, "keepout": 6}.get(reason, 0)
                self.receive(pack_frame(0xF2, bytes([2, code])))
                if reason == "stalled":
                    self.assertTrue(page._move_progress.isActive())
                    page._on_move_stalled()
                elif reason == "fault":
                    self.receive(extended(status=255, error=7))
                elif reason == "basic_fault":
                    self.receive(pack_frame(0xF0, struct.pack("<ffBB", 10, 20, 255, 7)))
                elif reason == "axis_fault":
                    self.poll(2, axes=(2, 3))
                elif reason == "session":
                    self.poll(1, session=22)
                elif reason == "disconnect":
                    page._on_connection_changed(False, "断线")
                    page._on_connection_changed(True, "FAKE")
                    page._poll_timer.stop()
                elif reason == "stop":
                    page.cmd_stop()
                    page._on_frame_written(CommandBuilder.stop())
                    self.receive(pack_frame(0xF2, bytes([6, 0])))
                elif reason == "wrong_endpoint":
                    self.receive(extended(25.06, 30))
                self.poll(3)
                self.receive(extended(25, 30))
                self.assertIs(page.unresolved, task)
                self.assertFalse(page._move_progress.isActive())
                self.assertEqual(task.state, "待核实")
                self.assertIsNone(page.submit_move(1, 2, 3))
                self.assertIsNone(page.submit_path(PATH, "被锁定"))
                self.assertEqual([call.args[0] for call in send.call_args_list
                                  if call.args[0][1] in (2, 3, 17)], [task.frame])
                with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
                    page.manual_reconcile()
                self.assertIsNone(page.unresolved)
                self.assertEqual(task.state, "人工已核实")

    def test_busy_rejects_point_and_requires_fresh_status(self):
        self.ready()
        page = self.page
        disarm = Mock()
        page.disarm_requested.connect(disarm)
        task = page.submit_move(25, 30, 15)
        page._on_frame_written(task.frame)
        self.receive(extended())
        self.receive(pack_frame(0xF2, bytes([2, 11])))
        self.assertEqual(task.state, "拒收")
        disarm.assert_called()
        self.assertIsNone(page.unresolved)
        self.assertIsNone(page.submit_move(25, 30, 15))
        self.receive(extended())
        self.assertFalse(page.move_block_reason())

    def test_pending_queue_allows_initial_homing_and_recovery_only(self):
        page, send = self.page, self.worker.send_bytes
        page.queue_input_enabled = True
        disarm, controls = Mock(), Mock()
        page.disarm_requested.connect(disarm)
        page.control_changed.connect(controls)
        page.set_queue_pending(True)
        controls.assert_not_called()
        self.poll()
        self.receive(extended(flags=0, limits=5))
        send.reset_mock()
        page.cmd_clear_error()
        self.assertFalse(page._send_frame(CommandBuilder.set_outer_limit(0, 180, 0, 180), "外框"))
        self.assertTrue(page._motion_block(9))
        self.assertTrue(page._motion_block(10))
        self.assertTrue(page.move_block_reason())
        send.assert_not_called()
        page.cmd_home()
        send.assert_called_once_with(CommandBuilder.home())
        page._on_frame_written(CommandBuilder.home())
        self.receive(pack_frame(0xF2, bytes([1, 0])))
        self.receive(extended(flags=0, status=1, limits=1))
        self.receive(extended(0, 0))
        self.assertFalse(page.move_block_reason())
        self.assertFalse(page.path_block_reason())
        page.cmd_home()
        send.assert_called_once_with(CommandBuilder.home())
        task = page.submit_move(25, 30, 15)
        page._on_frame_written(task.frame)
        self.receive(pack_frame(0xF2, bytes([2, 0])))
        self.receive(extended(25, 30))
        disarm.assert_not_called()
        self.receive(extended(status=255, error=7))
        disarm.assert_called()
        page.cmd_clear_error()
        send.assert_called_with(CommandBuilder.clear_error())

    def test_offline_queue_can_auto_dispatch_after_first_connection_and_home(self):
        page = self.page
        sent, disarm = self.wait_for_move()
        page._on_connection_changed(True, "FAKE")
        page._poll_timer.stop()
        self.poll()
        self.receive(extended(flags=0, limits=1))
        page.cmd_home()
        page._on_frame_written(CommandBuilder.home())
        self.receive(pack_frame(0xF2, bytes([1, 0])))
        self.poll(2, platform=3)
        self.receive(extended(flags=0, status=1, limits=1))
        self.assertFalse(sent)
        self.poll(3)
        self.receive(extended(0, 0))
        disarm.assert_not_called()
        self.assertEqual(sent, [page.active_task])
        self.assertEqual(page.active_task.frame, CommandBuilder.move_abs(30, 50, 10))

    def test_config_ack_and_fresh_f1_allow_auto_dispatch(self):
        page = self.page
        self.ready()
        frame = CommandBuilder.set_motion_cfg(50, 300, 0.2, 1, 1)
        self.assertTrue(page._send_frame(frame, "配置"))
        sent, disarm = self.wait_for_move()
        page._on_frame_written(frame)
        self.receive(extended())
        self.receive(pack_frame(0xF2, bytes([10, 0])))
        self.assertFalse(sent)
        self.receive(extended())
        disarm.assert_not_called()
        self.assertEqual(sent, [page.active_task])
        self.assertIsNotNone(page.active_task)

    def test_fence_clear_after_manual_review_keeps_rest_of_queue_paused(self):
        self.ready()
        page = self.page
        task = page.submit_move(100, 100, 10)
        sent, disarm = self.wait_for_move()
        page._on_frame_written(task.frame)
        self.receive(pack_frame(0xF2, bytes([2, 5])))
        self.poll(2)
        self.receive(extended(35, 35, flags=3))
        self.assertIs(page.unresolved, task)
        self.assertTrue(page._motion_block(11))
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
            page.manual_reconcile()
        self.assertFalse(page._motion_block(11))
        page.cmd_clear_error()
        self.worker.send_bytes.assert_called_with(CommandBuilder.clear_error())
        page._on_frame_written(CommandBuilder.clear_error())
        self.receive(pack_frame(0xF2, bytes([11, 0])))
        self.receive(extended(35, 35))
        self.assertFalse(page.move_block_reason())
        disarm.assert_called()
        self.assertFalse(sent)
        self.receive(extended(35, 35, limits=1))
        self.assertFalse(page._motion_block(1))

    def test_submitted_program_is_drawn_from_the_latest_position(self):
        self.ready()
        path = MotionPath.polyline(((30, 40), (35, 50), (40, 30), (30, 40)), 10)
        self.page.submit_path(path, "测试")
        self.assertTrue(self.page.canvas.has_approach)
        self.assertEqual(self.page.canvas.preview_pts, [(10, 20), (30, 40), (35, 50), (40, 30), (30, 40)])
        self.assertEqual(self.page.canvas.target_pt, path.endpoint)
        self.page.cmd_stop()
        self.assertFalse(self.page.canvas.preview_pts)
        self.assertFalse(self.page.canvas.has_approach)

    def test_new_session_cannot_complete_pending_task(self):
        task = self.accept()
        self.poll(1, session=22, task_id=1, state=2, segment=2)
        self.receive(extended(x=150, y=100))
        self.assertIs(self.page.unresolved, task)
        self.assertEqual(self.page.motion_state, MotionState.ERROR)
        self.poll(2, session=22, task_id=2, state=1)
        with patch("PySide6.QtWidgets.QMessageBox.warning") as warning:
            self.page.manual_reconcile()
            warning.assert_called_once()
        self.assertIs(self.page.unresolved, task)

    def test_no_pre_submission_idle_snapshot_can_clear_a_lost_receipt(self):
        self.ready()
        page = self.page
        task = page.submit_path(PATH, "超时")
        page._on_frame_written(task.frame)
        page._on_task_timeout()
        self.assertIs(page.unresolved, task)
        self.assertFalse(page._stopped_for_review())
        self.receive(extended())
        self.assertFalse(page._stopped_for_review())
        self.poll(2)
        self.assertFalse(page._stopped_for_review())
        self.receive(extended())
        self.assertTrue(page._stopped_for_review())

    def test_terminal_query_does_not_release_wrong_endpoint(self):
        task = self.accept()
        self.poll(3, task_id=1, state=2, segment=2)
        self.receive(extended(x=150.06, y=100))
        self.assertEqual(task.state, "待核实")
        self.assertTrue(self.page.path_block_reason())
        self.receive(extended(x=150.04, y=100))
        self.assertIsNone(self.page.unresolved)
        self.assertEqual(task.state, "已完成")

    def test_retired_command_cannot_bypass_idle_or_acknowledge_a_write(self):
        self.ready()
        page = self.page
        self.assertEqual(page.motion_tabs.tabText(page.motion_tabs.indexOf(page.advanced)), "平台设置")
        for values in ((5, -3), (0, 0)):
            frame = pack_frame(0x08, struct.pack("<ff", *values))
            self.assertFalse(page._send_frame(frame, "旧指令"))
        self.worker.send_bytes.assert_not_called()
        page.cmd_home()
        page._on_frame_written(CommandBuilder.home())
        before = page.monitor.ack.text()
        self.receive(pack_frame(0xF2, bytes([8, 0])))
        self.receive(extended())
        self.assertTrue(page.path_block_reason())
        self.assertEqual(page.monitor.ack.text(), before)
        self.receive(pack_frame(0xF2, bytes([1, 0])))
        self.receive(extended())
        self.assertFalse(page.path_block_reason())

    def test_reserved_feedback_blocks_writes_and_keeps_estop_available(self):
        self.ready()
        page, send = self.page, self.worker.send_bytes
        disarm = Mock()
        page.disarm_requested.connect(disarm)
        for seq, platform, flags, status in ((2, 0, 5, 0), (3, 0, 1, 4), (4, 2, 1, 0)):
            with self.subTest(platform=platform, flags=flags, status=status):
                disarm.reset_mock()
                self.poll(seq, platform=platform)
                self.receive(extended(flags=flags, status=status))
                disarm.assert_called()
                self.assertEqual(page.motion_state, MotionState.NOT_READY)
                send.reset_mock()
                page.cmd_home()
                page.cmd_clear_error()
                self.assertIsNone(page.submit_path(PATH, "路径"))
                self.assertIsNone(page.submit_move(30, 40, 15))
                self.assertFalse(page.advanced.apply_limits.isEnabled())
                self.assertFalse(page.advanced.apply_motion.isEnabled())
                send.assert_not_called()
        self.poll(5)
        self.assertTrue(page.path_block_reason())  # 旧模式期间的空闲 F1 不可复用。
        self.receive(extended())
        self.assertFalse(page.path_block_reason())
        self.receive(extended(flags=5))
        self.assertTrue(page.path_block_reason())
        page.cmd_stop()
        send.assert_called_with(CommandBuilder.stop())

    def test_reserved_basic_status_and_old_error_code_revoke_readiness(self):
        self.ready()
        page = self.page
        disarm = Mock()
        page.disarm_requested.connect(disarm)
        for status, error in ((4, 0), (0, 7)):
            with self.subTest(status=status, error=error):
                self.receive(extended())
                disarm.reset_mock()
                self.receive(pack_frame(0xF0, struct.pack("<ffBB", 10, 20, status, error)))
                disarm.assert_called()
                self.assertIsNone(page.stage_status)
                self.assertTrue(page.path_block_reason())
                self.assertIsNone(page.submit_move(12, 34, 8))
        self.receive(extended(error=7))
        self.assertEqual(page.motion_state, MotionState.ERROR)
        self.assertIn("0x07", page.monitor.error.text())
        self.assertIsNone(page.submit_path(PATH, "无效状态"))
        self.assertIsNone(page.submit_move(12, 34, 8))
        self.worker.send_bytes.assert_not_called()

    def test_axis_feedback_and_point_speed_remain_independent_of_reserved_mode(self):
        self.ready()
        page = self.page
        task = page.submit_move(12, 25, 18)
        self.assertEqual(task.frame, CommandBuilder.move_abs(12, 25, 18))
        page._on_frame_written(task.frame)
        self.receive(pack_frame(0xF2, bytes([2, 0])))
        self.poll(2, platform=1, axes=(1, 2))
        self.receive(extended(11, 23, vx=3.5, vy=4.25, status=3))
        self.assertEqual(task.state, "执行中")
        self.assertEqual((page.monitor.vx.text(), page.monitor.vy.text()), ("3.50", "4.25"))
        self.assertIn("点位", page.monitor.state.text())
        self.poll(3)
        self.receive(extended(12, 25))
        self.assertEqual(task.state, "已完成")
