"""Run the integrated window and its real serial worker against an in-memory J18."""
import os
import struct
import subprocess
import tempfile
import time
import unittest
from collections import deque
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QComboBox, QMessageBox

from basic_xy_host.protocol import CommandBuilder, PlatformStatus, pack_frame
from host_app.ink.shape_packet import ShapePacket
from host_app.ink.shapes import Recognition, recognize
from host_app.ink.xy_data import demo
from host_app.ui.fusion_window import FusionWindow
from .test_path_interop import SIMULATOR

STATUS = bytes.fromhex("AA F0 0A 00 00 20 41 00 00 A0 41 00 00 7A FF")


def extended(*, x=0, y=0, status=0, flags=1):
    return pack_frame(0xF1, struct.pack("<ffff6B", x, y, 0, 0, status, 0, 0, flags, 0, 32))


def square(side):
    return recognize([(0, 0), (side, 0), (side, -side), (0, -side), (0, 0)])


class IntegratedHost(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        ports = [
            SimpleNamespace(device="COM2", description="IMU"),
            SimpleNamespace(device="COM3", description="CDC", vid=0x483, pid=0x5740),
        ]
        self.enterContext(patch("serial.tools.list_ports.comports", return_value=ports))
        self.rx = deque()
        self.tx = []
        self.reply = extended()
        self.board = dict(session=0x11223344, task=0, state=0, seq=0, segments=0)
        self.suppress = set()
        self.reject = 0
        self.receipt = None
        self.wire = Mock(is_open=True, in_waiting=0)
        self.wire.write.side_effect = self.write
        self.wire.read.side_effect = self.read
        self.open = self.enterContext(patch("serial.Serial", return_value=self.wire))
        output = self.enterContext(tempfile.TemporaryDirectory())
        self.win = FusionWindow(Path(output))
        self.stage, self.panel = self.win.workspace, self.win.drawing
        self.win.timer.stop()
        self.win.show()
        self.win.activateWindow()
        self.app.processEvents()

    def tearDown(self):
        self.win.close()
        self.wait(lambda: not self.win.isVisible() and not self.stage.busy)

    def read(self, size):
        if self.rx:
            return self.rx.popleft()
        time.sleep(0.002)
        return b""

    def write(self, frame):
        self.tx.append(frame)
        b = self.board
        cmd = frame[1]
        if cmd == 7:
            self.rx.append(STATUS)
        elif cmd == 12 and self.reply is not None:
            self.rx.append(self.reply)
        elif cmd in (0x0E, 0x11):
            b["seq"] += 1
            result = 0
            if cmd == 0x11:
                session, request, task = struct.unpack_from("<III", frame, 3)
                result = self.reject if session == b["session"] else 9
                if not result:
                    offset, count = 17, 0
                    while offset < len(frame) - 2:
                        offset += {2: 9, 4: 9, 5: 22}[frame[offset]]
                        count += 1
                    b.update(task=task, state=1, segments=count)
            else:
                request, = struct.unpack_from("<I", frame, 3)
            moving = b["state"] == 1
            reply = pack_frame(0xF3, struct.pack(
                "<BBIIII9B", 2, cmd, request, b["session"], b["task"], b["seq"],
                result, b["state"], 0, 1 if moving else b["segments"], b["segments"],
                1 if moving else 0, 2, 2, 0x66,
            ))
            if cmd == 0x11:
                self.receipt = reply
            if cmd not in self.suppress:
                self.rx.append(reply)
        elif cmd in (1, 2, 3, 6, 9, 10, 11):
            if cmd == 6 and b["state"] == 1:
                b["state"] = 3
            self.rx.append(pack_frame(0xF2, bytes([cmd, 0])))
        return len(frame)

    def wait(self, condition):
        deadline = time.monotonic() + 3
        while not condition():
            self.app.processEvents()
            time.sleep(0.002)
            self.assertLess(time.monotonic(), deadline)

    def prepare_source(self, mode="serial"):
        self.win.reset_source(mode, "COM2" if mode == "serial" else mode)
        self.win.feed(demo(circle=True)[:400])
        self.win.update_ui()
        self.assertTrue(self.win.shape_mark.isEnabled())

    def connect_stage(self, *, ready=True, imu=True):
        if imu and self.win.mode != "serial":
            self.prepare_source()
        self.assertEqual(self.stage.cmb_port.currentData(), "COM3")
        self.stage.btn_connect.click()
        self.wait(lambda: self.stage.online)
        self.assertIn("COM3", self.win.stage_link.text())
        self.wait(lambda: CommandBuilder.query_ext_status() in self.tx)
        if ready:
            self.wait(lambda: self.stage.stage_status is not None and self.stage.control_status
                      and self.stage.stage_status.ready and not self.stage._need_new_f1)

    def capture(self):
        w = self.win
        count = len(self.panel.queue)
        w.shape_mark.click()
        self.assertTrue(w.shapes.drawing)
        rows = demo(circle=True)[400:900].copy()
        rows[:, 0] += w.last + 0.01 - rows[0, 0]
        w.feed(rows)
        w.update_ui()
        self.assertIsNone(w.shapes.completed)
        self.assertEqual(len(self.panel.queue), count)
        w.shape_mark.click()
        result = w.shapes.completed.result
        self.assertEqual(result.kind, "circle")
        if w.mode == "serial":
            self.assertEqual(len(self.panel.queue), count + 1)
            self.assertEqual(self.panel.queue[-1].packet, ShapePacket.from_result(result))
        return result

    def reports(self):
        return [frame for frame in self.tx if frame[1] == 0x11]

    def finish(self, task):
        x, y = task.endpoint
        self.reply = extended(x=x, y=y)
        self.board["state"] = 2
        self.wait(lambda: task.state == "已完成")

    def accept_first_with_another_waiting(self):
        self.connect_stage()
        self.panel.enqueue(Recognition("circle", "", size_a_mm=50, clockwise=True))
        self.panel.enqueue(square(100))
        self.wait(lambda: self.panel.queue[0].state == "执行中")
        self.assertEqual(len(self.reports()), 1)
        return self.panel.queue

    def assert_queue_stopped(self, outcome):
        previous = self.stage.stage_status
        self.wait(lambda: self.stage.stage_status is not None
                  and self.stage.stage_status is not previous and self.stage.stage_status.ready)
        self.assertFalse(self.panel.busy)
        self.assertTrue(self.panel.paused)
        self.assertEqual([job.state for job in self.panel.queue], [outcome, "待发送"])
        self.assertEqual(self.reports(), [self.panel.queue[0].task_frame])

    def test_live_stroke_blocks_other_motion_and_waits_for_split_ack(self):
        self.connect_stage()
        self.suppress.update((0x0E, 0x11))
        result = self.capture()
        item = self.panel.queue[0]
        self.wait(lambda: self.receipt and self.stage._task_timer.isActive())
        self.assertEqual(item.state, "等待回执")
        self.assertEqual(self.reports(), [item.task_frame])
        self.assertEqual(item.task_frame[15:-2], ShapePacket.from_result(result).path.payload())
        self.assertFalse(hasattr(self.stage, "cmd_report_shape"))
        self.stage.cmd_line_interp()
        self.stage.cmd_arc_interp()
        self.rx.append(pack_frame(0xF2, b"\x11\x00") + STATUS
                       + self.receipt[:-2] + bytes([self.receipt[-2] ^ 1, 255]))
        QTest.qWait(60)
        self.assertEqual(item.state, "等待回执")
        self.rx.extend([self.receipt[:2], self.receipt[2:]])
        self.wait(lambda: item.state == "执行中")
        self.suppress.clear()
        self.stage.cmd_home()
        self.stage.cmd_move_rel()
        self.stage.cmd_line_interp()
        self.stage.cmd_arc_interp()
        self.assertTrue(self.panel.busy)
        self.assertEqual(len(self.panel.queue), 6)
        self.assertEqual(self.panel.waiting_count, 5)
        self.assertEqual(len(self.reports()), 1)
        self.assertFalse(self.stage.btn_home.isEnabled())
        self.assertFalse(self.stage.advanced.apply_limits.isEnabled())
        self.assertFalse(self.stage.advanced.apply_motion.isEnabled())
        self.finish(item.task)
        self.wait(lambda: self.panel.queue[1].state == "执行中")
        self.assertEqual(item.state, "已完成")
        self.assertEqual(len(self.reports()), 2)
        self.assertTrue(all(frame[1] in (7, 12, 14, 17) for frame in self.tx))
        self.open.assert_called_once()

    def test_next_round_while_busy_is_sent_once_after_previous_path_finishes(self):
        self.connect_stage()
        self.capture()
        self.wait(lambda: self.panel.queue[0].state == "执行中")
        self.win.canvas_zero.click()
        self.assertTrue(self.panel.busy)
        self.assertTrue(self.win.shape_mark.isEnabled())
        self.capture()
        first, second = self.panel.queue
        self.assertEqual(second.state, "待发送")
        self.assertEqual(self.reports(), [first.task_frame])
        self.reply = extended(x=100 + first.packet.a / 100, y=100)
        self.wait(lambda: self.stage.stage_status is not None and self.stage.stage_status.y == 100)
        self.assertEqual(first.state, "执行中")
        self.assertEqual(len(self.reports()), 1)
        self.finish(first.task)
        self.wait(lambda: second.state == "执行中")
        self.assertEqual(self.reports(), [first.task_frame, second.task_frame])
        self.assertEqual(second.task_id, first.task_id + 1)
        self.finish(second.task)
        self.assertFalse(self.panel.paused)
        self.assertEqual(len(self.reports()), 2)

    def test_rejection_stops_automatic_dispatch_without_retry(self):
        self.connect_stage()
        self.reject = 9
        self.capture()
        self.panel.enqueue(square(100))
        self.wait(lambda: not self.panel.busy)
        self.assertEqual([item.state for item in self.panel.queue], ["拒收", "待发送"])
        self.assertIn("0x09", self.panel.history.toPlainText())
        self.assertTrue(self.panel.paused)
        self.assertEqual(len(self.reports()), 1)

    def test_idle_and_endpoint_cannot_replace_matching_terminal_f3(self):
        first, _ = self.accept_first_with_another_waiting()
        self.reply = extended(x=150, y=100)
        self.wait(lambda: self.stage.stage_status is not None and self.stage.stage_status.x == 150)
        self.assertEqual(first.state, "执行中")
        self.assertEqual(len(self.reports()), 1)

    def test_accepted_path_stopping_away_from_expected_target_halts_queue(self):
        self.accept_first_with_another_waiting()
        self.reply = extended(x=145, y=100)  # A 50 mm circle must end at X=150.
        self.board["state"] = 2
        self.wait(lambda: not self.panel.busy)
        self.assert_queue_stopped("待核实")

    def test_emergency_during_motion_does_not_resume_on_next_idle_poll(self):
        self.accept_first_with_another_waiting()
        self.win.emergency()
        self.wait(lambda: CommandBuilder.stop() in self.tx)
        self.wait(lambda: self.panel.queue[0].state == "已中断")
        self.assert_queue_stopped("已中断")
        self.assertFalse(hasattr(self.stage, "btn_shape"))

    def test_disabling_status_polling_interrupts_automatic_dispatch(self):
        self.accept_first_with_another_waiting()
        self.stage.chk_auto_poll.click()
        self.assertIsNone(self.stage.stage_status)
        self.assertTrue(self.stage.path_block_reason())
        self.stage.chk_auto_poll.click()
        self.wait(lambda: self.stage.stage_status is not None and self.stage.stage_status.ready)
        self.assert_queue_stopped("待核实")

    def test_late_ack_does_not_revive_timed_out_command(self):
        self.connect_stage()
        self.suppress.add(0x11)
        self.stage._task_timer.setInterval(40)
        self.panel.enqueue(square(100))
        self.wait(lambda: self.panel.queue[0].state == "待核实")
        self.rx.append(self.receipt)
        QTest.qWait(60)
        self.assertTrue(self.panel.paused)
        self.assertFalse(self.panel.busy)
        self.assertEqual(self.panel.queue[0].state, "待核实")
        self.assertEqual(self.reports(), [self.panel.queue[0].task_frame])

    def test_disconnect_disarms_reporting_and_keeps_unresolved_command(self):
        self.connect_stage()
        job = self.panel.enqueue(recognize([(5, 20), (85, 5), (-15, 65), (5, 20)]))
        self.wait(lambda: job.state == "执行中")
        self.stage.btn_connect.click()
        self.wait(lambda: not self.stage.busy)
        self.assertFalse(self.panel.busy)
        self.assertTrue(self.panel.paused)
        self.assertEqual(job.state, "待核实")
        self.assertEqual(len(self.reports()), 1)

    def test_preview_never_writes_to_an_armed_port(self):
        self.connect_stage()
        for mode in ("demo", "csv"):
            self.prepare_source(mode)
            self.capture()
            self.win.finish_source("结束")
            self.assertFalse(self.panel.queue)
            self.assertFalse(self.panel.paused)
            self.assertTrue(self.panel.command.text().startswith("路径预览 "))
        self.stage._on_preview_line()
        self.stage._on_preview_arc()
        QTest.qWait(50)
        self.assertTrue(all(frame[1] in (7, 12, 14) for frame in self.tx))

    def test_separate_ports_and_safe_shortcuts(self):
        self.win.reset_source("serial", "COM2")
        self.stage._connect_serial("com2")
        self.open.assert_not_called()
        self.assertLess(self.win.port.findData("COM3"), 0)
        self.connect_stage()
        self.wait(lambda: not self.stage.path_block_reason())
        QTest.keyClick(self.win, Qt.Key_H)
        self.wait(lambda: CommandBuilder.home() in self.tx)
        QTest.keyClick(self.win, Qt.Key_Escape)
        self.wait(lambda: self.tx.count(CommandBuilder.stop()) == 1)
        self.win.show_tools(1)
        self.app.processEvents()
        QTest.keyClick(self.win.imu_tools, Qt.Key_Escape)
        self.wait(lambda: self.tx.count(CommandBuilder.stop()) == 2)
        self.assertEqual(self.tx.count(CommandBuilder.home()), 1)

    def test_single_workspace_fifo_preserves_active_item_when_clearing(self):
        self.assertFalse(self.panel.findChildren(QComboBox))
        for attr in ("auto_draw", "send_button", "send_all_button"):
            self.assertFalse(hasattr(self.panel, attr))
        self.connect_stage()
        self.capture()
        self.panel.enqueue(square(50))
        first, second = self.panel.queue
        self.wait(lambda: first.state == "执行中")
        self.assertEqual(second.state, "待发送")
        self.assertEqual(self.reports(), [first.task_frame])
        self.panel.queue_list.setCurrentRow(0)
        self.panel.delete_button.click()
        self.assertEqual(len(self.panel.queue), 2)
        self.panel.clear_button.click()
        self.assertEqual(self.panel.queue, [first])
        self.stage.cmd_arc_interp()
        self.finish(first.task)
        self.wait(lambda: self.panel.queue[-1].state == "执行中")
        self.assertEqual(self.reports(), [first.task_frame, self.panel.queue[-1].task_frame])
        self.open.assert_called_once()
        self.assertEqual(self.open.call_args.kwargs["port"], "COM3")

    def test_recovery_requires_explicit_confirmation_and_skips_interrupted_job(self):
        first, second = self.accept_first_with_another_waiting()
        self.win.emergency()
        self.wait(lambda: first.state == "已中断")
        self.wait(self.panel.resume_button.isEnabled)
        with patch.object(QMessageBox, "question", return_value=QMessageBox.No) as prompt:
            self.panel.resume_button.click()
            prompt.assert_called_once()
        self.assertTrue(self.panel.paused)
        self.assertEqual(self.reports(), [first.task_frame])
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
            self.panel.resume_button.click()
        self.wait(lambda: second.state == "执行中")
        self.assertEqual(self.reports(), [first.task_frame, second.task_frame])

    def test_f0_only_or_unhomed_status_blocks_sending_until_first_home(self):
        self.reply = None
        self.connect_stage(ready=False)
        self.capture()
        self.assertTrue(self.stage.online)
        self.assertTrue(self.stage.path_block_reason())
        self.reply = extended(flags=0)
        self.rx.append(self.reply)
        self.wait(lambda: self.stage.stage_status is not None)
        self.assertFalse(self.stage.stage_status.homed)
        self.assertTrue(self.stage.path_block_reason())
        self.assertFalse(self.reports())
        self.wait(self.stage.btn_home.isEnabled)
        self.stage.btn_home.click()
        self.wait(lambda: CommandBuilder.home() in self.tx)
        self.reply = extended()
        self.wait(lambda: self.panel.queue[0].state == "执行中")
        self.assertEqual(len(self.reports()), 1)

    def test_usb_port_selection_does_not_substitute_an_adapter(self):
        adapter = SimpleNamespace(device="COM4", description="CH340", vid=0x1A86, pid=0x7523)
        self.stage.populate([adapter])
        self.assertFalse(self.stage.cmb_port.currentData())
        self.assertLess(self.stage.cmb_port.findData("COM4"), 0)
        unknown = SimpleNamespace(device="COM7", description="USB Serial Device")
        self.stage.populate([adapter, unknown])
        self.assertIsNone(self.stage.cmb_port.currentData())
        self.assertEqual(self.stage.cmb_port.itemData(0), "COM7")
        self.open.assert_not_called()

    def test_stop_disarms_auto_drawing(self):
        self.win.emergency()
        self.assertIn("无法发送急停", self.win.note.text())
        self.connect_stage()
        self.stage.cmd_stop()
        self.assertTrue(self.panel.paused)
        self.capture()
        self.wait(lambda: CommandBuilder.stop() in self.tx)
        self.assertEqual(self.panel.queue[0].state, "待发送")
        self.assertFalse(self.reports())

    def test_imu_gap_calibration_zero_and_disconnect_leave_queued_jobs_intact(self):
        w = self.win
        first, second = self.accept_first_with_another_waiting()
        for action in (w.zero_position, w.request_calibration,
                       lambda: w.interrupt("模拟断流"), lambda: w.finish_source("已断开")):
            with self.subTest(action=action):
                self.prepare_source()
                action()
                self.assertFalse(self.panel.paused)
                self.assertEqual(self.reports(), [first.task_frame])
        self.finish(first.task)
        self.wait(lambda: second.state == "执行中")
        self.assertEqual(len(self.reports()), 2)

    def test_stage_reconnect_does_not_rearm_drawing(self):
        self.connect_stage()
        self.stage.btn_connect.click()
        self.wait(lambda: not self.stage.busy)
        self.connect_stage()
        self.capture()
        self.assertEqual(self.panel.queue[0].state, "待发送")
        self.assertFalse(self.reports())

    def test_use_current_position_preserves_individual_pulses(self):
        self.reply = extended(x=12.000625, y=15.003125)
        self.connect_stage(imu=False)
        self.stage.btn_use_curr.click()
        self.stage._on_preview_line()
        self.assertFalse(self.stage.canvas.has_approach)
        self.stage.queue_buttons[2].click()
        self.wait(lambda: self.reports())
        frame = self.reports()[0]
        self.assertEqual(frame[17], 2)
        self.assertEqual(frame[18:26], self.reply[3:11])
        self.assertIn("起点 (12.000625, 15.003125)", self.panel.queue[0].parameters)
        self.finish(self.panel.queue[0].task)

    def test_mixed_input_fifo_uses_one_active_task_and_frozen_parameters(self):
        self.connect_stage()
        self.stage.queue_buttons[2].click()
        self.wait(lambda: self.panel.queue[0].state == "执行中")
        self.capture()
        self.stage.queue_buttons[3].click()
        line, circle, arc = self.panel.queue
        self.stage.spn_arc_r.setValue(25)
        self.assertEqual(arc.path.segments[1][3], 35)
        self.assertEqual([s[0] for s in line.path.segments], [2, 4])
        self.assertEqual([s[0] for s in circle.path.segments], [2, 5])
        self.assertEqual([s[0] for s in arc.path.segments], [2, 5])
        self.assertEqual(self.reports(), [line.task_frame])
        self.assertEqual([circle.state, arc.state], ["待发送", "待发送"])
        self.stage.cmd_home()
        self.stage.cmd_clear_error()
        self.finish(line.task)
        self.wait(lambda: circle.state == "执行中")
        self.assertEqual(self.reports(), [line.task_frame, circle.task_frame])
        self.finish(circle.task)
        self.wait(lambda: arc.state == "执行中")
        self.finish(arc.task)
        self.assertEqual([job.task_id for job in self.panel.queue], [1, 2, 3])
        self.assertEqual([f[1] for f in self.tx if f[1] not in (7, 12, 14)], [17, 17, 17])

    def test_point_to_point_queue_uses_dispatch_position_and_needs_actual_completion(self):
        self.connect_stage(imu=False)
        self.assertFalse(self.win.mode)
        self.stage.queue_buttons[0].click()
        self.stage.queue_buttons[1].click()
        self.stage.queue_buttons[2].click()
        absolute, relative, line = self.panel.queue
        self.wait(lambda: absolute.state == "执行中")
        self.assertEqual(absolute.task.endpoint, (50, 50))
        self.assertFalse(self.reports())
        self.reply = extended(x=23, y=24, status=PlatformStatus.MANUAL)
        self.wait(lambda: self.stage.stage_status and self.stage.stage_status.x == 23)
        self.assertEqual(relative.state, "待发送")
        self.reply = extended(x=50, y=50)
        self.wait(lambda: relative.state == "执行中")
        self.assertEqual(relative.task.endpoint, (60, 50))
        self.assertEqual(absolute.state, "已完成")
        self.assertFalse(self.reports())
        self.reply = extended(x=60, y=50)
        self.wait(lambda: line.state == "执行中")
        self.assertEqual(relative.state, "已完成")
        self.assertEqual([f[1] for f in self.tx if f[1] not in (7, 12, 14)], [2, 3, 17])
        self.finish(line.task)

    def test_platform_settings_have_no_hold_control_or_speed_frames(self):
        self.connect_stage()
        tabs, settings = self.stage.motion_tabs, self.stage.advanced
        self.assertEqual(tabs.tabText(4), "平台设置")
        tabs.setCurrentIndex(4)
        self.assertFalse(hasattr(settings, "hold"))
        self.assertEqual([settings.selector.itemText(i) for i in range(settings.selector.count())],
                         ["软限位与禁区 (09)", "运动参数 (0A)"])
        self.wait(settings.apply_limits.isEnabled)
        settings.selector.setCurrentIndex(1)
        self.assertTrue(settings.apply_motion.isEnabled())
        self.capture()
        self.wait(lambda: self.panel.queue[0].state == "执行中")
        self.assertFalse(settings.apply_motion.isEnabled())
        for index in range(tabs.count()):
            tabs.setCurrentIndex(index)
            self.app.processEvents()
        self.assertEqual(len(self.reports()), 1)
        self.assertNotIn(0x08, [frame[1] for frame in self.tx])

    def test_no_imu_required_for_first_connection_with_prepared_jobs(self):
        self.stage.cmd_arc_interp()
        self.assertEqual(self.panel.waiting_count, 1)
        self.assertFalse(self.tx)
        self.connect_stage(imu=False)
        self.wait(lambda: self.panel.queue[0].state == "执行中")
        self.assertFalse(self.win.mode)
        self.assertEqual(len(self.reports()), 1)

    @unittest.skipUnless(SIMULATOR, "Build the STM32 native test executable first")
    def test_whole_workspace_fifo_against_native_stm32(self):
        # Route the serial worker's actual frames to xusb and the production motion
        # state machines. Virtual time advances between requests, without hardware.
        with subprocess.Popen(
            [str(SIMULATOR), "--frames"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            text=True, bufsize=1,
        ) as device:
            def native_write(frame):
                self.tx.append(frame)
                device.stdin.write(frame.hex() + "\n")
                device.stdin.flush()
                response = device.stdout.readline()
                if not response:
                    raise OSError("Native device stopped unexpectedly")
                self.rx.append(bytes.fromhex(response))
                return len(frame)

            self.wire.write.side_effect = native_write
            try:
                self.prepare_source()
                self.stage.cmd_move_abs()
                self.capture()
                self.stage.spn_rel_dx.setValue(-15)
                self.stage.spn_rel_dy.setValue(5)
                self.stage.cmd_move_rel()
                rectangle = self.panel.enqueue(recognize([(3, 5), (43, 35), (25, 59), (-15, 29), (3, 5)]))
                triangle = self.panel.enqueue(recognize([(5, 20), (85, 5), (-15, 65), (5, 20)]))
                self.stage.cmd_arc_interp()
                self.stage.cmd_line_interp()
                self.assertEqual(self.panel.waiting_count, 7)
                self.connect_stage()
                for job in self.panel.queue:
                    self.wait(lambda: job.state == "已完成")
                self.assertEqual([f[1] for f in self.tx if f[1] not in (7, 12, 14)],
                                 [2, 17, 3, 17, 17, 17, 17])
                # Each approach stays inside its numbered task, with no standalone move inserted.
                self.assertEqual([(f[17], f[26]) for f in self.reports()],
                                 [(2, 5), (2, 4), (2, 4), (2, 5), (2, 4)])
                self.assertEqual([j.task_id for j in self.panel.queue], [None, 1, None, 2, 3, 4, 5])
                self.assertEqual(rectangle.task.endpoint, (89, 73))
                self.assertEqual(triangle.task.endpoint, (80, 90))
                for job in (rectangle, triangle):
                    self.assertEqual(struct.unpack_from("<Bff", job.task_frame, 17),
                                     (2, *job.task.endpoint))
                self.assertEqual((len(rectangle.task_frame), len(triangle.task_frame)), (64, 55))
                self.assertEqual(self.reports()[1:3], [rectangle.task_frame, triangle.task_frame])
                self.assertAlmostEqual(self.panel.queue[2].task.endpoint[0],
                                       self.panel.queue[1].task.endpoint[0] - 15, places=2)
                self.assertAlmostEqual(self.stage.stage_status.x, 140, places=2)
                self.assertAlmostEqual(self.stage.stage_status.y, 120, places=2)
                self.assertFalse(self.panel.paused)
            finally:
                self.stage._disconnect_serial()
                self.wait(lambda: not self.stage.busy)

    def test_missing_v2_or_legacy_replies_never_grant_motion(self):
        self.suppress.add(0x0E)
        self.connect_stage(ready=False)
        self.capture()
        self.rx.append(pack_frame(0xF2, b"\x0e\x09"))
        self.wait(lambda: self.stage.stage_status is not None and self.stage.stage_status.ready)
        self.assertTrue(self.stage.path_block_reason())
        self.stage.cmd_move_abs()
        self.stage.cmd_line_interp()
        self.stage.cmd_home()
        QTest.qWait(60)
        self.assertTrue(all(frame[1] in (7, 12, 14) for frame in self.tx))
        self.suppress.clear()
        self.wait(lambda: self.panel.queue[0].state == "执行中")
        self.assertEqual(len(self.reports()), 1)

    def test_lost_task_receipt_reconciles_without_repeat(self):
        self.connect_stage()
        self.suppress.add(0x11)
        self.stage._task_timer.setInterval(80)
        self.capture()
        self.panel.enqueue(square(50))
        first, second = self.panel.queue
        self.wait(lambda: self.stage.unresolved is not None)
        self.assertTrue(self.panel.paused)
        self.stage.cmd_line_interp()
        self.finish(first.task)
        self.assertIsNone(self.stage.unresolved)
        self.assertEqual((first.state, second.state), ("已完成", "待发送"))
        self.assertTrue(self.panel.paused)
        self.assertEqual(self.reports(), [first.task_frame])

    def test_device_reboot_never_releases_a_numbered_task(self):
        self.connect_stage()
        self.capture()
        self.wait(lambda: self.panel.queue[0].state == "执行中")
        self.board.update(session=123, task=0, state=0, seq=0, segments=0)
        self.wait(lambda: self.stage.unresolved is not None)
        self.wait(self.stage._stopped_for_review)
        self.assertTrue(self.panel.paused)
        self.stage.cmd_move_abs()
        self.assertFalse(any(f[1] in (2, 13) for f in self.tx))
        self.assertEqual(len(self.reports()), 1)
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
            self.stage.control_bar.reconcile.click()
        self.assertIsNone(self.stage.unresolved)
        self.assertTrue(self.panel.paused)
        self.assertEqual(self.panel.queue[0].state, "人工已核实")
