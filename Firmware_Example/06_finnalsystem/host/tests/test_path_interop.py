"""Exercise the Python encoder and decoder against the native STM32 simulator."""

import os
from pathlib import Path
import struct
import subprocess
import unittest

import numpy as np

from basic_xy_host.protocol import (
    CommandBuilder, MotionPath, pack_frame, parse_ack_payload, parse_control_payload,
    parse_ext_status_payload, parse_status_payload, unpack_frame,
)
from host_app.ink.shape_packet import ShapePacket
from host_app.ink.shapes import Recognition, recognize


NATIVE = Path(__file__).resolve().parents[2] / "stm32_firmware" / "build" / "native"
NAME = "test_xy_motion.exe" if os.name == "nt" else "test_xy_motion"
SIMULATOR = next((d / NAME for d in (NATIVE, NATIVE / "Debug") if (d / NAME).is_file()), None)


def sampled_circle(angle, clockwise, radius):
    sweep = np.linspace(0, -360 if clockwise else 360, 257)
    theta = np.deg2rad(angle + sweep)
    # Pen coordinates are deliberately unrelated to the platform center.
    points = (37.5, -25.25) + radius * np.column_stack((np.cos(theta), np.sin(theta)))
    points[-1] = points[0]
    return recognize(points)


@unittest.skipUnless(SIMULATOR, "Build the native STM32 tests first to run cross-endpoint checks")
class PathInteropTests(unittest.TestCase):
    def exchange(self, frames):
        result = subprocess.run(
            [str(SIMULATOR), "--frames"], input="".join(f.hex() + "\n" for f in frames),
            capture_output=True, text=True, check=True, timeout=30,
        )
        replies = [unpack_frame(bytes.fromhex(line)) for line in result.stdout.splitlines()]
        self.assertEqual(len(replies), len(frames))
        return replies

    def test_home_without_switches_reports_latched_fault_and_stops_both_axes(self):
        # None of the virtual switches is asserted. With a 1 mm/s cap the fast
        # search must reach its travel guard instead of timing out at nominal speed.
        replies = self.exchange([
            CommandBuilder.set_motion_cfg(1, 10, 0.1, -1, -1), CommandBuilder.home(),
            CommandBuilder.query_status(), CommandBuilder.query_ext_status(),
            CommandBuilder.clear_error(), CommandBuilder.query_ext_status(),
        ])
        self.assertEqual([cmd for cmd, _ in replies], [0xF2, 0xF2, 0xF0, 0xF1, 0xF2, 0xF1])
        self.assertEqual(parse_ack_payload(replies[0][1]), (0x0A, 0))
        self.assertEqual(parse_ack_payload(replies[1][1]), (0x01, 0))
        basic = parse_status_payload(replies[2][1])
        st = parse_ext_status_payload(replies[3][1])
        self.assertEqual((basic.status, basic.error, st.status, st.error), (255, 0x22, 255, 0x22))
        self.assertEqual(st.error_text, "X轴快寻超程，未找到负限位")
        self.assertEqual((st.homed, st.vx, st.vy, st.queue_used), (False, 0, 0, 0))
        self.assertAlmostEqual(st.x, -212, places=3)
        self.assertEqual(parse_ack_payload(replies[4][1]), (0x0B, 0))
        after = parse_ext_status_payload(replies[5][1])
        self.assertEqual((after.status, after.error, after.homed, after.ready), (0, 0, False, False))

    def test_legacy_speed_frames_are_rejected_without_changing_telemetry(self):
        status = CommandBuilder.query_ext_status()
        frames = [status, pack_frame(8, struct.pack("<ff", 5, -3)), status,
                  pack_frame(8, bytes(8)), status]
        replies = self.exchange(frames)
        self.assertEqual([cmd for cmd, _ in replies], [0xF1, 0xF2, 0xF1, 0xF2, 0xF1])
        for _, data in replies[1::2]:
            self.assertEqual(parse_ack_payload(data), (0x08, 0x09))
        for _, data in replies[::2]:
            self.assertEqual(data, replies[0][1])
            self.assertTrue(parse_ext_status_payload(data).ready)

    def test_bare_interpolation_starts_only_at_the_commanded_start(self):
        status = CommandBuilder.query_ext_status()
        line = CommandBuilder.line_interp(10, 20, 30, 40, 15)
        arc = CommandBuilder.arc_interp(20, 40, 10, 0, 90, False, 5)
        cases = (
            (line, 0x0C, (0, 0)),
            (arc, 0x0C, (0, 0)),
            (CommandBuilder.move_abs(10, 20, 10), 0, (10, 20)),
            (line, 0, (30, 40)),
            (arc, 0, (20, 50)),
        )
        replies = self.exchange([frame for command, _, _ in cases for frame in (command, status)])
        for i, (command, result, point) in enumerate(cases):
            ack, telemetry = replies[2 * i:2 * i + 2]
            self.assertEqual((ack[0], telemetry[0]), (0xF2, 0xF1))
            self.assertEqual(parse_ack_payload(ack[1]), (command[1], result))
            st = parse_ext_status_payload(telemetry[1])
            self.assertEqual((st.x, st.y, st.vx, st.vy), (*point, 0, 0))

    def test_invalid_paths_are_rejected_before_the_first_move(self):
        position = struct.pack("<Bff", 2, 30, 40)
        line = struct.pack("<Bff", 4, 10, 20)
        arc = struct.pack("<BfffffB", 5, 50, 50, 10, 0, 90, 0)  # Starts at (60, 50).
        # Copying a two-decimal display coordinate into 02 breaks arc continuity.
        path = ShapePacket.from_result(sampled_circle(37.125, True, 50)).path
        x, y = path.endpoint
        rounded = struct.pack("<Bff", 2, round(x, 2), round(y, 2))
        full_arc = struct.pack("<BfffffB", *path.segments[1])
        cases = ((position, 9), (line + position, 9), (position + position + line, 9),
                 (position + arc, 9), (arc, 0x0C), (rounded + full_arc, 9))
        frames = []
        for i, (records, _) in enumerate(cases, 1):
            header = struct.pack("<IIIH", 0x12345678, i, i, 10)
            frames.extend((pack_frame(0x11, header + records), CommandBuilder.query_ext_status()))
        replies = self.exchange(frames)
        for i, (_, error) in enumerate(cases):
            ack, telemetry = replies[2 * i:2 * i + 2]
            self.assertEqual((ack[0], telemetry[0]), (0xF3, 0xF1))
            report = parse_control_payload(ack[1])
            self.assertEqual((report.result, report.task_id, report.platform_mode), (error, 0, 0))
            st = parse_ext_status_payload(telemetry[1])
            self.assertEqual((st.x, st.y, st.vx, st.vy), (0, 0, 0, 0))

    def test_duplicate_task_cannot_change_winding_with_the_same_closed_endpoint(self):
        points = [(3, 5), (43, 35), (25, 59), (-15, 29), (3, 5)]
        forward = ShapePacket.from_result(recognize(points)).path
        reverse = ShapePacket.from_result(recognize(points[::-1])).path
        self.assertEqual(forward.endpoint, (89, 73))
        self.assertEqual(forward.endpoint, reverse.endpoint)
        self.assertNotEqual(forward.payload(), reverse.payload())
        frames = [
            CommandBuilder.submit_task(0x12345678, request, 1, path)
            for request, path in enumerate((forward, forward, reverse, forward), 1)
        ]
        replies = self.exchange(frames)
        for i, (command, data) in enumerate(replies, 1):
            self.assertEqual(command, 0xF3)
            report = parse_control_payload(data)
            self.assertEqual((report.request_id, report.task_id, report.result), (i, 1, 9 if i == 3 else 0))
            self.assertEqual((report.task_state, report.segment, report.segments),
                             (1, 1, 5) if i == 1 else (2, 5, 5))

    def test_recognized_circles_position_and_close_at_pen_down_in_all_quadrants(self):
        paths = []
        for angle, radius in ((37.125, 50), (136.25, 50), (222.5, 50), (313.75, 100)):
            for clockwise in (False, True):
                with self.subTest(angle=angle, clockwise=clockwise):
                    result = sampled_circle(angle, clockwise, radius)
                    self.assertEqual((result.kind, result.clockwise), ("circle", clockwise))
                    start = result.start_angle_deg
                    self.assertAlmostEqual(start % 360, angle, places=6)
                    path = ShapePacket.from_result(result).path
                    self.assertEqual(path, MotionPath.arc(100, 100, radius, start, start, clockwise, 10))
                    theta = np.deg2rad(angle)
                    expected = (100 + radius * np.cos(theta), 100 + radius * np.sin(theta))
                    self.assertEqual(path.segments[0], (2, *path.endpoint))
                    np.testing.assert_allclose(path.endpoint, expected, rtol=0, atol=0.00001)
                    self.assertEqual(path.segments[1][4], path.segments[1][5])
                    self.assertEqual(path.segments[1][-1], clockwise)
                    paths.append(path)
        # Each new angle needs 02. Reversing the stroke from the same point starts directly in 05.
        self.check_numbered_paths(paths)

    def test_equal_nonzero_angles_still_check_the_opposite_side_of_a_full_circle(self):
        # The approach from (0, 0) ends near (65, 65). Only the arc reaches (135, 135).
        limits = CommandBuilder.set_soft_limit(0, 200, 0, 200, keepout=(134, 134, 136, 136))
        for clockwise in (False, True):
            with self.subTest(clockwise=clockwise):
                path = ShapePacket.from_result(sampled_circle(225, clockwise, 50)).path
                submit = CommandBuilder.submit_task(0x12345678, 1, 1, path)
                ack, rejected, telemetry = self.exchange([limits, submit, CommandBuilder.query_ext_status()])
                self.assertEqual((ack[0], rejected[0], telemetry[0]), (0xF2, 0xF3, 0xF1))
                self.assertEqual(parse_ack_payload(ack[1]), (9, 0))
                report = parse_control_payload(rejected[1])
                self.assertEqual((report.result, report.task_id, report.platform_mode), (6, 0, 0))
                st = parse_ext_status_payload(telemetry[1])
                self.assertEqual((st.x, st.y, st.vx, st.vy), (0, 0, 0, 0))

    def test_generated_paths_and_live_firmware_replies(self):
        def polygon(points):
            return ShapePacket.from_result(recognize(points)).path

        square = polygon([(0, 0), (0, 200), (-200, 200), (-200, 0), (0, 0)])
        triangle = polygon([(10, 10), (-60, 45), (20, 85), (10, 10)])
        rectangle = polygon([(3, 5), (43, 35), (25, 59), (-15, 29), (3, 5)])
        next_corner = polygon([(43, 35), (25, 59), (-15, 29), (3, 5), (43, 35)])
        self.assertEqual(square.endpoint, (200, 0))
        self.assertEqual(triangle.endpoint[0], 120)
        self.assertAlmostEqual(triangle.endpoint[1], 63.33, places=4)
        self.assertEqual((rectangle.endpoint, next_corner.endpoint), ((89, 73), (129, 103)))
        circle_cw = Recognition("circle", "", size_a_mm=50, clockwise=True, start_angle_deg=0)
        circle_ccw = Recognition("circle", "", size_a_mm=50, clockwise=False, start_angle_deg=0)
        paths = (
            MotionPath.line(10, 10, 40, 20, 10),
            MotionPath.line(40, 20, 50, 30, 10),  # Already at the start of a line.
            ShapePacket.from_result(circle_cw).path,
            ShapePacket.from_result(circle_ccw).path,  # Already at the start of an arc.
            MotionPath.arc(50, 100, 100, 90, 120, False, 10),
            MotionPath.arc(150, 100, 100, -90, -60, False, 10),
            # Retain sub-millimetre interpolation coverage below the IMU's recognition threshold.
            MotionPath.polyline([(100, 100), (100.2, 100), (100.1, 100.173205), (100, 100)], 10),
            square, triangle, rectangle,
            rectangle,  # Already at the starting point.
            next_corner,  # Same center and outline, new first vertex.
        )
        self.check_numbered_paths(paths)

    def check_numbered_paths(self, paths):
        session = 0x12345678
        frames = []
        for number, path in enumerate(paths, 1):
            frames.extend((
                CommandBuilder.submit_task(session, 2 * number, number, path),
                CommandBuilder.query_control(2 * number + 1),
                CommandBuilder.query_ext_status(),
            ))
        replies = self.exchange(frames)
        for number, path in enumerate(paths, 1):
            with self.subTest(task_id=number):
                ack, terminal, telemetry = replies[(number - 1) * 3:number * 3]
                self.assertEqual([ack[0], terminal[0], telemetry[0]], [0xF3, 0xF3, 0xF1])
                first, second = path.segments[:2]
                self.assertEqual(first[0], 2)
                previous = paths[number - 2].endpoint if number > 1 else (0, 0)
                skip = first[1:] == previous
                segments = len(path.segments) - int(skip)
                started = parse_control_payload(ack[1])
                self.assertEqual((started.segment, started.platform_mode), (1, second[0] if skip else 1))
                finished = parse_control_payload(terminal[1])
                self.assertEqual((finished.platform_mode, finished.segment), (0, segments))
                for (_, payload), cmd, state in ((ack, 0x11, 1), (terminal, 0x0E, 2)):
                    status = parse_control_payload(payload)
                    self.assertEqual((status.session_id, status.request_id, status.task_id),
                                     (session, 2 * number + state - 1, number))
                    self.assertEqual((status.command, status.result, status.task_state, status.segments),
                                     (cmd, 0, state, segments))
                st = parse_ext_status_payload(telemetry[1])
                self.assertTrue(st.ready)
                self.assertEqual((st.vx, st.vy), (0, 0))
                for actual, expected in zip((st.x, st.y), path.endpoint):
                    self.assertLess(abs(actual - expected), 0.0005)
