"""Offline wire-format and consistency checks for J18 control and motion commands."""

import struct
import unittest

from basic_xy_host.protocol import (
    CommandBuilder, CommandType, FrameStreamParser, MotionPath, pack_frame, parse_control_payload, unpack_frame,
)


class ControlProtocolTests(unittest.TestCase):
    def test_control_requests_use_little_endian_ids(self):
        self.assertEqual(unpack_frame(CommandBuilder.query_control(0x12003456)),
                         (0x0E, bytes.fromhex("56 34 00 12")))
        path = MotionPath.line(10, 20, 30, 40, 15)
        task = CommandBuilder.submit_task(0xFFAA, 1, 0xFFFFFFFF, path)
        self.assertEqual(unpack_frame(task), (
            0x11, bytes.fromhex("AA FF 00 00 01 00 00 00 FF FF FF FF 0F 00 "
                                "02 00 00 20 41 00 00 A0 41 04 00 00 F0 41 00 00 20 42"),
        ))

    def test_invalid_commands_never_pack(self):
        path = MotionPath.line(20, 30, 100, 50, 1)
        for bad in (0, -1, 2**32, True, 1.0, "1"):
            with self.assertRaises(ValueError):
                CommandBuilder.query_control(bad)
            for ids in ((bad, 1, 1), (1, bad, 1), (1, 1, bad)):
                with self.subTest(ids=ids), self.assertRaises(ValueError):
                    CommandBuilder.submit_task(*ids, path)
        for invalid in (None, 5, path.payload(), path.segments):
            with self.assertRaises(ValueError):
                CommandBuilder.submit_task(1, 1, 1, invalid)

    def test_control_response_keeps_previous_task_on_rejection(self):
        # Submission rejected as busy. The running task and its segment are unchanged.
        data = bytes.fromhex(
            "02 11 78 56 34 12 AA FF 00 00 02 00 00 00 FF FF FF FF "
            "0B 01 00 03 05 04 02 02 65"
        )
        raw = pack_frame(0xF3, data)
        parser = FrameStreamParser(responses_only=True)
        self.assertEqual(parser.feed(b"\xaa\xf3\x30" + raw[:12]), [])
        self.assertEqual(parser.feed(raw[12:]), [(0xF3, data, raw)])
        st = parse_control_payload(data)
        self.assertEqual((st.request_id, st.session_id, st.sequence), (0x12345678, 0xFFAA, 0xFFFFFFFF))
        self.assertEqual((st.command, st.result, st.task_id, st.task_state), (0x11, 11, 2, 1))
        self.assertEqual((st.version, len(data)), (2, 27))
        self.assertEqual((st.segment, st.segments, st.home_x, st.home_y), (3, 5, 5, 6))
        self.assertEqual((st.platform_mode, st.x_mode, st.y_mode), (4, 2, 2))

    def test_invalid_control_response_cannot_authorize_motion(self):
        valid = struct.pack("<BBIIII9B", 2, 0x0E, 1, 2, 0, 3, *([0] * 9))
        self.assertEqual(parse_control_payload(valid).task_state, 0)
        for bad in (valid[:-1], valid + b"\x00"):
            with self.assertRaises(ValueError):
                parse_control_payload(bad)
        for offset, value in (
            (0, 1), (1, 1), (2, 0), (6, 0), (10, 1), (18, 255), (19, 5),
            (20, 1), (21, 1), (22, 1), (23, 8), (24, 4), (25, 4),
            (26, 0x70), (26, 0x07),
        ):
            bad = bytearray(valid)
            bad[offset] = value
            with self.subTest(offset=offset, value=value), self.assertRaises(ValueError):
                parse_control_payload(bad)
        for task in ((1, 0, 0, 5), (2, 0, 1, 5), (1, 0, 3, 2), (1, 0, 3, 6), (2, 9, 3, 3)):
            data = struct.pack("<BBIIII9B", 2, 0x0E, 1, 2, 1, 3, 0, *task, 0, 0, 0, 0)
            with self.subTest(task=task), self.assertRaises(ValueError):
                parse_control_payload(data)

    def test_f3_rejects_homing_codes_in_both_result_fields(self):
        for base in (0x20, 0x30):
            for code in range(base, base + 11):
                for command, result, task_error in ((0x11, code, 0), (0x0E, 0, code)):
                    data = struct.pack(
                        "<BBIIII9B", 2, command, 78, 3, 9, 12,
                        result, 4, task_error, 1, 2, 7, 3, 3, 0,
                    )
                    with self.subTest(code=code, command=command), self.assertRaises(ValueError):
                        parse_control_payload(data)

    def test_start_mismatch_has_a_distinct_result_and_execution_error(self):
        reject = struct.pack("<BBIIII9B", 2, 0x11, 78, 3, 9, 12, 0x0C, 2, 0, 2, 2, 0, 2, 2, 0)
        last = parse_control_payload(reject)
        self.assertEqual((last.task_id, last.task_state, last.result, last.task_error), (9, 2, 12, 0))
        fault = struct.pack("<BBIIII9B", 2, 0x0E, 79, 3, 10, 13, 0, 4, 0x0C, 2, 2, 7, 3, 3, 0)
        current = parse_control_payload(fault)
        self.assertEqual((current.task_id, current.task_state, current.result, current.task_error), (10, 4, 0, 12))

    def test_retired_command_number_stays_unused(self):
        self.assertNotIn(0x08, {int(command) for command in CommandType})
        self.assertFalse(hasattr(CommandBuilder, "set_velocity"))

    def test_direct_wire_order_and_units(self):
        self.assertEqual(unpack_frame(CommandBuilder.set_outer_limit(1, 190, 2, 180)),
                         (9, struct.pack("<ffff", 1, 190, 2, 180)))
        full = CommandBuilder.set_soft_limit(1, 190, 2, 180, keepout=(3, 4, 5, 6))
        self.assertEqual(unpack_frame(full),
                         (9, struct.pack("<BffffBffff", 1, 1, 190, 2, 180, 1, 3, 4, 5, 6)))
        disabled = CommandBuilder.set_soft_limit(0, 200, 0, 200, outer_enabled=False)
        self.assertEqual(unpack_frame(disabled),
                         (9, struct.pack("<BffffBffff", 0, 0, 200, 0, 200, 0, 0, 0, 0, 0)))
        self.assertEqual(unpack_frame(CommandBuilder.set_motion_cfg(1, 5000, 0.02, 1, -1)),
                         (10, struct.pack("<fffbb", 1, 5000, 0.02, 1, -1)))

    def test_direct_parameters_reject_out_of_range_and_nonfinite_values(self):
        for bad in (True, "1", float("nan"), float("inf"), -float("inf"), 10**500):
            with self.assertRaises(ValueError):
                CommandBuilder.set_soft_limit(0, 100, 0, bad)
            with self.assertRaises(ValueError):
                CommandBuilder.set_motion_cfg(1, bad, 1, -1, 1)
        with self.assertRaises(ValueError):
            CommandBuilder.set_soft_limit(0, 100, 0, 100, outer_enabled=1)
        for bounds in ((0, 201, 0, 50), (1, 1, 0, 50), (0, 5, 0, -1), (1, 1.000000001, 0, 4)):
            with self.assertRaises(ValueError):
                CommandBuilder.set_outer_limit(*bounds)
        for zone in ((0, 0), (1, 2, 3, 2), (0, 0, 10, 201), (5, 0, 2, 3)):
            with self.assertRaises(ValueError):
                CommandBuilder.set_soft_limit(0, 200, 0, 200, keepout=zone)
        for args in ((0, 10, 1, 1, -1), (101, 10, 1, 1, -1), (1, 9, 1, 1, -1),
                     (1, 5001, 1, 1, -1), (1, 10, 0.01, 1, -1), (1, 10, 2.01, 1, -1),
                     (1, 10, 1, 0, 1), (1, 10, 1, 1, True)):
            with self.assertRaises(ValueError):
                CommandBuilder.set_motion_cfg(*args)
