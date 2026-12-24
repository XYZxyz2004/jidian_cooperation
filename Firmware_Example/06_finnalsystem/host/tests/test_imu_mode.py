"""Read AXIS6 on a simulated IMU port without altering its stream or settings."""

import struct
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

from host_app.ink.motion_io import ImuReader
from host_app.protocol.bwt901cl import build_wit_20b_packet, build_wit_packet


REQUEST = bytes.fromhex("FF AA 27 24 00")
PAIR = build_wit_packet(0x51, (0, 0, 2048, 0)) + build_wit_packet(0x52, (0, 0, 0, 0))
ANGLE = build_wit_packet(0x53, (8192, 0, 0, 0))
BLE = build_wit_20b_packet((0, 0, 2048, 0, 0, 0, 8192, 0, 0))


def standard(value):
    return build_wit_packet(0x5F, (value, 30, 0, 0))


def ble(value, address=0x24):
    return struct.pack("<BBH8h", 0x55, 0x71, address, value, 30, 0, 0, 0, 0, 0, 0)


class ImuModeTests(unittest.TestCase):
    def capture(self, chunks, *, request=True, write=len, again_at=None, dt=0.005):
        reader = ImuReader("IMU-MOCK")
        modes, rows, errors = [], [], []
        reader.mode_changed.connect(modes.append)
        reader.batch.connect(rows.extend)
        reader.notice.connect(errors.append)
        if request:
            reader.request_mode()
        wire = Mock(in_waiting=80)
        wire.write.side_effect = write
        now = 100.0
        chunks = iter(enumerate(chunks))

        def read(size):
            nonlocal now
            now += dt
            try:
                index, chunk = next(chunks)
            except StopIteration:
                reader.cancel.set()
                return b""
            if index == again_at:
                reader.request_mode()
            return chunk

        wire.read.side_effect = read
        with (
            patch("host_app.ink.motion_io.serial.Serial") as port,
            patch("host_app.ink.motion_io.time", SimpleNamespace(perf_counter=lambda: now)),
        ):
            port.return_value.__enter__.return_value = wire
            reader.run()
        self.assertFalse(errors)
        self.assertTrue(all(c == call(REQUEST) for c in wire.write.call_args_list))
        return modes, rows, wire.write.call_count

    def test_split_standard_reply_preserves_current_attitude_pair(self):
        for value, name in ((1, "六轴"), (0, "九轴")):
            reply = standard(value)
            for cut in range(len(reply) + 1):
                with self.subTest(mode=name, cut=cut):
                    modes, rows, count = self.capture([PAIR + reply[:cut], reply[cut:] + ANGLE])
                    self.assertEqual(modes, ["读取中", name])
                    self.assertEqual(count, 1)
                    self.assertEqual([row[7:] for row in rows], [[45, 0, 0, 1]])

    def test_ble_correlates_address_and_keeps_motion_frames(self):
        reply = ble(0, 0x3A) + BLE + ble(1) + BLE
        for cut in (2, 18, 31, 42, 58, 73):
            with self.subTest(cut=cut):
                modes, rows, count = self.capture([reply[:cut], reply[cut:]])
                self.assertEqual(modes, ["读取中", "六轴"])
                self.assertEqual(count, 1)
                self.assertEqual([row[7:] for row in rows], [[45, 0, 0, 1]] * 2)

    def test_ble_read_can_arrive_before_streaming_starts(self):
        reply = ble(0)
        modes, rows, count = self.capture([reply[:5], reply[5:]])
        self.assertEqual(modes, ["读取中", "九轴"])
        self.assertFalse(rows)
        self.assertEqual(count, 1)

    def test_unknown_on_corrupt_invalid_or_unrelated_reply(self):
        reply = standard(1)
        broken = reply[:-1] + bytes([reply[-1] ^ 1])
        for invalid in (broken, standard(2), ble(1, 0x64) + BLE, b""):
            with self.subTest(invalid=invalid):
                modes, _, count = self.capture([invalid, b"", b""], dt=0.45)
                self.assertEqual(modes, ["读取中", "未知"])
                self.assertEqual(count, 1)

    def test_late_and_unsolicited_replies_never_set_the_mode(self):
        modes, _, count = self.capture([standard(0), BLE], request=False)
        self.assertEqual((modes, count), ([], 0))
        modes, _, count = self.capture([b"", standard(0)], dt=0.55)
        self.assertEqual((modes, count), (["读取中", "未知"], 1))

    def test_read_failure_and_short_write_leave_motion_sampling_enabled(self):
        for problem in (OSError("receive only"), lambda data: 3):
            with self.subTest(problem=problem):
                modes, rows, count = self.capture([standard(1) + PAIR + ANGLE], write=problem)
                self.assertEqual(modes, ["读取中", "未知"])
                self.assertEqual(count, 1)
                self.assertEqual([row[7:] for row in rows], [[45, 0, 0, 1]])

    def test_explicit_refresh_after_success_and_coalescing_while_pending(self):
        modes, _, count = self.capture([standard(1), b"", standard(0)], again_at=1)
        self.assertEqual(modes, ["读取中", "六轴", "读取中", "九轴"])
        self.assertEqual(count, 2)
        modes, _, count = self.capture([b"", standard(1)], again_at=0)
        self.assertEqual(modes, ["读取中", "六轴"])
        self.assertEqual(count, 1)

    def test_disconnect_clears_pending_mode(self):
        modes, _, count = self.capture([b""])
        self.assertEqual((modes, count), (["读取中", "未知"], 1))
