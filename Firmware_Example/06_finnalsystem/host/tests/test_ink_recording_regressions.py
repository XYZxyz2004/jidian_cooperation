"""Offline checks of IMU stream recovery and replayable captures."""

import csv
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from host_app.ink import xy_data
from host_app.ink.motion_io import ImuReader
from host_app.protocol.bwt901cl import (
    ACC_SCALE_G,
    GYRO_SCALE_DPS,
    Bwt901clFrameParser,
    build_wit_20b_packet,
    build_wit_packet,
)
from host_app.ink.xy import Plane, Settings, calibrate


def packet(kind, n):
    return build_wit_packet(kind, (n, 0, 2048 if kind == 0x51 else 0, 0))


def broken(data):
    return data[:-1] + bytes([data[-1] ^ 0x80])


class ReaderTests(unittest.TestCase):
    def capture(self, chunks, *, unplug=False, elapsed=0.001):
        reader = ImuReader("MOCK")
        rows, reports, events = [], [], []
        now = 100.0
        chunks = iter(chunks)

        def read(_):
            nonlocal now
            now += elapsed
            try:
                return next(chunks)
            except StopIteration:
                if unplug:
                    raise OSError("unplugged")
                reader.cancel.set()
                return b""

        def batch(values):
            events.append("batch")
            rows.extend(values)

        reader.batch.connect(batch)
        reader.notice.connect(events.append)
        reader.telemetry.connect(reports.append)
        wire = Mock(in_waiting=100)
        wire.read.side_effect = read
        with (
            patch("host_app.ink.motion_io.serial.Serial") as serial,
            patch("host_app.ink.motion_io.time", SimpleNamespace(perf_counter=lambda: now)),
        ):
            serial.return_value.__enter__.return_value = wire
            reader.run()
        wire.write.assert_not_called()
        return rows, reports[-1][-1], events

    def test_bad_packet_boundaries_never_join_two_samples(self):
        # A1 + lost G1, lost A2 + G2 must not produce an A1/G2 combination.
        data = (
            packet(0x51, 200)
            + packet(0x52, 10)
            + packet(0x53, 5)
            + packet(0x51, 300)
            + broken(packet(0x52, 20))
            + broken(packet(0x51, 400))
            + packet(0x52, 30)
            + packet(0x53, 6)
            + packet(0x51, 500)
            + packet(0x52, 40)
            + packet(0x53, 7)
        )
        for cut in range(len(data) + 1):
            with self.subTest(cut=cut):
                rows, diag, events = self.capture([data[:cut], data[cut:]])
                self.assertEqual(
                    [(r[1] / ACC_SCALE_G, r[4] / GYRO_SCALE_DPS, r[10]) for r in rows],
                    [(200, 10, 1), (500, 40, 1)],
                )
                self.assertEqual(diag["checksum_errors"], 2)
                self.assertEqual(set(events), {"batch"})

    def test_pending_sample_survives_missing_bad_late_or_unplugged_angle(self):
        good_pair = packet(0x51, 100) + packet(0x52, 123)
        angle = packet(0x53, 8192)
        for suffix, unplug in (
            ([], False),
            ([broken(angle)], False),
            ([b"", angle], False),
            ([], True),
        ):
            with self.subTest(suffix=suffix, unplug=unplug):
                rows, _, events = self.capture(
                    [good_pair, *suffix], unplug=unplug, elapsed=0.05
                )
                self.assertEqual(len(rows), 1)
                self.assertEqual(rows[0][7:], [0, 0, 0, 0])
                self.assertEqual(events[0], "batch")
                if unplug:
                    self.assertIn("unplugged", events[-1])

    def test_bad_angle_does_not_discard_or_reassign_good_pairs(self):
        pair = packet(0x51, 100) + packet(0x52, 120)
        angle = packet(0x53, 8192)
        for chunks in (
            [pair, broken(angle) + angle + pair + angle],
            [pair + broken(angle) + angle + pair + angle],
        ):
            rows, diag, _ = self.capture(chunks)
            self.assertEqual([r[7:] for r in rows], [[0, 0, 0, 0], [45, 0, 0, 1]])
            self.assertEqual(diag["checksum_errors"], 1)

    def test_clean_packet_loss_cannot_pair_across_a_cycle_boundary(self):
        for trailer in (0x50, 0x53, 0x54, 0x59):
            with self.subTest(trailer=trailer):
                rows, diag, _ = self.capture(
                    [
                        packet(0x51, 100) + packet(trailer, 0),
                        packet(0x52, 120) + packet(0x53, 0),
                        packet(0x51, 200) + packet(0x52, 160) + packet(0x53, 0),
                    ]
                )
                self.assertEqual(len(rows), 1)
                self.assertEqual(rows[0][1], 200 * ACC_SCALE_G)
                self.assertEqual(rows[0][4], 160 * GYRO_SCALE_DPS)
                self.assertEqual(diag["checksum_errors"], 0)
        pair = packet(0x51, 100) + packet(0x52, 120)
        for trailer, valid in ((0x54, 0), (0x59, 0), (0x5F, 1)):
            rows, _, _ = self.capture([pair + packet(trailer, 0) + packet(0x53, 8192)])
            self.assertEqual([r[10] for r in rows], [valid])

    def test_parser_callback_preserves_data_diagnostics_and_ble(self):
        ble = build_wit_20b_packet((10, 0, 2048, 30, 0, 0, 4096, 0, 0))
        for data in (
            packet(0x51, 10) + broken(packet(0x52, 40)) + packet(0x51, 45),
            b"\x00" + ble * 2,
        ):
            original, observed = Bwt901clFrameParser(), Bwt901clFrameParser()
            losses = set()
            self.assertEqual(
                original.feed(data), observed.feed(data, on_resync=losses.add)
            )
            self.assertEqual(vars(original.diag), vars(observed.diag))
            self.assertEqual(losses, {0 if data.startswith(b"\x00") else 1})
        rows, _, _ = self.capture([ble[:17], ble[17:] + ble])
        self.assertEqual([r[7:] for r in rows], [[22.5, 0, 0, 1]] * 2)


class RecordingTests(unittest.TestCase):
    def setUp(self):
        temp = Path(__file__).resolve().parents[1] / "output" / "_tmp"
        temp.mkdir(parents=True, exist_ok=True)
        self.root = Path(
            self.enterContext(tempfile.TemporaryDirectory(dir=temp, prefix="ink-recording-"))
        )
        self.rows = xy_data.demo(circle=True)
        self.engine = Plane(calibrate(self.rows[:301]), Settings())
        self.engine.last = 3.0
        self.rec = xy_data.Recorder(self.root, "模拟输入", self.engine)
        self.addCleanup(self.rec.close)

    def append(self, row, moving=False):
        point = self.engine.step(row)
        if moving:
            point.still = False
        self.rec.append(row, point)

    def test_stop_before_first_sample_creates_no_record(self):
        self.rec.close()
        self.rec.close()
        self.assertEqual(self.rec.count, 0)
        self.assertFalse(self.rec.folder.exists())
        self.assertFalse(list(self.root.rglob("*.csv")))

    def test_flush_failure_does_not_repeat_already_written_points_on_close(self):
        for row in self.rows[301:305]:
            self.append(row, moving=True)
        writer = self.rec.path
        calls = 0

        def write(row):
            nonlocal calls
            calls += 1
            if calls == 2:
                raise OSError("temporary write failure")
            return writer.writerow(row)

        self.rec.path = SimpleNamespace(writerow=write)
        with self.assertRaises(OSError):
            self.rec.flush_points()
        self.rec.close()
        with (self.rec.folder / "XY里程计.csv").open(encoding="utf8") as stream:
            times = [float(v["t_s"]) for v in csv.DictReader(stream)]
        raw = xy_data.read_rows(self.rec.folder / "六轴.csv")
        np.testing.assert_allclose(times, raw[:, 0])
        self.assertEqual(len(times), 4)

    def test_reject_malformed_csv_without_silently_shifting_columns(self):
        f = self.root / "test.csv"
        for header, data in (
            (xy_data.HEADER + ",ax_g", "0,0.5,0,1,0,0,0,1.5"),
            (xy_data.HEADER, "0,0.5,0,1,0,0,0,1.5"),
            (xy_data.HEADER, "0,0,0,1,0,0"),
            (xy_data.HEADER, "-1e308,0,0,1,0,0,0\n1e308,0,0,1,0,0,0"),
        ):
            with self.subTest(data=data):
                f.write_text(header + "\n" + data, encoding="utf8")
                with self.assertRaises(ValueError):
                    xy_data.read_rows(f)

    def test_row_limit_includes_exactly_the_advertised_number(self):
        f = self.root / "test.csv"
        with patch.object(xy_data, "MAX_REPLAY_ROWS", 2):
            for count in (2, 3):
                f.write_text(
                    xy_data.HEADER + "\n" + "0,0,0,1,0,0,0\n" * count, encoding="utf8"
                )
                if count == 2:
                    self.assertEqual(xy_data.read_rows(f).shape, (2, 7))
                else:
                    with self.assertRaises(ValueError):
                        xy_data.read_rows(f)

    def test_bad_pose_or_state_rejected_before_first_replay_tick(self):
        self.append(self.rows[301])
        self.rec.close()
        raw = self.rec.folder / "六轴.csv"
        path = self.rec.folder / "参数.json"
        original = path.read_text(encoding="utf8")
        path.write_text(original, encoding="utf-8-sig")
        engine = xy_data.saved_capture(raw)
        engine.step(xy_data.read_rows(raw)[0])
        legacy = json.loads(original)
        del legacy["initial"]["bias"]
        legacy["baseline"]["gyro_bias"] = [0, 0, 0]
        path.write_text(json.dumps(legacy), encoding="utf8")
        engine = xy_data.saved_capture(raw)
        self.assertEqual(engine.bias.dtype.kind, "f")
        for section, key, value in (
            ("baseline", "basis", [[1, 0], [0, 1]]),
            ("baseline", "gravity_g", "unavailable"),
            ("baseline", "gyro_bias", [0.0, 0.0]),
            ("initial", "pose", [[0.0] * 3] * 3),
            ("initial", "quiet", float("inf")),
            ("initial", "distance", float("nan")),
            ("initial", "locked", "false"),
        ):
            with self.subTest(section=section, key=key):
                meta = json.loads(original)
                meta[section][key] = value
                if key == "basis":
                    meta["initial"]["pose"] = value
                path.write_text(json.dumps(meta), encoding="utf8")
                with self.assertRaises(ValueError):
                    xy_data.saved_capture(raw)
