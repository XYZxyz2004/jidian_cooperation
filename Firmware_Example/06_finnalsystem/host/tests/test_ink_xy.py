import csv
import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import call, patch

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

from basic_xy_host.main_window import BasicXYMainWindow
from host_app.ink import xy_data
from host_app.ui.fusion_window import FusionWindow as Window
from host_app.ink.motion_io import AttitudePair
from host_app.ink.xy import G, Plane, Settings, calibrate, compare
from host_app.protocol.bwt901cl import build_wit_packet


def rest():
    a = np.zeros((301, 7))
    a[:, 0] = np.arange(len(a)) * 0.01
    a[:, 3] = 1
    return a


class PlaneTests(unittest.TestCase):
    def test_freehand_turns_with_and_without_pauses(self):
        for duration, pause, angle in [(0.4, 0.12, 0), (0.6, 0, 0.47), (1, 0.5, 0.86)]:
            with self.subTest(duration=duration, pause=pause):
                rows = np.tile(rest(), (3, 1))
                t = rows[:, 0] = np.arange(len(rows)) * 0.01
                path = np.zeros((len(rows), 2))
                corners = []
                for i in range(4):
                    start = 1 + i * (duration + pause)
                    u = np.clip((t - start) / duration, 0, 1)
                    theta = angle + i * np.pi / 2
                    path += np.outer(
                        100 * u**3 * (10 - 15 * u + 6 * u**2),
                        [np.cos(theta), np.sin(theta)],
                    )
                    corners.append(round(100 * (start + duration + 0.03)))
                rows[:, 1:3] = (
                    np.gradient(np.gradient(path, 0.01, axis=0), 0.01, axis=0) / G
                )
                m = Plane(calibrate(rest()), Settings())
                points = [m.step(r) for r in rows]
                measured = np.array([(q.pen_x, q.pen_y) for q in points])
                np.testing.assert_allclose(measured[corners], path[corners], atol=4)
                np.testing.assert_allclose(measured[3:], path[:-3], atol=5)

    def test_freehand_translation_invariance_and_manual_stop(self):
        rows = rest()
        rows[50:80, 1] = 0.09
        rows[80:115, 1] = -0.12
        rows[130:155, 2] = 0.1
        models = [Plane(calibrate(rest()), Settings()) for _ in range(2)]
        offset = [310, -220]
        models[1].pen.p += offset
        tracks = []
        for model in models:
            track = [model.step(row) for row in rows]
            tracks.append(np.array([(q.pen_x, q.pen_y) for q in track]))
            model.stop_here()
            np.testing.assert_allclose(model.pen.p, tracks[-1][-1])
            np.testing.assert_array_equal(model.pen.v, [0, 0])
            model.zero()
            np.testing.assert_array_equal(model.pen.p, [0, 0])
        np.testing.assert_allclose(tracks[0] + offset, tracks[1], atol=1e-8)
        self.assertLess(np.ptp(tracks[0][120:155, 0]), 1)

    def test_relative_bias_and_oscillation(self):
        rows = np.tile(rest(), (5, 1))
        t = rows[:, 0] = np.arange(len(rows)) * 0.01
        rows[:, 1] = 0.005
        rows[:, 2] = -100 * (2 * np.pi) ** 2 * np.sin(2 * np.pi * t) / G
        m = Plane(calibrate(rest()), Settings(zupt=False))
        points = [m.step(row) for row in rows]
        self.assertGreater(points[-1].x, 5000)
        self.assertLess(max(abs(p.rel_x) for p in points), 12)
        y = np.array([p.rel_y for p in points[-500:]])
        self.assertAlmostEqual(np.ptp(y) / 2, 100, delta=3)
        self.assertGreater(np.corrcoef(y, np.sin(2 * np.pi * t[-500:]))[0, 1], 0.9)

    def test_relative_stop_does_not_redraw_or_recenter(self):
        rows = rest()
        rows[60:100, 1] = 0.05
        rows[100:140, 1] = -0.04
        m = Plane(calibrate(rest()), Settings())
        points = [m.step(row) for row in rows[:141]]
        live = [(q.rel_x, q.rel_vx, q.rel_ax) for q in points]
        end = [m.step(row) for row in rows[141:]]
        self.assertTrue(end[-1].still)
        self.assertTrue(any(q.x != q.live_x for q in points))
        self.assertEqual(live, [(q.rel_x, q.rel_vx, q.rel_ax) for q in points])
        locked = [q for q in end if q.still]
        self.assertGreater(len(locked), 50)
        self.assertNotEqual(locked[0].rel_x, 0)
        self.assertTrue(
            all(q.rel_x == locked[0].rel_x and q.rel_vx == 0 for q in locked)
        )
        m.stop_here()
        self.assertEqual(m.rel_p[0], locked[0].rel_x)
        self.assertGreater(m.rel_distance, 0)
        m.zero()
        np.testing.assert_array_equal(m.rel_p, [0, 0])
        self.assertEqual(m.rel_distance, 0)

    def test_noisy_hand_rest_and_deliberate_start(self):
        m = Plane(calibrate(rest()), Settings(deadband=18, gyro_limit=6.5))
        m.hand_noise = 15
        rows = rest()
        rows[:, 1] = 0.012 * np.sin(2 * np.pi * 2 * rows[:, 0])
        rows[240:, 1] = 0.07
        self.assertTrue(all(m.step(row).still for row in rows[:240]))
        self.assertFalse([m.step(row) for row in rows[240:245]][-1].still)

    def test_old_snapshot_without_relative_state(self):
        m = Plane(calibrate(rest()), Settings())
        m.last = 0
        state = {k: v for k, v in m.snapshot().items() if not k.startswith("rel_")}
        m.restore(state)
        np.testing.assert_array_equal(m.rel_p, [0, 0])
        with self.assertRaises(ValueError):
            m.restore(dict(m.snapshot(), rel_v=[float("nan"), 0]))

    def test_no_stale_angle_when_frame_missing(self):
        pair = AttitudePair()
        pair.pending = list(rest()[0])
        self.assertEqual(pair.push(0x51, (), 0.01)[10], 0)
        self.assertIsNone(pair.push(0x53, (1, 2, 3), 0.011))
        pair.pending = list(rest()[2])
        self.assertEqual(pair.push(0x53, (8192, 0, 0), 0.021)[7:], [45, 0, 0, 1])

    def test_board_tilt_during_rotation_and_fallback(self):
        a = np.zeros((701, 11))
        t = a[:, 0] = np.arange(len(a)) * 0.01
        angle = np.deg2rad(45) * np.clip(t - 3.5, 0, 1)
        a[:, 2], a[:, 3] = np.sin(angle), np.cos(angle)
        a[:, 4] = np.rad2deg(np.gradient(angle, 0.01)) * 0.98
        a[:, 7] = np.rad2deg(angle)
        a[:, 9] = np.where(t > 4, -179, 179)
        a[:, 10] = 1
        a[390:396, 10] = 0
        model = Plane(calibrate(a[:301]), Settings())
        model.last = 3
        points = []
        for i, row in enumerate(a[301:], 301):
            points.append(model.step(row))
            self.assertEqual(model.using_board, bool(row[10]))
        self.assertLess(max(np.hypot(v.live_x, v.live_y) for v in points), 10)
        self.assertLess(np.linalg.norm(model.p), 1)

    def test_disabled_tilt_matches_six_axis_only_and_keeps_raw_angles(self):
        rows = np.column_stack((xy_data.demo(circle=True)[:900], np.zeros((900, 3)), np.ones(900)))
        rows[400:, 8] = 3
        original = rows.copy()
        six = Plane(calibrate(rows[:301, :7]), Settings())
        no_tilt = Plane(calibrate(rows[:301]), Settings(tilt_assist=False))
        six.last = no_tilt.last = rows[300, 0]
        for row in rows[301:]:
            a, b = six.step(row[:7]), no_tilt.step(row)
            self.assertFalse(no_tilt.using_board)
            self.assertEqual((a.pen_x, a.pen_y, a.still), (b.pen_x, b.pen_y, b.still))
        np.testing.assert_array_equal(original, rows)
        self.assertIsNotNone(no_tilt.tilt_offset)

    def test_turn_with_scale_error_relocks(self):
        rows = rest()
        t = rows[:, 0]
        angle = np.deg2rad(45) * np.clip(t - 0.5, 0, 1)
        rows[:, 2] = np.sin(angle)
        rows[:, 3] = np.cos(angle)
        rows[:, 4] = np.rad2deg(np.gradient(angle, 0.01)) * 0.98
        p = Plane(calibrate(rest()), Settings())
        points = [p.step(r) for r in rows]
        self.assertTrue(all(q.still for q in points[-80:]))
        np.testing.assert_allclose(p.v, 0)
        self.assertLess(np.linalg.norm(p.p), 6)

    def test_stop_then_change_direction(self):
        for duration in (0.5, 1.0, 2.0):
            with self.subTest(duration=duration):
                rows = np.tile(rest(), (3, 1))
                t = rows[:, 0] = np.arange(len(rows)) * 0.01
                for col, start in [(1, 1), (2, 2 + duration)]:
                    u = np.clip((t - start) / duration, 0, 1)
                    s = 100 * u**3 * (10 - 15 * u + 6 * u**2)
                    rows[:, col] = np.gradient(np.gradient(s, 0.01), 0.01) / G
                p = Plane(calibrate(rest()), Settings(deadband=0.8, gyro_limit=0.6))
                points = [p.step(r) for r in rows]
                middle = points[round((1.9 + duration) * 100)]
                self.assertTrue(middle.still)
                np.testing.assert_allclose([middle.x, middle.y], [100, 0], atol=4)
                np.testing.assert_allclose(p.p, [100, 100], atol=4)
                self.assertTrue(points[-1].still)
                np.testing.assert_allclose(p.v, 0)

    def test_spike_and_manual_stop(self):
        rows = rest()
        rows[100, 1] = 0.6
        p = Plane(calibrate(rest()), Settings())
        for row in rows[:150]:
            p.step(row)
        self.assertLess(np.linalg.norm(p.p), 0.1)
        rows[150:175, 1] = 0.08
        for row in rows[150:210]:
            p.step(row)
        position = p.p.copy()
        p.stop_here()
        self.assertTrue(p.locked)
        np.testing.assert_allclose(p.v, 0)
        np.testing.assert_allclose(p.p, position)

    def test_tilted_vertical_only(self):
        rows = rest()
        rows[:, 1:4] = [0.36, 0.48, 0.8]
        model = Plane(calibrate(rows), Settings(deadband=0, cutoff=0, zupt=False))
        rows[:, 1:4] *= 1 + 0.25 * np.sin(rows[:, 0, None] * 6)
        for row in rows:
            model.step(row)
        np.testing.assert_allclose(model.p, [0, 0], atol=1e-8)
        self.assertEqual(len(model.v), 2)

    def test_known_xy_acceleration(self):
        model = Plane(calibrate(rest()), Settings(deadband=0, cutoff=0, zupt=False))
        rows = rest()
        rows[:, 1:3] = np.array([100, -50]) / G
        for row in rows[:101]:
            model.step(row)
        np.testing.assert_allclose(model.p, [50, -25], atol=1e-6)
        model.zero()
        np.testing.assert_allclose(model.p, [0, 0])
        np.testing.assert_allclose(model.v, [0, 0])
        with self.assertRaises(ValueError):
            model.step(rows[-1])

    def test_calibration_and_comparison(self):
        a = xy_data.demo()[:301]
        base = calibrate(a)
        self.assertAlmostEqual(base.gyro_bias[0], 0.15, delta=0.015)
        trace = compare(a, base, Settings())
        self.assertGreater(
            np.linalg.norm(trace[-1, 3:5]), np.linalg.norm(trace[-1, 5:7])
        )
        a[100, 1] = 0.28
        with self.assertRaises(ValueError):
            calibrate(a)


class BenchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        root = Path(__file__).resolve().parents[1] / "output" / "_tmp"
        root.mkdir(parents=True, exist_ok=True)
        self.temp = tempfile.TemporaryDirectory(dir=root, prefix="ink-xy-tests-")
        self.addCleanup(self.temp.cleanup)
        self.enterContext(patch("host_app.ink.bench.list_ports.comports", return_value=[]))
        self.w = Window(Path(self.temp.name))
        self.w.setAttribute(Qt.WA_DontShowOnScreen)
        self.w.show()
        self.w.timer.stop()
        self.app.processEvents()

    def wait(self, predicate):
        deadline = time.monotonic() + 4
        while not predicate():
            self.app.processEvents()
            time.sleep(0.003)
            self.assertLess(time.monotonic(), deadline)

    def tearDown(self):
        self.w.close()
        self.wait(lambda: not self.w.isVisible())

    def test_record_midstroke(self):
        w = self.w
        rows = xy_data.demo()
        w.reset_source("demo", "模拟输入")
        w.feed(rows[:690])
        w.update_ui()
        w.record.click()
        self.assertFalse(w.zero.isEnabled())
        self.assertFalse(w.calibrate.isEnabled())
        folder = w.recorder.folder
        w.feed(rows[690:1150])
        w.record.click()
        final = w.history[-1]
        source = folder / "六轴.csv"
        engine = xy_data.saved_capture(source)
        points = [engine.step(row) for row in xy_data.read_rows(source)]
        point = points[-1]
        self.assertTrue(point.still)
        np.testing.assert_allclose([point.x, point.y], [final.x, final.y], atol=1e-7)
        with (folder / "XY里程计.csv").open(encoding="utf8") as stream:
            r = csv.DictReader(stream)
            self.assertNotIn("z_mm", r.fieldnames)
            saved = list(r)
            self.assertEqual(len(saved), 460)
            np.testing.assert_allclose(
                [
                    [
                        float(v["pen_x_mm"]),
                        float(v["pen_y_mm"]),
                        float(v["pen_vy_mm_s"]),
                    ]
                    for v in saved
                ],
                [[v.pen_x, v.pen_y, v.pen_vy] for v in points],
                atol=1e-6,
            )
            np.testing.assert_allclose(
                [[float(v["x_mm"]), float(v["y_mm"])] for v in saved],
                [[v.x, v.y] for v in points],
                atol=1e-6,
            )
            np.testing.assert_allclose(
                [
                    [
                        float(v["rel_x_mm"]),
                        float(v["rel_vy_mm_s"]),
                        float(v["rel_ax_mm_s2"]),
                    ]
                    for v in saved
                ],
                [[v.rel_x, v.rel_vy, v.rel_ax] for v in points],
                atol=1e-6,
            )

    def test_switch_view_without_reset_or_reprocessing(self):
        w = self.w
        w.reset_source("demo", "模拟输入")
        w.feed(xy_data.demo()[:715])
        w.update_ui()
        q = w.history[-1]
        self.assertEqual(w.estimator.checkedId(), 2)
        self.assertFalse(len(w.path.data))  # No motion before pen-down.
        w.view_round.click()
        self.assertIs(w.path, w.live_path)
        np.testing.assert_allclose(w.path.data[-1, 1:3], [q.pen_x, q.pen_y])
        np.testing.assert_allclose(w.trace.data[-1, 1:], [q.pen_vx, q.pen_vy])
        w.show_tools(0)
        w.estimator.button(0).click()
        self.assertFalse(w.original.isVisible())
        self.assertNotAlmostEqual(q.rel_x, q.x)
        for i, pair in enumerate(
            (
                (q.rel_vx, q.rel_vy),
                (q.rel_ax, q.rel_ay),
                (q.rel_x, q.rel_y),
                (q.raw_x, q.raw_y),
            )
        ):
            w.channel.setCurrentIndex(i)
            w.update_ui()
            np.testing.assert_allclose(w.trace.data[-1, 1:], pair)
        np.testing.assert_allclose(w.path.data[-1, 1:3], [q.rel_x, q.rel_y])
        w.estimator.button(1).click()
        self.assertTrue(w.original.isVisible())
        self.assertEqual(w.coords[0].text(), f"{q.x:+.2f}")
        np.testing.assert_allclose(w.path.data[-1, 1:3], [q.x, q.y])
        w.estimator.button(0).click()
        self.assertEqual(w.coords[0].text(), f"{q.rel_x:+.2f}")
        self.assertIs(q, w.history[-1])

    def test_arrival_and_integration_chart(self):
        w = self.w
        w.reset_source("demo", "模拟输入")
        rows = xy_data.demo()[:600]
        rows[:, 0] = np.floor(np.arange(len(rows)) / 3) * 0.03
        w.feed(rows)
        w.channel.setCurrentIndex(4)
        w.update_ui()
        self.assertIn("到达", w.trace_labels[0].text())
        self.assertIn("积分", w.trace_labels[1].text())
        self.assertGreater(np.ptp(w.trace.data[:, 1]), 29)
        self.assertLess(np.std(w.trace.data[:, 2]), 0.5)
        w.channel.setCurrentIndex(0)
        w.update_ui()
        self.assertIn("X", w.trace_labels[0].text())

    def test_mode_query_on_connect_refresh_disconnect_and_capture_metadata(self):
        w = self.w
        serial = self.enterContext(patch("host_app.ink.motion_io.serial.Serial"))
        wire = serial.return_value.__enter__.return_value
        wire.in_waiting = 11
        responses = iter((1, 0))
        rx = []

        def write(frame):
            rx.append(build_wit_packet(0x5F, (next(responses), 30, 0, 0)))
            return len(frame)

        def read(_):
            time.sleep(0.002)
            return rx.pop() if rx else b""

        wire.write.side_effect = write
        wire.read.side_effect = read
        w.port.addItem("测试 IMU", "COM-TEST")
        w.port.setCurrentIndex(1)
        w.connect.click()
        self.wait(lambda: "六轴" in w.imu_mode.text())
        w.imu_mode.click()
        self.wait(lambda: "九轴" in w.imu_mode.text())
        self.assertEqual(wire.write.call_args_list, [call(bytes.fromhex("FF AA 27 24 00"))] * 2)
        w.feed(xy_data.demo()[:350])
        w.connect.click()
        self.wait(lambda: w.reader is None)
        self.assertFalse(w.imu_mode.isEnabled())
        self.assertNotIn("九轴", w.imu_mode.text())
        meta = next(w.output.glob("最近调试/*/参数.json"))
        self.assertEqual(json.loads(meta.read_text(encoding="utf8"))["imu_mode"], "九轴")

    def test_tilt_toggle_persists_in_new_capture_and_isolated_from_playback(self):
        w = self.w
        rows = np.column_stack((xy_data.demo(), np.zeros((2000, 3)), np.ones(2000)))
        w.reset_source("serial", "测试串口")
        w.feed(rows[:400])
        w.update_ui()
        self.assertTrue(w.engine.using_board)
        w.tilt_assist.click()
        w.feed(rows[400:420])
        self.assertFalse(w.engine.using_board)
        w.shape_mark.click()
        self.assertFalse(w.tilt_assist.isEnabled())
        w.shape_mark.click()
        w.record.click()
        self.assertFalse(w.tilt_assist.isEnabled())
        source = w.recorder.folder / "六轴.csv"
        w.feed(rows[420:490])
        w.record.click()
        self.assertFalse(xy_data.saved_capture(source).settings.tilt_assist)
        w.finish_source("结束")
        w.start_replay(rows, "demo", "测试")
        w.tilt_assist.click()
        self.assertTrue(w.cfg.tilt_assist)
        w.finish_source("结束")
        w.reset_source("serial", "测试串口")
        self.assertFalse(w.tilt_assist.isChecked())
        meta = source.with_name("参数.json")
        saved = json.loads(meta.read_text(encoding="utf8"))
        del saved["settings"]["tilt_assist"]
        meta.write_text(json.dumps(saved), encoding="utf8")
        self.assertTrue(xy_data.saved_capture(source).settings.tilt_assist)
        saved["settings"]["tilt_assist"] = "false"
        meta.write_text(json.dumps(saved), encoding="utf8")
        with self.assertRaises(ValueError):
            xy_data.saved_capture(source)

    def test_auto_capture_with_angles(self):
        w = self.w
        rows = np.column_stack((xy_data.demo(), np.zeros((2000, 3)), np.ones(2000)))
        w.reset_source("serial", "测试串口")
        w.feed(rows[:1200])
        w.estimator.button(1).click()
        w.original.click()
        w.update_ui()
        self.assertTrue(w.path.show_original)
        self.assertTrue(w.engine.using_board)
        w.finish_source("结束")
        source = next(w.output.glob("最近调试/*/六轴.csv"))
        engine = xy_data.saved_capture(source)
        data = xy_data.read_rows(source)
        self.assertEqual(data.shape, (899, 11))
        replayed = [engine.step(row) for row in data]
        np.testing.assert_allclose(
            [(v.x, v.y, v.live_x, v.live_y) for v in replayed],
            [(v.x, v.y, v.live_x, v.live_y) for v in w.history],
            atol=1e-6,
        )

    def test_reopen_calibration_for_offline_tuning(self):
        w = self.w
        rows = xy_data.demo()[:301]
        base = calibrate(rows)
        cfg = Settings(trim_x=0.8, deadband=3.2, zupt=False)
        trace = compare(rows, base, cfg)
        folder = xy_data.save_baseline(w.output, "模拟输入", rows, base, cfg, trace)
        with patch(
            "host_app.ink.bench.QFileDialog.getOpenFileName",
            return_value=(str(folder / "六轴.csv"), ""),
        ):
            w.load.click()
        self.wait(lambda: w.comparison is not None)
        self.assertFalse(w.mode)
        self.assertEqual(w.tabs.currentIndex(), 1)
        self.assertEqual(w.cfg, cfg)
        self.assertEqual(w.base.count, len(rows))
        np.testing.assert_allclose(w.comparison, trace, atol=1e-4)
        self.assertTrue(w.save.isEnabled())
        self.assertFalse(w.record.isEnabled())

    def test_static_controls_and_gap(self):
        w = self.w
        self.assertEqual(w.tabs.count(), 2)
        self.assertIs(w.workspace.parentWidget(), w.ink_column.parentWidget())
        self.assertIs(w.workspace.parentWidget(), w.feedback_column.parentWidget())
        self.assertIsInstance(w.workspace, BasicXYMainWindow)
        w.reset_source("demo", "模拟输入")
        rows = xy_data.demo()
        w.feed(rows[:400])
        w.update_ui()
        self.wait(lambda: w.comparison is not None)
        old = w.comparison.copy()
        w.edits["trim_x"].setValue(8)
        self.wait(lambda: w.comparison is not None)
        self.assertFalse(np.allclose(old[:, 5:7], w.comparison[:, 5:7]))
        w.save.click()
        self.assertEqual(len(list(w.output.glob("静止校准/*/静止误差.csv"))), 1)
        w.feed(rows[450:470])
        self.assertEqual(w.gaps, 1)
        self.assertIsNone(w.engine)
        self.assertFalse(w.history)
        self.assertIsNone(w.comparison)

    def test_freeze_and_reset(self):
        w = self.w
        w.start_replay(xy_data.demo(circle=True), "csv", "模拟记录")
        w.opened -= 7
        w.tick()
        w.tick()
        w.view_round.click()
        self.assertIs(w.path, w.live_path)
        w.freeze.click()
        old = w.path.data.copy()
        w.opened -= 1
        w.tick()
        np.testing.assert_array_equal(old, w.path.data)
        self.assertGreater(len(w.history), len(old))
        w.freeze.click()
        w.update_ui()
        self.assertGreater(len(w.path.data), len(old))
        w.zero.click()
        self.assertFalse(w.history)
        self.assertIsNotNone(w.engine)
