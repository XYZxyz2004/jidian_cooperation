"""Exercise a full button-delimited stroke, including its optional review."""

import os
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication, QDialog

from host_app.ink.shape_packet import ShapePacket
from host_app.ink.shape_review import ShapeReview
from host_app.ink.shapes import (
    SHAPE_IDS,
    ManualStrokeTracker,
    Recognition,
    drawing_error,
    manual_path,
    recognize,
)
from host_app.ink.xy import G
from tools.recognition_replay import calibrated, reference, simulated


def motion(kind, seconds):
    """100 Hz ideal IMU, at rest before and after the reference movement."""
    rest = np.zeros((301, 7))
    rest[:, 0], rest[:, 3] = np.arange(301) / 100, 1.0
    model = calibrated(rest)
    t = np.arange(0.01, seconds + 3, 0.01)
    xy, expected = reference(kind, (t - 0.5) / seconds)
    acc = np.gradient(np.gradient(xy, 0.01, axis=0), 0.01, axis=0) / G
    rows = np.column_stack((3 + t, acc, np.ones(len(t)), np.zeros((len(t), 3))))
    return [model.step(row) for row in rows], expected


def open_pen_trace(points):
    """Make explicitly different XY channels, independent of sensor filter tuning."""
    # The corrected estimate is still the reference circle. The measured pen
    # trace drifts open, so choosing the wrong channel would change the result.
    for p, offset in zip(points, np.linspace(0, 100, len(points))):
        p.pen_y += offset
    return points


def capture(points):
    tracker = ManualStrokeTracker()
    tracker.begin(points[0])
    for point in points[1:]:
        tracker.feed(point)
    return tracker


class ManualStrokeTests(unittest.TestCase):
    def test_only_explicit_stop_classifies_full_interval_once(self):
        points, _ = motion("circle", 1.2)
        tracker = ManualStrokeTracker()
        for p in points:
            self.assertIsNone(tracker.feed(p))
        self.assertFalse(tracker.samples)
        tracker.begin(None)
        for p in points:
            self.assertIsNone(tracker.feed(p))
            self.assertTrue(tracker.drawing)
            self.assertIsNone(tracker.completed)
        stroke = tracker.finish()
        self.assertEqual(stroke.result.kind, "circle")
        self.assertEqual(stroke.times, [p.t for p in points])
        self.assertFalse(tracker.drawing)
        self.assertIsNone(tracker.finish())
        tracker.feed(points[0])
        self.assertEqual(len(tracker.samples), len(points))
        tracker.begin(points[-1])
        self.assertIsNone(tracker.completed)
        self.assertEqual(len(tracker.samples), 1)
        self.assertEqual(tracker.finish().result.kind, "unknown")
        tracker.reset()
        self.assertFalse(tracker.samples)
        self.assertIsNone(tracker.finish())

    def test_rest_bounded_shapes_recover_dimensions_without_early_lock(self):
        targets = {kind: kind for kind in SHAPE_IDS}
        targets.update(square="rectangle", right="triangle")
        for kind, target in targets.items():
            for duration in (1.2, 3, 4, 5, 6):
                with self.subTest(kind=kind, duration=duration):
                    points, expected = motion(kind, duration)
                    tracker = capture(points)
                    self.assertIsNone(tracker.completed)
                    stroke = tracker.finish()
                    self.assertTrue(stroke.corrected)
                    self.assertEqual(stroke.result.kind, target)
                    if target == "triangle":
                        # Both reference triangles close with a 160 mm final leg.
                        # Keep the old mean accuracy, and catch compensating
                        # errors and reordered sides with RMS and peak bounds.
                        actual = np.asarray(stroke.result.side_lengths_mm)
                        desired = (*expected, 160)
                        self.assertAlmostEqual(np.mean(actual), np.mean(desired), delta=1.5)
                        self.assertLess(np.sqrt(np.mean((actual - desired) ** 2)), 1.5)
                        np.testing.assert_allclose(actual, desired, atol=2, rtol=0)
                        np.testing.assert_allclose(
                            (stroke.result.size_a_mm, stroke.result.size_b_mm),
                            actual[:2], atol=1e-9, rtol=0,
                        )
                    else:
                        self.assertAlmostEqual(stroke.result.size_a_mm, expected[0], delta=1.5)
                        if len(expected) == 2:
                            self.assertAlmostEqual(stroke.result.size_b_mm, expected[1], delta=1.5)

    def test_no_forced_closure_or_partial_lap(self):
        for kind in ("arc", "line", "eight"):
            with self.subTest(kind=kind):
                points, _ = motion(kind, 4)
                self.assertNotIn(capture(points).finish().result.kind, SHAPE_IDS)
        xy, _ = reference("circle", np.linspace(0, 1, 250))
        points = [
            SimpleNamespace(t=i / 100, pen_x=x, pen_y=y)
            for i, (x, y) in enumerate(np.vstack((xy, xy)))
        ]
        self.assertEqual(capture(points).finish().result.kind, "unknown")

    def test_pause_mid_stroke_does_not_commit_a_partial_shape(self):
        points, _ = motion("square", 3)
        tracker = capture(points)
        self.assertTrue(tracker.drawing)
        line, _ = motion("line", 2)
        for point in line:
            point.t += points[-1].t
            tracker.feed(point)
        stroke = tracker.finish()
        self.assertEqual(len(stroke.points), len(points) + len(line))
        self.assertNotIn(stroke.result.kind, SHAPE_IDS)

    def test_replay_simulation_checks_entire_rotated_stroke(self):
        rest = np.zeros((602, 7))
        rest[:, 0], rest[:, 3] = np.arange(602) / 100, 1.0
        with patch("tools.recognition_replay.read_rows", return_value=rest):
            results = list(simulated(Path("ideal/simulation"), rotated=True))
        expected_names = {"right": "三角形", "square": "矩形"}
        self.assertEqual(
            {r["记录"].split("/")[-1] for r in results},
            {*SHAPE_IDS, *expected_names, "line", "eight", "arc"},
        )
        for result in results:
            with self.subTest(kind=result["记录"], duration=result["模拟用时_s"]):
                kind = result["记录"].split("/")[-1]
                if kind in expected_names:
                    self.assertEqual(result["预期"], expected_names[kind])
                    self.assertGreater(result["预期B_mm"], 0)
                if result["预期A_mm"]:
                    self.assertEqual(result["判定"], "正确")
                    self.assertEqual(result["锁定依据"], "手动整段回算")
                    self.assertLess(result["A绝对误差_mm"], 1.5)
                    if result["预期B_mm"]:
                        self.assertLess(result["B绝对误差_mm"], 1.5)
                else:
                    self.assertEqual(result["判定"], "未触发")

    def test_snapshot_preserves_raw_pen_if_either_boundary_is_moving(self):
        points, _ = motion("circle", 5)
        open_pen_trace(points)
        for index in (0, -1):
            with self.subTest(index=index):
                points[index].pen_state = "continuous"
                tracker = capture(points)
                stroke = tracker.finish()
                self.assertFalse(stroke.corrected)
                self.assertEqual(stroke.result.kind, "unknown")
                points[index].pen_state = "locked"
                self.assertEqual(tracker.samples[index].pen_state, "continuous")
                self.assertEqual(stroke.points, [(p.pen_x, p.pen_y) for p in points])

    def test_dimensions_checked_before_queueing(self):
        circle = Recognition("circle", "", size_a_mm=100, clockwise=True)
        self.assertFalse(drawing_error(circle))
        self.assertTrue(drawing_error(replace(circle, size_a_mm=100.01)))
        self.assertTrue(drawing_error(replace(circle, clockwise=None)))
        rectangle = recognize([(0, 0), (60, 0), (60, 90), (0, 90), (0, 0)])
        self.assertFalse(drawing_error(rectangle))
        self.assertAlmostEqual(rectangle.size_a_mm, 90)
        self.assertAlmostEqual(rectangle.size_b_mm, 60)
        for a, b in ((100, 0), (float("nan"), 10), (90, 0.19)):
            self.assertTrue(drawing_error(replace(rectangle, size_a_mm=a, size_b_mm=b)))
        self.assertTrue(drawing_error(replace(rectangle, vertices_mm=())))
        self.assertTrue(drawing_error(recognize([(0, 0), (100, 0)])))

    def test_each_vertex_must_fit_after_centering_the_geometric_centroid(self):
        for kind, vertices in (
            ("triangle", [(0, 0), (120, 0), (30, 150), (0, 0)]),
            ("rectangle", [(0, 0), (200, 0), (200, 60), (0, 60), (0, 0)]),
        ):
            for turn in range(4):
                with self.subTest(kind=kind, turn=turn):
                    result = recognize(vertices)
                    self.assertEqual(result.kind, kind)
                    packet = ShapePacket.from_result(result)
                    expected = np.asarray(vertices) + 100 - np.mean(vertices[:-1], axis=0)
                    np.testing.assert_allclose(
                        [s[1:] for s in packet.path.segments], expected, atol=1e-6, rtol=0
                    )
                    self.assertEqual(packet.path.endpoint, tuple(expected[0]))
                    # Even a 0.001 mm overflow would round to the boundary.
                    # It must be rejected before packing the path.
                    for scale in (1.0001, 1.00001):
                        oversize = recognize(np.asarray(vertices) * scale)
                        self.assertEqual(oversize.kind, kind)
                        self.assertIn("超出工作区", drawing_error(oversize))
                        with self.assertRaises(ValueError):
                            ShapePacket.from_result(oversize)
                vertices = [(-y, x) for x, y in vertices]

    def test_rotation_can_exceed_travel_even_when_both_sides_fit(self):
        vertices = [(0, 0), (160, 0), (160, 140), (0, 140), (0, 0)]
        self.assertFalse(drawing_error(recognize(vertices)))
        rotated = vertices @ (np.array([[1, 1], [-1, 1]]) / np.sqrt(2))
        result = recognize(rotated)
        self.assertEqual(result.kind, "rectangle")
        np.testing.assert_allclose((result.size_a_mm, result.size_b_mm), (160, 140))
        self.assertIn("超出工作区", drawing_error(result))
        with self.assertRaises(ValueError):
            ShapePacket.from_result(result)


class ManualReviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_review_must_explicitly_confirm_a_valid_range(self):
        rows = [
            (0, -150, 0), (1, 0, 0), (2, 90, 0), (3, 90, 90),
            (4, 0, 90), (5, 0, 0), (6, 100, 0),
        ]
        w = ShapeReview(rows, confirm=True)
        self.addCleanup(w.close)
        self.assertFalse(w.confirm_button.isEnabled())
        w.accept()
        self.assertEqual(w.result(), QDialog.Rejected)
        w.set_range(1000, 5000)
        self.assertEqual(w.confirm_button.text(), "确认加入")
        self.assertTrue(w.confirm_button.isEnabled())
        self.assertEqual(w.result(), QDialog.Rejected)
        w.confirm_button.click()
        self.assertEqual(w.result(), QDialog.Accepted)
        self.assertEqual(w.selection().result.kind, "rectangle")
        self.assertEqual((w.selection().start, w.selection().end), (1, 5))

    def test_review_and_stop_share_same_correction_and_preview_only_mode(self):
        points, _ = motion("circle", 6)
        tracker = capture(points)
        stroke = tracker.finish()
        rows = [(p.t - points[0].t, p.pen_x, p.pen_y) for p in points]
        w = ShapeReview(rows, samples=tracker.samples)
        self.addCleanup(w.close)
        self.assertEqual(w.confirm_button.text(), "确认预览")
        self.assertTrue(w.using_corrected)
        self.assertEqual(w.selection().result, stroke.result)
        self.assertIn("仅预览", w.command.text())
        w.close()
        self.assertEqual(w.result(), QDialog.Rejected)

    def test_rest_bounded_selection_keeps_the_original_full_stroke_coordinates(self):
        points, _ = motion("circle", 6)
        open_pen_trace(points)
        points[0].pen_state = points[-1].pen_state = "continuous"
        tracker = capture(points)
        stroke = tracker.finish()
        self.assertFalse(stroke.corrected)
        # Re-evaluating the selected endpoints would switch to a different path.
        first, last = 10, 851
        other, corrected = manual_path(tracker.samples[first:last])
        expected = stroke.points[first:last]
        self.assertTrue(corrected)
        self.assertFalse(np.array_equal(other, expected))
        rows = [(p.t - points[0].t, p.pen_x, p.pen_y) for p in points]
        for w in (ShapeReview(stroke, confirm=True),
                  ShapeReview(rows, samples=tracker.samples, confirm=True)):
            with self.subTest(dialog=w):
                self.addCleanup(w.close)
                w.set_range(100, 8500)
                selection = w.selection()
                self.assertFalse(selection.corrected)
                np.testing.assert_array_equal(w.preview.context, stroke.points)
                np.testing.assert_array_equal(w.preview.data, expected)
                np.testing.assert_array_equal(selection.points, expected)
                np.testing.assert_array_equal(
                    selection.times, np.asarray(stroke.times[first:last]) - stroke.start
                )
                self.assertEqual(selection.result, recognize(expected))
                self.assertFalse(w.confirm_button.isEnabled())
                w.reset_range()
                self.assertEqual(w.selection().result, stroke.result)
                np.testing.assert_array_equal(w.preview.data, stroke.points)
                w.set_range(100, 8500)
                self.assertEqual(w.selection(), selection)

    def test_corrected_stroke_keeps_its_path_inside_a_moving_interval(self):
        points, _ = motion("circle", 6)
        tracker = capture(points)
        stroke = tracker.finish()
        self.assertTrue(stroke.corrected)
        self.assertFalse(manual_path(tracker.samples[150:451])[1])
        np.testing.assert_array_equal(tracker.points, stroke.points)
        with patch("host_app.ink.shape_review.manual_path", side_effect=AssertionError):
            w = ShapeReview(stroke)
            self.addCleanup(w.close)
            self.assertIs(w.recognition, stroke.result)
            w.set_range(1500, 4500)
            self.assertTrue(w.selection().corrected)
            np.testing.assert_array_equal(w.preview.data, stroke.points[150:451])
            np.testing.assert_array_equal(w.preview.context, stroke.points)
            w.reset_range()
            self.assertIs(w.recognition, stroke.result)
            np.testing.assert_array_equal(w.preview.data, stroke.points)
