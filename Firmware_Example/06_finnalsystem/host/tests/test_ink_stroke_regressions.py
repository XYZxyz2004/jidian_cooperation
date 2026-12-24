"""Regression checks for the automatic lock, planned path and review interval."""

import unittest
from types import SimpleNamespace

import numpy as np
from PySide6.QtWidgets import QApplication

from basic_xy_host.protocol import MotionPath
from host_app.ink.shape_packet import ShapePacket
from host_app.ink.shape_review import ShapeReview
from host_app.ink.shapes import SHAPE_IDS, OneShotTracker, recognize


def outline(vertices, count, *, equal_time=False):
    corners = np.asarray(vertices, dtype=float)
    sides = np.linalg.norm(np.diff(corners, axis=0), axis=1)
    stops = np.arange(len(corners)) if equal_time else np.r_[0, np.cumsum(sides)]
    ticks = np.linspace(0, stops[-1], count)
    return np.column_stack([np.interp(ticks, stops, values) for values in corners.T])


def feed(tracker, xy, start=0):
    accepted = []
    for i, (x, y) in enumerate(xy, start):
        stroke = tracker.feed(SimpleNamespace(t=i / 100, pen_x=x, pen_y=y))
        if stroke:
            accepted.append(stroke)
    return accepted


class RecognitionRegressions(unittest.TestCase):
    def test_changing_start_preserves_center_and_starts_at_the_nearest_vertex(self):
        # These straddle the old 1.32 aspect-ratio threshold for a square.
        for width in (65, 66, 67):
            corners = np.array([(0, 0), (width, 0), (width, 50), (0, 50)])
            xy = outline([*corners, corners[0]], 601)
            for start in (0, 2, 12, 19, 30, 59, 95):
                with self.subTest(width=width, start=start):
                    loop = np.vstack((xy[start:-1], xy[: start + 1]))
                    first = int(xy[start, 0] > width / 2)
                    relative = np.roll(corners, -first, axis=0) - corners[first]
                    result = recognize(loop)
                    self.assertEqual(result.kind, "rectangle")
                    self.assertAlmostEqual(result.size_a_mm, width, delta=0.005)
                    self.assertAlmostEqual(result.size_b_mm, 50, delta=0.005)
                    np.testing.assert_allclose(result.vertices_mm, relative, atol=0.005)
                    np.testing.assert_allclose(result.centroid_mm, (width / 2, 25), atol=0.005)
                    actual = ShapePacket.from_result(result)
                    centered = corners + (100 - width / 2, 75)
                    vertices = np.roll(centered, -first, axis=0).tolist()
                    np.testing.assert_allclose(result.platform_vertices_mm, vertices, atol=0.005)
                    expected = MotionPath.polyline([*vertices, vertices[0]], 10)
                    self.assertEqual(actual.path.payload(), expected.payload())

    def test_midpoint_tie_uses_preceding_corner_in_each_direction(self):
        xy = outline([(33, 0), (66, 0), (66, 50), (0, 50), (0, 0), (33, 0)], 465)
        for path, step in ((xy, 66), (xy[::-1], -66)):
            with self.subTest(step=step):
                result = recognize(path)
                np.testing.assert_allclose(
                    result.vertices_mm, [(0, 0), (step, 0), (step, 50), (0, 50)], atol=0.005
                )
                packet = ShapePacket.from_result(result)
                self.assertEqual(packet.path.segments[0], (2, 100 - step / 2, 75))
                self.assertEqual(packet.path.segments[1], (4, 100 + step / 2, 75))
                self.assertEqual(packet.path.endpoint, (100 - step / 2, 75))

    def test_off_center_circle_retains_winding_at_platform_center(self):
        angle = 0.84 + 2 * np.pi * np.linspace(0, 1, 357) ** 1.6
        center = (-753.12, 823.4)
        points = center + 72.343 * np.column_stack((np.cos(angle), np.sin(angle)))
        for xy, clockwise in ((points, False), (points[::-1], True)):
            with self.subTest(clockwise=clockwise):
                result = recognize(xy)
                self.assertEqual(result.kind, "circle")
                np.testing.assert_allclose(result.centroid_mm, center, atol=1e-7, rtol=0)
                self.assertAlmostEqual(result.size_a_mm, 72.343)
                packet = ShapePacket.from_result(result)
                start_angle = float(np.degrees(angle[0]))
                expected = MotionPath.arc(100, 100, 72.34, start_angle, start_angle, clockwise, 10)
                self.assertEqual(packet.path.payload(), expected.payload())

    def test_slow_single_lap_waits_for_the_last_edge_and_stillness(self):
        t = np.linspace(0, 2 * np.pi, 1001)
        for kind, xy, a, b in (
            ("circle", 100 * np.column_stack((np.cos(t), np.sin(t))), 100, 0),
            (
                "rectangle",
                outline(
                    [(0, 0), (150, 0), (150, 100), (0, 100), (0, 0)],
                    len(t),
                    equal_time=True,
                ),
                150,
                100,
            ),
            (
                "triangle",
                outline([(0, 0), (100, 0), (50, 50 * np.sqrt(3)), (0, 0)], len(t)),
                100,
                100,
            ),
        ):
            with self.subTest(kind=kind):
                tracker = OneShotTracker(SHAPE_IDS)
                self.assertEqual(len(feed(tracker, xy)), 0)
                self.assertFalse(tracker.locked)
                (stroke,) = feed(tracker, [xy[-1]] * 110, len(xy))
                self.assertFalse(stroke.loop)
                self.assertEqual(stroke.result.kind, kind)
                self.assertAlmostEqual(stroke.result.size_a_mm, a, delta=0.2)
                self.assertAlmostEqual(stroke.result.size_b_mm, b, delta=0.2)

    def test_a_second_lap_is_still_recognized_without_a_pause(self):
        t = np.linspace(0, 4 * np.pi, 2001)
        tracker = OneShotTracker(SHAPE_IDS)
        (stroke,) = feed(tracker, 100 * np.column_stack((np.cos(t), np.sin(t))))
        self.assertTrue(stroke.loop)
        self.assertGreaterEqual(stroke.end, 10)
        self.assertLess(stroke.end, 10.5)
        self.assertAlmostEqual(stroke.result.size_a_mm, 100, delta=0.3)

    def test_invalid_shapes_do_not_raise_or_generate_infinite_lengths(self):
        for xy in (
            [[0, 0], [1, 2, 3]],
            [[0, 0], ["x", "y"]],
            [[1e307, 0], [-1e307, 0], [1e307, 0]],
        ):
            with self.subTest(xy=xy), np.errstate(all="raise"):
                result = recognize(xy)
                self.assertEqual(result.kind, "unknown")
                self.assertTrue(np.isfinite([result.gap, result.length]).all())


class ReviewRegressions(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_clamped_input_matches_the_visible_interval_and_returned_points(self):
        dialog = ShapeReview([[3, 0, 0], [3.5, 20, 0], [4, 30, 0]])
        self.addCleanup(dialog.close)
        dialog.set_range(-1, 10000)
        self.assertIn("时长 1.000 s", dialog.metrics.text())
        dialog.set_range(4100, 4500)
        selection = dialog.selection()
        self.assertEqual((selection.start, selection.end), (4, 4))
        self.assertEqual(selection.points, [[30, 0]])
        self.assertIn("时长 0.000 s", dialog.metrics.text())

    def test_late_window_uses_relative_slider_positions_and_absolute_seconds(self):
        start = 3_000_000
        dialog = ShapeReview([[start, 0, 0], [start + 1, 30, 0], [start + 2, 30, 30]])
        self.addCleanup(dialog.close)
        self.assertEqual(dialog.boxes[0].value(), start)
        dialog.boxes[0].setValue(start + 1)
        self.assertEqual(dialog.selection().points, [[30, 0], [30, 30]])
        dialog.reset_range()
        self.assertEqual(dialog.selection().start, start)
        self.assertEqual(dialog.selection().end, start + 2)
