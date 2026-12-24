"""Offline regression cases at the fit limits for button and range recognition."""

import os
import unittest
from itertools import pairwise
from types import SimpleNamespace

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication

from host_app.ink.shape_packet import ShapePacket
from host_app.ink.shape_review import ShapeReview
from host_app.ink.shapes import (
    OPEN_STROKE, SHAPE_IDS, ManualStrokeTracker, drawing_error, recognize,
)


def bowed(vertices, bend=0.0):
    """Give each hand-drawn side a shallow bow and a different sample count."""
    sides = []
    for i, (start, end) in enumerate(pairwise(vertices + [vertices[0]])):
        t = np.linspace(0, 1, 71 + 11 * i)[:, None]
        dx, dy = np.subtract(end, start)
        sides.append(start + t * [dx, dy] + bend * np.sin(np.pi * t) * [-dy, dx])
    return np.vstack(sides)


def outlines():
    t = np.linspace(0, 2 * np.pi, 301)
    radius = 75 * (1 + 0.086 * np.cos(3 * t))
    yield "circle", radius[:, None] * np.column_stack((np.cos(t), 0.98 * np.sin(t))), (75, 0)
    yield "triangle", bowed([(0, 0), (140, 0), (70, 70 * np.sqrt(3))], 0.060), (140, 140)
    yield "rectangle", bowed([(0, 0), (140, 0), (140, 140), (0, 140)], 0.086), (140, 140)
    yield "rectangle", bowed([(0, 0), (160, 0), (160, 95), (0, 95)], 0.080), (160, 95)


class ClosedShapeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_full_stroke_and_manual_range_use_the_same_fit_and_preserve_samples(self):
        for kind, points, size in outlines():
            with self.subTest(kind=kind, size=size):
                # Centering also permits the original, full-size polygons.
                self.assertFalse(drawing_error(recognize(points)))
                scale = 1 if kind == "circle" else 0.5
                points = points * scale
                points.setflags(write=False)
                tracker = ManualStrokeTracker()
                tracker.begin()
                for i, (x, y) in enumerate(points):
                    tracker.feed(SimpleNamespace(t=i / 100, pen_x=x, pen_y=y))
                captured = tracker.finish()
                np.testing.assert_array_equal(captured.points, points - points[0])
                self.assertEqual(captured.result.kind, kind)
                self.assertFalse(drawing_error(captured.result))
                self.assertAlmostEqual(captured.result.size_a_mm / scale, size[0], delta=3)
                if kind == "triangle":
                    # A deliberately bowed equilateral used to report its mean.
                    # Keep that bound and also verify all three measured sides.
                    sides = captured.result.side_lengths_mm
                    self.assertAlmostEqual(np.mean(sides) / scale, size[0], delta=3)
                    np.testing.assert_allclose(sides, size[0] * scale, atol=2)
                    self.assertAlmostEqual(captured.result.size_b_mm, sides[1])
                else:
                    self.assertAlmostEqual(captured.result.size_b_mm / scale, size[1], delta=3)

                # Stray motion on either side must not authorize the full stroke.
                xy = np.vstack(([-300, -120], points, [350, 140]))
                rows = np.column_stack((np.arange(len(xy)) / 100, xy))
                review = ShapeReview(rows, confirm=True)
                self.addCleanup(review.close)
                self.assertFalse(review.confirm_button.isEnabled())
                review.set_range(10, len(points) * 10)
                self.assertTrue(review.confirm_button.isEnabled())
                self.assertEqual(review.selection().result.kind, kind)
                # The tracker records relative positions. The review here
                # was given the original input coordinates.
                np.testing.assert_allclose(
                    review.selection().result.centroid_mm,
                    captured.result.centroid_mm + points[0],
                    atol=1e-8,
                )
                self.assertEqual(
                    ShapePacket.from_result(review.selection().result).path.payload(),
                    ShapePacket.from_result(captured.result).path.payload(),
                )
                np.testing.assert_array_equal(review.selection().points, points)
                np.testing.assert_array_equal(review.preview.context, xy)
                review.reset_range()
                self.assertFalse(review.confirm_button.isEnabled())

    def test_rotated_reversed_noisy_outlines_and_size_limits(self):
        for kind, points, _ in outlines():
            with self.subTest(kind=kind):
                rng = np.random.default_rng(971)
                xy = points[::-1] @ [[0.8, -0.6], [0.6, 0.8]] + [1550, -600]
                xy += rng.normal(0, 0.1, xy.shape)
                self.assertEqual(recognize(xy).kind, kind)
                oversized = recognize(points * 1.6)
                self.assertEqual(oversized.kind, kind)
                self.assertTrue(drawing_error(oversized))
                with self.assertRaises(ValueError):
                    ShapePacket.from_result(oversized)
                self.assertNotIn(recognize(np.vstack((points, points))).kind, SHAPE_IDS)

    def test_extra_tolerance_does_not_extend_the_closure_window(self):
        def arc(turns):
            t = np.linspace(0, turns * 2 * np.pi, 240)
            return 70 * np.column_stack((np.cos(t), np.sin(t)))

        self.assertEqual(recognize(arc(0.95)).kind, "circle")  # Existing near-closed match.
        self.assertEqual(recognize(arc(0.90)).reason, OPEN_STROKE)
        _, xy, _ = next(outlines())
        xy += np.linspace([0, 0], [16, 0], len(xy))
        self.assertEqual(recognize(xy).kind, "unknown")  # Gap too wide for the second fit.

    def test_extra_corners_degenerate_triangles_and_folds_stay_blocked(self):
        cases = [
            bowed([(0, 0), (140, 0), (80.5, 100), (59.5, 100)]),  # Clipped tip.
            bowed([(0, 0), (100, 0), (20, 0)]),
            bowed([(0, 0), (100, 0), (60, 1)]),
            bowed([(0, 0), (100, 0), (0, 0), (0, 100)]),
            bowed([(0, 0), (140, 0), (230, 100), (90, 100)]),
            bowed([(0, 0), (140, 0), (140, 140), (0, 140)], 0.12),
        ]
        for n in (5, 6, 7, 8):
            t = np.linspace(0, 2 * np.pi, n, endpoint=False)
            cases.append(bowed((65 * np.column_stack((np.cos(t), np.sin(t)))).tolist()))
        for i, points in enumerate(cases):
            with self.subTest(i=i):
                self.assertEqual(recognize(points).kind, "unknown")

    def test_self_crossing_and_open_strokes_cannot_be_queued(self):
        t = np.linspace(0, 2 * np.pi, 301)
        eight = np.column_stack((80 * np.sin(t), 40 * np.sin(2 * t)))
        for points in (eight, [(0, 0), (100, 80)]):
            result = recognize(points)
            self.assertEqual(result.kind, "unknown")
            self.assertTrue(result.reason)
            self.assertTrue(drawing_error(result))
            with self.assertRaises(ValueError):
                ShapePacket.from_result(result)

    def test_right_and_scalene_triangles_fit_at_the_boundary(self):
        for top in ((0, 150), (20, 150)):
            with self.subTest(top=top):
                result = recognize(bowed([(0, 0), (100, 0), top]))
                self.assertEqual(result.kind, "triangle")
                self.assertFalse(drawing_error(result))
                # The centroid of a triangle sits one third of its height
                # above the base, so its top reaches exactly Y = 200.
                cx = (100 + top[0]) / 3
                expected = [(100 - cx, 50), (200 - cx, 50), (100 + top[0] - cx, 200)]
                np.testing.assert_allclose(result.centroid_mm, (cx, 50), atol=1e-8, rtol=0)
                np.testing.assert_allclose(
                    result.platform_vertices_mm, expected, atol=1e-8, rtol=0
                )
                segments = ShapePacket.from_result(result).path.segments
                self.assertEqual([command for command, *_ in segments], [2, 4, 4, 4])
                np.testing.assert_allclose(
                    [s[1:] for s in segments], np.round([*expected, expected[0]], 2),
                    atol=1e-5, rtol=0,
                )
