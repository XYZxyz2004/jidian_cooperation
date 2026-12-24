"""Keep automatic IMU verification separate from the displayed pen trace."""

import unittest
from itertools import pairwise
from types import SimpleNamespace

import numpy as np

from host_app.ink.shapes import SHAPE_IDS, OneShotTracker, recognize
from tools.recognition_replay import reference


def samples(pen, short, *, stopped=True):
    for i in range(len(pen) + 110):
        j = min(i, len(pen) - 1)
        yield SimpleNamespace(
            t=i / 100,
            pen_x=pen[j, 0],
            pen_y=pen[j, 1],
            x=short[j, 0],
            y=short[j, 1],
            pen_state="locked" if stopped and i >= len(pen) else "continuous",
        )


class AutomaticVerification(unittest.TestCase):
    u = np.linspace(0, 1, 301)

    def test_only_verify_at_rest_and_keep_original_positions(self):
        for kind in SHAPE_IDS:
            with self.subTest(kind=kind):
                short, size = reference(kind, self.u)
                pen = short + self.u[:, None] * [80, -30]
                self.assertEqual(recognize(pen).kind, "unknown")
                data = list(samples(pen, short))
                tracker = OneShotTracker(SHAPE_IDS)
                locks = [s for p in data if (s := tracker.feed(p))]
                self.assertEqual(len(locks), 1)
                stroke = locks[0]
                self.assertTrue(stroke.corrected)
                self.assertEqual(stroke.result.kind, kind)
                self.assertAlmostEqual(stroke.result.size_a_mm, size[0], delta=0.25)
                if len(size) == 2:
                    self.assertAlmostEqual(stroke.result.size_b_mm, size[1], delta=0.25)
                self.assertEqual(len(stroke.points), len(stroke.times))
                np.testing.assert_array_equal(
                    [(p.pen_x, p.pen_y) for p in data[: len(pen)]], pen
                )
                self.assertIsNone(tracker.finish())
                tracker.restart()
                for point in samples(pen, short, stopped=False):
                    self.assertIsNone(tracker.feed(point))
                self.assertFalse(tracker.locked)

    def test_manual_range_does_not_borrow_another_estimate(self):
        short, _ = reference("square", self.u)
        pen = short + self.u[:, None] * [80, -30]
        tracker = OneShotTracker(SHAPE_IDS)
        tracker.begin()
        for point in samples(pen, short):
            tracker.feed(point)
        self.assertIsNone(tracker.finish())
        self.assertFalse(tracker.completed.corrected)

    def test_reject_damped_circle_when_short_trace_is_open(self):
        pen, _ = reference("circle", self.u)
        short, _ = reference("arc", self.u)
        tracker = OneShotTracker(SHAPE_IDS)
        for point in samples(pen, short):
            self.assertIsNone(tracker.feed(point))
        self.assertEqual(tracker.result.reason, "圆弧未闭合")

    def test_sustained_lap_still_locks_before_stop(self):
        a = np.linspace(0, 4 * np.pi, 601)
        pen = 80 * np.column_stack((np.sin(a), np.cos(a)))
        tracker = OneShotTracker(SHAPE_IDS)
        locks = [s for p in samples(pen, pen, stopped=False) if (s := tracker.feed(p))]
        self.assertEqual(len(locks), 1)
        self.assertTrue(locks[0].loop)
        self.assertGreater(locks[0].end, 3.8)
        self.assertLess(locks[0].end, 6)

    def test_right_triangle_keeps_its_own_vertices_despite_different_short_estimate(self):
        pen, _ = reference("right", self.u)
        short, _ = reference("triangle", self.u)
        tracker = OneShotTracker(SHAPE_IDS)
        locks = [s for p in samples(pen, short) if (s := tracker.feed(p))]
        self.assertEqual(len(locks), 1)
        self.assertFalse(locks[0].corrected)
        self.assertEqual(locks[0].result.kind, "triangle")
        np.testing.assert_allclose(locks[0].result.centroid_mm, (160 / 3, 160 / 3), atol=0.25)
        np.testing.assert_allclose(
            locks[0].result.side_lengths_mm, (160, 160 * np.sqrt(2), 160), atol=0.25
        )

    def test_short_trace_cannot_override_an_explicit_self_crossing_rejection(self):
        pen, _ = reference("eight", self.u)
        short, _ = reference("triangle", self.u)
        tracker = OneShotTracker(SHAPE_IDS)
        for point in samples(pen, short):
            self.assertIsNone(tracker.feed(point))
        self.assertEqual(tracker.result.kind, "unknown")
        self.assertIn("交叉", tracker.result.reason)
        self.assertFalse(tracker.completed.corrected)

    def test_regular_hexagon_is_not_an_ellipse(self):
        angles = np.linspace(0, 2 * np.pi, 7)
        vertices = 80 * np.column_stack((np.cos(angles), np.sin(angles)))
        path = np.vstack([np.linspace(a, b, 51) for a, b in pairwise(vertices)])
        for start in (0, 17, 45):
            ring = np.roll(path[:-1], start, axis=0)
            self.assertEqual(recognize(np.vstack([ring, ring[0]])).kind, "unknown")
