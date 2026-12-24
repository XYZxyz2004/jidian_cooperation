"""Synthetic XY strokes in mm, independent of the estimator and the GUI."""

import itertools
import unittest
from types import SimpleNamespace

import numpy as np

from host_app.ink.shapes import (
    OPEN_STROKE,
    SHAPE_IDS,
    OneShotTracker,
    Recognition,
    StrokeTracker,
    format_size,
    recognize,
)


def polygon(vertices):
    # Each leg has a different speed and a short pause at the corner.
    return np.vstack(
        [
            np.linspace(a, b, 39 + i * 23)
            for i, (a, b) in enumerate(itertools.pairwise(vertices))
        ]
    )


def transform(xy):
    c, s = np.cos(0.63), np.sin(0.63)
    return xy[::-1] @ [[c, -s], [s, c]] + [1870, -420]


class ShapeTests(unittest.TestCase):
    def test_only_closed_outline_categories_are_available(self):
        self.assertCountEqual(SHAPE_IDS, ("rectangle", "triangle", "circle"))

    def test_size_labels_and_missing_dimensions(self):
        self.assertEqual(format_size("circle", 100, 0), "半径 100.00 mm")
        self.assertEqual(format_size("rectangle", 150, 90), "150.00 × 90.00 mm")
        self.assertEqual(format_size("rectangle", 150, 0), "")
        self.assertEqual(format_size("triangle", 30, 40, 50), "三边 30.00 / 40.00 / 50.00 mm")
        self.assertEqual(format_size("triangle", 30, 40), "")
        for kind in ("unknown", "line", "eight", "square"):
            self.assertEqual(format_size(kind, 55, 30), "")
        self.assertEqual(format_size("circle", 0, 0), "")
        for invalid in (None, True, 10 ** 500, np.nan, np.inf):
            self.assertEqual(format_size("circle", invalid, 0), "")
            self.assertEqual(format_size("rectangle", 10, invalid), "")
            self.assertEqual(format_size("triangle", 30, 40, invalid), "")

    def test_curves_at_variable_speed_and_arbitrary_start(self):
        for phase in (0, 0.87):
            a = phase + 2 * np.pi * np.linspace(0, 1, 377) ** 1.7
            for height, radius in ((100, 100), (52, 76)):
                xy = np.column_stack((100 * np.sin(a), height * np.cos(a)))
                for path, clockwise in ((xy, True), (transform(xy), False)):
                    with self.subTest(phase=phase, radius=radius, clockwise=clockwise):
                        result = recognize(path)
                        self.assertEqual(result.kind, "circle")
                        self.assertEqual(result.name, "圆形")
                        self.assertIs(result.clockwise, clockwise)
                        self.assertAlmostEqual(result.size_a_mm, radius, delta=0.8)
                        self.assertEqual(result.size_b_mm, 0)
                        if height == 100:
                            center = (0, 0) if clockwise else (1870, -420)
                            np.testing.assert_allclose(
                                result.centroid_mm, center, atol=1e-7, rtol=0
                            )
            eight = np.column_stack((100 * np.sin(a), 48 * np.sin(2 * a)))
            result = recognize(transform(eight))
            self.assertEqual(result.kind, "unknown")
            self.assertTrue(result.reason)
            self.assertNotEqual(result.reason, OPEN_STROKE)
            self.assertEqual((result.size_a_mm, result.size_b_mm), (0, 0))

    def test_polygon_centroid_follows_geometry_independent_of_corner_order_and_pauses(self):
        for kind, corners in (
            ("rectangle", [(0, 0), (130, 0), (130, 60), (0, 60)]),
            ("triangle", [(0, 0), (120, 0), (30, 110)]),
        ):
            for angle, offset in ((0, [0, 0]), (0.63, [1870, -420])):
                c, s = np.cos(angle), np.sin(angle)
                xy = corners @ np.array([[c, s], [-s, c]]) + offset
                centroid = xy.mean(axis=0)
                for first, step in itertools.product(range(len(xy)), (1, -1)):
                    with self.subTest(kind=kind, angle=angle, first=first, step=step):
                        order = (first + np.arange(len(xy)) * step) % len(xy)
                        ordered = xy[order]
                        # Holding at the first corner biases the mean of raw
                        # samples and must not shift the geometric centroid.
                        path = polygon([*ordered, ordered[0]])
                        path = np.vstack((np.repeat(ordered[:1], 250, axis=0), path))
                        result = recognize(path)
                        self.assertEqual(result.kind, kind)
                        np.testing.assert_allclose(
                            result.centroid_mm, centroid, atol=1e-7, rtol=0
                        )
                        np.testing.assert_allclose(
                            result.vertices_mm, ordered - ordered[0], atol=1e-7, rtol=0
                        )
                        np.testing.assert_allclose(
                            result.platform_vertices_mm, 100 + ordered - centroid,
                            atol=1e-7, rtol=0,
                        )

    def test_polygons_starting_on_a_side_with_pauses(self):
        for kind, vertices, size_a, size_b in (
            ("rectangle", [(0, 0), (140, 0), (140, 140), (0, 140)], 140, 140),
            ("rectangle", [(0, 0), (210, 0), (210, 90), (0, 90)], 210, 90),
            ("triangle", [(0, 0), (180, 0), (90, 90 * np.sqrt(3))], 180, 180),
        ):
            with self.subTest(kind=kind):
                xy = polygon([*vertices, vertices[0]])
                xy = np.vstack((xy[17:], xy[:18]))
                xy = np.repeat(
                    xy, np.where(np.arange(len(xy)) % 51 == 0, 30, 1), axis=0
                )
                result = recognize(transform(xy).tolist())
                self.assertEqual(result.kind, kind)
                self.assertAlmostEqual(result.size_a_mm, size_a, delta=0.2)
                self.assertAlmostEqual(result.size_b_mm, size_b, delta=0.2)

    def test_triangle_reports_each_side_in_stroke_order(self):
        for base in (100, 115, 120):
            with self.subTest(base=base):
                top = (base / 2, np.sqrt(100**2 - (base / 2) ** 2))
                xy = polygon([(0, 0), (base, 0), top, (0, 0)])
                result = recognize(xy)
                self.assertEqual(result.kind, "triangle")
                self.assertEqual(result.name, "三角形")
                self.assertAlmostEqual(result.size_a_mm, base, delta=0.2)
                self.assertAlmostEqual(result.size_b_mm, 100, delta=0.2)
                np.testing.assert_allclose(result.side_lengths_mm, (base, 100, 100), atol=0.2)
                self.assertEqual(result.size_text, f"三边 {base}.00 / 100.00 / 100.00 mm")

    def test_right_and_scalene_triangles_preserve_direction_and_corner_order(self):
        for vertices in (
            [(0, 0), (100, 0), (0, 100)],
            [(0, 0), (180, 0), (0, 100)],
            [(0, 0), (185, 0), (57, 151)],
            [(0, 0), (121, 0), (60.5, np.sqrt(100**2 - 60.5**2))],
        ):
            with self.subTest(vertices=vertices):
                closed = np.asarray([*vertices, vertices[0]])
                xy = transform(closed)
                result = recognize(transform(polygon(closed)))
                self.assertEqual(result.kind, "triangle")
                self.assertIsInstance(result.vertices_mm, tuple)
                self.assertEqual(result.vertices_mm[0], (0, 0))
                np.testing.assert_allclose(result.vertices_mm, xy[:-1] - xy[0], atol=0.2)
                lengths = np.linalg.norm(np.diff(xy, axis=0), axis=1)
                self.assertIsInstance(result.side_lengths_mm, tuple)
                np.testing.assert_allclose(result.side_lengths_mm, lengths, atol=0.2)
                np.testing.assert_allclose(
                    (result.size_a_mm, result.size_b_mm), lengths[:2], atol=0.2
                )

    def test_near_square_reports_both_rectangle_dimensions(self):
        xy = polygon([(0, 0), (160, 0), (160, 130), (0, 130), (0, 0)])
        result = recognize(transform(xy))
        self.assertEqual(result.kind, "rectangle")
        self.assertEqual(result.name, "矩形")
        self.assertAlmostEqual(result.size_a_mm, 160, delta=0.2)
        self.assertAlmostEqual(result.size_b_mm, 130, delta=0.2)

    def test_imperfect_square_with_drift_does_not_modify_input(self):
        xy = polygon([(0, 0), (175, 5), (179, 192), (-5, 184), (0, 0)])
        xy += np.linspace([0, 0], [12, -14], len(xy))
        xy += np.random.default_rng(42).normal(0, 0.4, xy.shape)
        original = xy.copy()
        xy.setflags(write=False)
        self.assertEqual(recognize(xy).kind, "rectangle")
        np.testing.assert_array_equal(xy, original)

    def test_nearly_closed_hand_drawn_circle(self):
        a = np.linspace(0, 1.95 * np.pi, 300)
        radius = 85 + 3 * np.cos(3 * a) + 1.4 * np.sin(5 * a)
        xy = radius[:, None] * np.column_stack((np.cos(a), np.sin(a)))
        self.assertEqual(recognize(xy).kind, "circle")

    def test_open_line_with_small_lateral_error(self):
        u = np.linspace(0, 1, 150)
        xy = np.column_stack((180 * u, 2 * np.sin(3 * np.pi * u)))
        result = recognize(transform(xy))
        self.assertEqual(result.kind, "unknown")
        self.assertEqual(result.reason, OPEN_STROKE)
        self.assertAlmostEqual(result.gap, 180)
        self.assertEqual((result.size_a_mm, result.size_b_mm), (0, 0))

    def test_legacy_constructor_preserves_length_and_gap(self):
        result = Recognition("unknown", OPEN_STROKE, 150, 148)
        self.assertEqual((result.length, result.gap), (150, 148))
        self.assertEqual((result.size_a_mm, result.size_b_mm), (0.0, 0.0))

    def test_insufficient_or_invalid_motion_is_unknown(self):
        interrupted = np.linspace([0, 0], [150, 0], 120)
        interrupted[60] = np.nan
        for xy in (
            [],
            [[14, 7]],
            np.zeros((200, 2)),
            np.random.default_rng(9).normal(0, 0.35, (400, 2)),
            interrupted,
        ):
            with self.subTest(samples=len(xy)):
                result = recognize(xy)
                self.assertEqual(result.kind, "unknown")
                self.assertEqual((result.size_a_mm, result.size_b_mm), (0, 0))

    def test_incomplete_and_unrelated_strokes_are_unknown(self):
        a = np.linspace(0, np.pi, 180)
        for name, xy in (
            ("arc", 100 * np.column_stack((np.cos(a), np.sin(a)))),
            ("elbow", polygon([(0, 0), (130, 0), (130, 130)])),
            ("zigzag", polygon([(0, 0), (50, 120), (85, 0), (135, 110), (175, 0)])),
            (
                "scribble",
                polygon([(0, 0), (120, 170), (65, -45), (0, 130), (180, 80), (0, 0)]),
            ),
        ):
            with self.subTest(name=name):
                self.assertEqual(recognize(xy).kind, "unknown")

    def test_returning_on_nearly_the_same_line_is_not_a_triangle(self):
        a = np.linspace(0, 2 * np.pi, 300)
        xy = np.column_stack((100 * np.cos(a), 8 * np.sin(a)))
        self.assertEqual(recognize(xy).kind, "unknown")


class StrokeTests(unittest.TestCase):
    def setUp(self):
        self.tracker = StrokeTracker()
        self.t = 0

    def draw(self, points):
        accepted = []
        for x, y in points:
            stroke = self.tracker.feed(SimpleNamespace(t=self.t, pen_x=x, pen_y=y))
            if stroke is not None:
                accepted.append(stroke)
            self.t += 0.01
        return accepted

    def test_live_filter_keeps_disallowed_results_without_locking(self):
        self.tracker = OneShotTracker(allowed=SHAPE_IDS)
        a = np.linspace(0, 2 * np.pi, 301)
        for kind, xy in (
            ("line", np.linspace([0, 0], [150, 0], 120)),
            ("eight", np.column_stack((100 * np.sin(a), 48 * np.sin(2 * a)))),
            ("fold", polygon([(0, 0), (100, 0), (0, 0), (0, 100), (0, 0)])),
        ):
            with self.subTest(kind=kind):
                self.tracker.begin()
                self.assertEqual(self.draw(xy), [])
                self.assertIsNone(self.tracker.finish())
                self.assertEqual(self.tracker.completed.result.kind, "unknown")
                self.assertTrue(self.tracker.completed.result.reason)
                self.assertFalse(self.tracker.locked)
                self.tracker.reset()
        self.tracker.begin()
        self.draw(polygon([(0, 0), (100, 0), (0, 100), (0, 0)]))
        self.assertEqual(self.tracker.finish().result.kind, "triangle")
        self.assertTrue(self.tracker.locked)
        self.assertIsNone(self.tracker.finish())

    def test_confirmation_during_continuous_drawing_obeys_filter(self):
        a = np.linspace(0, 4 * np.pi, 421)
        xy = np.column_stack((85 * np.cos(a), 85 * np.sin(a)))
        self.tracker = OneShotTracker(allowed={"rectangle"})
        self.assertEqual(self.draw(xy), [])
        self.assertEqual(self.tracker.completed.result.kind, "circle")
        self.assertFalse(self.tracker.locked)
        self.tracker.restart()
        self.assertEqual(self.draw(xy), [])
        self.assertFalse(self.tracker.locked)

    def test_short_corner_pauses_then_new_stroke_and_stationary_jitter(self):
        corners = [(0, 0), (0, 130), (130, 130), (130, 0), (0, 0)]
        for a, b in itertools.pairwise(corners):
            self.draw(np.linspace(a, b, 60))
            self.draw([b] * 49)
            self.assertIsNone(self.tracker.result)
        self.draw([(0, 0)] * 45)
        self.assertEqual(self.tracker.result.kind, "rectangle")
        self.assertAlmostEqual(self.tracker.result.length, 520)
        self.draw(np.linspace((0, 0), (100, 0), 94))
        self.draw([(100, 0)] * 95)
        self.assertEqual(self.tracker.result.kind, "unknown")
        self.assertEqual(self.tracker.result.reason, OPEN_STROKE)
        self.assertAlmostEqual(self.tracker.result.length, 100)
        previous = self.tracker.result
        self.draw([(100.2, 0.3), (100, -0.2)] * 190)
        self.assertIs(self.tracker.result, previous)

    def test_continuous_laps_are_reported_as_a_subsection_only(self):
        a = np.linspace(0, 4 * np.pi, 421)
        xy = np.column_stack((85 * np.cos(a), 85 * np.sin(a)))
        self.draw(xy)
        self.assertEqual(self.tracker.loop.result.kind, "circle")
        self.assertIsNone(self.tracker.result)
        self.tracker.finish()
        stroke = self.tracker.completed
        self.assertTrue(stroke.loop)
        self.assertGreater(stroke.start, 1.5)
        self.assertAlmostEqual(stroke.end - stroke.start, 2.1, delta=0.04)
        np.testing.assert_allclose(
            stroke.points, xy[round(stroke.start * 100) : round(stroke.end * 100) + 1]
        )
        # A manual selection is judged in full, even if it contains a loop.
        self.tracker.begin()
        self.draw(xy)
        self.tracker.finish()
        self.assertEqual(self.tracker.result.kind, "unknown")
        self.assertFalse(self.tracker.completed.loop)

    def test_live_oval_becomes_circle_and_preserves_raw_samples(self):
        angle = np.linspace(0, 4 * np.pi, 421)
        xy = np.column_stack((100 * np.cos(angle), 52 * np.sin(angle)))
        self.draw(xy)
        stroke = self.tracker.loop
        self.assertIsNotNone(stroke)
        self.assertEqual(stroke.result.name, "圆形")
        self.assertAlmostEqual(stroke.result.size_a_mm, 76, delta=0.5)
        self.assertEqual(stroke.result.size_b_mm, 0)
        np.testing.assert_array_equal(
            stroke.points, xy[round(stroke.start * 100) : round(stroke.end * 100) + 1]
        )

    def test_manual_selection_survives_long_corner_pauses(self):
        self.tracker.begin()
        corners = [(0, 0), (0, 200), (105, 200), (105, 0), (0, 0)]
        for a, b in itertools.pairwise(corners):
            self.draw(np.linspace(a, b, 60))
            self.draw([b] * 200)
            self.assertIsNone(self.tracker.result)
        self.tracker.finish()
        self.assertEqual(self.tracker.result.kind, "rectangle")
        self.assertAlmostEqual(self.tracker.result.length, 610)

    def test_switching_off_auto_discards_the_partial_stroke(self):
        self.draw(np.linspace((0, 0), (100, 0), 100))
        self.tracker.set_auto(False)
        self.draw([(100, 0)] * 200)
        self.tracker.finish()
        self.assertIsNone(self.tracker.result)
        self.tracker.begin()
        self.tracker.finish()
        self.assertEqual(self.tracker.result.kind, "unknown")
