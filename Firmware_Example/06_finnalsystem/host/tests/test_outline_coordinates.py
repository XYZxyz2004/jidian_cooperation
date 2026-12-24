"""Verify interpolation labels in platform coordinates independently of pen rendering."""

import math
import os
from itertools import combinations
import unittest

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtCore import QPointF, QRectF
from PySide6.QtWidgets import QApplication

from host_app.ink.shape_packet import ShapePacket
from host_app.ink.shape_review import ShapeReview
from host_app.ink.shapes import recognize, standard_outline
from host_app.ink.xy_plots import _coordinate_boxes, interpolation_marks


class OutlineCoordinates(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def check_packet(self, outline, result, expected, clockwise):
        self.assertIs(outline.clockwise, clockwise)
        points = outline.platform_points_mm
        self.assertIsInstance(points, tuple)
        self.assertTrue(all(isinstance(point, tuple) for point in points))
        np.testing.assert_allclose(points, expected, atol=1e-10, rtol=0)

        labels = outline.coordinate_labels()
        self.assertEqual(len(labels), len(points))
        self.assertTrue(labels[0].startswith("起/终"))
        for i, (x, y) in enumerate(expected):
            self.assertIn(f"({x:.2f}, {y:.2f})", labels[i])
            if i:
                self.assertTrue(labels[i].startswith(f"P{i} "))
        path = ShapePacket.from_result(result).path
        start, *interpolation = path.segments
        self.assertEqual(start[0], 0x02)
        self.assertEqual(path.endpoint, start[1:])
        if result.kind == "circle":
            (arc,) = interpolation
            self.assertEqual(arc[:3], (0x05, 100, 100))
            self.assertEqual(arc[4], arc[5])
            self.assertEqual(outline.start_angle_deg, result.start_angle_deg)
            self.assertLessEqual(abs(outline.start_angle_deg), 180)
            difference = math.remainder(arc[4] - outline.start_angle_deg, 360)
            self.assertAlmostEqual(difference, 0, delta=1e-5)
            self.assertEqual(bool(arc[6]), clockwise)
            theta = math.radians(arc[4])
            expected_start = (100 + arc[3] * math.cos(theta), 100 + arc[3] * math.sin(theta))
            np.testing.assert_allclose(start[1:], expected_start, atol=1e-5, rtol=0)
        else:
            self.assertEqual([s[0] for s in interpolation], [0x04] * len(points))
        # The final endpoint is the start again. Compare displayed values to
        # the float32 coordinates in the records at the label precision.
        encoded = [(round(x, 2), round(y, 2)) for _, x, y in path.segments[:-1]]
        np.testing.assert_allclose(points, encoded, atol=1e-10, rtol=0)

    def test_rotated_polygons_keep_pen_order_including_reversed_strokes(self):
        rotation = np.array([[0.8, 0.6], [-0.6, 0.8]])
        for kind, corners in (
            ("rectangle", [(0, 0), (122.26, 0), (122.26, 71.68), (0, 71.68)]),
            ("triangle", [(0, 0), (122.26, 0), (31.18, 74.163)]),
        ):
            vertices = corners @ rotation
            for step in (1, -1):
                with self.subTest(kind=kind, step=step):
                    ordered = np.roll(vertices, -1, axis=0)[::step]
                    pen = ordered + [813, -500]
                    xy = np.vstack([pen, pen[0]])
                    original = xy.copy()
                    xy.setflags(write=False)
                    result = recognize(xy)
                    self.assertEqual(result.kind, kind)
                    outline = standard_outline(result, xy)
                    np.testing.assert_allclose(outline.vertices_mm, pen, atol=1e-7, rtol=0)
                    platform = np.round(100 + ordered - vertices.mean(axis=0), 2)
                    self.check_packet(outline, result, platform, step == -1)
                    np.testing.assert_array_equal(xy, original)

    def test_corrected_outline_translates_on_canvas_only(self):
        pen = np.array([(0, 0), (120, 0), (30, 110), (0, 0)], dtype=float)
        corrected = pen + [930, -402]
        original = pen.copy(), corrected.copy()
        result = recognize(corrected)
        aligned = standard_outline(result, pen, corrected)
        unaligned = standard_outline(result, corrected)
        np.testing.assert_allclose(aligned.vertices_mm, pen[:-1], atol=1e-8)
        np.testing.assert_allclose(aligned.centroid_mm, (50, 110 / 3), atol=1e-8)
        self.assertEqual(aligned.platform_points_mm, unaligned.platform_points_mm)
        self.check_packet(aligned, result, [(50, 63.33), (170, 63.33), (80, 173.33)], False)
        np.testing.assert_array_equal(pen, original[0])
        np.testing.assert_array_equal(corrected, original[1])

    def test_circle_lists_the_projected_pen_down_point_once_for_either_direction(self):
        for phase in (1.25, -2.19, np.pi, -np.pi / 2):
            angle = phase + np.linspace(0, 2 * np.pi, 361)
            xy = (842, 547) + 72.346 * np.column_stack((np.cos(angle), np.sin(angle)))
            original = xy.copy()
            unit = np.array([np.cos(phase), np.sin(phase)])
            expected = np.round(100 + 72.35 * unit, 2)
            for samples, clockwise in ((xy, False), (xy[::-1], True)):
                with self.subTest(phase=phase, clockwise=clockwise):
                    result = recognize(samples)
                    outline = standard_outline(result, samples)
                    self.assertEqual(result.kind, "circle")
                    self.assertAlmostEqual(outline.radius_mm, 72.346)
                    np.testing.assert_allclose(outline.centroid_mm, (842, 547), atol=1e-7)
                    delta = math.remainder(outline.start_angle_deg - math.degrees(phase), 360)
                    self.assertAlmostEqual(delta, 0, delta=1e-8)
                    self.check_packet(outline, result, [expected], clockwise)
                    pen = samples - (930, -402)
                    aligned = standard_outline(result, pen, samples)
                    self.assertEqual(aligned.platform_points_mm, outline.platform_points_mm)
                    marks, _ = interpolation_marks(aligned, lambda x: x, lambda y: -y)
                    self.assertEqual(len(marks), 1)
                    np.testing.assert_allclose(
                        (marks[0].x(), -marks[0].y()), pen[0], atol=1e-7, rtol=0
                    )
            np.testing.assert_array_equal(xy, original)

    def test_label_at_rounding_boundary_uses_the_encoded_positioning_coordinate(self):
        # At 30 degrees the double-precision projection can fall just below
        # 136.175. The actual float32 02 record contains 136.175003... mm.
        angle = np.deg2rad(np.linspace(30, 390, 361))
        pen = 72.346 * np.column_stack((np.cos(angle), np.sin(angle)))
        result = recognize(pen)
        self.check_packet(standard_outline(result, pen), result, [(162.66, 136.18)], False)

    def test_review_changes_or_clears_coordinates_without_appending_predictions(self):
        square = [(40, 0), (100, 0), (100, 100), (0, 100), (0, 0)]
        angle = np.deg2rad(np.linspace(-47, -367, 180))
        arc = 70 * np.column_stack((np.cos(angle) - 1, np.sin(angle)))
        points = np.vstack((square, arc))
        rows = np.column_stack((np.arange(len(points)) / 100, points))
        original = rows.copy()
        review = ShapeReview(rows, confirm=True)
        self.addCleanup(review.close)
        review.set_range(0, 40)
        selection = review.selection()
        self.assertTrue(selection.has_prediction)
        self.assertEqual(selection.outline, review.preview.outline)
        self.check_packet(
            selection.outline, selection.result, [(50, 50), (150, 50), (150, 150), (50, 150)], False
        )
        np.testing.assert_array_equal(selection.points, square)
        review.predict.click()
        self.assertIsNone(review.preview.outline)
        self.assertIsNone(review.selection().outline)

        review.set_range(50, (len(rows) - 1) * 10)
        review.predict.click()
        selection = review.selection()
        self.assertTrue(selection.has_prediction)
        self.assertEqual(selection.outline, review.preview.outline)
        # A leading forecast can complete the fit, but must not move the
        # execution start to the first *predicted* sample.
        self.assertIsNotNone(selection.predicted_start_points)
        radial = arc[0] - selection.result.centroid_mm
        measured_angle = math.degrees(math.atan2(radial[1], radial[0]))
        self.assertAlmostEqual(selection.result.start_angle_deg, measured_angle, delta=1e-8)
        self.assertAlmostEqual(measured_angle, -47, delta=0.1)
        radius = round(selection.result.size_a_mm * 100) / 100
        start = np.round(100 + radius * radial / np.linalg.norm(radial), 2)
        self.check_packet(selection.outline, selection.result, [start], True)
        np.testing.assert_array_equal(selection.points, arc)
        np.testing.assert_array_equal(selection.times, original[len(square):, 0])
        np.testing.assert_array_equal(review.preview.context, original[:, 1:])
        np.testing.assert_array_equal(rows, original)

    def test_screen_arrows_follow_every_edge_including_the_closing_segment(self):
        for pen in ([(0, 0), (48, 36), (24, 68), (-24, 32), (0, 0)],
                    [(0, 0), (60, 0), (20, 40), (0, 0)]):
            for samples in (pen, pen[::-1]):
                outline = standard_outline(recognize(samples), samples)
                points, arrows = interpolation_marks(outline, lambda x: 70 + x, lambda y: 180 - y)
                self.assertEqual(len(points), len(pen) - 1)
                for (mid, tangent), start, end in zip(arrows, points, points[1:] + points[:1], strict=True):
                    self.assertEqual(mid, (start + end) / 2)
                    step = end - start
                    self.assertGreater(QPointF.dotProduct(step, tangent), 0)
                    self.assertAlmostEqual(step.x() * tangent.y(), step.y() * tangent.x())

    def test_circle_arrows_have_the_right_tangent_after_screen_y_inversion(self):
        for sign in (-1, 1):
            for degrees in (0, 90, 145.25, -71.4, -180):
                with self.subTest(sign=sign, degrees=degrees):
                    angles = np.deg2rad(degrees) + sign * np.linspace(0, 2 * np.pi, 257)
                    pen = (12, -9) + 50 * np.column_stack((np.cos(angles), np.sin(angles)))
                    outline = standard_outline(recognize(pen), pen)
                    points, arrows = interpolation_marks(outline, lambda x: x, lambda y: -y)
                    self.assertEqual(len(points), 1)
                    self.assertAlmostEqual(points[0].x(), pen[0, 0])
                    self.assertAlmostEqual(points[0].y(), -pen[0, 1])
                    self.assertGreaterEqual(len(arrows), 2)
                    for at, tangent in arrows:
                        r = at - QPointF(12, 9)
                        self.assertAlmostEqual(math.hypot(r.x(), r.y()), 50)
                        self.assertAlmostEqual(QPointF.dotProduct(r, tangent), 0, places=7)
                        self.assertAlmostEqual(r.x() * tangent.y() - r.y() * tangent.x(), -50 * sign)

    def test_labels_fit_without_covering_direction_or_center_at_small_plot_sizes(self):
        for width, height, text_width in ((260, 140, 82), (313, 163, 95), (431, 378, 113)):
            rect = QRectF(64, 19, width - 95, height - 48)
            bounds = QRectF(5, 20, width - 10, height - 46)
            for a in np.deg2rad([0, 18, 45, 85, 140, 210, 270, 330]):
                c, s = np.cos(a), np.sin(a)
                pen = np.array([(0, 0), (100, 0), (100, 60), (0, 60), (0, 0)]) @ [[c, s], [-s, c]]
                outline = standard_outline(recognize(pen), pen)
                scale = min(rect.width(), rect.height()) / (2.24 * np.abs(pen).max())
                px = lambda x: rect.center().x() + x * scale
                py = lambda y: rect.center().y() - y * scale
                points, arrows = interpolation_marks(outline, px, py)
                cx, cy = outline.centroid_mm
                center = QPointF(px(cx), py(cy))
                sizes = [(text_width + 10, 18)] + [(text_width, 18)] * 3
                boxes = _coordinate_boxes(points, arrows, center, sizes, bounds)
                self.assertEqual(len(boxes), 4)
                self.assertFalse(any(b.intersects(c) for b, c in combinations(boxes, 2)))
                for b in boxes:
                    self.assertTrue(bounds.contains(b))
                    for p in [center, *points, *(at for at, _ in arrows)]:
                        self.assertFalse(b.adjusted(-3, -3, 3, 3).contains(p))
