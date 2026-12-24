import unittest

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

from host_app.ink.shape_packet import ShapePacket
from host_app.ink.shape_review import ShapeReview, StrokePreview


class ShapeReviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_time_inputs_include_repeated_boundary_samples_and_keep_snapshot(self):
        rows = np.array(
            [
                [1.5, -70, 80],
                [2.0, 0, 0],
                [2.0, 100, 0],
                [2.5, 100, 100],
                [3.0, 0, 100],
                [3.0, 0, 0],
                [3.5, -30, -50],
            ]
        )
        w = ShapeReview(rows)
        self.addCleanup(w.close)
        np.testing.assert_array_equal(w.preview.data, rows[:, 1:])
        original = rows.copy()
        rows[-1] = [4.5, 400, 600]
        w.boxes[0].setValue(2)
        w.sliders[1].setValue(3000)
        self.assertEqual(w.sliders[0].value(), 2000)
        self.assertEqual(w.boxes[1].value(), 3)
        self.assertEqual(w.name.text(), "矩形")
        self.assertIn("仅预览", w.command.text())
        self.assertIn("5 段", w.command.text())
        self.assertIn("重心 (100, 100)", w.command.toolTip())
        self.assertIsNotNone(w.preview.outline)
        self.assertEqual(w.preview.outline, w.selection().outline)
        np.testing.assert_allclose(w.preview.outline.centroid_mm, [50, 50])
        self.assertIn("10 mm/s", w.command.text())
        self.assertIn("(50.00, 50.00)", w.command.text())
        self.assertIn(ShapePacket.from_result(w.recognition).hex_text, w.command.toolTip())
        self.assertIn("400.0 mm", w.metrics.text())
        np.testing.assert_array_equal(w.preview.data, original[1:6, 1:])
        w.reset_range()
        np.testing.assert_array_equal(w.preview.data, original[:, 1:])

    def test_corrected_circle_overlay_tracks_pen_origin_and_keeps_platform_center(self):
        t = np.linspace(0, 2 * np.pi, 201)
        raw = np.column_stack((t, 14 + 40 * np.cos(t), -9 - 40 * np.sin(t)))
        corrected = raw + [0, 1234, -7000]
        w = ShapeReview(raw, corrected=corrected, confirm=True)
        self.addCleanup(w.close)
        self.assertEqual(w.preview.outline, w.selection().outline)
        np.testing.assert_allclose(w.preview.outline.centroid_mm, (14, -9), atol=1e-8)
        self.assertAlmostEqual(w.preview.outline.radius_mm, 40)
        self.assertIn("顺时针", w.command.text())
        packet = ShapePacket.from_result(w.recognition)
        self.assertEqual(packet.path.segments[1], (5, 100, 100, 40, 0, 0, True))
        np.testing.assert_array_equal(w.preview.data, raw[:, 1:])

    def test_corrected_circle_keeps_visible_pen_down_bearing(self):
        t = np.linspace(0, 2 * np.pi, 201)
        raw = np.column_stack((t, 40 * np.sin(t), 40 * np.cos(t) - 40))
        shifted = t + np.deg2rad(8)
        corrected = np.column_stack((t, 110 + 40 * np.sin(shifted), 230 + 40 * np.cos(shifted)))
        w = ShapeReview(raw, corrected=corrected, confirm=True)
        self.addCleanup(w.close)
        self.assertTrue(w.selection().corrected)
        np.testing.assert_allclose(w.preview.outline.centroid_mm, (0, -40), atol=1e-8)
        self.assertEqual(w.preview.outline.platform_points_mm, ((100, 140),))
        path = ShapePacket.from_result(w.selection().result).path
        self.assertEqual(path.segments, ((2, 100, 140), (5, 100, 100, 40, 90, 90, True)))
        self.assertEqual(path.endpoint, (100, 140))

    def test_circle_prediction_preserves_first_measured_bearing_as_sliders_move(self):
        a = np.deg2rad(np.linspace(90, -270, 361))
        rows = np.column_stack((np.arange(len(a)) / 100, 50 * np.cos(a), 50 * np.sin(a) - 50))
        w = ShapeReview(rows, confirm=True)
        self.addCleanup(w.close)
        for first, before, after in ((20, 100, 100), (20, 80, 90), (27, 80, 90), (40, 50, 75)):
            with self.subTest(first=first, before=before, after=after):
                w.set_range(first * 10, (first + 320) * 10)
                w.start_extension.setValue(before)
                w.extension.setValue(after)
                stroke = w.selection()
                self.assertTrue(stroke.predicted_start_points)
                self.assertTrue(stroke.predicted_points)
                self.assertTrue(w.confirm_button.isEnabled())
                self.assertEqual(stroke.outline, w.preview.outline)
                self.assertAlmostEqual(stroke.outline.start_angle_deg, 90 - first, places=3)
                path = ShapePacket.from_result(stroke.result).path
                self.assertEqual(path.segments[0], (2, *path.endpoint))
                self.assertEqual(path.segments[1][4], path.segments[1][5])
                expected = (100 + 50 * np.cos(a[first]), 100 + 50 * np.sin(a[first]))
                np.testing.assert_allclose(path.endpoint, expected, rtol=0, atol=0.001)
                self.assertEqual(stroke.outline.platform_points_mm, (tuple(round(v, 2) for v in path.endpoint),))

    def test_aligned_correction_stays_fixed_across_repeated_timestamps(self):
        raw = [[0, 0, 0], [1, 10, 0], [1, 20, 0], [2, 30, 0]]
        corrected = np.array([[0, 0, 0], [1, 10, 30], [1, 20, 30], [2, 30, 0]])
        w = ShapeReview(raw, corrected=corrected)
        self.addCleanup(w.close)
        self.assertTrue(w.selection().corrected)
        w.set_range(1000, 1000)
        self.assertTrue(w.selection().corrected)
        pen = np.asarray(raw)[:, 1:]
        np.testing.assert_array_equal(w.preview.data, pen[1:3])
        np.testing.assert_array_equal(w.preview.context, pen)
        np.testing.assert_array_equal(w.selection().corrected_points, corrected[1:3, 1:])
        w.reset_range()
        np.testing.assert_array_equal(w.preview.data, pen)
        np.testing.assert_array_equal(w.selection().corrected_points, corrected[:, 1:])

    def test_empty_interval_and_coincident_timestamps(self):
        w = ShapeReview([[1, 20, 0], [1, 30, 0], [1.1, 120, 0]])
        self.addCleanup(w.close)
        self.assertEqual(w.name.text(), "未识别")
        w.boxes[0].setValue(1.05)
        w.boxes[1].setValue(1.04)
        self.assertLessEqual(w.boxes[0].value(), w.boxes[1].value())
        self.assertEqual(w.name.text(), "未识别")
        self.assertTrue(w.reason.text())
        self.assertEqual(w.command.toolTip(), "")
        self.assertFalse(len(w.preview.data))
        np.testing.assert_array_equal(w.preview.context, [[20, 0], [30, 0], [120, 0]])
        w.boxes[1].setValue(1)
        self.assertEqual(len(w.preview.data), 2)

    def test_changing_selection_clears_unavailable_path_and_confirmation(self):
        w = ShapeReview([[0, 0, 0], [1, 40, 0], [2, 40, 40], [3, 0, 40], [4, 0, 0]], confirm=True)
        self.addCleanup(w.close)
        self.assertIn("待确认", w.command.text())
        self.assertTrue(w.confirm_button.isEnabled())
        self.assertIn(ShapePacket.from_result(w.recognition).hex_text, w.command.toolTip())
        w.set_range(0, 1000)
        self.assertFalse(w.confirm_button.isEnabled())
        self.assertIsNone(w.preview.outline)
        self.assertFalse(w.command.toolTip())

    def test_preview_fits_thumbnail_without_stretching_or_recentering_input(self):
        w = StrokePreview()
        self.addCleanup(w.close)
        w.setAttribute(Qt.WA_DontShowOnScreen)
        w.resize(60, 40)
        # A translated L with equal legs should retain equal pixel spans.
        xy = [[2000, 2040], [2000, 2000], [2040, 2000]]
        w.set_data(xy)
        image = w.grab().toImage()
        self.assertEqual(image.deviceIndependentSize().toSize(), w.size())
        ratio = image.devicePixelRatio()
        # The short dimension limits both spans to 30 logical pixels.
        for x, y in ((15, 20), (30, 35), (45, 35)):
            color = image.pixelColor(round(x * ratio), round(y * ratio))
            self.assertGreater(color.blue() - color.red(), 70)
        np.testing.assert_array_equal(w.data, xy)
        w.set_data([])
        self.assertFalse(len(w.data))
