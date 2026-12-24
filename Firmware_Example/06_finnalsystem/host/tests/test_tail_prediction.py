"""Two-ended prediction stays separate from measured IMU samples."""

import os
import unittest

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication

from host_app.ink.shape_review import ShapeReview
from host_app.ink.shapes import Stroke, drawing_error, recognize
from host_app.ink.tail_prediction import predict_ends, predict_tail


def arc(degrees=320, radius=70, count=180):
    angle = np.deg2rad(np.linspace(0, degrees, count))
    return radius * np.c_[np.cos(angle) - 1, np.sin(angle)]


def rows(points):
    return np.column_stack((np.arange(len(points)) / 100, points))


class TailPredictionTests(unittest.TestCase):
    def test_two_sides_share_a_single_arc_budget_and_reverse_together(self):
        for degrees in (315, -320, 328):
            xy = arc(degrees)
            xy = np.vstack((np.tile(xy[0], (11, 1)), xy, np.tile(xy[-1], (17, 1))))
            before, after, hint = predict_ends(xy)
            self.assertFalse(hint)
            self.assertFalse(before.preview_only or after.preview_only)
            np.testing.assert_array_equal(before.path[0], xy[0])
            np.testing.assert_array_equal(after.path[0], xy[-1])
            self.assertAlmostEqual(before.length, after.length, delta=0.1)
            expected = 70 * np.deg2rad(360 - abs(degrees))
            self.assertAlmostEqual(before.length + after.length, expected, delta=0.1)
            self.assertLess(np.linalg.norm(before.path[-1] - after.path[-1]), 0.1)
            reverse_start, reverse_end, _ = predict_ends(xy[::-1])
            np.testing.assert_allclose(before.path, reverse_end.path, atol=1e-8)
            np.testing.assert_allclose(after.path, reverse_start.path, atol=1e-8)
            result = recognize(np.vstack((before.portion(100)[::-1], xy, after.portion(100))))
            self.assertEqual(result.kind, "circle")
            self.assertAlmostEqual(result.length, 2 * np.pi * 70, delta=0.2)

    def test_missing_corner_intersects_only_forward_rays_within_combined_limit(self):
        for a, b, accepted in [(24, 21, True), (28, 32, False), (24, -20, False)]:
            xy = np.array([[a, 0], [100, 0], [100, 100], [0, 100], [0, b]], dtype=float)
            before, after, _ = predict_ends(xy)
            if not accepted:
                self.assertTrue(before.preview_only or after.preview_only)
                continue
            self.assertFalse(before.preview_only or after.preview_only)
            np.testing.assert_allclose(before.path[-1], [0, 0], atol=1e-8)
            np.testing.assert_allclose(after.path[-1], [0, 0], atol=1e-8)
            self.assertAlmostEqual(before.length, a)
            self.assertAlmostEqual(after.length, b)
            self.assertEqual(recognize(np.vstack((before.path[::-1], xy, after.path))).kind, "rectangle")

    def test_both_turn_directions_and_pauses(self):
        for degrees in [315, -320, -330, 322]:
            xy = arc(degrees)
            xy = np.vstack((xy, np.tile(xy[-1], (40, 1))))
            xy.setflags(write=False)
            self.assertEqual(recognize(xy).kind, "unknown")
            tail, _ = predict_tail(xy)
            self.assertEqual(tail.kind, "圆弧")
            np.testing.assert_array_equal(tail.path[0], xy[-1])
            self.assertLess(tail.length, 0.16 * recognize(xy).length)
            result = recognize(np.vstack((xy, tail.portion(100))))
            self.assertEqual(result.kind, "circle")
            self.assertAlmostEqual(result.size_a_mm, 70, delta=0.5)
            self.assertLess(result.gap, 0.5)
            # A chord would cut inside the circle at the midpoint.
            self.assertAlmostEqual(np.linalg.norm(tail.path[50] + [70, 0]), 70, delta=0.3)

    def test_open_trend_follows_the_selected_endpoint_without_claiming_closure(self):
        for degrees in (120, -180, 230, -270):
            xy = arc(degrees)
            model, reason = predict_tail(xy, show_trend=True)
            self.assertTrue(model.preview_only)
            self.assertTrue(reason)
            self.assertEqual(model.kind, "圆弧")
            np.testing.assert_array_equal(model.path[0], xy[-1])
            self.assertGreater(np.dot(model.path[1] - xy[-1], xy[-1] - xy[-2]), 0)
            np.testing.assert_allclose(np.linalg.norm(model.path + [70, 0], axis=1), 70, atol=0.1)
            self.assertIsNone(predict_tail(xy)[0])
        line = np.column_stack((np.arange(100), np.zeros(100)))
        model, _ = predict_tail(line, show_trend=True)
        self.assertEqual(model.kind, "直线")
        self.assertTrue(model.preview_only)
        self.assertGreater(model.path[-1, 0], line[-1, 0])

    def test_polygons_with_short_missing_part_of_final_side(self):
        for kind, points in (
            ("rectangle", [[0, 0], [100, 0], [100, 100], [0, 100], [0, 40]]),
            ("rectangle", [[0, 0], [140, 0], [140, 80], [0, 80], [0, 48]]),
            ("triangle", [[0, 0], [100, 0], [50, 50 * np.sqrt(3)], [16, 16 * np.sqrt(3)]]),
        ):
            with self.subTest(shape=kind):
                xy = np.asarray(points) @ [[0.6, -0.8], [0.8, 0.6]] + [12, 32]
                self.assertEqual(recognize(xy).kind, "unknown")
                tail, _ = predict_tail(xy)
                self.assertEqual(tail.kind, "直线")
                result = recognize(np.vstack((xy, tail.portion(100))))
                self.assertEqual(result.kind, kind)
                self.assertLess(result.gap, 0.01)

    def test_no_prediction_for_large_gap_straight_line_reversal_or_unseen_turn(self):
        for xy in ([], np.zeros((12, 2)), [[0, 0], [2, 3], [4, 5], [np.nan, 1]],
                   arc(270), arc(180), arc(360), arc(685),
                   [[0, 0], [30, 0], [60, 0], [90, 0], [120, 0]],
                   [[0, 0], [100, 0], [100, 100], [0, 100], [0, 10], [0, 40]],
                   [[0, 0], [100, 0], [100, 100], [0, 100], [30, 30]]):
            tail, reason = predict_tail(xy)
            self.assertIsNone(tail)
            self.assertTrue(reason)


class PredictReviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def review(self, points, **kwargs):
        w = ShapeReview(points, confirm=True, **kwargs)
        self.addCleanup(w.close)
        return w

    def test_review_selects_measured_bounds_and_predicted_endpoint_separately(self):
        xy = arc()
        captured = rows(np.vstack(([-85, 70], xy, [-120, 100])))
        original = captured.copy()
        w = self.review(captured)
        self.assertTrue(w.predict.isChecked())
        w.set_range(10, len(xy) * 10)
        self.assertTrue(w.predict.isEnabled())
        self.assertTrue(w.predict.isChecked())
        self.assertTrue(w.confirm_button.isEnabled())
        self.assertEqual(w.recognition.kind, "circle")
        self.assertIn("预测", w.reason.text())
        self.assertIn("预测后间距", w.metrics.text())
        np.testing.assert_array_equal(w.preview.data, xy)
        np.testing.assert_array_equal(w.preview.context, captured[:, 1:])
        selection = w.selection()
        self.assertEqual(len(selection.predicted_points), 100)
        np.testing.assert_array_equal(selection.points, xy)
        np.testing.assert_array_equal(selection.times, captured[1:-1, 0])
        self.assertGreater(selection.pen_metrics[1], 40)
        self.assertLess(selection.result.gap, 1)
        w.extension.setValue(10)
        self.assertEqual(len(w.selection().predicted_start_points), 100)
        w.start_extension.setValue(10)
        self.assertEqual(len(w.selection().predicted_start_points), 10)
        self.assertEqual(len(w.selection().predicted_points), 10)
        self.assertFalse(w.confirm_button.isEnabled())
        w.extension.setValue(0)
        self.assertIsNone(w.selection().predicted_points)
        self.assertEqual(len(w.selection().predicted_start_points), 10)
        w.start_extension.setValue(100)
        w.extension.setValue(100)
        self.assertEqual(w.selection(), selection)
        w.reset_range()
        self.assertTrue(w.predict.isChecked())
        self.assertIsNone(w.selection().predicted_points)
        self.assertIs(w.recognition, w.measured_result)
        np.testing.assert_array_equal(w.preview.data, original[:, 1:])
        np.testing.assert_array_equal(captured, original)

    def test_missing_start_only_reverses_forecast_for_recognition(self):
        xy = np.array([[40, 0], [100, 0], [100, 100], [0, 100], [0, 0]])
        w = self.review(rows(xy))
        st = w.selection()
        self.assertEqual(st.result.kind, "rectangle")
        self.assertAlmostEqual(st.result.size_a_mm, 100)
        self.assertTrue(st.has_prediction)
        self.assertIsNone(st.predicted_points)
        self.assertIsNotNone(w.preview.prediction)  # Local direction only.
        self.assertGreater(st.predicted_start_points[0][0], 39)
        np.testing.assert_allclose(st.predicted_start_points[-1], [0, 0], atol=1e-9)
        np.testing.assert_array_equal(st.points, xy)
        self.assertEqual(st.pen_metrics, (360, 40))
        self.assertAlmostEqual(st.result.length, 400)
        self.assertIn("起点前预测", w.reason.text())

    def test_estimates_do_not_replace_the_corrected_or_measured_arrays(self):
        xy = arc()
        analysis = xy * 1.2
        stroke = Stroke(recognize(analysis), xy.tolist(), 0, 1.79,
                        times=rows(xy)[:, 0].tolist(), corrected=True, corrected_points=analysis.tolist())
        w = self.review(stroke)
        self.assertTrue(w.predict.isChecked())
        self.assertFalse(w.selection().corrected)
        self.assertAlmostEqual(w.recognition.size_a_mm, 70, delta=1)
        np.testing.assert_array_equal(w.selected_analysis, analysis)
        w.predict.click()
        self.assertIs(w.recognition, stroke.result)
        self.assertIsNone(w.preview.prediction)
        w.reset_range()
        self.assertFalse(w.predict.isChecked())
        np.testing.assert_array_equal(w.selection().corrected_points, analysis)
        np.testing.assert_array_equal(w.selection().points, xy)

    def test_observed_loop_with_divergent_correction_needs_no_predicted_points(self):
        xy = arc(360)
        other = xy + np.linspace([0, 0], [90, 0], len(xy))
        w = self.review(rows(xy), corrected=rows(other))
        self.assertFalse(w.confirm_button.isEnabled())
        self.assertFalse(w.use_pen.isHidden())
        self.assertFalse(w.use_pen.isChecked())
        w.use_pen.click()
        self.assertTrue(w.confirm_button.isEnabled())
        self.assertFalse(w.selection().corrected)
        self.assertIsNone(w.selection().predicted_points)
        self.assertEqual(w.recognition.kind, "circle")
        np.testing.assert_array_equal(w.preview.data, xy)
        w.reset_range()
        self.assertTrue(w.selection().corrected)
        self.assertFalse(w.confirm_button.isEnabled())

    def test_limits_and_unavailable_predictions_clear_old_commands(self):
        w = self.review(rows(arc(radius=110)))
        self.assertTrue(w.predict.isChecked())
        self.assertEqual(w.recognition.kind, "circle")
        self.assertIn("超出工作区", drawing_error(w.recognition))
        self.assertFalse(w.confirm_button.isEnabled())
        w.set_range(0, 800)
        self.assertTrue(w.predict.isEnabled())
        self.assertTrue(w.predict.isChecked())
        self.assertTrue(w.extension.isEnabled())
        self.assertIsNotNone(w.preview.prediction)
        self.assertIsNone(w.selection().predicted_points)
        self.assertFalse(w.command.toolTip())
        self.assertFalse(w.confirm_button.isEnabled())
