"""Exercise the time and prediction sliders while the mouse is still down."""

import os
import unittest
from contextlib import contextmanager

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QStyle, QStyleOptionSlider

from host_app.ink.shape_review import ShapeReview


def handle(slider, value):
    # Use the actual stylesheet margins and handle size, including at both ends.
    opt = QStyleOptionSlider()
    slider.initStyleOption(opt)
    opt.sliderPosition = opt.sliderValue = value
    return slider.style().subControlRect(
        QStyle.CC_Slider, opt, QStyle.SC_SliderHandle, slider
    ).center()


class ReviewDragTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def review(self, divergent=False, noisy_context=False, compact=False):
        angle = np.deg2rad(np.arange(361))
        self.rows = np.column_stack((
            np.arange(361) / 100, 70 * (np.cos(angle) - 1), 70 * np.sin(angle)
        ))
        if noisy_context:
            # The interval 200..3400 ms still covers the same blue arc.
            self.rows[:20, 1:] += [140, -150]
            self.rows[341:, 1:] += [-200, 110]
        corrected = None
        if divergent:
            corrected = self.rows.copy()
            corrected[:, 1] += np.linspace(0, 90, len(angle))
        w = self.w = ShapeReview(self.rows, confirm=True, corrected=corrected)
        self.addCleanup(w.close)
        if compact:
            w.resize(640, 460)
        w.show()
        QTest.qWait(10)
        if compact:
            self.assertLessEqual(w.width(), 640)
            self.assertLessEqual(w.height(), 460)
            self.assertGreaterEqual(w.preview.height(), 130)
        self.assertEqual((w.start_extension.value(), w.extension.value()), (100, 100))
        self.layout = self.geometry()
        self.auto_predict = True
        self.check_layout()
        return w

    def geometry(self):
        w = self.w
        widgets = (w.preview, *w.sliders, w.predict, w.use_pen, w.start_extension,
                   w.extension, w.start_extension_label, w.extension_label)
        return w.size(), [widget.geometry() for widget in widgets]

    def check_layout(self):
        w = self.w
        QTest.qWait(2)
        self.assertEqual(self.geometry(), self.layout)
        self.assertTrue(w.predict.isVisible())
        self.assertTrue(w.predict.isEnabled())
        self.assertEqual(w.predict.isChecked(), self.auto_predict)
        for slider, readout in ((w.start_extension, w.start_extension_label),
                                (w.extension, w.extension_label)):
            self.assertTrue(slider.isVisible() and readout.isVisible())
            self.assertEqual(slider.isEnabled(), self.auto_predict)
            self.assertTrue(readout.text().startswith(f"{slider.value()}%"))
            self.assertGreaterEqual(readout.width(), readout.minimumSizeHint().width())
        start, end = (slider.value() for slider in w.sliders)
        times = np.arange(len(self.rows)) * 10
        np.testing.assert_array_equal(w.preview.data, self.rows[(start <= times) & (times <= end), 1:])
        np.testing.assert_array_equal(w.preview.context, self.rows[:, 1:])

    def check_no_prediction(self):
        w = self.w
        selected = w.selection()
        for value in (w.preview.start_prediction, w.preview.prediction,
                      w.start_prediction, w.prediction,
                      selected.predicted_start_points, selected.predicted_points):
            self.assertIsNone(value)

    def check_both_ends(self, *, preview_only=False):
        w = self.w
        xy = w.preview.data
        selected = w.selection()
        np.testing.assert_array_equal(selected.points, xy)
        np.testing.assert_array_equal(selected.times, w.selected_rows[:, 0])
        for anchor, neighbor, overlay, fitted, saved in (
            (xy[0], xy[1], w.preview.start_prediction,
             w.start_prediction, selected.predicted_start_points),
            (xy[-1], xy[-2], w.preview.prediction, w.prediction, selected.predicted_points),
        ):
            self.assertIsNotNone(overlay)
            # Both arrays go outwards. Neither repeats its measured anchor.
            offsets = np.asarray(overlay) - anchor
            self.assertGreater(offsets[0] @ (anchor - neighbor), 0)
            self.assertTrue(np.all(np.diff(np.linalg.norm(offsets, axis=1)) > 0))
            if preview_only:
                self.assertIsNone(fitted)
                self.assertIsNone(saved)
            else:
                np.testing.assert_array_equal(fitted, overlay)
                np.testing.assert_array_equal(saved, overlay)
        return np.array([w.preview.start_prediction[-1], w.preview.prediction[-1]])

    def check_both_moved(self, previous):
        current = self.check_both_ends()
        for before, after in zip(previous, current):
            self.assertFalse(np.allclose(before, after))

    @contextmanager
    def drag(self, slider):
        position = handle(slider, slider.value())

        def move(value):
            nonlocal position
            position = handle(slider, value)
            QTest.mouseMove(slider, position, delay=1)
            self.check_layout()
            self.assertTrue(slider.isSliderDown())
            # A time slider tick can be smaller than a physical pixel.
            resolution = slider.maximum() / slider.width()
            self.assertAlmostEqual(slider.value(), value, delta=resolution + 1)

        QTest.mousePress(slider, Qt.LeftButton, Qt.NoModifier, position)
        try:
            yield move
        finally:
            QTest.mouseRelease(slider, Qt.LeftButton, Qt.NoModifier, position)
        self.check_layout()

    def test_end_drag_updates_prediction_without_losing_percentage(self):
        w = self.review()
        self.check_no_prediction()
        with self.drag(w.start_extension) as extend:
            extend(60)
        with self.drag(w.extension) as extend:
            extend(75)  # Can adjust even when the measured circle is complete.
        with self.drag(w.sliders[1]) as end:
            end(3200)
            first = self.check_both_ends()
            end(2000)
            self.check_both_ends(preview_only=True)
            self.assertFalse(w.confirm_button.isEnabled())
            end(0)
            self.check_no_prediction()
            self.assertEqual((w.start_extension.value(), w.extension.value()), (60, 75))
            end(3150)
            self.check_both_moved(first)
            self.assertEqual((len(w.start_prediction), len(w.prediction)), (60, 75))
            end(3600)
            self.check_no_prediction()
        self.assertEqual((w.start_extension.value(), w.extension.value()), (60, 75))

    def test_start_drag_switches_pen_choice_without_moving_controls(self):
        w = self.review(divergent=True)
        self.assertTrue(w.use_pen.isVisible() and w.use_pen.isEnabled())
        w.use_pen.click()
        self.check_layout()
        self.assertTrue(w.confirm_button.isEnabled())
        with self.drag(w.sliders[0]) as start:
            start(400)
            self.assertTrue(w.use_pen.isVisible())
            self.assertFalse(w.use_pen.isEnabled())
            self.assertFalse(w.use_pen.isChecked())
            first = self.check_both_ends()
            start(1600)
            self.check_both_ends(preview_only=True)
            start(3600)
            self.check_no_prediction()
            start(450)
            self.check_both_moved(first)
            start(0)
            self.assertTrue(w.use_pen.isVisible() and w.use_pen.isEnabled())
            self.check_no_prediction()
            self.assertFalse(w.confirm_button.isEnabled())

    def test_independent_sliders_scale_and_clear_only_their_own_end(self):
        w = self.review(compact=True)
        with self.drag(w.sliders[1]) as end:
            end(3200)
        self.check_both_ends()
        full = w.selection()
        with self.drag(w.start_extension) as extend:
            extend(50)
            self.check_both_ends()
            np.testing.assert_array_equal(w.start_prediction, full.predicted_start_points[:50])
            np.testing.assert_array_equal(w.prediction, full.predicted_points)
            extend(0)
            self.assertIsNone(w.preview.start_prediction)
            self.assertIsNone(w.selection().predicted_start_points)
            np.testing.assert_array_equal(w.selection().predicted_points, full.predicted_points)
            extend(100)
            self.assertEqual(w.selection(), full)
        with self.drag(w.extension) as extend:
            extend(30)
            self.check_both_ends()
            np.testing.assert_array_equal(w.start_prediction, full.predicted_start_points)
            np.testing.assert_array_equal(w.prediction, full.predicted_points[:30])
            extend(0)
            self.assertIsNone(w.preview.prediction)
            self.assertIsNone(w.selection().predicted_points)
            np.testing.assert_array_equal(w.selection().predicted_start_points, full.predicted_start_points)
        with self.drag(w.start_extension) as extend:
            extend(0)
            self.check_no_prediction()
            self.assertFalse(w.confirm_button.isEnabled())
        self.assertEqual(w.selection().times, full.times)
        self.assertEqual(w.selection().points, full.points)

    def test_gray_samples_do_not_affect_either_prediction(self):
        def inner_arc(noisy):
            w = self.review(noisy_context=noisy)
            with self.drag(w.sliders[0]) as start:
                start(200)
            with self.drag(w.sliders[1]) as end:
                end(3400)
                self.check_both_ends()
                self.assertEqual(w.recognition.kind, "circle")
            selection = w.selection()
            w.close()
            return selection

        self.assertEqual(inner_arc(False), inner_arc(True))

    def test_manual_disable_survives_drag_until_reenabled(self):
        w = self.review()
        with self.drag(w.start_extension) as extend:
            extend(80)
        with self.drag(w.extension) as extend:
            extend(90)
        w.predict.click()
        self.auto_predict = False
        with self.drag(w.sliders[1]) as end:
            for value in (3200, 2000, 3150):
                end(value)
                self.assertFalse(w.predict.isChecked())
                self.check_no_prediction()
        w.predict.click()
        self.auto_predict = True
        self.check_layout()
        self.check_both_ends()
        self.assertEqual((len(w.start_prediction), len(w.prediction)), (80, 90))
        self.assertTrue(w.confirm_button.isEnabled())
