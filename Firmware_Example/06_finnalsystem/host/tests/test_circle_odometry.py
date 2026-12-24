"""Exercise the displayed, causal pen coordinates without a serial device."""

import json
import unittest

import numpy as np

from host_app.ink.xy import Plane
from .test_ink_planar_tracking import length, model_for, signals, smooth, track


def sweep(duration, *, turns=1.0, aspect=1.0, **sensor):
    t = np.arange(0, duration + 2.25, 0.01)
    angle = turns * 2 * np.pi * smooth((t - 1) / duration)
    path = 80 * np.column_stack((np.sin(angle), aspect * (1 - np.cos(angle))))
    return signals(t, path, **sensor), path


class CircleOdometryTests(unittest.TestCase):
    def test_smooth_turns_in_both_directions_keep_phase_and_scale(self):
        for seconds in (2, 3, 4, 6):
            for direction in (1, -1):
                with self.subTest(seconds=seconds, direction=direction):
                    rows, expected = sweep(seconds, turns=direction)
                    model = model_for(rows)
                    actual, points = track(model, rows)
                    error = np.linalg.norm(actual - expected, axis=1)
                    self.assertLess(error.max(), max(15, 5.5 * seconds))
                    self.assertLess(error[-1], 5.5 * seconds)
                    np.testing.assert_allclose(np.ptp(actual, axis=0), 160, atol=10)
                    self.assertAlmostEqual(length(actual) / length(expected), 1, delta=0.025)
                    self.assertEqual(points[-1].pen_state, "locked")

    def test_wrist_tilt_and_noise_do_not_collapse_a_single_sweep(self):
        rows, expected = sweep(3, tilt=True, noise=0.6, bias=0.3, seed=1)
        xy, _ = track(model_for(rows), rows)
        self.assertLess(np.linalg.norm(xy - expected, axis=1).max(), 22)
        np.testing.assert_allclose(np.ptp(xy, axis=0), 160, atol=10)

    def test_open_arc_and_ellipse_are_not_forced_to_a_circle(self):
        for turns, aspect in ((0.75, 1.0), (1.0, 0.5)):
            with self.subTest(turns=turns, aspect=aspect):
                rows, expected = sweep(3, turns=turns, aspect=aspect)
                xy, _ = track(model_for(rows), rows)
                np.testing.assert_allclose(xy[-1], expected[-1], atol=20)
                np.testing.assert_allclose(np.ptp(xy, axis=0), np.ptp(expected, axis=0), atol=10)

    def test_straight_diagonal_does_not_gain_a_lateral_component(self):
        t = np.arange(0, 4, 0.01)
        path = np.outer(smooth((t - 1) / 1.5), (160, 96))
        rows = signals(t, path)
        xy, _ = track(model_for(rows), rows)
        np.testing.assert_allclose(xy[:, 1], 0.6 * xy[:, 0], atol=1e-6)
        np.testing.assert_allclose(xy[-1], path[-1], atol=5)

    def test_saved_mid_turn_replays_without_mutating_any_previous_sample(self):
        rows, _ = sweep(4, turns=-1)
        model = model_for(rows)
        prefix, points = track(model, rows[:290])
        saved = json.loads(json.dumps(model.snapshot(), allow_nan=False))
        self.assertLess(saved["pen"]["lateral_impulse"], 0)
        expected, _ = track(model, rows[290:])
        np.testing.assert_array_equal(prefix, [(p.pen_x, p.pen_y) for p in points])
        clone = Plane(model.base, model.settings)
        clone.last = rows[289, 0]
        clone.restore(saved)
        actual, _ = track(clone, rows[290:])
        np.testing.assert_allclose(actual, expected, rtol=0, atol=1e-6)
        del saved["pen"]["lateral_impulse"]
        clone.restore(saved)
        self.assertEqual(clone.pen.lateral_impulse, 0)
        np.testing.assert_array_equal(clone.pen.p, prefix[-1])
