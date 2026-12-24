"""Known motions for the default XY channel. Coordinates in mm, time in seconds."""

import json
import unittest

import numpy as np

from host_app.ink.xy import G, Plane, Settings, calibrate


def smooth(u):
    u = np.clip(u, 0, 1)
    return u**3 * (10 - 15 * u + 6 * u**2)


def signals(t, position, noise=0, bias=0, tilt=False, seed=0):
    dt = t[1] - t[0]
    velocity = np.gradient(position, dt, axis=0)
    acceleration = np.gradient(velocity, dt, axis=0) / G
    a = np.zeros((len(t), 11 if tilt else 7))
    a[:, 0], a[:, 1:3], a[:, 3] = t, acceleration, 1
    if tilt:
        angle = np.deg2rad(17) * np.sin(4.1 * (t - 1)) * smooth((t - 1) / 0.6)
        angle *= 1 - smooth((t - t[-1] + 2.1) / 0.6)
        s, c = np.sin(angle), np.cos(angle)
        a[:, 2] = acceleration[:, 1] * c + s
        a[:, 3] = c - acceleration[:, 1] * s
        a[:, 4] = np.rad2deg(np.gradient(angle, dt)) * 0.995
        a[:, 7] = np.rad2deg(angle)
        a[:, 10] = 1
    rng = np.random.default_rng(seed)
    a[:, 1:4] += rng.normal(0, noise / 1000, (len(t), 3))
    a[:, 4:7] += rng.normal(0, noise / 10, (len(t), 3))
    residual = np.column_stack(
        (1 + 0.55 * np.sin(0.91 * t), -0.66 + 0.33 * np.cos(0.3 * t))
    )
    a[:, 1:3] += residual * (bias / 1000 * smooth((t - 1) / 0.55))[:, None]
    return a


def model_for(rows):
    base = calibrate(rows[:101])
    return Plane(
        base,
        Settings(
            deadband=round(base.threshold, 1),
            gyro_limit=round(base.angular_threshold, 1),
        ),
    )


def track(model, rows):
    pts = [model.step(r) for r in rows]
    return np.array([(q.pen_x, q.pen_y) for q in pts]), pts


def length(xy):
    return np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()


def periodic(duration, hz, line=False):
    t = np.arange(0, duration + 2.5, 0.01)
    speed = smooth((t - 1) / 0.48) * (1 - smooth((t - duration - 0.52) / 0.48))
    phase = 2 * np.pi * hz * np.cumsum(speed) * 0.01
    xy = 100 * np.column_stack((1 - np.cos(phase), np.sin(phase)))
    if line:
        xy[:, 1] = 0
    return t, xy


class TrackingTests(unittest.TestCase):
    def test_second_brake_pulse_cannot_start_a_runaway_return(self):
        # A sharp final braking pulse used to reset the local speed peak and
        # sustain a fictitious reverse cruise through the entire rest period.
        t = np.arange(0, 5, 0.01)

        def ramp(x):
            return (1 - np.cos(np.pi * np.clip(x, 0, 1))) / 2

        speed = (250 * ramp((t - 1) / 0.16) - 195 * ramp((t - 1.37) / 0.22)
                 - 55 * ramp((t - 1.625) / 0.06))
        accel = np.gradient(speed, 0.01) / G
        for degrees in (0, 15):
            with self.subTest(degrees=degrees):
                angle = np.deg2rad(degrees) * ramp((t - 1) / 0.5)
                rows = np.zeros((len(t), 11))
                rows[:, 0], rows[:, 3], rows[:, 10] = t, 1, 1
                rows[:, 1] = accel * np.cos(angle)
                rows[:, 2] = -accel * np.sin(angle)
                rows[:, 6] = np.rad2deg(np.gradient(angle, 0.01))
                rows[:, 9] = np.rad2deg(angle)
                xy, pts = track(Plane(calibrate(rows[:90]), Settings()), rows)
                self.assertGreater(xy[156, 0], 80)
                self.assertTrue(all(p.still and p.pen_state == "locked" for p in pts[205:]))
                self.assertLess(np.ptp(xy[205:], axis=0).max(), 1e-7)

    def test_cruises_through_rotated_square_keep_every_edge(self):
        angles = 0.4 + np.arange(4) * np.pi / 2
        legs = 430 * np.column_stack((np.cos(angles), np.sin(angles)))
        self._check_cruise_legs(legs, spacing=2.7, ramp=0.23)

    def test_two_forward_cruises_accumulate_displacement(self):
        self._check_cruise_legs([(400, 0), (400, 0)], spacing=2.5, ramp=0.24)

    def _check_cruise_legs(self, legs, spacing, ramp):
        t = np.arange(0, 15, 0.01)
        path = np.zeros((len(t), 2))
        boundaries = 1 + spacing * np.arange(len(legs) + 1)
        # Each brake ends just 20 ms before the next launch.
        for start, leg in zip(boundaries[:-1], legs, strict=True):
            u = t - start
            speed = smooth(u / ramp) * (1 - smooth((u - spacing + ramp + 0.02) / ramp))
            path += np.outer(np.cumsum(speed) / speed.sum(), leg)
        indices = np.rint(boundaries * 100).astype(int)
        for noise, bias in [(0, 0), (1.1, 2), (4, 1.5)]:
            with self.subTest(noise=noise, bias=bias):
                rows = signals(t, path, noise, bias)
                xy, pts = track(model_for(rows), rows)
                measured = np.diff(xy[indices], axis=0)
                self.assertLess(np.max(np.linalg.norm(measured - legs, axis=1)), 25)
                self.assertLess(np.max(np.linalg.norm(xy - path, axis=1)), 35)
                self.assertAlmostEqual(length(xy) / length(path), 1, delta=0.05)
                self.assertTrue(all(p.still for p in pts[-100:]))
                self.assertLess(np.ptp(xy[indices[-1] + 40 :], axis=0).max(), 1e-7)

    def test_fast_reversals_keep_each_return_stroke(self):
        for gap in (0, 0.05):
            # The returning launch has the same sign as the preceding brake.
            starts = 1.2 + np.arange(8) * (0.4 + gap)
            t = np.arange(0, 1.2 + 8 * (0.4 + gap) + 2, 0.01)
            path = np.zeros((len(t), 2))
            for i, start in enumerate(starts):
                path[:, 0] += (-1) ** i * 120 * smooth((t - start) / 0.4)
            ends = np.rint((starts + 0.4) * 100).astype(int)
            for noise, bias in [(0, 0), (1.1, 2.0)]:
                with self.subTest(gap=gap, noise=noise):
                    rows = signals(t, path, noise, bias)
                    xy, pts = track(model_for(rows), rows)
                    np.testing.assert_allclose(xy[ends], path[ends], atol=30)
                    self.assertLess(np.max(np.linalg.norm(xy - path, axis=1)), 40)
                    self.assertAlmostEqual(length(xy) / length(path), 1, delta=0.08)
                    self.assertLess(np.linalg.norm(xy[-1] - path[-1]), 25)
                    self.assertEqual(pts[-1].pen_state, "locked")
                    self.assertLess(np.ptp(xy[-100:], axis=0).max(), 1e-7)

    def test_gentle_brake_after_four_second_cruise(self):
        brake_start = 1 + 0.25 + 4
        stop = brake_start + 2.4
        t = np.arange(0, stop + 2.5, 0.01)
        speed = 145 * smooth((t - 1) / 0.25) * (1 - smooth((t - brake_start) / 2.4))
        path = np.outer(np.cumsum(speed) * 0.01, [1, 0])
        for noise, bias in [(0, 0), (1.1, 2.0)]:
            with self.subTest(noise=noise, bias=bias):
                rows = signals(t, path, noise, bias)
                xy, pts = track(model_for(rows), rows)
                self.assertTrue(all(130 < p.pen_vx < 160 for p in pts[170:520]))
                self.assertLess(
                    np.max(np.linalg.norm(xy - path, axis=1)), 60 if noise else 30
                )
                self.assertAlmostEqual(length(xy) / length(path), 1, delta=0.08)
                rest = xy[t >= stop + 0.4]
                self.assertLess(np.max(np.linalg.norm(rest - rest[0], axis=1)), 12)
                self.assertTrue(all(p.still for p in pts[-100:]))
                self.assertLess(np.ptp(xy[-100:], axis=0).max(), 1e-7)

    def test_residual_survives_short_pause_and_legacy_states_restore(self):
        t = np.arange(0, 10, 0.01)
        path = np.zeros((len(t), 2))
        for i, leg in enumerate([(140, 0), (0, 180), (-190, 0), (0, -155)]):
            path += np.outer(smooth((t - 1 - 1.58 * i) / 1.55), leg)
        rows = signals(t, path, noise=1.1, bias=2)
        model = model_for(rows)
        snapshots, expected = {}, []
        for i, row in enumerate(rows):
            p = model.step(row)
            expected.append((p.pen_x, p.pen_y, p.pen_vx, p.pen_vy))
            pen = model.pen
            if pen.residual.any() and pen.paused not in snapshots:
                snapshots[pen.paused] = (
                    i,
                    json.loads(json.dumps(model.snapshot(), allow_nan=False)),
                )
        self.assertEqual(set(snapshots), {True, False})
        self.assertTrue(model.locked)
        np.testing.assert_array_equal(model.pen.residual, [0, 0])
        for paused, (i, state) in snapshots.items():
            with self.subTest(paused=paused):
                clone = Plane(model.base, model.settings)
                clone.last = t[i]
                clone.restore(state)
                np.testing.assert_array_equal(
                    clone.pen.residual, state["pen"]["residual"]
                )
                _, tail = track(clone, rows[i + 1 :])
                actual = [(p.pen_x, p.pen_y, p.pen_vx, p.pen_vy) for p in tail]
                np.testing.assert_allclose(actual, expected[i + 1 :], rtol=0, atol=1e-6)

        # Old recordings may lack just the residual or the whole observer.
        saved = snapshots[False][1]["pen"]
        legacy_keys = (
            "p",
            "v",
            "prev",
            "peak_v",
            "brake",
            "distance",
            "age",
            "peak",
            "quiet",
            "brake_time",
            "paused",
        )
        legacy = {k: saved[k] for k in legacy_keys}
        legacy["bias"] = [0.0, 0.0]
        for old in (legacy, {k: v for k, v in saved.items() if k != "residual"}):
            with self.subTest(observer="observed" in old):
                model.pen.restore(saved)
                model.pen.restore(old)
                np.testing.assert_array_equal(model.pen.residual, [0, 0])
                np.testing.assert_array_equal(model.pen.p, saved["p"])
                np.testing.assert_array_equal(model.pen.v, saved["v"])
                self.assertEqual(model.pen.distance, saved["distance"])
                np.testing.assert_array_equal(
                    model.pen.observed, old.get("observed", old["v"])
                )

    def test_extended_cruise_does_not_expire_into_reverse_motion(self):
        t = np.arange(0, 10.5, 0.01)
        speed = smooth((t - 1) / 0.22) * (1 - smooth((t - 8.78) / 0.22))
        path = np.outer(np.cumsum(speed) / speed.sum(), [1440, 0])
        rows = signals(t, path, noise=1.1, bias=0.8)
        xy, points = track(model_for(rows), rows)
        self.assertLess(np.max(np.linalg.norm(xy - path, axis=1)), 30)
        self.assertTrue(all(p.pen_vx > 150 for p in points[150:870]))
        self.assertEqual(points[-1].pen_state, "locked")

    def test_cruise_preserves_velocity_and_braking_stops_at_destination(self):
        t = np.arange(0, 5.5, 0.01)
        speed = smooth((t - 1) / 0.22) * (1 - smooth((t - 3.78) / 0.22))
        expected = np.outer(np.cumsum(speed) / speed.sum(), [400, 300])
        for noise, bias in [(0, 0), (1.1, 2.0)]:
            with self.subTest(noise=noise, bias=bias):
                rows = signals(t, expected, noise, bias)
                xy, points = track(model_for(rows), rows)
                self.assertTrue(all(q.pen_state == "coasting" for q in points[170:360]))
                self.assertLess(
                    np.linalg.norm(xy[-1] - expected[-1]), 20 if noise else 5
                )
                self.assertLess(np.max(np.linalg.norm(xy - expected, axis=1)), 24)
                self.assertTrue(points[-1].still)
                np.testing.assert_array_equal(xy[-60:].std(0).round(7), [0, 0])

    def test_no_loss_of_displacement_across_repeated_stops_and_turns(self):
        t = np.arange(0, 22, 0.01)
        path = np.zeros((len(t), 2))
        stops = []
        for i in range(12):
            theta = 0.42 + (i % 2) * np.pi / 2
            start = 1 + 1.6 * i
            path += np.outer(
                145 * smooth((t - start) / 0.8), [np.cos(theta), np.sin(theta)]
            )
            stops.append(round((start + 1.35) * 100))
        rows = signals(t, path)
        model = model_for(rows)
        xy, points = track(model, rows)
        np.testing.assert_allclose(xy[stops], path[stops], atol=16)
        self.assertTrue(all(points[k].still for k in stops))
        self.assertGreater(model.pen.distance, 0.98 * 12 * 145)
        self.assertGreater(np.linalg.norm(xy[-1]), 1200)

    def test_slow_rotated_square_has_four_edges_without_pausing(self):
        t = np.arange(0, 14.5, 0.01)
        path = np.zeros((len(t), 2))
        corners = []
        for i in range(8):
            theta = 0.43 + i * np.pi / 2
            start = 1 + 1.5 * i
            path += np.outer(
                160 * smooth((t - start) / 1.5), [np.cos(theta), np.sin(theta)]
            )
            corners.append(round((start + 1.53) * 100))
        rows = signals(t, path)
        xy, _ = track(model_for(rows), rows)
        np.testing.assert_allclose(xy[corners], path[corners], atol=10)
        self.assertGreater(length(xy), 0.97 * length(path))

    def test_noisy_slow_corners_do_not_trigger_a_runaway_cruise(self):
        t = np.arange(0, 14.5, 0.01)
        path = np.zeros((len(t), 2))
        for i in range(8):
            theta = 0.43 + i * np.pi / 2
            path += np.outer(
                160 * smooth((t - 1 - 1.5 * i) / 1.5), [np.cos(theta), np.sin(theta)]
            )
        corners = np.arange(100, 1301, 150)
        for seed in (0, 3):
            with self.subTest(seed=seed):
                rows = signals(t, path, noise=5, bias=1.5, seed=seed)
                xy, points = track(model_for(rows), rows)
                sides = np.linalg.norm(np.diff(xy[corners], axis=0), axis=1)
                self.assertTrue(np.all((sides > 110) & (sides < 195)), sides)
                self.assertLess(np.max(np.linalg.norm(xy - path, axis=1)), 145)
                self.assertTrue(all(q.pen_state == "locked" for q in points[-50:]))
                np.testing.assert_allclose(xy[-50:], np.tile(xy[-1], (50, 1)))

    def test_thirty_second_continuous_motion_retains_scale(self):
        t, path = periodic(30, 0.65)
        rows = signals(t, path, noise=1.1, bias=2)
        xy, pts = track(model_for(rows), rows)
        self.assertTrue(all(p.pen_state == "continuous" for p in pts[450:2900]))
        self.assertAlmostEqual(length(xy) / length(path), 1, delta=0.05)
        # Compare path error to ground truth, including late motion and rest.
        self.assertLess(np.max(np.linalg.norm(xy - path, axis=1)), 125)
        windows = np.array_split((xy - path)[500:3000], 5)
        self.assertLess(
            max(np.linalg.norm(w.mean(0) - windows[0].mean(0)) for w in windows), 55
        )
        self.assertEqual(pts[-1].pen_state, "locked")
        self.assertLess(np.ptp(xy[-70:], axis=0).max(), 1e-7)

    def test_return_impulses_are_not_discarded(self):
        for hz, tilt in [(0.45, False), (0.65, True), (0.9, False), (1.2, False)]:
            with self.subTest(hz=hz, tilt=tilt):
                t, path = periodic(12, hz, line=True)
                rows = signals(t, path, noise=1.1, bias=0.8, tilt=tilt)
                xy, pts = track(model_for(rows), rows)
                self.assertAlmostEqual(length(xy) / length(path), 1, delta=0.13)
                self.assertLess(np.max(np.linalg.norm(xy - path, axis=1)), 230)
                self.assertGreater(np.ptp(xy[-500:-180, 0]), 160)
                measured = max(np.hypot(p.ax, p.ay) for p in pts)
                self.assertLess(
                    max(np.hypot(p.pen_ax, p.pen_ay) for p in pts), 3 * measured
                )

    def test_board_settling_cannot_relaunch_a_stopped_hand(self):
        t = np.arange(0, 8.3, 0.01)
        path = np.outer(smooth((t - 1) / 0.8), [155, 70])
        for degrees in (0.12, 0.3, 0.6):
            rows = np.column_stack(
                (
                    signals(t, path),
                    degrees * smooth(t - 1.5),
                    np.zeros((len(t), 2)),
                    np.ones(len(t)),
                )
            )
            xy, pts = track(model_for(rows), rows)
            self.assertTrue(all(p.still for p in pts[280:]))
            self.assertLess(np.linalg.norm(xy[280] - path[-1]), 18)
            np.testing.assert_array_equal(xy[-1], xy[280])

    def test_clock_regularizes_bursts_and_preserves_gaps_and_raw_timestamps(self):
        t, path = periodic(9, 0.8)
        regular = signals(t, path)
        burst = regular.copy()
        burst[:, 0] = (np.arange(len(t)) // 3) * 0.03
        xy, _ = track(model_for(regular), regular)
        m = model_for(burst)
        jittered, pts = track(m, burst)
        np.testing.assert_array_equal([p.t for p in pts], burst[:, 0])
        self.assertLess(np.std([p.sample_dt_s for p in pts[1:]]), 0.0005)
        self.assertLess(np.max(np.linalg.norm(xy - jittered, axis=1)), 8)
        gap = burst[-1].copy()
        gap[0] += 0.075
        self.assertGreater(m.step(gap).sample_dt_s, 0.05)
        gap[0] += 0.121
        with self.assertRaises(ValueError):
            m.step(gap)

    def test_saved_state_replays_from_hold_turn_and_midmotion(self):
        t, path = periodic(10, 0.9, line=True)
        rows = signals(t, path, noise=0.45, bias=0.8)
        rows[:, 0] = (np.arange(len(t)) // 2) * 0.02 + 80000
        m = model_for(rows)
        snapshots = {}
        points = []
        for i, row in enumerate(rows):
            points.append(m.step(row))
            if m.tracking_state not in snapshots:
                snapshots[m.tracking_state] = (
                    i,
                    json.loads(json.dumps(m.snapshot(), allow_nan=False)),
                )
        self.assertTrue({"locked", "braking", "continuous"}.issubset(snapshots))
        for state, (i, snapshot) in snapshots.items():
            with self.subTest(state=state):
                other = Plane(m.base, m.settings)
                other.last = 0
                other.restore(snapshot)
                tail = rows[i + 1 :].copy()
                tail[:, 0] -= rows[i, 0]
                xy, pts = track(other, tail)
                np.testing.assert_allclose(
                    xy, [(q.pen_x, q.pen_y) for q in points[i + 1 :]], atol=1e-6
                )
                self.assertEqual(
                    [q.pen_state for q in pts], [q.pen_state for q in points[i + 1 :]]
                )

    def test_all_live_channels_are_invariant_to_translation(self):
        t, path = periodic(6, 0.8)
        rows = signals(t, path, noise=0.35, tilt=True)
        a, b = model_for(rows), model_for(rows)
        offset = np.array([850.0, -410.0])
        for j, r in enumerate(rows):
            if j in (0, 240, 500):
                b.pen.p += offset
                b.rel_p += offset
                b.p += offset
            qa, qb = a.step(r), b.step(r)
            expected = offset * (1 + int(j >= 240) + int(j >= 500))
            for prefix in ("pen_", "rel_", "live_"):
                delta = np.array(
                    [
                        getattr(qb, prefix + k) - getattr(qa, prefix + k)
                        for k in ("x", "y")
                    ]
                )
                if np.linalg.norm(delta - expected) > 1e-6:
                    self.fail(f"{prefix} position feedback at {j}")
        self.assertAlmostEqual(a.pen.distance, b.pen.distance)
