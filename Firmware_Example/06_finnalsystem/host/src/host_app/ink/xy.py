"""Causal horizontal inertial odometry. No shape, endpoint or closure assumptions."""

from collections import deque
from dataclasses import dataclass
from math import cos, exp, pi, radians, sin

import numpy as np

from .freehand import Freehand, observed_velocity
from .odometry import rotation

G = 9806.65  # mm/s²
MAX_GAP = 0.12
RELATIVE_HZ = 0.35


@dataclass
class Settings:
    trim_x: float = 0.0  # mg
    trim_y: float = 0.0
    deadband: float = 2.0  # mg, horizontal vector norm
    gyro_limit: float = 2.0  # deg/s
    hold: float = 0.22  # s
    cutoff: float = 8.0  # Hz
    zupt: bool = True
    tilt_assist: bool = True  # Use paired device roll/pitch when available.


@dataclass
class Baseline:
    basis: list
    gyro_bias: list
    noise: list
    gyro_noise: list
    threshold: float
    angular_threshold: float
    gravity_g: float
    duration: float
    count: int
    tilt_offset: list | None = None
    period_s: float | None = None


class SampleClock:
    """Recover fixed-rate IMU intervals while keeping the host clock for gaps."""

    def __init__(self, base):
        self.period = base.period_s or base.duration / max(1, base.count - 1)
        if not 0 < self.period <= MAX_GAP:
            raise ValueError("静止记录的采样周期无效")
        self.lag = 0.0

    def advance(self, elapsed):
        if not 0 <= elapsed <= MAX_GAP:
            raise ValueError("数据间隔异常")
        # USB can deliver several frames at the same instant. Spread the
        # phase error over ~0.35 s instead of weighting a single frame by it.
        available = elapsed + self.lag
        error = available - self.period
        if abs(error) > max(0.04, 3.5 * self.period):
            # A larger discontinuity is not ordinary delivery jitter.
            dt = max(0.0, available)
        else:
            dt = max(0.0, self.period + error * (1 - exp(-self.period / 0.35)))
        self.lag = available - dt
        return dt


def board_up(row):
    roll, pitch = radians(row[7]), radians(row[8])
    return np.array([-sin(pitch), sin(roll) * cos(pitch), cos(roll) * cos(pitch)])


def horizontal_basis(gravity):
    up = gravity / np.linalg.norm(gravity)
    # Project the initial sensor X axis onto the horizontal plane.
    x = np.array([1.0, 0.0, 0.0]) - up[0] * up
    if np.linalg.norm(x) < 0.1:
        x = np.cross([0.0, 1.0, 0.0], up)
    x /= np.linalg.norm(x)
    return np.stack((x, np.cross(up, x), up))


def calibrate(rows):
    a = np.asarray(rows, dtype=float)
    if (
        a.ndim != 2
        or a.shape[1] not in (7, 11)
        or len(a) < 20
        or not np.isfinite(a).all()
    ):
        raise ValueError("有效样本不足")
    dt = np.diff(a[:, 0])
    if dt.min() < 0 or dt.max() > MAX_GAP or dt.sum() < 0.44:
        raise ValueError("静止记录不连续")
    acc, gyro = a[:, 1:4], a[:, 4:7]
    gravity, bias = acc.mean(0), gyro.mean(0)
    magnitude = np.linalg.norm(gravity)
    if not 0.88 < magnitude < 1.12 or np.linalg.norm(bias) > 4:
        raise ValueError("检测到平移或持续转动")
    if (
        acc.std(0).max() > 0.015
        or gyro.std(0).max() > 3
        or np.linalg.norm(acc - gravity, axis=1).max() > 0.09
        or np.linalg.norm(gyro - bias, axis=1).max() > 16
    ):
        raise ValueError("手持波动过大")
    basis = horizontal_basis(gravity)
    tilt_offset = None
    if a.shape[1] == 11:
        paired = a[a[:, 10] == 1]
        if len(paired) >= 0.8 * len(a):
            offset = paired[:, 1:4].mean(0) / magnitude - np.mean(
                [board_up(r) for r in paired], axis=0
            )
            if np.linalg.norm(offset) < 0.05:
                tilt_offset = offset.tolist()
    # Estimate noise after compensating the small rotations of a handheld IMU.
    pose = basis.copy()
    projected = []
    rates = np.deg2rad(gyro - bias)
    # Estimate the frame period from the entire calibration, so the first
    # and last USB reads do not determine the scale of all future motion.
    index = np.arange(len(a)) - (len(a) - 1) / 2
    period = float(index @ (a[:, 0] - a[0, 0]) / (index @ index))
    for i, v in enumerate(acc):
        if i:
            pose = pose @ rotation((rates[i - 1] + rates[i]) * (0.5 * period))
        projected.append((pose[:2] @ v) * 1000)
    xy = np.array(projected)
    noise = xy.std(0)
    threshold = np.clip(np.percentile(np.linalg.norm(xy, axis=1), 98) * 1.15, 0.8, 18)
    angular = np.clip(
        np.percentile(np.linalg.norm(gyro - bias, axis=1), 98) * 1.15, 0.6, 8
    )
    return Baseline(
        basis.tolist(),
        bias.tolist(),
        noise.tolist(),
        gyro.std(0).tolist(),
        float(threshold),
        float(angular),
        float(magnitude),
        float(dt.sum()),
        len(a),
        tilt_offset,
        period,
    )


@dataclass
class Point:
    t: float
    x: float
    y: float
    vx: float
    vy: float
    ax: float
    ay: float
    raw_x: float
    raw_y: float
    gyro: float
    still: bool
    live_x: float = 0.0
    live_y: float = 0.0
    live_vx: float = 0.0
    live_vy: float = 0.0
    rel_x: float = 0.0
    rel_y: float = 0.0
    rel_vx: float = 0.0
    rel_vy: float = 0.0
    rel_ax: float = 0.0
    rel_ay: float = 0.0
    pen_x: float = 0.0
    pen_y: float = 0.0
    pen_vx: float = 0.0
    pen_vy: float = 0.0
    pen_ax: float = 0.0
    pen_ay: float = 0.0
    sample_dt_s: float = 0.0
    clock_lag_s: float = 0.0
    pen_state: str = "idle"
    pen_age_s: float = 0.0


class Plane:
    def __init__(self, base, settings):
        self.base = base
        self.settings = settings
        self.pose = np.array(base.basis)
        self.bias = np.array(base.gyro_bias)
        self.tilt_offset = (
            None if base.tilt_offset is None else np.array(base.tilt_offset)
        )
        self.hand_noise = float(np.linalg.norm(base.noise))
        self.angular_noise = float(np.linalg.norm(base.gyro_noise))
        self.last = None
        self.clock = SampleClock(base)
        self.rate = np.zeros(3)
        self.using_board = False
        self.zero()

    def zero(self):
        self.distance = 0.0
        self.quiet = self.settings.hold
        self.p = np.zeros(2)
        self.v = np.zeros(2)
        self.rel_p = np.zeros(2)
        self.rel_v = np.zeros(2)
        self.rel_offset = np.zeros(2)
        self.rel_distance = 0.0
        self.pen = Freehand()
        self.prev = np.zeros(2)
        self.filtered = np.zeros(2)
        self.locked = True
        self.onset = 0.0
        self.trend = np.zeros(2)
        self.window = deque(maxlen=1024)
        self.travel_deg = 0.0
        self.peak_mg = 0.0
        self.peak_speed = 0.0
        self.cruising = False
        self.stable_time = 0.0
        self.stable_gravity = None
        self.previous_xy = None
        self.previous_input = None
        self.stroke = []
        self.stroke_start = None
        self.stroke_length = 0.0
        self.end_error = np.zeros(2)

    def snapshot(self):
        return {
            "clock_lag_s": self.clock.lag,
            "tilt_offset": None
            if self.tilt_offset is None
            else self.tilt_offset.tolist(),
            "pose": self.pose.tolist(),
            "rate": self.rate.tolist(),
            "p": self.p.tolist(),
            "v": self.v.tolist(),
            "rel_p": self.rel_p.tolist(),
            "rel_v": self.rel_v.tolist(),
            "rel_offset": self.rel_offset.tolist(),
            "rel_distance": self.rel_distance,
            "pen": self.pen.snapshot(),
            "prev": self.prev.tolist(),
            "filtered": self.filtered.tolist(),
            "distance": float(self.distance),
            "quiet": float(self.quiet),
            "locked": self.locked,
            "onset": self.onset,
            "trend": self.trend.tolist(),
            "travel_deg": self.travel_deg,
            "peak_mg": self.peak_mg,
            "peak_speed": self.peak_speed,
            "cruising": self.cruising,
            "stable_time": self.stable_time,
            "stable_gravity": None
            if self.stable_gravity is None
            else self.stable_gravity.tolist(),
            "bias": self.bias.tolist(),
            "window": [[float(r[0] - self.last), *r[1:]] for r in self.window],
            "previous_xy": None
            if self.previous_xy is None
            else self.previous_xy.tolist(),
            "previous_input": None
            if self.previous_input is None
            else self.previous_input.tolist(),
            "stroke_age": None
            if self.stroke_start is None
            else self.last - self.stroke_start,
        }

    def restore(self, state):
        lag = float(state.get("clock_lag_s", 0.0))
        if not np.isfinite(lag) or abs(lag) > MAX_GAP * 4:
            raise ValueError("记录中的采样时钟无效")
        self.clock.lag = lag
        if state.get("tilt_offset") is not None:
            offset = np.asarray(state["tilt_offset"], dtype=float)
            if (
                offset.shape != (3,)
                or not np.isfinite(offset).all()
                or np.linalg.norm(offset) > 0.05
            ):
                raise ValueError("记录中的倾角校正无效")
            self.tilt_offset = offset
        for name in ("pose", "rate", "p", "v", "prev", "filtered"):
            value = np.asarray(state[name], dtype=float)
            if value.shape != getattr(self, name).shape or not np.isfinite(value).all():
                raise ValueError("记录中的积分状态无效")
            setattr(self, name, value)
        self.distance = float(state["distance"])
        if "pen" in state:
            self.pen.restore(state["pen"])
        elif state.get("stroke_age") is not None and state["stroke_age"] > 1.35:
            # Old rolling buffers may start well into motion. A fresh launch
            # with zero initial velocity would manufacture a large impulse.
            self.pen.resume_motion()
        if "rel_p" in state:
            for name in ("rel_p", "rel_v", "rel_offset"):
                if name == "rel_offset" and name not in state:
                    continue
                value = np.asarray(state[name], dtype=float)
                if value.shape != (2,) or not np.isfinite(value).all():
                    raise ValueError("记录中的相对运动状态无效")
                setattr(self, name, value)
            self.rel_distance = float(state["rel_distance"])
            if not np.isfinite(self.rel_distance) or self.rel_distance < 0:
                raise ValueError("记录中的相对路程无效")
        self.quiet = float(state["quiet"])
        self.cruising = bool(state.get("cruising", False))
        self.locked = bool(state.get("locked", self.quiet >= self.settings.hold))
        if state.get("stroke_age") is not None:
            self.stroke_start = self.last - float(state["stroke_age"])
        for key in ("onset", "travel_deg", "peak_mg", "peak_speed", "stable_time"):
            setattr(self, key, float(state.get(key, 0)))
        for key in ("bias", "previous_xy", "previous_input", "trend", "stable_gravity"):
            if state.get(key) is not None:
                value = np.asarray(state[key], dtype=float)
                if (
                    value.shape != (3 if key in ("bias", "stable_gravity") else 2,)
                    or not np.isfinite(value).all()
                ):
                    raise ValueError("记录中的滤波状态无效")
                setattr(self, key, value)
        if state.get("window"):
            window = np.asarray(state["window"], dtype=float)
            if (
                window.ndim != 2
                or window.shape[1] != 7
                or not np.isfinite(window).all()
            ):
                raise ValueError("记录中的静止窗口无效")
            window[:, 0] += self.last
            self.window.extend(window.tolist())

    def _rest_window(self, row, dt, spin, magnitude):
        """A stable raw gravity vector can reveal a stop even with a bad tilt estimate."""
        cfg, t = self.settings, row[0] - self.clock.lag
        self.cruising = False
        self.window.append([t, *row[1:7]])
        # Shifting absolute perf_counter times to a CSV origin must not put
        # an extra frame into a window whose length is exactly the threshold.
        held = cfg.hold - 1e-8
        while len(self.window) > 2 and t - self.window[1][0] >= held:
            self.window.popleft()
        if self.locked:
            self.trend += (self.filtered - self.trend) * (1 - exp(-dt / 0.055))
            # A hand tremor can be coherent over several USB reads. Require
            # a sustained trend above the calibrated noise, while allowing a
            # strong launch or a turn to bypass the waiting interval below.
            onset_limit = max(
                0.65, cfg.deadband * 0.5, min(cfg.deadband, self.hand_noise * 1.05)
            )
            moving = np.linalg.norm(self.trend) > onset_limit or spin > cfg.gyro_limit
            self.onset = self.onset + dt if moving else 0.0
            if (
                self.onset < 0.05
                and magnitude < max(5, 2 * cfg.deadband)
                and spin < max(5, 2 * cfg.gyro_limit)
            ):
                return True
            self.locked = False
            self.window.clear()
            self.onset = 0.0
        self.travel_deg += max(0.0, spin - cfg.gyro_limit) * dt
        self.peak_mg = max(self.peak_mg, magnitude)
        speed = np.linalg.norm(self.v)
        self.peak_speed = max(self.peak_speed, speed)
        if len(self.window) < 4 or t - self.window[0][0] < held:
            return False
        a = np.asarray(self.window)
        acc = a[:, 1:4]
        gravity = acc.mean(0)
        rms = np.sqrt(np.mean(np.sum((a[:, 4:] - self.bias) ** 2, axis=1)))
        scatter = np.linalg.norm(acc.std(0)) * 1000
        # Without board inclination, even a small gyro bias can project gravity
        # into XY over several straight legs. A translating hand may still have
        # a quiet gyro. Check against the original calibration so a sustained
        # rotation cannot drag the reference along with it.
        if (
            (not cfg.tilt_assist or self.tilt_offset is None)
            and self.travel_deg < 1.5
            and self.hand_noise > 3
            and rms < cfg.gyro_limit
        ):
            mean_rate = a[:, 4:].mean(0)
            uncertainty = min(0.5, 2 * self.angular_noise / len(a) ** 0.5)
            if np.linalg.norm(mean_rate - self.base.gyro_bias) < uncertainty:
                self.bias += (mean_rate - self.bias) * (1 - exp(-dt / 1.2))
        # During a slow corner, braking on one axis and launching on the
        # other can cancel in the mean and pass a noisy hand's scatter limit.
        changing = False
        if self.travel_deg < 1.5 and cfg.deadband > 6:
            half = len(acc) // 2
            change_mg = np.linalg.norm(acc[:half].mean(0) - acc[-half:].mean(0)) * 1000
            changing = change_mg > max(4, cfg.deadband * 0.55)
        if (
            rms > cfg.gyro_limit
            or changing
            or scatter > max(3.0, cfg.deadband * 1.1)
            or abs(np.linalg.norm(gravity) - self.base.gravity_g) > 0.025
        ):
            self.stable_time = 0.0
            self.stable_gravity = None
            return False
        if self.stable_gravity is None or np.linalg.norm(
            gravity - self.stable_gravity
        ) * 1000 > max(2, cfg.deadband * 0.55):
            self.stable_gravity = gravity
            self.stable_time = 0.0
        self.stable_time += dt
        # A zero crossing in the middle of a stroke is not a stop. Require
        # deceleration or a longer stable interval when there was little rotation.
        horizontal = (self.pose[:2] @ gravity) * 1000
        residual = np.linalg.norm(horizontal)
        # A brake can reset Freehand's local peak and turn, making recoil
        # look like a fresh launch. Keep the full interval's gyro and velocity
        # evidence through the quiet window above. A real straight cruise can
        # last arbitrarily long and must not be stopped by a timer alone.
        slowing = speed <= max(12, self.peak_speed * 0.58)
        if self.pen.can_coast(residual, cfg) and not self._brake_recoil(speed, slowing):
            # For a weak launch the zero crossing at peak speed can look
            # like a cruise. Keep integrating until the quiet interval lasts.
            if (
                not self.pen.cruise_time
                and self.pen.peak_accel < 4 * cfg.deadband * (G / 1000)
                and self.stable_time < 0.15
            ):
                return False
            # Integrate departures from the cruise baseline, even a slow
            # deceleration too small to exceed the full startup threshold.
            mean = horizontal - (cfg.trim_x, cfg.trim_y)
            change = 0.5 * (self.filtered + mean) - self.pen.residual * (1000 / G)
            self.cruising = bool(
                self.pen.cruise_time < 1.0
                or np.linalg.norm(change) < max(1.6, cfg.deadband * 0.6)
            )
            return False
        if self.travel_deg < 1.5:
            if (
                self.pen.cruise_time
                and residual > max(2.3, cfg.deadband * 0.8)
                and self.stable_time < 1.35
            ):
                # Leveling on a weak brake would turn it into a gravity error.
                return False
            if (
                not slowing or residual > max(2, cfg.deadband * 0.60)
            ) and self.stable_time < 0.57:
                return False
            if (
                residual > max(8, cfg.deadband, self.peak_mg * 0.65)
                and self.stable_time < 0.85
            ):
                return False
        self.locked = True
        self.end_error = (
            (self.pose[:2] @ gravity) * G if self.travel_deg >= 1.5 else np.zeros(2)
        )
        # A small wrist adjustment may leave tremor in the last few frames.
        # With paired inclination, spread the correction over the pause
        # instead of treating that entire residual as a new gravity direction.
        weak = self.using_board and self.peak_mg < 2 * cfg.deadband
        self._level(acc[-max(3, len(acc) // 2) :].mean(0), 0.5 if weak else 1.0)
        self.travel_deg = self.peak_mg = 0.0
        self.stable_time = self.peak_speed = 0.0
        self.stable_gravity = None
        self.filtered.fill(0)
        self.trend.fill(0)
        self.previous_input = self.previous_xy = None
        return True

    def _brake_recoil(self, speed, slowing):
        """A local cruise must still agree with motion since the last rest."""
        # The short integral can drift across successive straight legs.
        # Only trust a near-stop or a strong slowdown following a wrist turn.
        if not slowing or (self.travel_deg < 5 and speed > 12):
            return False
        # Compare velocity along the proposed line. Lateral integration
        # drift alone should not cancel a well-supported forward motion.
        v = self.pen.v
        return self.v @ v < 0.5 * (v @ v)

    def stop_here(self):
        """Operator confirms rest. Retain position, path length and heading."""
        if self.window:
            self._level(np.asarray(self.window)[:, 1:4].mean(0), 1.0)
        position, distance = self.p.copy(), self.distance
        relative, rel_distance = self.rel_p.copy(), self.rel_distance
        pen = self.pen
        pen.stop()
        self.zero()
        self.pen = pen
        self.p, self.distance = position, distance
        self.rel_p, self.rel_distance = relative, rel_distance

    def _relative(self, accel, dt, lock):
        """Continuous-motion reference, with a new local filter after a stop."""
        if lock:
            self.rel_v.fill(0)
            self.rel_offset.fill(0)
            return np.zeros(2)
        before = self.rel_v
        self.rel_v, self.rel_offset = observed_velocity(
            before, self.rel_offset, (self.prev + accel) * (0.5 * dt), dt, RELATIVE_HZ
        )
        delta = (before + self.rel_v) * (0.5 * dt)
        self.rel_p += delta
        self.rel_distance += float(np.linalg.norm(delta))
        return (self.rel_v - before) / dt if dt else accel

    def _finish_stroke(self):
        """Constrain end velocity, without constraining the position or path shape."""
        if not self.stroke or self.stroke_start is None:
            return
        times = np.array([p.t - p.clock_lag_s - self.stroke_start for p in self.stroke])
        duration = times[-1]
        if not 0.08 <= duration <= 15:
            return
        # A constant offset plus a linear drift in projected gravity. Integrating
        # this polynomial gives zero initial correction and the measured end speed.
        u = times[:, None] / duration
        ramp = self.end_error * duration
        dv = u * self.v + (u**2 - u) * (0.5 * ramp)
        dp = duration * (0.5 * u**2 * self.v + (u**3 / 6 - u**2 / 4) * ramp)
        positions = np.array([(p.x, p.y) for p in self.stroke]) - dp
        da = (self.v + (u - 0.5) * ramp) / duration
        for point, pos, change, adjust in zip(self.stroke, positions, dv, da):
            point.x, point.y = pos
            point.vx -= change[0]
            point.vy -= change[1]
            point.ax -= adjust[0]
            point.ay -= adjust[1]
        start = self.stroke_origin
        self.distance -= self.stroke_length
        self.distance += float(
            np.linalg.norm(np.diff(positions, axis=0, prepend=[start]), axis=1).sum()
        )
        self.p = positions[-1].copy()

    def _level(self, gravity, gain):
        observed = self.pose @ gravity
        axis = np.array([observed[1], -observed[0], 0.0])
        sine = np.linalg.norm(axis)
        if sine > 1e-12:
            self.pose = (
                rotation(axis * (gain * np.arctan2(sine, observed[2]) / sine))
                @ self.pose
            )

    @property
    def tracking_state(self):
        if self.locked and self.settings.zupt:
            return "locked"
        if self.pen.reverse_limit or self.pen.brake_time:
            return "braking"
        if self.pen.paused:
            return "idle"
        if self.cruising:
            return "coasting"
        if self.pen.blend:
            return "continuous"
        return "inertial"

    def step(self, row):
        t = row[0]
        dt = self.clock.advance(t - self.last) if self.last is not None else 0.0
        sample_t = t - self.clock.lag
        self.last = t
        cfg = self.settings
        rate = np.deg2rad(np.asarray(row[4:7]) - self.bias)
        self.pose = self.pose @ rotation((rate + self.rate) * (0.5 * dt))
        self.rate = rate
        spin = float(np.rad2deg(np.linalg.norm(rate)))
        self.using_board = False
        if cfg.tilt_assist and len(row) == 11 and row[10] and self.tilt_offset is not None:
            # Correct inclination only. The module's absolute yaw may change at
            # startup and must never rotate an existing track.
            board = board_up(row)
            up = board + self.tilt_offset
            if np.linalg.norm(self.pose[2] - up) < 0.15:
                # A module may continue settling after the hand has stopped.
                # Let the stationary gravity reference win during that time.
                if not (cfg.zupt and self.locked and spin < cfg.gyro_limit):
                    self._level(up, 1 - exp(-dt / 0.085))
                self.using_board = True
        xy = (self.pose[:2] @ row[1:4]) * 1000
        linear = xy - (cfg.trim_x, cfg.trim_y)
        if cfg.zupt:
            # Suppress an isolated spike, retaining the original sample for diagnostics.
            if self.previous_input is not None and self.previous_xy is not None:
                excursion = np.linalg.norm(
                    self.previous_input - (linear + self.previous_xy) / 2
                )
                if excursion > max(30, 3 * np.linalg.norm(linear - self.previous_xy)):
                    filtered_input = (linear + self.previous_xy) / 2
                else:
                    filtered_input = self.previous_input
            else:
                filtered_input = linear
            self.previous_xy, self.previous_input = self.previous_input, linear
            linear = filtered_input
        alpha = 1 - exp(-2 * pi * cfg.cutoff * dt) if dt and cfg.cutoff else 1.0
        self.filtered += alpha * (linear - self.filtered)
        magnitude = np.linalg.norm(self.filtered)
        if cfg.zupt:
            still = self._rest_window(row, dt, spin, magnitude)
        else:
            self.locked = False
            self.cruising = False
            self.window.clear()
            quiet = magnitude <= cfg.deadband and spin <= cfg.gyro_limit
            self.quiet = self.quiet + dt if quiet else 0.0
            still = self.quiet >= cfg.hold
        # Preserve small accelerations through a stroke, including deceleration.
        accel = np.zeros(2) if still else self.filtered * (G / 1000)
        if cfg.zupt and still:
            self._finish_stroke()
            self.stroke.clear()
            self.stroke_start = None
            self.stroke_length = 0.0
            self.v.fill(0.0)
            if not self.onset and np.linalg.norm(xy) < max(5, 1.5 * cfg.deadband):
                self._level(row[1:4], 1 - exp(-dt / 0.60))
                if spin < min(1.5, cfg.gyro_limit):
                    self.bias += (np.asarray(row[4:7]) - self.bias) * (1 - exp(-dt / 4))
                    if self.using_board:
                        alignment = self.pose[2] - board
                        if np.linalg.norm(alignment) < 0.05:
                            self.tilt_offset += (alignment - self.tilt_offset) * (
                                1 - exp(-dt / 0.25)
                            )
        else:
            if cfg.zupt and not self.stroke:
                if self.stroke_start is None:
                    self.stroke_start = sample_t - dt
                self.stroke_origin = self.p.copy()
            velocity = self.v + (self.prev + accel) * (0.5 * dt)
            delta = (self.v + velocity) * (0.5 * dt)
            length = float(np.linalg.norm(delta))
            self.distance += length
            if cfg.zupt:
                self.stroke_length += length
            self.p += delta
            self.v = velocity
        rel_accel = self._relative(accel, dt, cfg.zupt and still)
        pen_accel = self.pen.step(
            accel, dt, cfg.zupt and still, spin, cfg, self.cruising
        )
        self.prev = accel
        point = Point(
            t,
            *self.p,
            *self.v,
            *accel,
            *xy,
            spin,
            still,
            *self.p,
            *self.v,
            *self.rel_p,
            *self.rel_v,
            *rel_accel,
            *self.pen.p,
            *self.pen.v,
            *pen_accel,
            dt,
            self.clock.lag,
            self.tracking_state,
            self.pen.age,
        )
        if (
            cfg.zupt
            and not still
            and sample_t - self.stroke_start <= 15
            and len(self.stroke) < 6000
        ):
            self.stroke.append(point)
        elif not cfg.zupt or not still:
            self.stroke.clear()
            if not cfg.zupt:
                self.stroke_start = None
                self.stroke_length = 0.0
        return point


def compare(rows, base, settings):
    untreated = Plane(base, Settings(deadband=0, cutoff=0, zupt=False, tilt_assist=settings.tilt_assist))
    corrected = Plane(base, settings)
    pairs = [(untreated.step(row), corrected.step(row)) for row in rows]
    return np.asarray(
        [
            (
                before.t - rows[0][0],
                before.raw_x,
                before.raw_y,
                before.x,
                before.y,
                after.x,
                after.y,
                after.ax,
                after.ay,
            )
            for before, after in pairs
        ]
    )
