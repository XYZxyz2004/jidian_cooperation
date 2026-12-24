"""Causal XY velocity tracking. A pause holds the last measured position."""

from math import exp, pi

import numpy as np


def observed_velocity(v, offset, impulse, dt, hz):
    """Integrate a damped rate and its slowly changing acceleration offset.

    The trapezoidal update is stable across different sampling frequencies.
    Neither state reads the track. Both are local to the current motion.
    """
    w = 2 * pi * hz
    h, c, k = 0.5 * dt, 2**0.5 * w, w * w
    dv = (impulse - dt * (offset + (c + h * k) * v)) / (1 + h * c + h * h * k)
    return v + dv, offset + h * k * (2 * v + dv)


class Freehand:
    _vectors = (
        "p",
        "v",
        "prev",
        "peak_v",
        "brake",
        "observed",
        "offset",
        "reverse_v",
        "slow_v",
        "recovery",
        "residual",
    )
    _scalars = (
        "distance",
        "age",
        "peak",
        "quiet",
        "brake_time",
        "brake_level",
        "peak_accel",
        "impulse",
        "turn",
        "blend",
        "bandwidth",
        "reverse_limit",
        "cruise_time",
    )

    def __init__(self):
        self.p = np.zeros(2)
        self.distance = 0.0
        self.stop()

    def stop(self):
        self.residual = np.zeros(2)
        self._pause()

    def _pause(self):
        """Reset one motion interval, carrying its bias until confirmed rest."""
        self.v = np.zeros(2)
        self.prev = np.zeros(2)
        self.peak_v = np.zeros(2)
        self.brake = np.zeros(2)
        self.observed = np.zeros(2)
        self.offset = np.zeros(2)
        self.slow_v = np.zeros(2)
        self.reverse_v = np.zeros(2)
        self.recovery = np.zeros(2)
        self.reverse_limit = 0.0
        self.brake_time = self.brake_level = 0.0
        self.peak = self.age = self.quiet = 0.0
        self.cruise_time = 0.0
        self.peak_accel = self.impulse = self.turn = self.blend = 0.0
        self.lateral_impulse = 0.0
        self.bandwidth = 0.14
        self.paused = True

    def resume_motion(self):
        self.paused = False
        self.blend = 1.0
        self.bandwidth = 0.33

    def snapshot(self):
        return {
            **{key: getattr(self, key).tolist() for key in self._vectors},
            **{key: float(getattr(self, key)) for key in self._scalars},
            "lateral_impulse": float(self.lateral_impulse),
            "paused": self.paused,
        }

    def restore(self, state):
        self.stop()
        # Older recordings have the motion state but no parallel observer.
        legacy = "observed" not in state
        for key in self._vectors:
            if key == "residual" and key not in state:
                continue
            if legacy and key in (
                "observed",
                "offset",
                "reverse_v",
                "slow_v",
                "recovery",
            ):
                continue
            a = np.asarray(state[key], dtype=float)
            if a.shape != (2,) or not np.isfinite(a).all():
                raise ValueError("里程计向量无效")
            setattr(self, key, a.copy())
        for key in self._scalars:
            value = float(state.get(key, getattr(self, key)) if legacy else state[key])
            if not np.isfinite(value) or value < 0:
                raise ValueError("里程计状态无效")
            setattr(self, key, value)
        # This signed quantity was not stored in older captured states.
        self.lateral_impulse = float(state.get("lateral_impulse", 0.0))
        if (
            type(state["paused"]) is not bool
            or self.blend > 1
            or not 0 < self.bandwidth <= 1
            or not np.isfinite(self.lateral_impulse)
            or abs(self.lateral_impulse) > self.impulse + 1e-6
        ):
            raise ValueError("里程计滤波状态无效")
        self.paused = state["paused"]
        if legacy:
            self.observed = self.v.copy()

    def _settling(self, accel, magnitude, gate, dt):
        """Reject the remaining brake pulse and its weaker elastic recoil."""
        if self.brake_time <= 0:
            return False
        self.brake_time = max(0.0, self.brake_time - dt)
        along = self.brake @ accel
        if along > 0.65 * magnitude and magnitude > gate:
            # A second acceleration in the braking direction is a return
            # stroke. Only reject the decaying tail of the first pulse.
            if self.brake_level and magnitude > 1.05 * self.brake_level + 0.30 * gate:
                self.brake_time = 0.0
                return False
            self.brake_level = magnitude
            return True
        if self.brake_level and (
            magnitude < 0.23 * self.brake_level
            or (along < -0.55 * magnitude and magnitude < 0.48 * self.brake_level)
        ):
            return True
        self.brake_time = 0.0
        return False

    def _braking(self, velocity, speed, impulse, accel, magnitude, spin, gate, cfg):
        # End of a launch/brake pair. With imperfect gravity subtraction the
        # speed may bottom out above zero and never change sign. The falling
        # acceleration distinguishes this minimum from a brisk reversal.
        # A long gentle brake can be much weaker than the launch.
        tail = 0.055 if self.cruise_time else 0.15
        if (
            self.peak > 55
            and self.age > 0.28
            and self.impulse > 1.55 * self.peak
            and speed < 0.30 * self.peak
            and magnitude < max(tail * self.peak_accel, 0.8 * gate)
            and self.peak_v @ accel < 0.2 * self.peak * magnitude
        ):
            # A near-zero end velocity gives a local acceleration-bias
            # observation. Only use it on the next leg, never move old points.
            if (
                self.age > 0.45
                and self.impulse < 2.45 * self.peak
                and not self.cruise_time
            ):
                self.residual += 0.65 * velocity / self.age
                limit = min(40.0, 0.9 * gate)
                self.residual *= min(
                    1.0, limit / max(1e-6, np.linalg.norm(self.residual))
                )
            brake = -self.peak_v / self.peak
            self._pause()
            self.brake = brake
            self.brake_time = 0.12
            self.brake_level = magnitude
            return True
        # A reversal at peak acceleration can be a genuine return stroke. A
        # decaying brake or a nearly stopped, turning hand gives more evidence.
        if self.peak <= 30 or speed >= 0.26 * self.peak or velocity @ impulse <= 0:
            return False
        if (
            self.peak_v @ accel < -0.65 * self.peak * magnitude
            and magnitude > gate
            and spin < max(25, 4 * cfg.gyro_limit)
        ):
            # Retain the impulse through a zero crossing. A strong brake can
            # produce more recoil and needs more evidence of a real return.
            self.brake = accel / magnitude
            # After a long straight or a wrist turn the velocity zero is
            # less certain, so a small overshoot alone cannot confirm reversal.
            ambiguous = (
                self.cruise_time or self.turn > 5 or magnitude >= 0.68 * self.peak_accel
            )
            self.reverse_limit = (0.65 if ambiguous else 0.14) * self.peak
            self.reverse_v = velocity
            self.v = np.zeros(2)
            if magnitude > 2000:
                self.brake_level = magnitude
                self.brake_time = 0.36
            return True
        if speed < 0.09 * self.peak and magnitude < 0.5 * self.peak_accel:
            self._pause()
            return True
        return False

    def can_coast(self, residual_mg, cfg):
        """Check the current leg, independent of older turns in the same stroke."""
        if self.paused or self.blend or self.reverse_limit or self.turn >= 5:
            return False
        # A turn between two cruises adds impulse while preserving speed.
        # The first launch needs a more nearly unidirectional impulse.
        peak_ratio, impulse_ratio = (0.62, 0.24) if self.cruise_time else (0.70, 0.60)
        return (
            np.linalg.norm(self.v)
            > max(35, peak_ratio * self.peak, impulse_ratio * self.impulse)
            and self.peak_accel > max(12, 1.2 * cfg.deadband) * 9.80665
            and residual_mg
            < min(0.12 * self.peak_accel / 9.80665, max(4, cfg.deadband))
        )

    def _coast(self, accel, dt, cfg):
        # After a full quiet window, small remaining acceleration is a local
        # bias estimate. Never learn the transition into the next straight.
        if (
            self.cruise_time
            and self.age - self.cruise_time < 0.045
            and np.linalg.norm(accel) < max(60, cfg.deadband * 9.80665)
        ):
            # Learn quickly on entry, then slow down so a gentle brake
            # cannot be learned as the new zero.
            tau = 0.18 if self.cruise_time < 1.0 else 0.65
            self.residual += (accel - self.residual) * (1 - exp(-dt / tau))
            limit = max(40, cfg.deadband * 8)
            self.residual *= min(1.0, limit / max(1e-6, np.linalg.norm(self.residual)))
        # The last reliable velocity is the reference for the next brake or
        # turn. Accumulating earlier impulses would eventually force damping.
        self.cruise_time = self.age
        self.peak = self.impulse = float(np.linalg.norm(self.v))
        self.lateral_impulse = 0.0
        self.peak_v = self.v.copy()

    def _short_turn(self, gate):
        # During a short, consistently turning sweep the impulse can far
        # exceed the peak speed even with no bias. Switching to the damped
        # observer partway through advances the velocity phase on both axes.
        # Only defer it if the mean acceleration is well above calibrated
        # noise. Weak signals, persistent forces and repeated turns still
        # need the continuous-motion drift filter.
        # Discount part of the launch, which is mostly tangential even for
        # a clean turn. Later changes must be dominated by one lateral direction.
        lateral = abs(self.lateral_impulse)
        return (
            not self.cruise_time
            and self.peak > 45
            and self.age < 6.0
            and lateral > 0.72 * (self.impulse - 0.5 * self.peak)
            and self.impulse < 8 * self.peak
            and 4 * gate * self.age < self.impulse < 0.75 * self.age * self.peak_accel
        )

    def step(self, accel, dt, locked, spin, cfg, cruising=False):
        if locked:
            if (
                not self.paused
                or self.brake_time
                or self.reverse_limit
                or self.residual.any()
            ):
                self.stop()
            return np.zeros(2)
        if cruising and not self.paused and not self.blend:
            self._coast(accel, dt, cfg)
            accel = np.zeros(2)
        elif cfg.zupt:
            accel = accel - self.residual
        magnitude = float(np.linalg.norm(accel))
        gate = max(12, cfg.deadband * 9.80665)
        if self.reverse_limit:
            self.brake_time = max(0.0, self.brake_time - dt)
            if (
                not cfg.zupt
                or magnitude < gate
                or self.brake @ accel < 0.65 * magnitude
            ):
                braking = self.brake, self.brake_time, self.brake_level
                self._pause()
                self.brake, self.brake_time, self.brake_level = braking
        if (
            self.paused
            and cfg.zupt
            and (self._settling(accel, magnitude, gate, dt) or magnitude < gate)
        ):
            return np.zeros(2)
        self.paused = False
        self.age += dt
        self.turn += max(0.0, spin - 2) * dt
        self.peak_accel = max(self.peak_accel, magnitude)
        impulse = (self.prev + accel) * (0.5 * dt)
        self.prev = accel
        self.impulse += float(np.linalg.norm(impulse))
        velocity = self.v + impulse
        speed = float(np.linalg.norm(velocity))
        # Signed normal component of the measured velocity change. Successive
        # opposite bends cancel. Do not infer a center, radius or destination.
        self.lateral_impulse += (
            velocity[0] * impulse[1] - velocity[1] * impulse[0]
        ) / max(speed, 10.0)
        if speed > self.peak:
            self.peak, self.peak_v = speed, velocity.copy()
        # Run in parallel from the launch. Switching on an empty filter in the
        # middle of a turn would integrate its transient as a permanent offset.
        self.bandwidth = max(self.bandwidth, 0.14 + 0.19 * min(1.0, self.turn / 6))
        self.observed, self.offset = observed_velocity(
            self.observed, self.offset, impulse, dt, self.bandwidth
        )
        # A small gyro bias makes projected gravity ramp over time. The
        # observer rejects constant acceleration offsets, but such a ramp
        # leaves a steady rate. Track it only for the continuous branch.
        self.slow_v += (self.observed - self.slow_v) * (1 - exp(-dt / 5.0))
        if (
            cfg.zupt
            and self.blend
            and self.peak > 100
            and speed < 0.32 * self.peak
            and magnitude < min(75, 0.04 * self.peak_accel)
            and spin < max(4, cfg.gyro_limit)
        ):
            # The hand may leave a continuous sweep and immediately launch
            # into a straight. Release the damped state before that launch.
            self._pause()
            return np.zeros(2)
        if self.reverse_limit:
            self.reverse_v += impulse
            if self.reverse_v @ self.brake < self.reverse_limit:
                return np.zeros(2)
            self.reverse_limit = 0.0
            self.brake_time = self.brake_level = 0.0
            self.recovery = self.reverse_v - velocity
        elif (
            cfg.zupt
            and not self.blend
            and not self.recovery.any()
            and self._braking(
                velocity, speed, impulse, accel, magnitude, spin, gate, cfg
            )
        ):
            return np.zeros(2)
        # Reintroduce a confirmed return over several samples. Releasing
        # the held impulse in one frame would look like an acceleration spike.
        recovery_speed = float(np.linalg.norm(self.recovery))
        if recovery_speed:
            change = self.recovery * min(1.0, self.peak_accel * dt / recovery_speed)
            self.recovery -= change
            velocity += change
            speed = float(np.linalg.norm(velocity))
        # A launch and brake need about twice the peak speed in absolute
        # impulse. More changes, or sustained rotation, lower our confidence
        # in the uncorrected integral. A straight cruise needs neither.
        damp = (
            (
                self.age > 0.45
                and self.turn > 8
                and self.peak > 55
                and speed > 0.60 * self.peak
                and velocity @ self.peak_v < 0.70 * speed * self.peak
            )
            or (
                self.age > 0.8
                and self.impulse
                > max((3.25 if self.cruise_time else 2.65) * self.peak, 55)
            )
            or (
                self.age > 1.35
                and self.turn > 10
                and self.impulse > 1.32 * self.peak
                and speed > 0.72 * self.peak
            )
            or self.age - self.cruise_time > 4.5
        )
        if self.blend or (damp and not self._short_turn(gate)):
            gain = min(1.0, dt / (0.38 * (1 - self.blend))) if self.blend < 1 else 1.0
            self.blend = min(1.0, self.blend + dt / 0.38)
            velocity += gain * (self.observed - self.slow_v - velocity)
        if (
            cfg.zupt
            and self.peak > 30
            and np.linalg.norm(velocity) < 0.55 * self.peak
            and magnitude < gate
            and spin < max(8, 2 * cfg.gyro_limit)
        ):
            self.quiet += dt
            if self.quiet >= min(0.065, cfg.hold):
                self._pause()
                return np.zeros(2)
        else:
            self.quiet = 0.0
        delta = (self.v + velocity) * (0.5 * dt)
        self.p += delta
        self.distance += float(np.linalg.norm(delta))
        acceleration = (velocity - self.v) / dt if dt else np.zeros(2)
        self.v = velocity
        return acceleration
