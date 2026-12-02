"""Constant-velocity pose tracker with timestamped prediction (ROS-free).

The servo loop consumes a cell-frame ``(x, y, yaw)`` at a fixed tick, but the
measurement arrives with latency and occasionally not at all. This module
keeps a 6-state constant-velocity Kalman filter ``[x, y, yaw, vx, vy, omega]``
over the rectangle pose and predicts it to an arbitrary future timestamp.

Two properties matter for the servo path:

* **Yaw is a rectangle angle (mod pi).** A measurement is first rotated by a
  multiple of pi to the branch nearest the prediction, so a wrap from +179 deg
  to -179 deg is a 2 deg change, not 358 deg.
* **Coasting is bounded and explicit.** A prediction is valid while the last
  measurement is younger than ``lost_s``; between ``coast_s`` and ``lost_s``
  the result is flagged ``coasting`` and the covariance has grown. The caller
  decides whether to keep servoing; the tracker never invents a measurement.

No OpenCV, no ROS and no I/O: the live producer and the offline bench feed the
same class.
"""

from __future__ import annotations

import dataclasses
import math
from typing import Optional

import numpy as np

STATE_SIZE = 6
POSITION_COLUMNS = (0, 1, 2)  # x, y, yaw


class TrackerError(ValueError):
    """Raised when a tracker input is not usable."""


@dataclasses.dataclass(frozen=True)
class TrackState:
    """A predicted or updated tray pose at one timestamp.

    ``position_m`` is the planar ``(x, y)`` cell-frame position, ``yaw_rad``
    is wrapped to ``[-pi/2, pi/2)`` (rectangle symmetry), ``covariance`` is
    the 3x3 pose block, and ``valid`` is false once the coast window is
    exhausted. ``source_age_s`` is the time since the last measurement.
    """

    stamp_ns: int
    position_m: np.ndarray
    yaw_rad: float
    velocity_mps: np.ndarray
    yaw_rate_rad_s: float
    covariance: np.ndarray
    source_age_s: float
    coasting: bool
    valid: bool


def wrap_half_pi(angle_rad):
    """Wrap an angle to ``[-pi/2, pi/2)`` (a rectangle has 180 deg symmetry)."""
    return (float(angle_rad) + math.pi / 2.0) % math.pi - math.pi / 2.0


def align_yaw(measured_rad, reference_rad):
    """Return the pi-equivalent of ``measured`` closest to ``reference``."""
    return float(measured_rad) + math.pi * round(
        (float(reference_rad) - float(measured_rad)) / math.pi)


class PoseTracker:
    """A 6-state constant-velocity Kalman filter over ``(x, y, yaw)``."""

    def __init__(self, *, position_sigma_m=0.003, yaw_sigma_rad=0.01,
                 velocity_sigma_mps=0.05, yaw_rate_sigma_rad_s=0.2,
                 accel_sigma_mps2=0.5, yaw_accel_sigma_rad_s2=2.0,
                 coast_s=0.30, lost_s=0.80):
        """Create an empty tracker; the first :meth:`update` initialises it."""
        if not (0.0 < coast_s < lost_s):
            raise TrackerError('need 0 < coast_s < lost_s')
        self.position_sigma_m = float(position_sigma_m)
        self.yaw_sigma_rad = float(yaw_sigma_rad)
        self.velocity_sigma_mps = float(velocity_sigma_mps)
        self.yaw_rate_sigma_rad_s = float(yaw_rate_sigma_rad_s)
        self.accel_sigma_mps2 = float(accel_sigma_mps2)
        self.yaw_accel_sigma_rad_s2 = float(yaw_accel_sigma_rad_s2)
        self.coast_s = float(coast_s)
        self.lost_s = float(lost_s)
        self.state = None  # (6,) float array
        self.covariance = None  # (6, 6) float array
        self.stamp_ns = None
        self.last_update_ns = None

    # -- helpers ---------------------------------------------------------
    def _transition(self, dt_s):
        matrix = np.eye(STATE_SIZE)
        matrix[0, 3] = dt_s
        matrix[1, 4] = dt_s
        matrix[2, 5] = dt_s
        return matrix

    def _process_noise(self, dt_s):
        noise = np.zeros((STATE_SIZE, STATE_SIZE))
        position_accel = self.accel_sigma_mps2 ** 2
        yaw_accel = self.yaw_accel_sigma_rad_s2 ** 2
        for position, velocity in ((0, 3), (1, 4)):
            noise[position, position] = position_accel * dt_s ** 4 / 4.0
            noise[position, velocity] = position_accel * dt_s ** 3 / 2.0
            noise[velocity, position] = position_accel * dt_s ** 3 / 2.0
            noise[velocity, velocity] = position_accel * dt_s ** 2
        noise[2, 2] = yaw_accel * dt_s ** 4 / 4.0
        noise[2, 5] = yaw_accel * dt_s ** 3 / 2.0
        noise[5, 2] = yaw_accel * dt_s ** 3 / 2.0
        noise[5, 5] = yaw_accel * dt_s ** 2
        return noise

    def _propagate(self, stamp_ns):
        if self.state is None:
            raise TrackerError('tracker has no state')
        dt_s = (int(stamp_ns) - int(self.stamp_ns)) / 1e9
        if dt_s < 0.0:
            raise TrackerError('timestamp moved backwards')
        transition = self._transition(dt_s)
        self.state = transition @ self.state
        self.covariance = (transition @ self.covariance @ transition.T
                           + self._process_noise(dt_s))
        self.stamp_ns = int(stamp_ns)
        return dt_s

    def _state_snapshot(self, state=None, covariance=None, stamp_ns=None):
        state = self.state if state is None else state
        covariance = self.covariance if covariance is None else covariance
        stamp_ns = self.stamp_ns if stamp_ns is None else int(stamp_ns)
        age_s = (int(stamp_ns) - int(self.last_update_ns)) / 1e9
        valid = age_s <= self.lost_s
        return TrackState(
            stamp_ns=int(stamp_ns),
            position_m=np.array(state[0:2], dtype=np.float64),
            yaw_rad=wrap_half_pi(state[2]),
            velocity_mps=np.array(state[3:5], dtype=np.float64),
            yaw_rate_rad_s=float(state[5]),
            covariance=np.array(
                covariance[np.ix_(POSITION_COLUMNS, POSITION_COLUMNS)],
                dtype=np.float64),
            source_age_s=age_s,
            coasting=age_s > self.coast_s,
            valid=valid,
        )

    # -- public API ------------------------------------------------------
    def update(self, position_m, yaw_rad, stamp_ns, *,
               position_sigma_m=None, yaw_sigma_rad=None):
        """Fold one measurement into the filter and return the state.

        The first call initialises the state with zero velocity. A later call
        at an older timestamp than the last measurement is rejected.
        """
        stamp_ns = int(stamp_ns)
        position = np.asarray(position_m, dtype=np.float64).reshape(-1)
        if position.size < 2 or not np.all(np.isfinite(position[:2])):
            raise TrackerError('position must be 2 finite values')
        if not math.isfinite(float(yaw_rad)):
            raise TrackerError('yaw must be finite')
        xy_sigma = float(self.position_sigma_m if position_sigma_m is None
                         else position_sigma_m)
        yaw_sigma = float(self.yaw_sigma_rad if yaw_sigma_rad is None
                          else yaw_sigma_rad)
        if xy_sigma <= 0.0 or yaw_sigma <= 0.0:
            raise TrackerError('measurement sigma must be positive')
        if self.state is None:
            self.state = np.array([
                position[0], position[1], float(yaw_rad), 0.0, 0.0, 0.0])
            self.covariance = np.diag([
                xy_sigma ** 2, xy_sigma ** 2, yaw_sigma ** 2,
                self.velocity_sigma_mps ** 2,
                self.velocity_sigma_mps ** 2,
                self.yaw_rate_sigma_rad_s ** 2])
            self.stamp_ns = stamp_ns
            self.last_update_ns = stamp_ns
            return self._state_snapshot()
        if stamp_ns < self.stamp_ns:
            raise TrackerError('measurement is older than the track state')
        self._propagate(stamp_ns)
        measurement = np.array([
            position[0], position[1],
            align_yaw(float(yaw_rad), float(self.state[2]))])
        observation = np.zeros((3, STATE_SIZE))
        observation[0, 0] = 1.0
        observation[1, 1] = 1.0
        observation[2, 2] = 1.0
        noise = np.diag([xy_sigma ** 2, xy_sigma ** 2, yaw_sigma ** 2])
        residual = measurement - observation @ self.state
        innovation = observation @ self.covariance @ observation.T + noise
        gain = self.covariance @ observation.T @ np.linalg.inv(innovation)
        self.state = self.state + gain @ residual
        identity = np.eye(STATE_SIZE)
        # Joseph form keeps the covariance symmetric positive definite.
        correction = identity - gain @ observation
        self.covariance = (correction @ self.covariance @ correction.T
                           + gain @ noise @ gain.T)
        self.last_update_ns = max(
            int(getattr(self, 'last_update_ns', stamp_ns)), stamp_ns)
        return self._state_snapshot()

    def predict(self, stamp_ns, *, hold_below_mps=0.0):
        """Return the state predicted to ``stamp_ns`` without mutating it.

        ``hold_below_mps`` gates extrapolation on the estimated speed: below
        the threshold the pose is held at the last update (only the
        covariance grows). A static target with a noisy velocity estimate
        would otherwise be pushed away by ``v * dt`` for no benefit; the gate
        is what keeps prediction from losing to a zero-order hold.

        The track must have been initialised. A timestamp older than the last
        update is rejected; equal timestamps return the current state.
        """
        if self.state is None:
            raise TrackerError('tracker has no state')
        target = int(stamp_ns)
        if target < self.last_update_ns:
            raise TrackerError('prediction target is older than the last '
                               'measurement')
        speed = math.hypot(self.state[3], self.state[4])
        if hold_below_mps > 0.0 and speed < float(hold_below_mps):
            dt_s = (target - int(self.stamp_ns)) / 1e9
            covariance = self.covariance + self._process_noise(dt_s)
            return self._state_snapshot(
                state=self.state, covariance=covariance, stamp_ns=target)
        saved_state = self.state.copy()
        saved_covariance = self.covariance.copy()
        saved_stamp = self.stamp_ns
        try:
            self._propagate(target)
            return self._state_snapshot()
        finally:
            self.state = saved_state
            self.covariance = saved_covariance
            self.stamp_ns = saved_stamp

    def reset(self):
        """Forget the track (e.g. after a stop or a lost target)."""
        self.state = None
        self.covariance = None
        self.stamp_ns = None
        self.last_update_ns = None


class ShadowTracker:
    """Run a tracker beside a live target stream without changing it.

    The producer keeps publishing its measured target; this class only writes
    a sidecar record. Each accepted measurement is predicted from the
    previous state *before* the update, so the record carries the shadow
    prediction error at the real capture interval. Rejected or missing frames
    are recorded with ``measured=False`` and the hold policy applied.

    ``hold_below_mps`` gates the prediction before a measurement (the control
    tick); across a missed frame the pose is held, because extrapolating a
    target that just stopped overshoots.
    """

    def __init__(self, tracker=None, *, hold_below_mps=0.015,
                 coast_hold=True):
        """Create the shadow wrapper around an optional tracker."""
        self.tracker = tracker if tracker is not None else PoseTracker()
        self.hold_below_mps = float(hold_below_mps)
        self.coast_hold = bool(coast_hold)

    def observe(self, position_m, yaw_rad, stamp_ns, *,
                position_sigma_m=None, yaw_sigma_rad=None):
        """Record one accepted measurement and update the filter.

        Returns the shadow record. If the stream timestamp moved backwards,
        the filter is reset and the record says so instead of raising.
        """
        stamp_ns = int(stamp_ns)
        position = np.asarray(position_m, dtype=np.float64).reshape(-1)
        record = {'stamp_ns': stamp_ns, 'measured': True}
        if self.tracker.state is not None:
            try:
                prediction = self.tracker.predict(
                    stamp_ns, hold_below_mps=self.hold_below_mps)
                record['prediction_mm'] = float(np.linalg.norm(
                    prediction.position_m - position[:2]))
                record['prediction_yaw_deg'] = self._yaw_error_deg(
                    prediction.yaw_rad, yaw_rad)
                record['predicted_source_age_s'] = prediction.source_age_s
            except TrackerError:
                self.tracker.reset()
                record['reset'] = True
        try:
            state = self.tracker.update(
                position, yaw_rad, stamp_ns,
                position_sigma_m=position_sigma_m,
                yaw_sigma_rad=yaw_sigma_rad)
        except TrackerError:
            self.tracker.reset()
            state = self.tracker.update(
                position, yaw_rad, stamp_ns,
                position_sigma_m=position_sigma_m,
                yaw_sigma_rad=yaw_sigma_rad)
            record['reset'] = True
        record.update(self._state_fields(state))
        return record

    def miss(self, stamp_ns, reason=''):
        """Record a frame that produced no accepted measurement."""
        stamp_ns = int(stamp_ns)
        record = {'stamp_ns': stamp_ns, 'measured': False, 'reason': reason}
        gate = (float('inf') if self.coast_hold else self.hold_below_mps)
        try:
            state = self.tracker.predict(stamp_ns, hold_below_mps=gate)
        except TrackerError:
            record.update({'valid': False, 'reason': reason or 'no state'})
            return record
        record.update(self._state_fields(state))
        record['held_position_m'] = [float(value)
                                     for value in state.position_m]
        record['held_yaw_deg'] = math.degrees(state.yaw_rad)
        return record

    @staticmethod
    def _state_fields(state):
        return {
            'position_m': [float(value) for value in state.position_m],
            'yaw_deg': math.degrees(state.yaw_rad),
            'velocity_mps': [float(value) for value in state.velocity_mps],
            'speed_mps': float(np.linalg.norm(state.velocity_mps)),
            'yaw_rate_rad_s': float(state.yaw_rate_rad_s),
            'source_age_s': float(state.source_age_s),
            'coasting': bool(state.coasting),
            'valid': bool(state.valid),
        }

    @staticmethod
    def _yaw_error_deg(first, second):
        difference = (float(first) - float(second) + math.pi / 2.0) % math.pi
        return math.degrees(abs(difference - math.pi / 2.0))
