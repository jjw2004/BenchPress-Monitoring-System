#!/usr/bin/env python3
"""BarTone 3D tracker: where is the M5StickC Plus in 3D space?

Reads raw IMU data from the stick (BarTone_IMUStream sketch) and shows a live
3D view of where the stick is and which way it's pointing, using dead reckoning.

How it works (the method from github.com/xioTechnologies/Gait-Tracking):
  1. Fusion AHRS (the imufusion library) tracks the stick's orientation from
     the gyroscope, so the accelerometer readings can be turned into room
     directions and gravity can be subtracted.
  2. What's left is the stick's own acceleration. Adding it up gives velocity,
     and adding velocity up gives position.
  3. On its own that drifts away very quickly. But whenever the stick is held
     still, we know its velocity is really 0. So each movement (from one still
     moment to the next) is corrected afterwards: any velocity left over at the
     end is drift, and it's removed, spread evenly over the movement. Then the
     tilt is re-levelled from gravity too.

  4. In longer movements without a stop (e.g. reps), every change of direction
     is used the same way: at the top and bottom of a rep the speed along that
     axis is really 0 for an instant, so the drift is measured there, removed,
     and predicted forward (see _live_step). So it keeps tracking non-stop
     back-and-forth movement instead of drifting away.

While it's moving you see a live estimate (orange). When it stops, that
movement is corrected and added to the blue trail. Short moves with a stop at
the end are the most accurate; back-and-forth movement is good to several cm;
long one-way movement without stopping still drifts.

Room axes: "forward" is the way the top of the stick (the end away from the
USB port) pointed, level with the floor, when it calibrated. "Up" is up.
There's no compass in the stick, so this is relative, not north/south.

Setup (once):
    pip3 install imufusion pyserial matplotlib numpy

Live (close the Arduino Serial Monitor / Chrome / bar_tracker.py first):
    python3 imu_tracker_3d.py
  Put the stick down still for a second to calibrate, then move it around.
  Keys in the window: z = re-zero (start again from here), c = clear the trail,
  scroll or +/- = zoom, f = fit the whole trail, x = swap the side of the 2D
  bar path view (right/up or forward/up). The views follow the stick.
  Button A on the stick also re-zeros.
  Everything received is saved in recordings/ (next to this script).

Replay a saved recording:
    python3 imu_tracker_3d.py --replay recordings/imu3d_raw_20261107_170000.csv
    python3 imu_tracker_3d.py --replay FILE --realtime         # play it back live
    python3 imu_tracker_3d.py --replay FILE --save path.png --no-gui
"""

import argparse
import glob
import math
import os
import queue
import sys
import threading
import time
import warnings
from collections import deque

import imufusion
import numpy as np

G = 9.80665       # 1 g in m/s^2
RATE = 100.0      # samples per second sent by the stick

# ---- Calibration: the stick sits still for a second at the start ----
CAL_S = 1.0
CAL_GYRO_STD = 1.5    # deg/s, maximum wobble allowed while calibrating
CAL_ACC_STD = 0.02    # g

# ---- When is the stick "still"? ----
ACC_MOVING = 0.35     # m/s^2, acceleration (gravity removed) above this = moving
GYRO_MOVING = 8.0     # deg/s, rotating faster than this = moving
STILL_MAX_V = 0.12    # m/s, the (uncorrected) speed must also be below this. Halfway
                      # through a smooth move the stick is fast but hardly
                      # accelerating, which would otherwise look still.
DRIFT_ALLOW = 0.02    # m/s per second: that speed limit grows the longer a move lasts,
                      # because the uncorrected speed drifts more over time
STILL_S = 0.25        # must look still for this long
# Backup check that doesn't rely on the orientation or speed being right. It
# looks at the last STILL_WIN_S as a whole, so a hand that's holding the stick
# (and shakes a little) still counts as still: one shaky reading doesn't reset it.
STILL_WIN_S = 0.4      # length of that window
STILL_GYRO_MEAN = 8.0  # deg/s, average rotation in the window must be below this
STILL_GYRO_PEAK = 20.0 # deg/s, and no reading above this
STILL_ACC_STD = 0.015  # g, total acceleration barely changing...
STILL_ACC_G = 0.04     # g, ...and on average within this of 1 g (only gravity)
LEAD_S = 0.10         # a move is taken to start this much before it was noticed
BIAS_STILL_S = 1.0    # s: whenever it's been still this long, the gyro offset is measured again. The offset
                      # shifts as the chip warms up or after hard spinning, which makes the tilt slowly go wrong.
BIAS_STILL_STD = 1.5  # deg/s: ...as long as the gyro is this steady (not a shaky hand)
# ---- Turnarounds: correcting drift while it's still moving (see _live_step) ----
KNOT_AFTER_S = 3.0    # s, only look for turnarounds in moves longer than this (shorter ones are corrected
                      # when they stop, which is more accurate for a single move). Then the whole move is checked.
KNOT_WIN_S = 1.6      # s, turnarounds are found by comparing the velocity with its average over this long
                      # (centred on it), so each one is confirmed half of this after it happens
KNOT_MIN_V = 0.08     # m/s, it must have moved at least this fast along an axis since the last turnaround...
KNOT_MIN_S = 0.3      # s, ...and for at least this long, before a change of direction counts
KNOT_QUIET_V = 0.1    # m/s, at a turnaround, axes that have hardly moved (slower than this) are treated as stopped too
RATE_BLEND = 0.3      # how much each turnaround updates the predicted drift (1 = only trust the newest)
MAX_DRIFT_RATE = 0.5  # m/s^2, ignore drift estimates bigger than this (a missed or false turnaround)
GLIDE_S = 0.25        # s, when a correction moves the dot, it glides there over about this long instead of jumping

LONG_MOVE_S = 5.0     # moves longer than this without a stop get a "probably drifted" warning

TRAIL_S = 120         # s of history shown
AXIS_LEN = 0.08       # m, length of the stick's axes drawn in the 3D view
VIEW_SIZE = 1.0       # m, width of the 3D view. It follows the stick instead of zooming out.
VIEW_EDGE = 0.2       # the view slides along when the stick gets this close to an edge (fraction of the width)

# Columns of the history table
T, DT, AX, AY, AZ, PX, PY, PZ = range(8)


def quat_from_accel(a):
    """Orientation (w, x, y, z) that turns the measured "up" into +Z, from gravity alone."""
    ax, ay, az = a / np.linalg.norm(a)
    if az < -0.999:
        return np.array([0.0, 1.0, 0.0, 0.0])
    q = np.array([1 + az, ay, -ax, 0.0])
    return q / np.linalg.norm(q)


def matrix_to_quat(R):
    """Rotation matrix -> quaternion (w, x, y, z)."""
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


class History:
    """A growable table of samples (one row per sample)."""

    def __init__(self, cols):
        self.a = np.zeros((4096, cols))
        self.n = 0

    def append(self, row):
        if self.n == len(self.a):
            self.a = np.concatenate([self.a, np.zeros_like(self.a)])
        self.a[self.n] = row
        self.n += 1


class Tracker3D:
    """All the maths. Feed it samples with add(); it works the same live or from a file."""

    def __init__(self, rate=RATE):
        self.rate = rate
        self.state = "calibrating"   # then "still" or "moving"
        self.cal = deque(maxlen=int(CAL_S * rate))
        self.recent_acc = deque(maxlen=int(STILL_S * rate))
        self.win_gyro = deque(maxlen=int(STILL_WIN_S * rate))  # for the backup still check
        self.win_acc = deque(maxlen=int(STILL_WIN_S * rate))
        self.still_gyro = deque(maxlen=int(BIAS_STILL_S * rate))  # raw gyro while still, to re-measure the offset
        self.rezero_at = None        # sample where z / button A was pressed during a move (see rezero)
        self.t_prev_us = None
        self.t = 0.0
        self.h = History(8)
        self.done = -1               # positions are final (corrected) up to this row
        self.last_move_end = -1
        self.move_start = 0
        self.quiet = 0.0
        self.p_start = np.zeros(3)   # where the current move started
        self.p_live = np.zeros(3)    # live position while moving
        self.v_now = np.zeros(3)     # live (drift-corrected) velocity while moving
        self.live_path = []          # positions during the current move (revised at each turnaround)
        self._reset_move_state()
        self.R = np.eye(3)           # orientation: stick axes -> room axes
        self.F = np.eye(3)           # room axes -> display axes (right, forward, up)
        self.origin = np.zeros(3)    # subtracted from positions (z key)
        self.trail_start = 0
        self.glide = np.zeros(3)     # display only: what's left of the last correction's jump (fades to 0)
        self.moves = 0

    # ---------- Input ----------

    def add(self, t_us, gyro_dps, acc_g):
        gyro = np.asarray(gyro_dps, float)
        acc = np.asarray(acc_g, float)
        dt = 1.0 / self.rate if self.t_prev_us is None else ((t_us - self.t_prev_us) & 0xFFFFFFFF) / 1e6
        self.t_prev_us = t_us
        if dt <= 0 or dt > 0.5:
            dt = 1.0 / self.rate  # missing data: carry on as best we can

        if self.state == "calibrating":
            self._calibrate(gyro, acc)
            return

        self.t += dt
        self.glide *= math.exp(-dt / GLIDE_S)
        gyro_raw = gyro
        gyro = self.bias.update(gyro - self.gyro_bias)  # Fusion keeps fine-tuning the bias when still
        acc = acc * self.acc_scale

        # Orientation. The accelerometer is only used to correct the tilt while
        # the stick is still; while moving, its own acceleration would be
        # mistaken for gravity. Giving Fusion zeros makes it use the gyro alone.
        self.ahrs.set_sample_period(dt)
        self.ahrs.update_no_magnetometer(gyro, acc if self.state == "still" else np.zeros(3))
        self.R = imufusion.quaternion_to_matrix(self.ahrs.get_quaternion())
        # Acceleration in room axes, minus gravity, in m/s^2
        a = self.F @ ((self.R @ acc - np.array([0, 0, 1.0])) * G)

        moving_now = np.linalg.norm(a) > ACC_MOVING or np.linalg.norm(gyro) > GYRO_MOVING
        self.recent_acc.append(acc)
        self.win_gyro.append(np.linalg.norm(gyro))
        self.win_acc.append(np.linalg.norm(acc))

        i = self.h.n
        self.h.append([self.t, dt, *a, 0, 0, 0])
        H = self.h.a

        if self.state == "still":
            if moving_now:
                # A move started. It probably began a moment before we noticed.
                self.state = "moving"
                self.quiet = 0.0
                self.still_gyro.clear()
                self.move_start = max(i - int(LEAD_S * self.rate), self.last_move_end + 1, 0)
                self.done = self.move_start - 1
                self.p_start = H[self.done, PX:PZ + 1].copy() if self.done >= 0 else np.zeros(3)
                self.p_live = self.p_start.copy()
                self._reset_move_state()
                for k in range(self.move_start, i + 1):
                    self._live_step(H[k])
            else:
                if i > 0:
                    H[i, PX:PZ + 1] = H[i - 1, PX:PZ + 1]  # still: position doesn't change
                self.done = i
                self._remeasure_gyro_offset(gyro_raw)
        else:  # moving
            self._live_step(H[i])
            moving_for = H[i, T] - H[self.move_start, T]
            slow = np.linalg.norm(self.v_now) < STILL_MAX_V + DRIFT_ALLOW * moving_for
            self.quiet = self.quiet + dt if (not moving_now and slow) else 0.0
            if self.quiet >= STILL_S or self._window_still(i):
                self._finish_move(self.move_start, i)
                self._level_from_gravity()
                self.state = "still"

    def _remeasure_gyro_offset(self, gyro_raw):
        """Still for BIAS_STILL_S and the gyro is steady: whatever it reads now is its offset."""
        self.still_gyro.append(gyro_raw)
        if len(self.still_gyro) < self.still_gyro.maxlen:
            return
        g = np.array(self.still_gyro)
        if (g.std(axis=0) < BIAS_STILL_STD).all():
            self.gyro_bias = g.mean(axis=0)
            self.bias.set_offset(np.zeros(3))  # Fusion's own fine-tuning starts again from here
        self.still_gyro.clear()

    def _window_still(self, i):
        """Backup still check over the last STILL_WIN_S, all of it since the move began."""
        n = self.win_gyro.maxlen
        if i - self.move_start < n or len(self.win_gyro) < n:
            return False
        g, a = np.array(self.win_gyro), np.array(self.win_acc)
        return (g.mean() < STILL_GYRO_MEAN and g.max() < STILL_GYRO_PEAK
                and a.std() < STILL_ACC_STD and abs(a.mean() - 1) < STILL_ACC_G)

    def _reset_move_state(self):
        self.mv_n = 0
        self.mv_t = np.zeros(1024)          # time since the move started, per sample
        self.mv_dt = np.zeros(1024)
        self.mv_vraw = np.zeros((1024, 3))  # uncorrected velocity per sample
        self.mv_path = np.zeros((1024, 3))  # position per sample (revised at each turnaround)
        self.live_path = self.mv_path[:0]
        self.v_raw = np.zeros(3)
        self.v_now = np.zeros(3)
        self.knot = np.zeros(3, int)        # per axis: sample (in this move) of the last turnaround
        self.drift0 = np.zeros(3)           # per axis: drift in the velocity at that turnaround
        self.drift_rate = np.zeros(3)       # per axis: how fast the drift is growing (m/s^2), predicted
        self.peak = np.zeros(3)             # per axis: biggest detrended speed since the last turnaround
        self.vd_prev = np.zeros(3)
        self.scan = 0                       # next sample to check for a turnaround
        self.turnarounds = 0

    def _live_step(self, row):
        """One sample while moving.

        Plain integration drifts: small errors in the acceleration keep adding up
        in the velocity. But every time the stick changes direction along an
        axis (the top and bottom of a rep, say), its speed along that axis is
        really 0 for an instant, so the velocity left over there is the drift.

        To spot those turnarounds without being fooled by the drift itself, the
        velocity is compared with its own average over the KNOT_WIN_S around it:
        drift is slow, so it's in the average too and cancels out, while the
        back-and-forth movement doesn't. Where the difference changes sign, the
        stick turned round. That needs the samples after it too, so each
        turnaround is confirmed half a window late.

        At each turnaround the stretch since the previous one is corrected (the
        drift spread evenly over it, as at a stop) and the drift is predicted
        forward from how fast it was growing. Between turnarounds it's plain
        integration minus that prediction, so it follows the stick without
        being pulled back. When the stick stops, the last stretch is corrected
        the same way (a stop is a turnaround on every axis).
        """
        if self.mv_n == len(self.mv_t):  # grow the buffers
            for name in ("mv_t", "mv_dt", "mv_vraw", "mv_path"):
                old = getattr(self, name)
                new = np.zeros((len(old) * 2,) + old.shape[1:])
                new[:len(old)] = old
                setattr(self, name, new)
        j = self.mv_n
        dt = row[DT]
        t = self.mv_t[j - 1] + dt if j else 0.0
        self.v_raw = self.v_raw + row[AX:AZ + 1] * dt
        self.mv_t[j], self.mv_dt[j], self.mv_vraw[j] = t, dt, self.v_raw
        self.v_now = self.v_raw - self.drift0 - self.drift_rate * (t - self.mv_t[self.knot])
        p = self.mv_path[j - 1] if j else self.p_start
        self.mv_path[j] = p + self.v_now * dt
        self.mv_n = j + 1

        # Look for turnarounds (half a window back, so the window around them is complete)
        half = int(KNOT_WIN_S * self.rate / 2)
        if t >= KNOT_AFTER_S:
            self.scan = max(self.scan, half)
            while self.scan <= j - half:
                self._check_turnaround(self.scan, half)
                self.scan += 1

        self.live_path = self.mv_path[:self.mv_n]
        self.p_live = self.mv_path[self.mv_n - 1].copy()

    def _check_turnaround(self, c, half):
        """Did the stick turn round, along any axis, at sample c of this move?"""
        vd = self.mv_vraw[c] - self.mv_vraw[c - half:c + half + 1].mean(axis=0)
        since = self.mv_t[c] - self.mv_t[self.knot]
        self.peak = np.maximum(self.peak, np.abs(vd))
        turned = [k for k in range(3)
                  if self.vd_prev[k] * vd[k] < 0 and self.peak[k] > KNOT_MIN_V and since[k] >= KNOT_MIN_S]
        self.vd_prev = vd
        if turned:
            # Axes that have hardly moved since their last turnaround are taken as stopped too
            quiet = [k for k in range(3)
                     if k not in turned and self.peak[k] < KNOT_QUIET_V and since[k] >= KNOT_MIN_S]
            self._turnaround(c, turned + quiet, predict=True)
            self.turnarounds += 1

    def _turnaround(self, j, axes, predict):
        """The stick's velocity along these axes was 0 at sample j of this move: correct everything since the last one."""
        n = self.mv_n
        before = self.mv_path[n - 1].copy()
        t, dt, vraw, path = self.mv_t[:n], self.mv_dt[:n], self.mv_vraw[:n], self.mv_path[:n]
        for k in axes:
            a = self.knot[k]
            d_end = vraw[j, k]  # the true speed is 0 here, so this is all drift
            span = t[j] - t[a]
            seg_rate = (d_end - self.drift0[k]) / span if span > 0 else 0.0
            if predict and abs(seg_rate) < MAX_DRIFT_RATE:
                self.drift_rate[k] = (1 - RATE_BLEND) * self.drift_rate[k] + RATE_BLEND * seg_rate
            # last turnaround -> this one: drift goes evenly from drift0 to d_end
            frac = (t[a:j + 1] - t[a]) / span if span > 0 else np.zeros(j - a + 1)
            drift = np.empty(n - a)
            drift[:j - a + 1] = self.drift0[k] + (d_end - self.drift0[k]) * frac
            # after this one (samples not confirmed yet): predicted
            drift[j - a + 1:] = d_end + self.drift_rate[k] * (t[j + 1:] - t[j])
            v = vraw[a:, k] - drift
            path[a + 1:, k] = path[a, k] + np.cumsum(v[1:] * dt[a + 1:])
            self.drift0[k] = d_end
            self.knot[k] = j
            self.peak[k] = 0.0
        self.v_now = vraw[n - 1] - self.drift0 - self.drift_rate * (t[n - 1] - t[self.knot])
        self.glide += before - path[n - 1]  # so the dot glides to the corrected position instead of jumping
        self.p_live = path[n - 1].copy()

    # ---------- Calibration ----------

    def _calibrate(self, gyro, acc):
        self.cal.append(np.concatenate([gyro, acc]))
        if len(self.cal) < self.cal.maxlen:
            return
        c = np.array(self.cal)
        if (c[:, :3].std(axis=0) > CAL_GYRO_STD).any() or (c[:, 3:].std(axis=0) > CAL_ACC_STD).any():
            return  # moved: keep waiting for a still second
        self.gyro_bias = c[:, :3].mean(axis=0)
        m = c[:, 3:].mean(axis=0)
        self.acc_scale = 1.0 / np.linalg.norm(m)

        s = imufusion.AhrsSettings()
        s.convention = imufusion.CONVENTION_NWU
        s.gain = 0.5
        s.gyroscope_range = 2000
        s.acceleration_rejection = 10
        s.magnetic_rejection = 0
        s.rejection_timeout = int(10 * self.rate)
        s.sample_rate = self.rate
        self.ahrs = imufusion.Ahrs()
        self.ahrs.set_settings(s)
        self.ahrs.skip_startup()
        q = quat_from_accel(m)
        self.ahrs.set_quaternion(q)
        self.R = imufusion.quaternion_to_matrix(q)

        bs = imufusion.BiasSettings()
        bs.sample_rate = self.rate
        bs.stationary_threshold = 3
        bs.stationary_period = 3
        self.bias = imufusion.Bias()
        self.bias.set_settings(bs)

        # Display axes: forward = where the top of the stick (+Y) points, made
        # level. If the stick is standing upright, use its +X instead.
        fwd = self.R @ np.array([0, 1.0, 0])
        if math.hypot(fwd[0], fwd[1]) < 0.3:
            fwd = self.R @ np.array([1.0, 0, 0])
        fwd = np.array([fwd[0], fwd[1], 0.0]) / math.hypot(fwd[0], fwd[1])
        up = np.array([0, 0, 1.0])
        right = np.cross(fwd, up)
        self.F = np.vstack([right, fwd, up])

        self.state = "still"
        print(f"Calibrated (gyro bias {np.round(self.gyro_bias, 2)} deg/s). Move the stick, then hold it still.")

    # ---------- Correcting a finished move (Gait-Tracking) ----------

    def _finish_move(self, s, e):
        H = self.h.a
        # The stick is still at the end, so its velocity is 0 on every axis:
        # correct the last stretch on each axis, back to its last turnaround.
        self._turnaround(self.mv_n - 1, [0, 1, 2], predict=False)
        p0 = self.p_start
        H[s:e + 1, PX:PZ + 1] = self.mv_path[:e - s + 1]
        if self.rezero_at is not None:
            # z / button A was pressed during this move. Zero is where the stick was at that
            # moment, now that the move has been corrected (the live estimate was a guess).
            if s <= self.rezero_at <= e:
                self.origin = H[self.rezero_at, PX:PZ + 1].copy()
            self.rezero_at = None
        t = self.mv_t[:e - s + 1] + self.mv_dt[0]
        self.done = self.last_move_end = e
        self.moves += 1

        moved = H[e, PX:PZ + 1] - p0
        here = H[e, PX:PZ + 1] - self.origin
        if np.linalg.norm(moved) > 0.02:  # don't report tiny nudges
            print(f"Moved {np.linalg.norm(moved) * 100:5.1f} cm in {t[-1]:4.1f} s  ->  now at "
                  f"right {here[0] * 100:+6.1f}, forward {here[1] * 100:+6.1f}, up {here[2] * 100:+6.1f} cm")
        if t[-1] > LONG_MOVE_S:
            print(f"   (that move went on for {t[-1]:.0f} s without stopping, so it has probably drifted: "
                  f"stop for a moment every few seconds for accurate tracking, or press z to re-zero)")

    def _level_from_gravity(self):
        """Just stopped: re-level the tilt from gravity, keeping the heading."""
        g = np.mean(self.recent_acc, axis=0)
        # The accelerometer reads gravity slightly differently in each orientation
        # (small per-axis errors). Re-scale so gravity is exactly 1 g again here,
        # otherwise the difference shows up as the stick "falling" or "rising".
        size = np.linalg.norm(g)
        if 0.95 < size < 1.05:
            self.acc_scale /= size
        up_now = self.R @ (g / size)  # where we think "up" is
        axis = np.cross(up_now, [0, 0, 1.0])
        s, c = np.linalg.norm(axis), up_now[2]
        if s < 1e-6:
            return
        k = axis / s
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        self.R = (np.eye(3) + s * K + (1 - c) * K @ K) @ self.R  # smallest rotation onto true "up"
        self.ahrs.set_quaternion(matrix_to_quat(self.R))

    # ---------- For the display ----------

    def rezero(self):
        self.glide = np.zeros(3)
        self.origin = self.current_position()[0] + self.origin
        # If it's moving, this spot is only the live estimate: fix it once the move is corrected
        self.rezero_at = self.h.n - 1 if self.state == "moving" else None
        self.clear_trail()
        print("Re-zeroed: this is now (0, 0, 0).")

    def clear_trail(self):
        self.trail_start = max(self.done, 0)

    def trail(self):
        start = max(self.trail_start, self.done - int(TRAIL_S * self.rate), 0)
        return self.h.a[start:self.done + 1, PX:PZ + 1] - self.origin

    def current_position(self):
        """(position, is_live_estimate)"""
        if self.state == "moving":
            return self.p_live + self.glide - self.origin, True
        if self.done >= 0:
            return self.h.a[self.done, PX:PZ + 1] + self.glide - self.origin, False
        return np.zeros(3), False

    def stick_axes(self):
        """The stick's own X, Y, Z axes in display axes (as columns)."""
        return self.F @ self.R


# ---------- Drawing ----------

class View:
    def __init__(self, tracker):
        import matplotlib.pyplot as plt
        self.plt = plt
        self.tr = tracker
        # Free up keys we use that matplotlib also has shortcuts for (f = fullscreen, c = back)
        for name, key in (("keymap.fullscreen", "f"), ("keymap.back", "c")):
            if key in plt.rcParams[name]:
                plt.rcParams[name] = [k for k in plt.rcParams[name] if k != key]
        self.fig = plt.figure(figsize=(14, 7.5))
        self.ax = self.fig.add_subplot(1, 2, 1, projection="3d")
        # axlim_clip: anything outside the view is hidden instead of spilling over the edges
        (self.trail_line,) = self.ax.plot([], [], [], color="tab:blue", lw=1.5, label="corrected path", axlim_clip=True)
        (self.live_line,) = self.ax.plot([], [], [], "--", color="tab:orange", lw=1.5,
                                         label="moving (live estimate)", axlim_clip=True)
        (self.dot,) = self.ax.plot([], [], [], "o", ms=8, color="tab:green")
        self.axis_lines = [self.ax.plot([], [], [], color=c, lw=3)[0] for c in ("red", "green", "blue")]
        self.ax.plot([], [], [], color="grey", lw=3, label="stick axes: X red, Y green, Z blue")
        self.ax.set_xlabel("right (m)")
        self.ax.set_ylabel("forward (m)")
        self.ax.set_zlabel("up (m)")
        self.ax.legend(loc="upper left", fontsize=8)

        # 2D bar path: a side view, looking along the bar. With the stick's long
        # side along the bar, that's "right" (across the stick) against "up".
        # The x key swaps to "forward" if the stick is mounted the other way.
        self.side = 0  # 0 = right, 1 = forward
        self.ax2 = self.fig.add_subplot(1, 2, 2)
        (self.trail2,) = self.ax2.plot([], [], color="tab:blue", lw=1.5, label="corrected path")
        (self.live2,) = self.ax2.plot([], [], "--", color="tab:orange", lw=1.5, label="moving (live estimate)")
        (self.dot2,) = self.ax2.plot([], [], "o", ms=8, color="tab:green")
        self.ax2.set_ylabel("up (cm)")
        self.ax2.set_aspect("equal", adjustable="box")
        self.ax2.grid(alpha=0.3)
        self.ax2.legend(loc="upper left", fontsize=8)
        self.fig.subplots_adjust(left=0.02, right=0.97, top=0.92, bottom=0.14, wspace=0.12)
        self.info = self.fig.text(0.02, 0.02, "", family="monospace", fontsize=9)
        # The view is a cube of width self.size centred on self.centre. It doesn't
        # zoom out by itself: it slides along to follow the stick, and snaps back
        # onto it after a re-zero. Scroll or +/- to zoom, f to fit the whole trail.
        self.size = VIEW_SIZE
        self.centre = None
        self.seen_reset = None
        self.fig.canvas.mpl_connect("key_press_event", self._key)
        self.fig.canvas.mpl_connect("scroll_event", self._scroll)

    def _key(self, event):
        if event.key == "z":
            self.tr.rezero()
        elif event.key == "c":
            self.tr.clear_trail()
        elif event.key in ("+", "="):
            self.size /= 1.25
        elif event.key in ("-", "_"):
            self.size *= 1.25
        elif event.key == "f":
            self._fit_trail()
        elif event.key == "x":
            self.side = 1 - self.side

    def _scroll(self, event):
        self.size *= 1 / 1.15 if event.button == "up" else 1.15

    def _fit_trail(self):
        """Zoom to show the whole trail once (it goes back to following the stick after)."""
        cur, _ = self.tr.current_position()
        pts = np.vstack([self.tr.trail(), cur[None]])
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        self.centre = (lo + hi) / 2
        self.size = max((hi - lo).max() * 1.2, 0.2)

    def update(self):
        tr = self.tr
        if tr.state == "calibrating":
            self.ax.set_title("Calibrating: put the stick down and keep it still")
            return
        pts = tr.trail()
        cur, live = tr.current_position()
        self.trail_line.set_data_3d(*(pts.T if len(pts) else ([], [], [])))
        lp = tr.live_path - tr.origin if live and len(tr.live_path) else np.empty((0, 3))
        self.live_line.set_data_3d(*(lp.T if len(lp) else ([], [], [])))
        self.dot.set_data_3d([cur[0]], [cur[1]], [cur[2]])
        self.dot.set_color("tab:orange" if live else "tab:green")
        axes = tr.stick_axes()
        for k, line in enumerate(self.axis_lines):
            end = cur + axes[:, k] * AXIS_LEN
            line.set_data_3d([cur[0], end[0]], [cur[1], end[1]], [cur[2], end[2]])

        # Follow the stick at a fixed zoom. Re-zeroing (z or button A) or clearing
        # the trail snaps the view back onto it.
        reset = (tr.trail_start, tuple(tr.origin))
        if self.centre is None or reset != self.seen_reset:
            self.centre = cur.copy()
            self.seen_reset = reset
        # Slide along when the stick gets near an edge (keeps it from being jumpy)
        room = self.size * (0.5 - VIEW_EDGE)
        self.centre = np.clip(self.centre, cur - room, cur + room)
        lo, hi = self.centre - self.size / 2, self.centre + self.size / 2
        self.ax.set_xlim(lo[0], hi[0])
        self.ax.set_ylim(lo[1], hi[1])
        self.ax.set_zlim(lo[2], hi[2])
        self.ax.set_box_aspect((1, 1, 1))

        # 2D bar path (side view), in cm
        h = self.side
        self.trail2.set_data(pts[:, h] * 100, pts[:, 2] * 100)
        self.live2.set_data(lp[:, h] * 100, lp[:, 2] * 100)
        self.dot2.set_data([cur[h] * 100], [cur[2] * 100])
        self.dot2.set_color("tab:orange" if live else "tab:green")
        self.ax2.set_xlim(lo[h] * 100, hi[h] * 100)
        self.ax2.set_ylim(lo[2] * 100, hi[2] * 100)
        self.ax2.set_xlabel(("right (cm), across the stick" if h == 0 else "forward (cm), along the stick")
                            + "   [x = swap]")
        self.ax2.set_title("X, Y axis")

        speed = np.linalg.norm(tr.v_now) if live else 0.0
        self.ax.set_title("MOVING (live estimate, corrected when it stops)" if live else "Still (corrected)",
                          color="tab:orange" if live else "tab:green")
        self.info.set_text(f"position  right {cur[0] * 100:+7.1f} cm   forward {cur[1] * 100:+7.1f} cm   "
                           f"up {cur[2] * 100:+7.1f} cm\nspeed {speed:4.2f} m/s   moves corrected: {tr.moves}"
                           f"\nkeys: z = re-zero, c = clear trail, scroll or +/- = zoom ({self.size * 100:.0f} cm wide), "
                           f"f = fit trail, x = swap side view")


# ---------- Input ----------

def handle_line(tracker, line):
    parts = line.strip().split(",")
    try:
        if parts[0] == "D" and len(parts) == 8:
            v = list(map(float, parts[2:8]))
            tracker.add(int(parts[1]), v[0:3], v[3:6])
        elif parts[0] == "EV" and parts[1:2] == ["A"] and tracker.state != "calibrating":
            tracker.rezero()
    except (ValueError, IndexError):
        pass  # half a line (e.g. plugged in mid-message): ignore it


def find_port():
    ports = glob.glob("/dev/cu.usbserial-*") + glob.glob("/dev/cu.wchusbserial*")
    if not ports:
        sys.exit("Couldn't find the stick. Plug it in, or give the port, e.g. /dev/cu.usbserial-XXXX")
    return ports[0]


def serial_reader(port, baud, lines, stop):
    """Background thread: reads lines from the stick, reconnecting if the cable drops out."""
    import serial
    ser = None
    while not stop.is_set():
        if ser is None:
            try:
                ser = serial.Serial()
                ser.port, ser.baudrate, ser.timeout = port, baud, 0.1
                ser.dtr = ser.rts = False  # don't reset the stick when connecting
                ser.open()
                print("Connected.")
            except (serial.SerialException, OSError):
                ser = None
                time.sleep(1)
                continue
        try:
            line = ser.readline().decode(errors="ignore")
        except (serial.SerialException, OSError):
            print("Lost the stick (USB unplugged or loose cable). Waiting for it to come back...")
            ser.close()
            ser = None
            continue
        if line:
            lines.put(line)
    if ser:
        ser.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="serial port (found automatically if left out)")
    ap.add_argument("--replay", help="process a saved recording instead of the stick")
    ap.add_argument("--realtime", action="store_true", help="with --replay: play it back at real speed")
    ap.add_argument("--save", help="save the final picture to this file (e.g. path.png)")
    ap.add_argument("--no-gui", action="store_true", help="with --replay: don't open a window")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    tracker = Tracker3D()

    if args.replay and not args.realtime:
        if args.no_gui:
            import matplotlib
            matplotlib.use("Agg")
        with open(args.replay) as f:
            for line in f:
                handle_line(tracker, line)
        view = View(tracker)
        view.update()
        if args.save:
            view.fig.savefig(args.save, dpi=120)
            print("Saved", args.save)
        if not args.no_gui:
            view.plt.show()
        return

    view = View(tracker)
    view.plt.ion()
    view.plt.show()
    lines = queue.Queue()
    stop = threading.Event()
    log = None

    if args.replay:  # play a file back at real speed
        def player():
            start, first = time.time(), None
            with open(args.replay) as f:
                for line in f:
                    parts = line.split(",")
                    if parts[0] == "D" and len(parts) == 8:
                        t = int(parts[1]) / 1e6
                        first = t if first is None else first
                        wait = (t - first) - (time.time() - start)
                        if wait > 0:
                            time.sleep(wait)
                    lines.put(line)
                    if stop.is_set():
                        return
        threading.Thread(target=player, daemon=True).start()
    else:
        port = args.port or find_port()
        rec_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "recordings")
        os.makedirs(rec_dir, exist_ok=True)
        log_name = os.path.join(rec_dir, time.strftime("imu3d_raw_%Y%m%d_%H%M%S.csv"))
        log = open(log_name, "w")
        print(f"Reading {port}, saving to {log_name}.\nKeys: z = re-zero, c = clear trail, scroll or +/- = zoom, f = fit trail, x = swap side view. Close the window to stop.")
        threading.Thread(target=serial_reader, args=(port, args.baud, lines, stop), daemon=True).start()

    try:
        while view.plt.fignum_exists(view.fig.number):
            while not lines.empty():
                line = lines.get()
                if log and line[:2] in ("D,", "EV"):
                    log.write(line)
                handle_line(tracker, line)
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                view.update()
            view.plt.pause(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if log:
            log.close()
        if args.save:
            view.fig.savefig(args.save, dpi=120)


if __name__ == "__main__":
    main()
