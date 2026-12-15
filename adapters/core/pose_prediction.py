"""Bounded, fading prediction of short VR pose gaps; never changes freshness."""
from __future__ import annotations

import math
import numpy as np


def _cap3(vx: float, vy: float, vz: float, limit: float) -> tuple[float, float, float]:
    norm = math.sqrt(vx * vx + vy * vy + vz * vz)
    if norm <= limit or norm < 1e-12:
        return vx, vy, vz
    scale = limit / norm
    return vx * scale, vy * scale, vz * scale


def _cap(vector, limit):
    vx, vy, vz = float(vector[0]), float(vector[1]), float(vector[2])
    cx, cy, cz = _cap3(vx, vy, vz, float(limit))
    return np.array((cx, cy, cz), dtype=float)


def _qmul(
    ax: float, ay: float, az: float, aw: float,
    bx: float, by: float, bz: float, bw: float,
) -> tuple[float, float, float, float]:
    return (
        aw * bx + bw * ax + (ay * bz - az * by),
        aw * by + bw * ay + (az * bx - ax * bz),
        aw * bz + bw * az + (ax * by - ay * bx),
        aw * bw - (ax * bx + ay * by + az * bz),
    )


def _multiply(a, b):
    return np.array(
        _qmul(
            float(a[0]), float(a[1]), float(a[2]), float(a[3]),
            float(b[0]), float(b[1]), float(b[2]), float(b[3]),
        ),
        dtype=float,
    )


def _rotvec_tuples(
    ax: float, ay: float, az: float, aw: float,
    bx: float, by: float, bz: float, bw: float,
) -> tuple[float, float, float]:
    qx, qy, qz, qw = _qmul(ax, ay, az, aw, -bx, -by, -bz, bw)
    if qw < 0.0:
        qx, qy, qz, qw = -qx, -qy, -qz, -qw
    size = math.sqrt(qx * qx + qy * qy + qz * qz)
    scale = 2.0 * math.atan2(size, max(0.0, qw)) / max(size, 1e-12)
    return qx * scale, qy * scale, qz * scale


def _rotation_vector(a, b):
    return np.array(
        _rotvec_tuples(
            float(a[0]), float(a[1]), float(a[2]), float(a[3]),
            float(b[0]), float(b[1]), float(b[2]), float(b[3]),
        ),
        dtype=float,
    )


def _rotate(q, vector):
    vx, vy, vz = float(vector[0]), float(vector[1]), float(vector[2])
    angle = math.sqrt(vx * vx + vy * vy + vz * vz)
    half = 0.5 * angle
    s = math.sin(half) / max(angle, 1e-12)
    rx, ry, rz, rw = _qmul(
        vx * s, vy * s, vz * s, math.cos(half),
        float(q[0]), float(q[1]), float(q[2]), float(q[3]),
    )
    rn = math.sqrt(rx * rx + ry * ry + rz * rz + rw * rw)
    inv = 1.0 / rn
    return np.array((rx * inv, ry * inv, rz * inv, rw * inv), dtype=float)


class BoundedPosePredictor:
    """Predict at most 100 ms/20 mm/0.04 rad, then hold the bounded pose.

    Sample-clock intervals estimate velocity, receive age bounds prediction.
    25 ms grace avoids extrapolating between ordinary 90 Hz packets. Prediction
    velocity fades with a 40 ms time constant; late samples reconcile over 40 ms.
    """
    grace = 0.025
    decay = 0.04
    max_distance = 0.02
    max_angle = 0.04

    def __init__(self):
        self.reset()

    def reset(self):
        self.pose = None
        self.stamp = None
        self.sample_time = None
        self.velocity = np.zeros(3)
        self.angular_velocity = np.zeros(3)
        self.correction = np.zeros(3)
        self.angular_correction = np.zeros(3)

    def observe(self, pose, stamp, sample_time=None):
        p_src, q_src = pose
        px, py, pz = float(p_src[0]), float(p_src[1]), float(p_src[2])
        qx, qy, qz, qw = float(q_src[0]), float(q_src[1]), float(q_src[2]), float(q_src[3])
        qnorm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if (
            not math.isfinite(stamp)
            or not math.isfinite(px + py + pz + qnorm)
            or qnorm < 1e-8
        ):
            self.reset()
            return
        inv_q = 1.0 / qnorm
        qx, qy, qz, qw = qx * inv_q, qy * inv_q, qz * inv_q, qw * inv_q
        position = np.array((px, py, pz), dtype=float)
        quaternion = np.array((qx, qy, qz, qw), dtype=float)
        if sample_time is not None and not math.isfinite(sample_time):
            self.reset()
            return
        if self.stamp is not None and stamp <= self.stamp:
            self.reset()
        old = self.pose
        age = stamp - self.stamp if self.stamp is not None else 0.0
        if old is not None:
            if age > self.grace:
                predicted = self.predict(stamp)
                self.correction = _cap(predicted[0] - position, self.max_distance)
                self.angular_correction = _cap(_rotation_vector(predicted[1], quaternion), self.max_angle)
            else:
                fade = math.exp(-age / self.decay)
                self.correction *= fade
                self.angular_correction *= fade
        dt = sample_time - self.sample_time if sample_time is not None and self.sample_time is not None else age
        # A repeated/out-of-order sample or a long outage must not seed a catch-up velocity.
        if old is not None and 0.002 <= dt <= 0.10 and age <= 0.10:
            inv_dt = 1.0 / dt
            old_p, old_q = old
            vx, vy, vz = _cap3(
                (px - float(old_p[0])) * inv_dt,
                (py - float(old_p[1])) * inv_dt,
                (pz - float(old_p[2])) * inv_dt,
                0.4,
            )
            rx, ry, rz = _rotvec_tuples(
                qx, qy, qz, qw,
                float(old_q[0]), float(old_q[1]), float(old_q[2]), float(old_q[3]),
            )
            wx, wy, wz = _cap3(rx * inv_dt, ry * inv_dt, rz * inv_dt, 0.8)
            self.velocity[:] = (vx, vy, vz)
            self.angular_velocity[:] = (wx, wy, wz)
        else:
            self.velocity[:] = 0.0
            self.angular_velocity[:] = 0.0
        self.pose = (position, quaternion)
        self.stamp, self.sample_time = stamp, sample_time

    def predict(self, now, *, horizon=0.10):
        if self.pose is None:
            return None
        if not math.isfinite(horizon) or not 0 < horizon < 0.15:
            raise ValueError("prediction horizon must be in (0, 0.15)")
        age = min(max(0.0, now - self.stamp), horizon)
        integrated = self.decay * (1 - math.exp(-max(0.0, age - self.grace) / self.decay))
        correction_decay = math.exp(-age / self.decay)
        displacement = _cap(self.velocity * integrated + self.correction * correction_decay, self.max_distance)
        rotation = _cap(self.angular_velocity * integrated + self.angular_correction * correction_decay, self.max_angle)
        return self.pose[0] + displacement, _rotate(self.pose[1], rotation)
