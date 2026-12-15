"""Reference-frame helpers.

gnss-ins-sim works natively in NED (navigation) / FRD (body, x-forward,
y-right, z-down).  This project exposes the data in one of two body-frame
conventions, selectable per scenario:

* ``"flu"`` (default): body x-forward, y-left, z-up, with the navigation
  frame NWU (x-north, y-west, z-up).  This is ROS REP-103 style, and it is
  how an LSM6DSOX lying flat reads: +1 g on Z.
* ``"frd"``: the gnss-ins-sim native aerospace convention (NED / FRD).

Euler angles are always ZYX (yaw, then pitch, then roll) *of the chosen
convention*, so they stay consistent with the sensor axes (integrating the
gyro gives the same signs as the truth angles).  Going FRD->FLU flips y and z
of every vector and maps (roll, pitch, yaw) -> (roll, -pitch, -yaw).
"""
from __future__ import annotations

import numpy as np

GRAVITY_STD = 9.80665  # m/s^2, only used to convert m/s^2 <-> g

# 180 deg rotation about x. Maps NED<->NWU and FRD<->FLU (it is its own inverse).
S_FLIP = np.diag([1.0, -1.0, -1.0])

FRAMES = ("flu", "frd")


def check_frame(frame: str) -> str:
    if frame not in FRAMES:
        raise ValueError(f"body_frame must be one of {FRAMES}, got {frame!r}")
    return frame


def frd_to_output_vec(v: np.ndarray, frame: str) -> np.ndarray:
    """Convert (n,3) vectors from gnss-ins-sim's FRD to the chosen body frame."""
    return v * np.array([1.0, -1.0, -1.0]) if frame == "flu" else v.copy()


# FRD <-> FLU is the same axis flip, so the inverse is the same function.
output_to_frd_vec = frd_to_output_vec


def euler_from_frd(roll: np.ndarray, pitch: np.ndarray, yaw: np.ndarray, frame: str):
    """Aerospace (NED/FRD) ZYX Euler angles -> angles in the chosen convention."""
    if frame == "flu":
        return roll, -pitch, -yaw
    return roll, pitch, yaw


# Euler conversion is symmetric: (r, p, y) -> (r, -p, -y) undoes itself.
euler_to_frd = euler_from_frd


def euler_to_dcm(roll, pitch, yaw) -> np.ndarray:
    """ZYX Euler angles (rad) -> body-to-navigation DCM, shape (...,3,3).

    R = Rz(yaw) @ Ry(pitch) @ Rx(roll); columns are the body axes expressed
    in the navigation frame of the same convention.
    """
    r, p, y = (np.asarray(a, dtype=float) for a in (roll, pitch, yaw))
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    R = np.empty(np.broadcast(r, p, y).shape + (3, 3))
    R[..., 0, 0] = cy * cp
    R[..., 0, 1] = cy * sp * sr - sy * cr
    R[..., 0, 2] = cy * sp * cr + sy * sr
    R[..., 1, 0] = sy * cp
    R[..., 1, 1] = sy * sp * sr + cy * cr
    R[..., 1, 2] = sy * sp * cr - cy * sr
    R[..., 2, 0] = -sp
    R[..., 2, 1] = cp * sr
    R[..., 2, 2] = cp * cr
    return R


def sensor_axes_in_nwu(roll, pitch, yaw, frame: str) -> np.ndarray:
    """Columns = sensor x/y/z axes expressed in NWU, shape (...,3,3).

    Used by the 3D viewer so both body-frame conventions draw consistently
    against the same NWU world.
    """
    R = euler_to_dcm(roll, pitch, yaw)
    # FRD angles live in NED; re-express that navigation frame as NWU.
    return R if frame == "flu" else S_FLIP @ R


def tilt_from_accel(a: np.ndarray, frame: str):
    """Roll/pitch (rad) from a static specific-force vector ``a = (ax, ay, az)``.

    This is what the Kalman filter's measurement update needs; it is only valid
    when linear acceleration is small compared with gravity.

    flu: level reads (0, 0, +g)   -> roll = atan2( ay,  az), pitch = atan2(-ax, hypot(ay, az))
    frd: level reads (0, 0, -g)   -> roll = atan2(-ay, -az), pitch = atan2( ax, hypot(ay, az))
    """
    a = np.asarray(a, dtype=float)
    ax, ay, az = a[..., 0], a[..., 1], a[..., 2]
    if frame == "flu":
        return np.arctan2(ay, az), np.arctan2(-ax, np.hypot(ay, az))
    return np.arctan2(-ay, -az), np.arctan2(ax, np.hypot(ay, az))
