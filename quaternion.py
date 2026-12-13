
"""Quaternions from scratch: construction, slerp, and gimbal-lock demos.

Uses only Python standard-library math and tuple arithmetic.
Quaternion format: (w, x, y, z).
"""
from __future__ import annotations

import math


def quat_from_axis_angle(axis, angle_deg):
    ax, ay, az = axis
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm == 0.0:
        raise ValueError("Rotation axis cannot be zero")

    ax, ay, az = ax / norm, ay / norm, az / norm
    half = math.radians(angle_deg) / 2.0
    s = math.sin(half)
    return (math.cos(half), ax * s, ay * s, az * s)


def quat_dot(q0, q1):
    return sum(a * b for a, b in zip(q0, q1))


def quat_scale(q, s):
    return tuple(c * s for c in q)


def quat_add(q0, q1):
    return tuple(a + b for a, b in zip(q0, q1))


def quat_negate(q):
    return tuple(-c for c in q)


def slerp(q0, q1, t: float):
    """Spherical linear interpolation between two unit quaternions."""
    cos_theta = quat_dot(q0, q1)

    if cos_theta < 0.0:
        q1 = quat_negate(q1)
        cos_theta = -cos_theta

    cos_theta = max(-1.0, min(1.0, cos_theta))

    if cos_theta > 0.9995:
        result = quat_add(
            quat_scale(q0, 1.0 - t),
            quat_scale(q1, t),
        )
    else:
        theta = math.acos(cos_theta)
        sin_theta = math.sin(theta)
        coeff0 = math.sin((1.0 - t) * theta) / sin_theta
        coeff1 = math.sin(t * theta) / sin_theta

        result = quat_add(
            quat_scale(q0, coeff0),
            quat_scale(q1, coeff1),
        )

    n = math.sqrt(sum(c * c for c in result))
    return tuple(c / n for c in result)


def quat_to_axis_angle(q):
    w, x, y, z = q
    w = max(-1.0, min(1.0, w))
    angle = 2.0 * math.degrees(math.acos(w))
    s = math.sqrt(max(0.0, 1.0 - w * w))

    if s < 1e-8:
        return (0.0, 0.0, 1.0), angle

    return (x / s, y / s, z / s), angle


def _matmul(a, b):
    return [
        [
            sum(a[i][k] * b[k][j] for k in range(3))
            for j in range(3)
        ]
        for i in range(3)
    ]


def _rotation_matrices(pitch_deg, yaw_deg, roll_deg):
    p, y, r = (
        math.radians(a)
        for a in (pitch_deg, yaw_deg, roll_deg)
    )

    cx, sx = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    cz, sz = math.cos(r), math.sin(r)

    rx = [
        [1, 0, 0],
        [0, cx, -sx],
        [0, sx, cx],
    ]

    ry = [
        [cy, 0, sy],
        [0, 1, 0],
        [-sy, 0, cy],
    ]

    rz = [
        [cz, -sz, 0],
        [sz, cz, 0],
        [0, 0, 1],
    ]

    return rx, ry, rz


def euler_xyz_to_matrix(pitch_deg, yaw_deg, roll_deg):
    """Original order: Rx -> Ry -> Rz; matrix = Rz @ Ry @ Rx."""
    rx, ry, rz = _rotation_matrices(
        pitch_deg, yaw_deg, roll_deg
    )
    return _matmul(_matmul(rz, ry), rx)


def euler_xzy_to_matrix(pitch_deg, yaw_deg, roll_deg):
    """New order: Rx -> Rz -> Ry; matrix = Rx @ Rz @ Ry."""
    rx, ry, rz = _rotation_matrices(
        pitch_deg, yaw_deg, roll_deg
    )
    return _matmul(_matmul(rx, rz), ry)


def _max_matrix_difference(a, b):
    return max(
        abs(a[i][j] - b[i][j])
        for i in range(3)
        for j in range(3)
    )


def running_example_slerp():
    """Slerp 40% from identity to a 90-degree yaw quaternion."""
    identity = (1.0, 0.0, 0.0, 0.0)
    yaw90 = quat_from_axis_angle((0, 1, 0), 90.0)
    return slerp(identity, yaw90, 0.4)


def gimbal_lock_demo():
    """Original XYZ order: middle Y (yaw) locks at yaw=90 degrees."""
    m1 = euler_xyz_to_matrix(20.0, 90.0, 10.0)
    m2 = euler_xyz_to_matrix(15.0, 90.0, 5.0)
    m3 = euler_xyz_to_matrix(10.0, 90.0, 0.0)

    return (
        _max_matrix_difference(m1, m2),
        _max_matrix_difference(m1, m3),
    )


def gimbal_lock_xzy_demo():
    """New XZY order: middle Z (roll) locks at roll=90 degrees.

    At this singularity, only pitch-yaw is observable.
    """
    m1 = euler_xzy_to_matrix(20.0, 10.0, 90.0)
    m2 = euler_xzy_to_matrix(15.0, 5.0, 90.0)
    m3 = euler_xzy_to_matrix(10.0, 0.0, 90.0)

    return (
        _max_matrix_difference(m1, m2),
        _max_matrix_difference(m1, m3),
    )


if __name__ == "__main__":
    print("=== Slerp test ===")
    q = running_example_slerp()

    print(
        f"slerp(identity, yaw90, t=0.4) = "
        f"({q[0]:.4f}, {q[1]:.4f}, "
        f"{q[2]:.4f}, {q[3]:.4f})"
    )

    axis, angle = quat_to_axis_angle(q)
    print(
        f"  -> axis {tuple(round(c, 3) for c in axis)}, "
        f"angle {angle:.2f} deg (expect 36.00 deg = 0.4 x 90)"
    )

    print("\n=== Original XYZ gimbal-lock test ===")
    d12, d13 = gimbal_lock_demo()

    print(
        f"max|M(20,90,10) - M(15,90,5)| = {d12:.2e}"
    )
    print(
        f"max|M(20,90,10) - M(10,90,0)| = {d13:.2e}"
    )
    print("  -> middle Y (yaw) locks at yaw=90 degrees")

    print("\n=== New XZY gimbal-lock test ===")
    d12, d13 = gimbal_lock_xzy_demo()

    print(
        f"max|M(20,10,90) - M(15,5,90)| = {d12:.2e}"
    )
    print(
        f"max|M(20,10,90) - M(10,0,90)| = {d13:.2e}"
    )
    print("  -> middle Z (roll) locks at roll=90 degrees")
    print("  -> only (pitch-yaw) matters; one DOF is lost")
