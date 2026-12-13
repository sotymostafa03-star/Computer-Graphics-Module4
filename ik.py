
"""Analytic 2-bone inverse kinematics (law of cosines).

Supports both elbow-up and elbow-down solutions while preserving
the original running_example() interface for existing tests.
"""
from __future__ import annotations

import math

from fk import Bone, forward_kinematics


class UnreachableTarget(Exception):
    pass


def solve_two_bone_ik_solutions(
    l1: float,
    l2: float,
    target: tuple[float, float],
):
    """Return (elbow_up, elbow_down) angle pairs."""
    if l1 <= 0 or l2 <= 0:
        raise ValueError("Bone lengths must be positive")

    tx, ty = target
    d = math.hypot(tx, ty)

    if d > l1 + l2 or d < abs(l1 - l2):
        raise UnreachableTarget(
            f"target at distance {d:.3f} is outside "
            f"[{abs(l1 - l2):.3f}, {l1 + l2:.3f}]"
        )

    cos_theta2 = (
        d * d - l1 * l1 - l2 * l2
    ) / (2 * l1 * l2)

    cos_theta2 = max(-1.0, min(1.0, cos_theta2))
    positive_theta2 = math.acos(cos_theta2)
    angle_to_target = math.atan2(ty, tx)

    solutions = []

    for theta2 in (positive_theta2, -positive_theta2):
        adjust = math.atan2(
            l2 * math.sin(theta2),
            l1 + l2 * math.cos(theta2),
        )
        theta1 = angle_to_target - adjust

        solutions.append((
            math.degrees(theta1),
            math.degrees(theta2),
        ))

    return tuple(solutions)


def solve_two_bone_ik(
    l1: float,
    l2: float,
    target: tuple[float, float],
):
    """Backward-compatible elbow-up solver."""
    elbow_up, _ = solve_two_bone_ik_solutions(l1, l2, target)
    return elbow_up


def verify_solution(l1, l2, angles, target):
    """Verify an IK solution using forward kinematics."""
    theta1, theta2 = angles

    positions, _ = forward_kinematics([
        Bone(l1, theta1),
        Bone(l2, theta2),
    ])

    hand = positions[-1]
    error = math.hypot(
        hand[0] - target[0],
        hand[1] - target[1],
    )

    return hand, error


def running_example():
    """Preserve the original four-value return interface."""
    l1, l2 = 3.0, 2.0
    target = (4.0, 1.0)

    theta1, theta2 = solve_two_bone_ik(l1, l2, target)
    hand, _ = verify_solution(l1, l2, (theta1, theta2), target)

    return theta1, theta2, hand, target


def running_example_both():
    """Return both IK configurations for the improvement demonstration."""
    l1, l2 = 3.0, 2.0
    target = (4.0, 1.0)

    results = []

    for name, angles in zip(
        ("Elbow-Up", "Elbow-Down"),
        solve_two_bone_ik_solutions(l1, l2, target),
    ):
        hand, error = verify_solution(l1, l2, angles, target)
        results.append((name, angles, hand, error))

    return target, results


if __name__ == "__main__":
    target, results = running_example_both()

    print(f"target = ({target[0]:.3f}, {target[1]:.3f})")

    for name, angles, hand, error in results:
        theta1, theta2 = angles

        print(f"\n{name}")
        print(f"theta1 (shoulder) = {theta1:.2f} deg")
        print(f"theta2 (elbow)    = {theta2:.2f} deg")
        print(f"FK hand position  = ({hand[0]:.3f}, {hand[1]:.3f})")
        print(f"position error    = {error:.2e}")

        assert error < 1e-9, f"{name} failed FK verification"

    print("\nBoth IK solutions passed FK verification.")
