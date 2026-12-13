
"""Forward kinematics for a planar (2D) bone chain -- from scratch, no engine.

Each bone contains (length, local_angle_deg). A child's global orientation
is the sum of its parent's global orientation and its local rotation.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Bone:
    length: float
    local_angle_deg: float


def forward_kinematics(bones: list[Bone], base=(0.0, 0.0)):
    """Return joint positions and global link angles."""
    x, y = base
    positions = [(x, y)]
    global_angle = 0.0
    global_angles = []

    for bone in bones:
        global_angle += bone.local_angle_deg
        rad = math.radians(global_angle)

        x += bone.length * math.cos(rad)
        y += bone.length * math.sin(rad)

        positions.append((x, y))
        global_angles.append(global_angle)

    return positions, global_angles


def running_example():
    """Original Module 4 two-bone example."""
    bones = [Bone(3.0, 30.0), Bone(2.0, 60.0)]
    return forward_kinematics(bones)


def three_bone_example():
    """Three-bone demonstration using an added test segment.

    The third bone is an illustrative test input, not a measured arm length.
    """
    bones = [
        Bone(3.0, 30.0),
        Bone(2.0, 60.0),
        Bone(1.0, 0.0),
    ]
    return forward_kinematics(bones)


if __name__ == "__main__":
    print("=== Original 2-bone example ===")
    positions, angles = running_example()

    names = ["shoulder", "elbow", "hand"]
    for i, (name, pos) in enumerate(zip(names, positions)):
        if i == 0:
            print(f"{name:8s} = ({pos[0]:.3f}, {pos[1]:.3f})")
        else:
            print(
                f"{name:8s} = ({pos[0]:.3f}, {pos[1]:.3f})"
                f"   global angle = {angles[i - 1]:.1f} deg"
            )

    print("\n=== Extended 3-bone example ===")
    positions, angles = three_bone_example()

    names = ["shoulder", "elbow", "wrist", "hand"]
    for i, (name, pos) in enumerate(zip(names, positions)):
        if i == 0:
            print(f"{name:8s} = ({pos[0]:.3f}, {pos[1]:.3f})")
        else:
            print(
                f"{name:8s} = ({pos[0]:.3f}, {pos[1]:.3f})"
                f"   global angle = {angles[i - 1]:.1f} deg"
            )
