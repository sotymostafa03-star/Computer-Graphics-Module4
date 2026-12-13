
"""Catmull-Rom spline sampler -- from scratch, no library.

Standard uniform Catmull-Rom interpolation for 2D/3D point tuples.
Includes the Module 4 camera path and a separate illustrative path.
"""
from __future__ import annotations

import json
import os


def _add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _scale(a, s):
    return tuple(x * s for x in a)


def catmull_rom_point(p0, p1, p2, p3, t: float):
    """Evaluate one Catmull-Rom segment at parameter t."""
    t2 = t * t
    t3 = t2 * t

    term1 = _scale(p1, 2.0)
    term2 = _scale(_sub(p2, p0), t)
    term3 = _scale(
        _add(
            _add(_scale(p0, 2.0), _scale(p1, -5.0)),
            _add(_scale(p2, 4.0), _scale(p3, -1.0)),
        ),
        t2,
    )
    term4 = _scale(
        _add(
            _add(_scale(p0, -1.0), _scale(p1, 3.0)),
            _add(_scale(p2, -3.0), _scale(p3, 1.0)),
        ),
        t3,
    )

    total = _add(_add(term1, term2), _add(term3, term4))
    return _scale(total, 0.5)


def sample_path(control_points: list[tuple], samples_per_segment: int = 20):
    """Sample a full Catmull-Rom path through >=4 control points.

    The first and last control points are duplicated to clamp the endpoints.
    """
    if len(control_points) < 4:
        raise ValueError("Catmull-Rom path requires at least 4 control points")
    if samples_per_segment < 1:
        raise ValueError("samples_per_segment must be at least 1")

    pts = [control_points[0]] + list(control_points) + [control_points[-1]]
    out = []
    n_segments = len(pts) - 3

    for seg in range(n_segments):
        p0, p1, p2, p3 = (
            pts[seg],
            pts[seg + 1],
            pts[seg + 2],
            pts[seg + 3],
        )

        steps = (
            samples_per_segment
            if seg < n_segments - 1
            else samples_per_segment + 1
        )

        for i in range(steps):
            t = i / samples_per_segment
            out.append(catmull_rom_point(p0, p1, p2, p3, t))

    return out


def load_camera_path(path=None):
    if path is None:
        path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "data",
            "camera_path.json",
        )

    with open(path, encoding="utf-8") as f:
        data = json.load(f)

    return [tuple(p) for p in data["control_points"]]


def running_example():
    """Original Module 4 example: evaluate P1->P2 at t=0.5."""
    p0 = (0.0, 0.0)
    p1 = (2.0, 0.0)
    p2 = (4.0, 2.0)
    p3 = (6.0, 2.0)

    return catmull_rom_point(p0, p1, p2, p3, 0.5)


def own_path_example():
    """Five illustrative 3D control points, separate from camera_path.json."""
    control_points = [
        (0.0, 0.0, 0.0),
        (2.0, 1.0, 0.0),
        (4.0, 1.0, 2.0),
        (6.0, 3.0, 2.0),
        (8.0, 2.0, 0.0),
    ]

    samples = sample_path(control_points, samples_per_segment=4)
    return control_points, samples


if __name__ == "__main__":
    q = running_example()
    print(f"q(0.5) on segment P1->P2 = ({q[0]:.3f}, {q[1]:.3f})")

    cps = load_camera_path()
    path = sample_path(cps, samples_per_segment=10)

    print(
        f"camera_path.json: {len(cps)} control points"
        f" -> {len(path)} sampled points"
    )
    print(
        f"path start = ({path[0][0]:.3f}, "
        f"{path[0][1]:.3f}, {path[0][2]:.3f})"
    )
    print(
        f"path end   = ({path[-1][0]:.3f}, "
        f"{path[-1][1]:.3f}, {path[-1][2]:.3f})"
    )

    print("\n=== Own illustrative 3D path ===")
    own_cps, own_samples = own_path_example()

    print(f"Control points: {len(own_cps)}")
    for i, point in enumerate(own_cps):
        print(
            f"P{i} = ({point[0]:.3f}, "
            f"{point[1]:.3f}, {point[2]:.3f})"
        )

    print(f"Sampled points: {len(own_samples)}")
    for i, point in enumerate(own_samples):
        print(
            f"S{i:02d} = ({point[0]:.3f}, "
            f"{point[1]:.3f}, {point[2]:.3f})"
        )
