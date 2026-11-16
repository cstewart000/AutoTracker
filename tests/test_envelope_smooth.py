"""Swept envelope must stay a clean outline when the simulator steps coarsely."""

import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
VEHICLE = ROOT / "vehicles" / "ap_g34_single_unit_truck_12_5m.xml"


def _sharp_facets(ring, min_edge=0.35, min_turn_deg=40.0):
    """Corners where two long edges meet at a hard angle (stamp stairs)."""
    n = len(ring)
    if n < 3:
        return 0
    count = 0
    for i in range(n):
        x0, y0 = ring[(i - 1) % n]
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % n]
        ax, ay = x1 - x0, y1 - y0
        bx, by = x2 - x1, y2 - y1
        la, lb = math.hypot(ax, ay), math.hypot(bx, by)
        if la < min_edge or lb < min_edge:
            continue
        dot = max(-1.0, min(1.0, (ax * bx + ay * by) / (la * lb)))
        if math.degrees(math.acos(dot)) >= min_turn_deg:
            count += 1
    return count


def _arc_poses(radius, sweep_deg, step_m):
    """Steering-axle poses every step_m along a left-hand circular arc."""
    sweep = math.radians(sweep_deg)
    length = radius * sweep
    n = max(2, int(math.ceil(length / step_m)))
    poses = []
    for i in range(n + 1):
        ang = sweep * (i / n)
        # Tangent heading is ang + pi/2 for a centre at the origin, arc from +x.
        heading = ang + math.pi / 2.0
        poses.append((radius * math.cos(ang), radius * math.sin(ang), heading))
    return poses


def test_coarse_arc_envelope_is_not_a_staircase():
    from pysweptpath.envelope import swept_envelope_polygon
    from pysweptpath.vehicle import load_vehicle

    vehicle = load_vehicle(VEHICLE)
    # 2 m stamps on a 15 m radius used to leave a stair of body edges.
    env = swept_envelope_polygon(_arc_poses(15.0, 90.0, 2.0), vehicle)
    assert env is not None and not env.is_empty
    ring = list(env.exterior.coords)
    # Square nose and tail of the body account for a few real corners.
    assert _sharp_facets(ring) <= 8
    assert len(ring) < 400


def test_straight_run_collapses_to_the_body_outline():
    from pysweptpath.envelope import swept_envelope_polygon
    from pysweptpath.vehicle import load_vehicle

    vehicle = load_vehicle(VEHICLE)
    poses = [(float(i) * 2.0, 0.0, 0.0) for i in range(40)]
    env = swept_envelope_polygon(poses, vehicle)
    assert env is not None
    # Aligned rectangles union to one box; simplify should keep it that way.
    assert len(list(env.exterior.coords)) <= 12


def test_densify_respects_step_and_turn():
    from pysweptpath.envelope import densify_poses, _ENVELOPE_MAX_STEP_M, _ENVELOPE_MAX_TURN_RAD

    assert _ENVELOPE_MAX_STEP_M == 0.10
    assert abs(_ENVELOPE_MAX_TURN_RAD - math.radians(1.0)) < 1e-12
    poses = [(0.0, 0.0, 0.0), (8.0, 0.0, math.radians(40.0))]
    dense, segs = densify_poses(poses)
    assert segs is None
    assert len(dense) > 4
    for a, b in zip(dense, dense[1:]):
        assert math.hypot(b[0] - a[0], b[1] - a[1]) <= _ENVELOPE_MAX_STEP_M + 1e-6
        dh = (b[2] - a[2] + math.pi) % (2.0 * math.pi) - math.pi
        assert abs(dh) <= _ENVELOPE_MAX_TURN_RAD + 1e-6


def _sampled_arc(cx, cy, r, sa, sweep, n):
    return [
        (cx + r * math.cos(sa + sweep * i / n), cy + r * math.sin(sa + sweep * i / n))
        for i in range(n + 1)
    ]


def _dist_point_to_ring(px, py, ring):
    best = 1e9
    n = len(ring)
    for i in range(n):
        x0, y0 = ring[i]
        x1, y1 = ring[(i + 1) % n]
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        if L2 < 1e-18:
            d = math.hypot(px - x0, py - y0)
        else:
            t = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / L2))
            d = math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))
        if d < best:
            best = d
    return best


def test_arc_fit_quarter_circle_is_one_bulge():
    from pysweptpath.envelope import (
        _ARC_FIT_TOL_M,
        arc_fit_closed_ring,
        flatten_xyb_ring,
    )

    r = 15.0
    arc = _sampled_arc(0.0, 0.0, r, 0.0, math.pi / 2, 36)
    ring = [(0.0, 0.0), *arc]
    xyb = arc_fit_closed_ring(ring, tolerance_m=0.03)
    assert len(xyb) == 3
    bulges = [(i, v) for i, v in enumerate(xyb) if abs(v[2]) > 1e-4]
    assert len(bulges) == 1
    i, (x, y, b) = bulges[0]
    nxt = xyb[(i + 1) % len(xyb)]
    chord = math.hypot(nxt[0] - x, nxt[1] - y)
    radius = chord * (1.0 + b * b) / (4.0 * abs(b))
    assert radius == pytest.approx(r, abs=0.05)
    assert abs(math.degrees(4.0 * math.atan(b))) == pytest.approx(90.0, abs=1.0)
    flat = flatten_xyb_ring(xyb, max_seg_m=0.05)
    for px, py in ring:
        assert _dist_point_to_ring(px, py, flat) <= _ARC_FIT_TOL_M + 0.01


def test_arc_fit_tangent_cap_stays_near_source():
    from pysweptpath.envelope import (
        _ARC_FIT_TOL_M,
        arc_fit_closed_ring,
        flatten_xyb_ring,
    )

    r = 15.0
    cx, cy = 10.0, 0.0
    lower = _sampled_arc(cx, cy, r, -math.pi / 2, math.pi / 2, 36)
    upper = _sampled_arc(cx, cy, r, 0.0, math.pi / 2, 36)
    ring = [
        (0.0, 15.0),
        (0.0, -15.0),
        (10.0, -15.0),
        *lower[1:-1],
        (25.0, 0.0),
        *upper[1:-1],
        (10.0, 15.0),
    ]
    xyb = arc_fit_closed_ring(ring, tolerance_m=0.03)
    assert len(xyb) < 16
    radii = []
    for i, (x, y, b) in enumerate(xyb):
        if abs(b) < 1e-4:
            continue
        nxt = xyb[(i + 1) % len(xyb)]
        chord = math.hypot(nxt[0] - x, nxt[1] - y)
        radii.append(chord * (1.0 + b * b) / (4.0 * abs(b)))
    assert radii
    assert any(abs(rr - r) < 0.5 for rr in radii)
    flat = flatten_xyb_ring(xyb, max_seg_m=0.05)
    for px, py in ring:
        assert _dist_point_to_ring(px, py, flat) <= _ARC_FIT_TOL_M + 0.01


def test_arc_fit_square_stays_straight():
    from pysweptpath.envelope import arc_fit_closed_ring

    sq = [(0.0, 0.0), (10.0, 0.0), (10.0, 8.0), (0.0, 8.0)]
    xyb = arc_fit_closed_ring(sq)
    assert len(xyb) == 4
    assert all(abs(b) < 1e-6 for _x, _y, b in xyb)
