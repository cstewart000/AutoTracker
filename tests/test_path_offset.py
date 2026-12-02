"""Signed path offsets on straights, arcs, and reverse curves."""

import math

import pytest
from shapely.geometry import LineString

from pysweptpath.path_follow import follow_path_exact
from pysweptpath.path_offset import apply_path_offset


def _arc(radius: float, n: int = 32):
    return [
        (radius * math.sin(i / n * math.pi / 2), radius * (1 - math.cos(i / n * math.pi / 2)))
        for i in range(n + 1)
    ]


def _reverse(radius: float = 15.0, n: int = 24):
    pts = []
    for i in range(n + 1):
        ang = i / n * math.pi / 2
        pts.append((radius * math.sin(ang), radius * (1 - math.cos(ang))))
    end_x, end_y = pts[-1]
    cx, cy = end_x + radius, end_y
    for i in range(1, n + 1):
        ang = math.pi - i / n * math.pi / 2
        pts.append((cx + radius * math.cos(ang), cy + radius * math.sin(ang)))
    return pts


def _dist(src, pts, target):
    line = LineString(src)
    out = LineString(pts)
    for i in range(9):
        got = line.distance(out.interpolate(i / 8, normalized=True))
        assert got == pytest.approx(target, abs=0.03)


def test_straight_offsets_left_and_right():
    left = apply_path_offset([(0, 0), (30, 0)], 1.5, "centreline")
    right = apply_path_offset([(0, 0), (30, 0)], -0.5, "centreline")
    assert left.warning == "" and right.warning == ""
    assert left.points[0] == pytest.approx((0, 1.5))
    assert left.points[-1] == pytest.approx((30, 1.5))
    assert right.points[0][1] == pytest.approx(-0.5)
    assert right.steer_shift_m == pytest.approx(-0.5)


def test_zero_offset_is_the_original_path():
    pts = [(0, 0), (10, 1), (20, 1)]
    off = apply_path_offset(pts, 0, "centreline")
    assert off.points == [(0.0, 0.0), (10.0, 1.0), (20.0, 1.0)]
    assert off.steer_shift_m == 0 and off.warning == ""
    raw = follow_path_exact(pts, 4.0, 0.5, 35.0)
    same = follow_path_exact(off.points, 4.0, 0.5, 35.0)
    assert raw[0] == same[0]


def test_arc_and_reverse_curve_stay_parallel():
    arc = _arc(20.0)
    inward = apply_path_offset(arc, 1.0, "centreline")
    outward = apply_path_offset(arc, -1.0, "centreline")
    assert inward.warning == "" and outward.warning == ""
    for x, y in inward.points[2:-2]:
        assert math.hypot(x, y - 20) == pytest.approx(19, abs=0.05)
    for x, y in outward.points[2:-2]:
        assert math.hypot(x, y - 20) == pytest.approx(21, abs=0.05)
    rev = _reverse()
    off = apply_path_offset(rev, 0.5, "centreline")
    assert off.warning == ""
    _dist(rev, off.points, 0.5)


def test_exact_tracking_follows_the_offset_line():
    off = apply_path_offset([(i, 0.0) for i in range(41)], 1.0, "centreline")
    poses, _steer, _seg = follow_path_exact(off.points, 4.0, 0.5, 35.0)
    for _x, y, _h in poses[1:-1]:
        assert y == pytest.approx(1.0, abs=0.02)
