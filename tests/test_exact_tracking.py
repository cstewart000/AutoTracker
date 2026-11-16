"""AutoTURN-style exact tracking, effective wheelbase, and clearance fixes.

Steady-state checks use closed-form results: on a circle of radius R traced
by the steering axle, a rigid unit of wheelbase L has steer asin(L/R), and a
trailer whose hitch runs on radius Rh has its axle on sqrt(Rh² - L²).
"""

import math
from pathlib import Path

import pytest

from pysweptpath.alignment import fillet_polyline, preferred_turn_radius_m
from pysweptpath.path_follow import _tractrix_heading, follow_path, follow_path_exact
from pysweptpath.vehicle import load_vehicle

ROOT = Path(__file__).resolve().parents[1]
VEH = ROOT / "vehicles"


def _circle_path(R: float, lead: float = 40.0, turns: float = 1.5, ds: float = 0.1):
    pts = [(i * ds, 0.0) for i in range(int(lead / ds))]
    n = int(turns * 2 * math.pi * R / ds)
    for i in range(n + 1):
        a = i * ds / R
        pts.append((lead + R * math.sin(a), R - R * math.cos(a)))
    return pts, (lead, R)


def _l_path(R: float, ds: float = 0.1):
    pts = [(i * ds, 0.0) for i in range(int(30 / ds))]
    n = int(0.5 * math.pi * R / ds)
    for i in range(n + 1):
        a = i * ds / R
        pts.append((30 + R * math.sin(a), R - R * math.cos(a)))
    ex, ey = pts[-1]
    pts += [(ex, ey + i * ds) for i in range(1, int(30 / ds))]
    return pts


def test_tractrix_closed_form_matches_fine_integration():
    h0, L = math.radians(30.0), 6.0
    coarse = _tractrix_heading(h0, 0.0, 0.0, 2.0, 0.0, L)
    h = h0
    n = 20000
    for k in range(n):
        h = _tractrix_heading(h, 2.0 * k / n, 0.0, 2.0 * (k + 1) / n, 0.0, L)
    assert coarse == pytest.approx(h, abs=1e-6)


def test_effective_wheelbase_uses_axle_group_centre():
    semi = load_vehicle(VEH / "ap_g34_prime_mover_semi_19m.xml")
    assert semi.design_wheelbase_m() == pytest.approx(2.25)  # tandem at -1.5/-3.0
    assert semi.effective_axle_long(1) == pytest.approx(-13.55)  # tandem -12.8/-14.3
    truck = load_vehicle(VEH / "ap_g34_single_unit_truck_12_5m.xml")
    assert truck.design_wheelbase_m() == pytest.approx(6.2)


def test_rigid_truck_front_axle_stays_on_circle():
    v = load_vehicle(VEH / "ap_g34_single_unit_truck_12_5m.xml")
    R = 15.0
    pts, (cx, cy) = _circle_path(R)
    pos, steer, _ = follow_path_exact(pts, 6.2, 0.2, 89.0, vehicle=v)
    k = int(len(pos) * 0.9)
    for x, y, _h in pos[k:]:
        assert math.hypot(x - cx, y - cy) == pytest.approx(R, abs=0.002)
    assert steer[k] == pytest.approx(math.degrees(math.asin(6.2 / R)), abs=0.02)


def test_legacy_pursuit_cuts_inside_curve():
    """Documents why exact is the default: pursuit sits ~0.4 m inside R15."""
    v = load_vehicle(VEH / "ap_g34_single_unit_truck_12_5m.xml")
    pts, (cx, cy) = _circle_path(15.0)
    pos, _s, _ = follow_path(pts, 6.2, 0.2, 3.0, 89.0, vehicle=v)
    x, y, _h = pos[int(len(pos) * 0.9)]
    assert math.hypot(x - cx, y - cy) < 15.0 - 0.2


def test_semi_trailer_offtracking_matches_theory():
    v = load_vehicle(VEH / "ap_g34_prime_mover_semi_19m.xml")
    R = 15.0
    pts, (cx, cy) = _circle_path(R)
    pos, _st, segs = follow_path_exact(pts, v.design_wheelbase_m(), 0.2, 89.0, vehicle=v)
    k = int(len(pos) * 0.9)
    x, y, h = segs[k][1]
    L = v._art_list()[0] - v.effective_axle_long(1)
    Rh = math.hypot(x - cx, y - cy)
    ax, ay = x - L * math.cos(h), y - L * math.sin(h)
    assert math.hypot(ax - cx, ay - cy) == pytest.approx(math.sqrt(Rh**2 - L**2), abs=0.005)


def test_over_lock_corner_runs_wide_and_reports():
    v = load_vehicle(VEH / "ap_g34_single_unit_truck_12_5m.xml")
    rep: dict = {}
    pos, steer, _ = follow_path_exact(_l_path(5.0), 6.2, 0.2, 40.0, vehicle=v, report=rep)
    assert max(abs(s) for s in steer) <= 40.0 + 1e-6
    assert rep["off_path_steps"] > 0
    assert rep["max_offtrack_m"] > 0.3
    # Curve starts at ch 30; steer builds over the tractrix transient.
    assert 30.0 < rep["first_lock_s"] < 38.0
    # Recovers onto the exit straight.
    assert pos[-1][0] == pytest.approx(35.0, abs=0.01)


def test_feasible_corner_never_leaves_path():
    v = load_vehicle(VEH / "ap_g34_single_unit_truck_12_5m.xml")
    rep: dict = {}
    follow_path_exact(_l_path(15.0), 6.2, 0.2, 40.0, vehicle=v, report=rep)
    assert rep["off_path_steps"] == 0
    assert rep["first_lock_s"] is None


def test_fillet_radius_is_front_axle_radius():
    r = preferred_turn_radius_m(min_turning_radius_m=None, wheelbase_m=6.2, max_steer_deg=40.0)
    assert r == pytest.approx(6.2 / math.sin(math.radians(40.0)))


def test_small_deflections_are_smoothed_but_not_reported_as_curves():
    verts = [(0.0, 0.0), (50.0, 0.0), (100.0, 3.0)]  # ~3.4° PI
    aln = fillet_polyline(verts, preferred_radius_m=12.0)
    assert aln.curves == []
    turns = []
    p = aln.points
    for i in range(1, len(p) - 1):
        a = math.atan2(p[i][1] - p[i - 1][1], p[i][0] - p[i - 1][0])
        b = math.atan2(p[i + 1][1] - p[i][1], p[i + 1][0] - p[i][0])
        turns.append(abs(b - a))
    assert max(turns) < math.radians(1.0)


def test_clearance_reports_penetration_and_clearance():
    shapely = pytest.importorskip("shapely.geometry")
    from pysweptpath.clearance import compute_clearance

    out = compute_clearance(shapely.box(0, 0, 12, 2), shapely.box(0, 0, 10, 10))
    assert out.has_encroachment
    assert out.max_penetration_m == pytest.approx(2.0)
    inside = compute_clearance(shapely.box(1, 1, 8, 2), shapely.box(0, 0, 10, 10))
    assert not inside.has_encroachment
    assert inside.min_lateral_clearance_m == pytest.approx(1.0)


def test_wheel_tracks_offset_by_half_track_plus_tyre():
    from pysweptpath.envelope import wheel_tracks

    v = load_vehicle(VEH / "ap_g34_single_unit_truck_12_5m.xml")
    pos = [(float(x), 0.0, 0.0) for x in range(0, 20)]
    tracks = dict(wheel_tracks(pos, v))
    a0 = v.axles[0]
    half = a0.track_width / 2 + a0.tyre_width / 2
    assert tracks["A0L"][0][1] == pytest.approx(half)
    assert tracks["A0R"][0][1] == pytest.approx(-half)
    assert len(tracks) == 2 * len(v.axles)
