"""Collapsed bends, crossings, and kerb/edge clearance."""

from pathlib import Path

import pytest

from pysweptpath.path_offset import apply_path_offset
from pysweptpath.vehicle import load_vehicle

TRUCK = Path(__file__).resolve().parents[1] / "vehicles" / "ap_g34_single_unit_truck_12_5m.xml"


def test_tight_bend_collapses_with_a_warning(caplog):
    caplog.set_level("WARNING")
    folded = [(0, 0), (15, 0), (15, 0.4), (0, 0.4)]
    off = apply_path_offset(folded, 2.0, "centreline")
    assert "collapsed" in off.warning.lower()
    assert off.steer_shift_m == 0
    assert off.points[0] == pytest.approx((0, 0))
    assert any("collapsed" in rec.message.lower() for rec in caplog.records)


def test_crossing_path_still_returns_a_line():
    bow = [(0, 0), (10, 10), (0, 10), (10, 0)]
    off = apply_path_offset(bow, 1.0, "centreline")
    assert len(off.points) >= 2
    assert off.warning
    assert "loop" in off.warning.lower() or "pieces" in off.warning.lower()


def test_edge_reference_adds_half_width():
    truck = load_vehicle(TRUCK)
    off = apply_path_offset([(0, 0), (30, 0)], 0.5, "kerb", truck)
    assert off.reference == "edge"
    assert off.steer_shift_m == pytest.approx(1.75)
    assert off.points[0][1] == pytest.approx(1.75, abs=1e-6)
    assert "0.50 m clearance" in off.note
    right = apply_path_offset([(0, 0), (30, 0)], -0.5, "edge", truck)
    assert right.steer_shift_m == pytest.approx(-1.75)
    assert "right" in right.note
