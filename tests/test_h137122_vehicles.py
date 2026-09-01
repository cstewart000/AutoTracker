"""Powerlink A1-H-137122 transformer-transport vehicles load into the library."""

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
VEH = ROOT / "vehicles"

EXPECTED = {
    "h137122_type1_10x8_beamset.xml": (23, 3, 64.2),
    "h137122_type2_16x8_platform.xml": (19, 2, 43.3),
    "h137122_type3_10x8_platform.xml": (13, 2, 27.0),
    "h137122_type4_10x8_lowloader.xml": (15, 3, 31.2),
    "h137122_type5_3x8_lowloader.xml": (8, 3, 19.6),
    "h137122_type6_control_building.xml": (7, 2, 21.1),
    "h137122_type7_13x8_beamset.xml": (29, 3, 74.7),
}


@pytest.mark.parametrize("filename", list(EXPECTED))
def test_h137122_vehicle_loads(filename):
    from pysweptpath.vehicle import load_vehicle

    path = VEH / filename
    assert path.is_file()
    v = load_vehicle(path)
    n_axles, n_seg, overall_m = EXPECTED[filename]
    assert len(v.axles) == n_axles
    assert v.num_segments() == n_seg
    assert v.axles[0].is_steering
    assert v.axles[0].longitudinal_pos == pytest.approx(0.0)
    front = v.get_body_for_segment(0)
    rear = v.get_body_for_segment(n_seg - 1)
    fl = front.front_longitudinal_pos if front.front_longitudinal_pos is not None else front.front_overhang
    rl = rear.rear_longitudinal_pos if rear.rear_longitudinal_pos is not None else -rear.rear_overhang
    assert (fl - rl) == pytest.approx(overall_m, abs=0.15)
    assert "Powerlink" in v.name
    assert v.vertical is not None
