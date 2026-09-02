"""Library save after editor edits — XML/JSON round-trip and API."""

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent


def _sample_editor_vehicle() -> dict:
    return {
        "name": "Edited test rig",
        "version": "1.0",
        "body": {"width": 2.5, "front_overhang": 1.2, "rear_overhang": 2.0},
        "axles": [
            {
                "index": 0,
                "longitudinal_pos": 0.0,
                "is_steering": True,
                "track_width": 2.05,
                "tyre_width": 0.35,
                "max_steer_angle_deg": 42,
                "steering_group": 0,
            },
            {
                "index": 1,
                "longitudinal_pos": -4.2,
                "is_steering": False,
                "track_width": 2.05,
                "tyre_width": 0.35,
                "steering_group": 0,
            },
        ],
        "articulation_positions_m": [-4.5, -8.0],
        "joints": [
            {"longitudinal_pos": -4.5, "type": "hinge"},
            {"longitudinal_pos": -8.0, "type": "rigid"},
        ],
        "body_segments": [
            {
                "width": 2.5,
                "front_longitudinal": 1.2,
                "rear_longitudinal": -4.5,
            },
            {
                "width": 0.45,
                "front_longitudinal": -4.5,
                "rear_longitudinal": -8.0,
                "role": "linkage",
                "hitch_end": "front",
                "profile_polygon": [[-4.5, 0.55], [-4.5, 0.9], [-8.0, 0.9], [-8.0, 0.55]],
            },
            {
                "width": 2.5,
                "front_longitudinal": -8.0,
                "rear_longitudinal": -12.0,
                "role": "rigid_body",
                "self_propelled": True,
            },
        ],
        "steering_groups": [
            {"id": 0, "role": "primary"},
            {"id": 1, "role": "subordinate", "ref": 0, "inverse": True},
        ],
        "vertical": {
            "wheel_radius_m": 0.55,
            "ground_clearance_m": 0.25,
            "body_depth_m": 0.35,
            "trailer_tangent_window_m": 4.0,
            "body_height_m": 2.8,
        },
    }


def test_json_roundtrip_keeps_editor_fields():
    from pysweptpath.vehicle_json import vehicle_from_dict, vehicle_to_dict

    v = vehicle_from_dict(_sample_editor_vehicle())
    assert v.body_segments is not None
    assert v.body_segments[1].role == "linkage"
    assert v.body_segments[1].hitch_end == "front"
    assert v.body_segments[1].profile_polygon
    assert v.body_segments[2].self_propelled is True
    assert not v.body_segments[1].self_propelled
    assert v.joint_type(1) == "rigid"
    assert v.steering_groups and v.steering_groups[1].inverse
    back = vehicle_to_dict(v)
    assert back["body_segments"][1]["role"] == "linkage"
    assert back["body_segments"][1]["hitch_end"] == "front"
    assert back["body_segments"][2]["self_propelled"] is True
    assert "self_propelled" not in back["body_segments"][1]
    assert len(back["body_segments"][1]["profile_polygon"]) == 4
    assert back["joints"][1]["type"] == "rigid"
    assert back["steering_groups"][1]["inverse"] is True
    assert back["vertical"]["wheel_radius_m"] == pytest.approx(0.55)


def test_xml_roundtrip_keeps_editor_fields(tmp_path):
    from pysweptpath.vehicle import load_vehicle, write_vehicle
    from pysweptpath.vehicle_json import vehicle_from_dict

    v = vehicle_from_dict(_sample_editor_vehicle())
    path = tmp_path / "edited_test_rig.xml"
    write_vehicle(v, path)
    loaded = load_vehicle(path)
    assert loaded.name == "Edited test rig"
    assert loaded.body_segments[1].role == "linkage"
    assert loaded.body_segments[1].hitch_end == "front"
    assert loaded.body_segments[2].self_propelled is True
    assert loaded.body_segments[1].profile_polygon[0][0] == pytest.approx(-4.5)
    assert loaded.joint_type(0) == "hinge"
    assert loaded.joint_type(1) == "rigid"
    assert loaded.vertical is not None
    assert loaded.vertical.wheel_radius_m == pytest.approx(0.55)
    assert loaded.steering_groups[1].ref == 0


def test_write_preserves_existing_metadata(tmp_path):
    from pysweptpath.vehicle import load_vehicle, write_vehicle

    src = ROOT / "vehicles" / "h137122_type1_10x8_beamset.xml"
    dest = tmp_path / "beamset.xml"
    dest.write_bytes(src.read_bytes())
    v = load_vehicle(dest)
    v.body_segments[1].profile_polygon = [(0.0, 0.55), (0.0, 3.0), (-10.0, 3.0), (-10.0, 0.55)]
    write_vehicle(v, dest)
    text = dest.read_text(encoding="utf-8")
    assert "Powerlink Queensland" in text
    assert "A1-H-137122-103" in text
    loaded = load_vehicle(dest)
    assert loaded.body_segments[1].profile_polygon
    assert loaded.joint_type(2) == "link"
    assert loaded.joint_type(3) == "turntable"


def test_save_api_overwrite_and_conflict(tmp_path, monkeypatch):
    pytest.importorskip("httpx")
    from fastapi.testclient import TestClient

    import webapp.main as main

    monkeypatch.setattr(main, "VEHICLES_DIR", tmp_path)
    client = TestClient(main.app)
    payload = {"vehicle": _sample_editor_vehicle(), "id": "edited_test_rig", "overwrite": False}

    res = client.post("/api/vehicles/save", json=payload)
    assert res.status_code == 200, res.text
    data = res.json()
    assert data["saved"] is True
    assert data["created"] is True
    assert data["id"] == "edited_test_rig"
    assert (tmp_path / "edited_test_rig.xml").is_file()
    assert data["body_segments"][1]["role"] == "linkage"

    clash = client.post("/api/vehicles/save", json=payload)
    assert clash.status_code == 409

    payload["vehicle"]["name"] = "Edited test rig v2"
    payload["overwrite"] = True
    again = client.post("/api/vehicles/save", json=payload)
    assert again.status_code == 200, again.text
    assert again.json()["created"] is False
    assert again.json()["name"] == "Edited test rig v2"

    got = client.get("/api/vehicles/edited_test_rig")
    assert got.status_code == 200
    body = got.json()
    assert body["name"] == "Edited test rig v2"
    assert body["body_segments"][1]["hitch_end"] == "front"
    assert body["joints"][1]["type"] == "rigid"

    listed = client.get("/api/vehicles").json()["vehicles"]
    assert any(v["id"] == "edited_test_rig" for v in listed)


def test_put_creates_library_vehicle(tmp_path, monkeypatch):
    pytest.importorskip("httpx")
    from fastapi.testclient import TestClient

    import webapp.main as main

    monkeypatch.setattr(main, "VEHICLES_DIR", tmp_path)
    client = TestClient(main.app)
    res = client.put(
        "/api/vehicles/custom_rigid",
        json={"vehicle": _sample_editor_vehicle()},
    )
    assert res.status_code == 200, res.text
    assert res.json()["id"] == "custom_rigid"
    assert (tmp_path / "custom_rigid.xml").is_file()
