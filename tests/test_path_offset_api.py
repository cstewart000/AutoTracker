"""Analyze API forwards the signed offset onto the simulation config."""

import pytest

pytest.importorskip("httpx")
from fastapi.testclient import TestClient

import webapp.main as main
from pysweptpath.analysis import AnalysisResult


def test_simulate_forwards_path_offset(tmp_path, monkeypatch):
    seen = {}

    def fake_run(**kwargs):
        seen["cfg"] = kwargs["cfg"]
        return AnalysisResult(
            ok=True,
            mode="plan",
            vehicle_name="t",
            report=kwargs["cfg"].simulation.__dict__.copy(),
            run_dir=tmp_path,
            message="ok",
        )

    monkeypatch.setattr(main, "JOBS_DIR", tmp_path)
    monkeypatch.setattr(main, "run_analysis", fake_run)
    res = TestClient(main.app).post(
        "/api/simulate",
        data={
            "vehicle": "semi_wb50",
            "path_offset_m": "0.5",
            "path_reference": "edge",
            "animation": "false",
        },
    )
    assert res.status_code == 200, res.text
    sim = seen["cfg"].simulation
    assert sim.path_offset_m == pytest.approx(0.5)
    assert sim.path_reference == "edge"
    assert res.json()["report"]["path_reference"] == "edge"
