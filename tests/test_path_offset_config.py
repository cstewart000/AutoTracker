"""Config, CLI, and analysis wiring for the path offset."""

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def _cfg(offset: float, reference: str = "centreline", vertical: bool = False):
    from pysweptpath.config import (
        DxfConfig,
        OutputConfig,
        PIDConfig,
        ProjectConfig,
        SimulationConfig,
        StopLockConfig,
        TurningConfig,
    )

    return ProjectConfig(
        design_vehicle=str(ROOT / "vehicles" / "semi_wb50.xml"),
        check_vehicle=None,
        dxf=DxfConfig("missing.dxf", "Steering_Centreline", "Carriageway_Boundary"),
        simulation=SimulationConfig(
            0.5, 0.5, 0.0, vertical, path_offset_m=offset, path_reference=reference
        ),
        turning=TurningConfig(
            5.0, 40.0, 15.0, PIDConfig(False, 0.5, 0.0, 0.1), StopLockConfig(True, None)
        ),
        output=OutputConfig(False, "Swept_", False, False, 8, ["text"]),
    )


def test_config_defaults_and_explicit_tags(tmp_path):
    from pysweptpath.config import load_config

    bare = tmp_path / "bare.xml"
    bare.write_text(
        "<pySweptPathConfig><vehicles><design_vehicle>v.xml</design_vehicle></vehicles>"
        "<dxf><input_file>a.dxf</input_file></dxf><simulation>"
        "<step_size_m>0.2</step_size_m></simulation><turning/><output/></pySweptPathConfig>",
        encoding="utf-8",
    )
    cfg = load_config(bare)
    assert cfg.simulation.path_offset_m == 0.0
    assert cfg.simulation.path_reference == "centreline"
    explicit = tmp_path / "off.xml"
    explicit.write_text(
        bare.read_text(encoding="utf-8").replace(
            "</simulation>",
            "<path_offset_m>-0.5</path_offset_m><path_reference>edge</path_reference></simulation>",
        ),
        encoding="utf-8",
    )
    loaded = load_config(explicit)
    assert loaded.simulation.path_offset_m == pytest.approx(-0.5)
    assert loaded.simulation.path_reference == "edge"
    repo = load_config(ROOT / "config.xml")
    assert repo.simulation.path_offset_m == 0.0
    assert repo.simulation.path_reference == "centreline"


def test_cli_override_does_not_change_the_file_defaults():
    from pysweptpath.cli import apply_cli_overrides
    from pysweptpath.config import load_config

    cfg = load_config(ROOT / "config.xml")
    updated = apply_cli_overrides(cfg, 0.5, "edge")
    assert updated.simulation.path_offset_m == pytest.approx(0.5)
    assert updated.simulation.path_reference == "edge"
    assert cfg.simulation.path_offset_m == 0.0


def test_analysis_offset_moves_the_steer_path(tmp_path):
    from pysweptpath.analysis import run_analysis

    plain = run_analysis(cfg=_cfg(0.0), output_dir=tmp_path / "a", write_files=False)
    shifted = run_analysis(cfg=_cfg(1.0), output_dir=tmp_path / "b", write_files=False)
    assert plain.report["path_offset_m"] == 0.0
    assert plain.report["path_reference"] == "centreline"
    assert "path_offset_warning" not in plain.report
    assert shifted.report["steer_offset_m"] == pytest.approx(1.0)
    assert shifted.positions[0][1] == pytest.approx(plain.positions[0][1] + 1.0, abs=0.05)
    assert shifted.positions[0][0] == pytest.approx(plain.positions[0][0], abs=0.05)


def test_vertical_profile_ignores_a_lateral_offset(tmp_path):
    from pysweptpath.analysis import run_analysis

    result = run_analysis(cfg=_cfg(0.5, "edge", vertical=True), output_dir=tmp_path, write_files=False)
    assert "ignored" in result.report["path_offset_warning"].lower()
    assert result.mode == "vertical"
