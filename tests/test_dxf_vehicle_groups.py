"""DXF vehicle snapshots: full outline + GROUPs at start/end/curve midpoints."""

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent


def test_extend_polyline_xyb_straight_and_arc():
    import math

    from pysweptpath.dxf_io import extend_polyline_xyb

    straight = [(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)]
    ext = extend_polyline_xyb(straight, 5.0)
    assert len(ext) == 4
    assert ext[0][0] == pytest.approx(-5.0, abs=1e-6)
    assert ext[-1][0] == pytest.approx(15.0, abs=1e-6)
    bulge = math.tan(math.pi / 8)
    arc = [(0.0, 0.0, bulge), (10.0, 0.0, 0.0)]
    ext_a = extend_polyline_xyb(arc, 4.0)
    assert len(ext_a) == 4
    d0 = math.hypot(ext_a[0][0] - 0.0, ext_a[0][1] - 0.0)
    assert d0 == pytest.approx(4.0, abs=0.05)


def test_extend_path_tangent():
    from pysweptpath.alignment import extend_path_tangent

    pts = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
    out = extend_path_tangent(pts, 3.0)
    assert out[0] == pytest.approx((-3.0, 0.0))
    assert out[-1] == pytest.approx((10.0, 13.0))


def test_bulge_flatten_and_midpoint():
    import math

    from pysweptpath.dxf_io import bulge_midpoint, flatten_bulge_segment

    p1, p2 = (0.0, 0.0), (10.0, 0.0)
    bulge = math.tan(math.pi / 8)  # 90° CCW
    mid = bulge_midpoint(p1, p2, bulge)
    assert mid[0] == pytest.approx(5.0, abs=1e-6)
    # Positive bulge is CCW → below a left-to-right chord
    assert mid[1] == pytest.approx(-2.0710678, abs=1e-4)
    pts = flatten_bulge_segment(p1, p2, bulge, max_seg_m=0.5)
    assert pts[-1][0] == pytest.approx(10.0, abs=1e-6)
    assert pts[-1][1] == pytest.approx(0.0, abs=1e-6)
    assert len(pts) >= 8
    # Mid sample near the geometric midpoint
    nearest = min(pts, key=lambda p: (p[0] - mid[0]) ** 2 + (p[1] - mid[1]) ** 2)
    assert math.hypot(nearest[0] - mid[0], nearest[1] - mid[1]) < 0.5


def test_fillet_sharp_pi_is_smooth_quarter():
    from pysweptpath.alignment import fillet_polyline

    # 90° left corner
    verts = [(0.0, 0.0), (20.0, 0.0), (20.0, 20.0)]
    aln = fillet_polyline(verts, preferred_radius_m=8.0, max_seg_m=0.25)
    assert len(aln.curves) == 1
    c = aln.curves[0]
    assert c.radius == pytest.approx(8.0, abs=0.05)
    assert abs(c.included_angle_deg) == pytest.approx(90.0, abs=1.0)
    # Path does not go through the sharp PI
    d_pi = min((p[0] - 20.0) ** 2 + (p[1] - 0.0) ** 2 for p in aln.points)
    assert d_pi > 1.0
    # Midpoint is on the fillet (inside the corner)
    assert c.midpoint[0] < 20.0
    assert c.midpoint[1] > 0.0


def test_grade_fillet_alignment_has_curve():
    ezdxf = pytest.importorskip("ezdxf")
    from pysweptpath.dxf_io import load_dxf, read_steering_alignment

    path = ROOT / "input models" / "grade_fillet_3pct_5pct_R10.dxf"
    if not path.is_file():
        pytest.skip("grade fillet DXF missing")
    doc = load_dxf(path)
    assert doc is not None
    aln = read_steering_alignment(
        doc,
        "Steering_Centreline",
        max_seg_m=0.25,
        fillet_corners=True,
        fillet_radius_m=10.0,
    )
    assert len(aln.points) > 10
    # Two ~90° corners (the stored bulge is a ~175° hairpin — ignored in plan)
    assert len(aln.curves) == 2
    for curve in aln.curves:
        assert 6.0 < curve.radius < 12.0
        assert 70.0 < abs(curve.included_angle_deg) < 110.0
        mx, my = curve.midpoint
        dmin = min((p[0] - mx) ** 2 + (p[1] - my) ** 2 for p in aln.points)
        assert dmin < 0.3**2


def test_paved_100x100_c_path_has_four_r15_corners():
    import math

    path = ROOT / "input models" / "paved_100x100_c.dxf"
    assert path.is_file()
    text = path.read_text(encoding="utf-8", errors="replace")
    assert "Steering_Centreline" in text
    assert "Carriageway_Boundary" in text
    lines = text.splitlines()
    verts: list[tuple[float, float, float]] = []
    in_poly = False
    pending: tuple[float, float] | None = None
    bulge = 0.0
    for i in range(0, len(lines) - 1, 2):
        code, val = lines[i].strip(), lines[i + 1].strip()
        if code == "0":
            if pending is not None and in_poly:
                verts.append((pending[0], pending[1], bulge))
                pending, bulge = None, 0.0
            in_poly = val == "LWPOLYLINE"
            continue
        if not in_poly:
            continue
        if code == "10":
            if pending is not None:
                verts.append((pending[0], pending[1], bulge))
            pending = (float(val), 0.0)
            bulge = 0.0
        elif code == "20" and pending is not None:
            pending = (pending[0], float(val))
        elif code == "42":
            bulge = float(val)
    if pending is not None:
        verts.append((pending[0], pending[1], bulge))
    assert len(verts) == 10
    core = verts[1:-1]
    xs = [v[0] for v in core]
    ys = [v[1] for v in core]
    assert min(xs) == pytest.approx(15.0, abs=0.05)
    assert max(xs) == pytest.approx(85.0, abs=0.05)
    assert min(ys) == pytest.approx(15.0, abs=0.05)
    assert max(ys) == pytest.approx(85.0, abs=0.05)
    arcs = [(core[k], core[k + 1]) for k in range(len(core) - 1) if abs(core[k][2]) > 1e-6]
    assert len(arcs) == 4
    for (x1, y1, b), (x2, y2, _b2) in arcs:
        chord = math.hypot(x2 - x1, y2 - y1)
        radius = chord * (1.0 + b * b) / (4.0 * abs(b))
        assert radius == pytest.approx(15.0, abs=0.05)
        sweep = 4.0 * math.atan(b)
        assert abs(math.degrees(sweep)) == pytest.approx(90.0, abs=1.0)
    assert core[0][0] == pytest.approx(85.0, abs=0.05)
    assert core[-1][0] == pytest.approx(85.0, abs=0.05)
    assert abs(core[0][1] - core[-1][1]) > 20.0
    # 64 m tangent runoff each end along the east leg
    assert verts[0][0] == pytest.approx(85.0, abs=0.05)
    assert verts[-1][0] == pytest.approx(85.0, abs=0.05)
    assert verts[0][1] < core[0][1]
    assert verts[-1][1] > core[-1][1]


def test_write_vehicle_groups_and_full_outline(tmp_path):
    ezdxf = pytest.importorskip("ezdxf")
    from pysweptpath.config import (
        DxfConfig,
        OutputConfig,
        PIDConfig,
        ProjectConfig,
        SimulationConfig,
        StopLockConfig,
        TurningConfig,
    )
    from pysweptpath.analysis import run_analysis

    dxf = ROOT / "input models" / "grade_fillet_3pct_5pct_R10.dxf"
    vehicle = ROOT / "vehicles" / "tiny_home_12m_trailer.xml"
    if not dxf.is_file():
        pytest.skip("input DXF missing")

    cfg = ProjectConfig(
        design_vehicle=str(vehicle),
        check_vehicle=None,
        dxf=DxfConfig(
            input_file=str(dxf),
            steering_layer="Steering_Centreline",
            carriageway_layer="Carriageway_Boundary",
        ),
        simulation=SimulationConfig(
            step_size_m=0.5,
            densify_arcs_to=0.25,
            path_recovery_gain=0.8,
            vertical_plane=False,
        ),
        turning=TurningConfig(
            design_speed_kmh=5.0,
            max_steer_angle_deg=42.0,
            rate_of_turn_deg_per_s=15.0,
            pid=PIDConfig(enabled=False, kp=0.5, ki=0.0, kd=0.1),
            stop_lock=StopLockConfig(enabled=True, min_turning_radius_m=None),
        ),
        output=OutputConfig(
            dxf=True,
            dxf_prefix="Swept_",
            plot=True,
            animation=False,
            animation_fps=8,
            report=["json"],
        ),
    )
    result = run_analysis(cfg=cfg, output_dir=tmp_path, write_files=True, animation=False)
    assert result.ok
    assert result.dxf_path and result.dxf_path.exists()
    assert result.plot_path and result.plot_path.exists()

    doc = ezdxf.readfile(str(result.dxf_path))
    group_items = list(doc.groups)  # (name, DXFGroup)
    group_names = [item[0] if isinstance(item, tuple) else str(item) for item in group_items]
    assert len(group_names) >= 3, f"expected start/curve/end groups, got {group_names}"
    labels = " ".join(group_names)
    assert "START" in labels
    assert "END" in labels
    assert "CURVE" in labels

    inserts = list(doc.modelspace().query("INSERT"))
    assert len(inserts) >= 3
    # Each snapshot is a unique block containing the full vehicle (bodies + wheels)
    veh_blocks = [b for b in doc.blocks if "VEH" in b.name.upper()]
    assert len(veh_blocks) >= 3
    for blk in veh_blocks:
        kinds = [e.dxftype() for e in blk]
        assert kinds.count("LWPOLYLINE") >= 4, f"{blk.name} missing body/wheel polylines: {kinds}"
        # Articulated tiny-home: wheels (circles/rects) + axle markers
        assert "CIRCLE" in kinds or kinds.count("LWPOLYLINE") >= 8

    # Groups are selectable and wrap the INSERT
    for name in group_names:
        grp = doc.groups.get(name)
        ents = list(grp)
        assert len(ents) >= 1
        assert any(e.dxftype() == "INSERT" for e in ents)


def test_write_swept_outer_uses_bulge_arcs(tmp_path):
    import math

    ezdxf = pytest.importorskip("ezdxf")
    from pysweptpath.dxf_io import write_swept_layers

    r = 20.0
    ring = [
        (r * math.cos(math.tau * i / 72), r * math.sin(math.tau * i / 72))
        for i in range(72)
    ]
    doc = ezdxf.new()
    write_swept_layers(doc, "Swept_", ring, [], [])
    out_path = tmp_path / "envelope.dxf"
    doc.saveas(str(out_path))
    loaded = ezdxf.readfile(str(out_path))
    polys = list(loaded.modelspace().query('LWPOLYLINE[layer=="Swept_outer"]'))
    assert len(polys) == 1
    verts = list(polys[0].get_points("xyb"))
    bulges = [abs(v[2]) for v in verts if abs(v[2]) > 1e-4]
    assert len(verts) < 12
    assert len(bulges) >= 3
    for v0, v1 in zip(verts, verts[1:] + verts[:1]):
        b = v0[2]
        if abs(b) < 1e-4:
            continue
        chord = math.hypot(v1[0] - v0[0], v1[1] - v0[1])
        radius = chord * (1.0 + b * b) / (4.0 * abs(b))
        assert radius == pytest.approx(r, abs=0.3)


def test_detect_gentle_sampled_curve():
    import math
    from pysweptpath.alignment import SteeringAlignment, detect_sampled_curves

    r, sweep, n = 250.0, math.radians(40.0), 24
    pts = [(-80.0, 0.0)]
    for k in range(n + 1):
        th = sweep * k / n
        pts.append((r * math.sin(th), r * (1.0 - math.cos(th))))
    hx, hy = math.cos(sweep), math.sin(sweep)
    end = pts[-1]
    pts.append((end[0] + 80.0 * hx, end[1] + 80.0 * hy))
    aln = SteeringAlignment(points=pts)
    assert detect_sampled_curves(aln) >= 1
    c = aln.curves[0]
    assert 200.0 < c.radius < 320.0
    mid_th = 0.5 * sweep
    exp = (r * math.sin(mid_th), r * (1.0 - math.cos(mid_th)))
    assert math.hypot(c.midpoint[0] - exp[0], c.midpoint[1] - exp[1]) < 12.0

