"""DXF read/write: steering path (polyline) and carriageway (hatch). See PDR §2."""

from __future__ import annotations

import logging
import math
import os
import shutil
import subprocess
from pathlib import Path
from typing import Sequence

from .alignment import AlignmentCurve, SteeringAlignment, _angle_sweep

logger = logging.getLogger(__name__)

PATH_RUNOUT_M = 64.0  # straight tangent extension at each end of steering paths

try:
    import ezdxf
    from ezdxf.document import Drawing
except ImportError:
    ezdxf = None
    Drawing = None


def _polyline_tangent_at_start(verts: list[tuple[float, float, float]]) -> tuple[float, float]:
    """Unit tangent along the path at the first vertex."""
    p0 = (verts[0][0], verts[0][1])
    p1 = (verts[1][0], verts[1][1])
    b = verts[0][2]
    if abs(b) < 1e-10:
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        l = math.hypot(dx, dy)
        return (dx / l, dy / l) if l > 1e-12 else (1.0, 0.0)
    (_cx, _cy), sa, _sweep, _r = bulge_arc_geometry(p0, p1, b)
    tx = -math.sin(sa) if b > 0 else math.sin(sa)
    ty = math.cos(sa) if b > 0 else -math.cos(sa)
    return (tx, ty)


def _polyline_tangent_at_end(verts: list[tuple[float, float, float]]) -> tuple[float, float]:
    """Unit tangent along the path at the last vertex."""
    p0 = (verts[-2][0], verts[-2][1])
    p1 = (verts[-1][0], verts[-1][1])
    b = verts[-2][2]
    if abs(b) < 1e-10:
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        l = math.hypot(dx, dy)
        return (dx / l, dy / l) if l > 1e-12 else (1.0, 0.0)
    (_cx, _cy), sa, sweep, _r = bulge_arc_geometry(p0, p1, b)
    ea = sa + sweep
    tx = -math.sin(ea) if b > 0 else math.sin(ea)
    ty = math.cos(ea) if b > 0 else -math.cos(ea)
    return (tx, ty)


def extend_polyline_xyb(
    verts: list[tuple[float, float, float]],
    extension_m: float = PATH_RUNOUT_M,
) -> list[tuple[float, float, float]]:
    """Prepend/append straight tangent legs to a bulge polyline."""
    if extension_m <= 0 or len(verts) < 2:
        return verts
    t0 = _polyline_tangent_at_start(verts)
    t1 = _polyline_tangent_at_end(verts)
    p0 = (verts[0][0], verts[0][1])
    pn = (verts[-1][0], verts[-1][1])
    start = (p0[0] - t0[0] * extension_m, p0[1] - t0[1] * extension_m, 0.0)
    end = (pn[0] + t1[0] * extension_m, pn[1] + t1[1] * extension_m, 0.0)
    return [start, *verts, end]


def extend_steering_dxf(
    path: str | Path,
    extension_m: float = PATH_RUNOUT_M,
    layer: str = "Steering_Centreline",
) -> int:
    """Extend steering polylines in a DXF file. Returns entities updated."""
    if ezdxf is None:
        raise RuntimeError("ezdxf is required")
    path = Path(path)
    doc = ezdxf.readfile(str(path))
    n = 0
    for e in doc.modelspace().query(f'LWPOLYLINE[layer=="{layer}"]'):
        verts = [(float(p[0]), float(p[1]), float(p[2])) for p in e.get_points("xyb")]
        if len(verts) < 2:
            continue
        ext = extend_polyline_xyb(verts, extension_m)
        e.set_points(ext, format="xyb")
        n += 1
        logger.info("Extended %s by %.1f m each end (%d vertices)", path.name, extension_m, len(ext))
    if n:
        doc.saveas(str(path))
    return n


def bulge_arc_geometry(
    p1: tuple[float, float], p2: tuple[float, float], bulge: float
) -> tuple[tuple[float, float], float, float, float]:
    """Return (center, start_angle, sweep, radius) for a bulge segment.

    Positive bulge is AutoCAD CCW from p1 to p2.
    """
    if ezdxf is None:
        raise RuntimeError("ezdxf is required")
    from ezdxf.math import bulge_center

    center = bulge_center(p1, p2, bulge)
    cx, cy = float(center.x), float(center.y)
    radius = math.hypot(p1[0] - cx, p1[1] - cy)
    sa = math.atan2(p1[1] - cy, p1[0] - cx)
    ea = math.atan2(p2[1] - cy, p2[0] - cx)
    sweep = _angle_sweep(sa, ea, bulge > 0.0)
    return (cx, cy), sa, sweep, radius


def flatten_bulge_segment(
    p1: tuple[float, float],
    p2: tuple[float, float],
    bulge: float,
    max_seg_m: float,
) -> list[tuple[float, float]]:
    """Sample a bulge arc from p1 to p2, returning points after p1 (includes p2)."""
    if abs(bulge) < 1e-10:
        return [p2]
    (cx, cy), sa, sweep, radius = bulge_arc_geometry(p1, p2, bulge)
    arc_len = abs(sweep) * max(radius, 1e-9)
    n = max(2, int(math.ceil(arc_len / max(max_seg_m, 1e-6))))
    out: list[tuple[float, float]] = []
    for k in range(1, n + 1):
        a = sa + sweep * (k / n)
        out.append((cx + radius * math.cos(a), cy + radius * math.sin(a)))
    return out


def bulge_midpoint(
    p1: tuple[float, float], p2: tuple[float, float], bulge: float
) -> tuple[float, float]:
    (cx, cy), sa, sweep, radius = bulge_arc_geometry(p1, p2, bulge)
    a = sa + 0.5 * sweep
    return (cx + radius * math.cos(a), cy + radius * math.sin(a))


def _append_curve(
    curves: list[AlignmentCurve],
    p1: tuple[float, float],
    p2: tuple[float, float],
    bulge: float,
) -> None:
    (cx, cy), _sa, sweep, radius = bulge_arc_geometry(p1, p2, bulge)
    curves.append(
        AlignmentCurve(
            start=p1,
            end=p2,
            midpoint=bulge_midpoint(p1, p2, bulge),
            center=(cx, cy),
            radius=radius,
            included_angle_deg=math.degrees(sweep),
            index=len(curves) + 1,
        )
    )


def _flatten_xyb(
    verts: list[tuple[float, float, float]],
    max_seg_m: float,
    curves: list[AlignmentCurve],
) -> list[tuple[float, float]]:
    if not verts:
        return []
    pts = [(verts[0][0], verts[0][1])]
    for i in range(len(verts) - 1):
        x0, y0, b = verts[i]
        x1, y1, _ = verts[i + 1]
        p1, p2 = (x0, y0), (x1, y1)
        if abs(b) >= 1e-10:
            _append_curve(curves, p1, p2, b)
            pts.extend(flatten_bulge_segment(p1, p2, b, max_seg_m))
        else:
            pts.append(p2)
    return pts


def _bulge_included_deg(
    p1: tuple[float, float], p2: tuple[float, float], bulge: float
) -> float:
    _c, _sa, sweep, _r = bulge_arc_geometry(p1, p2, bulge)
    return math.degrees(sweep)


def read_steering_alignment(
    doc: "Drawing",
    layer: str,
    max_seg_m: float = 0.10,
    *,
    fillet_corners: bool = False,
    fillet_radius_m: float | None = None,
) -> SteeringAlignment:
    """Read steering layer. Plan mode can fillet sharp PIs into circular curves."""
    aln = SteeringAlignment()
    if ezdxf is None:
        logger.error("ezdxf not installed")
        return aln
    msp = doc.modelspace()
    raw_polylines: list[list[tuple[float, float, float]]] = []
    extra_arcs: list[AlignmentCurve] = []
    extra_arc_pts: list[list[tuple[float, float]]] = []

    for e in msp.query(f'LINE LWPOLYLINE POLYLINE ARC[layer=="{layer}"]'):
        kind = e.dxftype()
        if kind == "LWPOLYLINE":
            raw_polylines.append(
                [(float(p[0]), float(p[1]), float(p[2])) for p in e.get_points("xyb")]
            )
        elif kind == "POLYLINE":
            verts = []
            for v in e.vertices:
                if hasattr(v.dxf, "location"):
                    loc = v.dxf.location
                    bulge = float(getattr(v.dxf, "bulge", 0.0) or 0.0)
                    verts.append((float(loc.x), float(loc.y), bulge))
            if verts:
                raw_polylines.append(verts)
        elif kind == "LINE":
            p0 = (float(e.dxf.start.x), float(e.dxf.start.y))
            p1 = (float(e.dxf.end.x), float(e.dxf.end.y))
            raw_polylines.append([(p0[0], p0[1], 0.0), (p1[0], p1[1], 0.0)])
        elif kind == "ARC":
            cx, cy = float(e.dxf.center.x), float(e.dxf.center.y)
            radius = float(e.dxf.radius)
            sa = math.radians(float(e.dxf.start_angle))
            ea = math.radians(float(e.dxf.end_angle))
            sweep = _angle_sweep(sa, ea, True)
            p_start = (cx + radius * math.cos(sa), cy + radius * math.sin(sa))
            p_end = (cx + radius * math.cos(ea), cy + radius * math.sin(ea))
            mid_a = sa + 0.5 * sweep
            p_mid = (cx + radius * math.cos(mid_a), cy + radius * math.sin(mid_a))
            extra_arcs.append(
                AlignmentCurve(
                    start=p_start,
                    end=p_end,
                    midpoint=p_mid,
                    center=(cx, cy),
                    radius=radius,
                    included_angle_deg=math.degrees(sweep),
                    index=0,
                )
            )
            arc_len = abs(sweep) * max(radius, 1e-9)
            n = max(2, int(math.ceil(arc_len / max(max_seg_m, 1e-6))))
            pts = [p_start]
            for k in range(1, n + 1):
                a = sa + sweep * (k / n)
                pts.append((cx + radius * math.cos(a), cy + radius * math.sin(a)))
            extra_arc_pts.append(pts)

    from .alignment import merge_designed_and_filleted

    for verts in raw_polylines:
        if fillet_corners and fillet_radius_m is not None and len(verts) >= 3:
            piece = merge_designed_and_filleted(
                verts,
                preferred_radius_m=fillet_radius_m,
                max_seg_m=max_seg_m,
                flatten_xyb_fn=_flatten_xyb,
                bulge_included_deg_fn=_bulge_included_deg,
            )
        else:
            piece = SteeringAlignment()
            piece.points = _flatten_xyb(verts, max_seg_m, piece.curves)
        _append_alignment(aln, piece)

    for curve, pts in zip(extra_arcs, extra_arc_pts):
        curve.index = len(aln.curves) + 1
        aln.curves.append(curve)
        start_i = len(aln.points)
        if aln.points and pts and aln.points[-1] == pts[0]:
            aln.points.extend(pts[1:])
        else:
            aln.points.extend(pts)
        if len(aln.points) - start_i >= 2:
            aln.movements.append((start_i, len(aln.points) - 1))

    from .alignment import detect_sampled_curves

    n_sampled = detect_sampled_curves(aln)
    logger.info(
        "Read %d steering points, %d curve(s) on layer %s (fillet=%s sampled=%d)",
        len(aln.points),
        len(aln.curves),
        layer,
        bool(fillet_corners),
        n_sampled,
    )
    return aln


def _append_alignment(dst: SteeringAlignment, src: SteeringAlignment) -> None:
    start_i = len(dst.points)
    if dst.points and src.points and dst.points[-1] == src.points[0]:
        dst.points.extend(src.points[1:])
        start_i -= 1
    else:
        dst.points.extend(src.points)
    for c in src.curves:
        dst.curves.append(
            AlignmentCurve(
                start=c.start,
                end=c.end,
                midpoint=c.midpoint,
                center=c.center,
                radius=c.radius,
                included_angle_deg=c.included_angle_deg,
                index=len(dst.curves) + 1,
            )
        )
    end_i = len(dst.points)
    if end_i - start_i >= 2:
        dst.movements.append((start_i, end_i - 1))


def read_steering_path(doc: "Drawing", layer: str) -> list[tuple[float, float]]:
    """Extract polyline points from layer (arcs/bulges flattened). Returns list of (x,y)."""
    return read_steering_alignment(doc, layer).points


def read_carriageway_hatch(doc: "Drawing", layer: str):
    """Get carriageway boundary as Shapely geometry. Returns None if not available."""
    if ezdxf is None:
        return None
    try:
        from shapely.geometry import Polygon
        from ezdxf.entities import Hatch
    except ImportError:
        return None
    msp = doc.modelspace()
    for e in msp.query(f'HATCH[layer=="{layer}"]'):
        if hasattr(e, "paths") and e.paths:
            path = e.paths[0]
            if hasattr(path, "vertices"):
                pts = [(v[0], v[1]) for v in path.vertices]
                if len(pts) >= 3:
                    return Polygon(pts)
    logger.warning(
        "Carriageway layer '%s' is not a closed hatch (or has no HATCH entity); continuing without carriageway boundary.",
        layer,
    )
    return None


def load_dxf(path: str | Path) -> "Drawing | None":
    """Load DXF file."""
    if ezdxf is None:
        logger.error("ezdxf not installed")
        return None
    path = Path(path)
    if not path.exists():
        logger.error("DXF file not found: %s", path)
        return None
    doc = ezdxf.readfile(str(path))
    logger.info("Loaded DXF: %s", path)
    return doc


def _body_outline_world_at_step(vehicle, positions: list, segment_poses: list | None, step: int):
    """Return list of segment polygons in world coords at given step (each segment = list of (x,y))."""
    from .envelope import body_outline_vehicle, transform_outline
    x, y, h = positions[step][0], positions[step][1], positions[step][2]
    if not segment_poses or step >= len(segment_poses) or len(segment_poses[step]) <= 1:
        outline = body_outline_vehicle(vehicle, segment_origin_m=0.0)
        return [transform_outline(outline, x, y, h)]
    row = segment_poses[step]
    out = []
    for seg_idx in range(len(row)):
        xk, yk, hk = row[seg_idx]
        body_k = vehicle.get_body_for_segment(seg_idx)
        origin_m = vehicle.get_origin_for_segment(seg_idx)
        outline = body_outline_vehicle(vehicle, body_k, segment_origin_m=origin_m)
        out.append(transform_outline(outline, xk, yk, hk))
    return out


def _vehicle_outline_local(vehicle):
    """Vehicle outline in local coords (steering axle at 0,0, heading 0). Returns list of segment polylines (closed)."""
    from .envelope import body_outline_vehicle
    num_seg = vehicle.num_segments()
    out = []
    for seg_idx in range(num_seg):
        origin_m = vehicle.get_origin_for_segment(seg_idx)
        body = vehicle.get_body_for_segment(seg_idx)
        outline = body_outline_vehicle(vehicle, body, segment_origin_m=origin_m)
        local_pts = [(origin_m + px, py) for px, py in outline]
        out.append(local_pts)
    return out


def _ensure_layer(doc: "Drawing", name: str, color: int | None = None) -> None:
    existing = [l.dxf.name for l in doc.layers]
    if name not in existing:
        if color is not None:
            doc.layers.add(name, color=color)
        else:
            doc.layers.add(name)


def _add_closed_poly(layout, pts, layer: str, color: int | None = None):
    if not pts or len(pts) < 2:
        return None
    attribs: dict = {"layer": layer}
    if color is not None:
        attribs["color"] = color
    return layout.add_lwpolyline(pts, close=True, dxfattribs=attribs)


def _as_xyb_closed(pts: list) -> list[tuple[float, float, float]]:
    """Closed envelope ring as AutoCAD (x, y, bulge) vertices."""
    if not pts:
        return []
    first = pts[0]
    if len(first) >= 3:
        return [(float(p[0]), float(p[1]), float(p[2])) for p in pts]
    from .envelope import arc_fit_closed_ring

    return arc_fit_closed_ring(pts)


def _safe_group_name(name: str) -> str:
    cleaned = "".join(ch if ch.isalnum() or ch in "_-" else "_" for ch in name)
    return (cleaned or "VEH")[:31]


def write_vehicle_snapshot(
    doc: "Drawing",
    prefix: str,
    label: str,
    index: int,
    primitives,
    body_color: int,
) -> object | None:
    """Write one full vehicle (as in the PNG) into a unique block + GROUP.

    The INSERT is a single object (delete it to remove the vehicle). The GROUP
    named ``{prefix}VEH_NN_LABEL`` also collects that insert for AutoCAD group
    selection / erase.
    """
    if ezdxf is None or doc is None:
        return None
    layer = f"{prefix}vehicle_positions"
    _ensure_layer(doc, layer, color=3)
    blk_name = _safe_group_name(f"{prefix}VEH_{index:02d}_{label}")
    n = 2
    base = blk_name
    while blk_name in doc.blocks:
        blk_name = _safe_group_name(f"{base}_{n}")
        n += 1
    blk = doc.blocks.new(blk_name)
    for poly in primitives.body_polys:
        _add_closed_poly(blk, poly, layer, body_color)
        if poly and len(poly) >= 3:
            try:
                hatch = blk.add_hatch(color=body_color)
                hatch.dxf.layer = layer
                hatch.paths.add_polyline_path(poly, is_closed=True)
            except Exception:
                pass
    for wi, poly in enumerate(primitives.wheels):
        is_steer = (
            primitives.wheel_is_steering[wi]
            if wi < len(primitives.wheel_is_steering)
            else False
        )
        _add_closed_poly(blk, poly, layer, 1 if is_steer else 8)
    for ax_x, ax_y, is_steer in primitives.axles:
        if is_steer:
            blk.add_circle(
                (ax_x, ax_y),
                0.18,
                dxfattribs={"layer": layer, "color": 1},
            )
        else:
            s = 0.15
            _add_closed_poly(
                blk,
                [
                    (ax_x - s, ax_y - s),
                    (ax_x + s, ax_y - s),
                    (ax_x + s, ax_y + s),
                    (ax_x - s, ax_y + s),
                ],
                layer,
                5,
            )
    for xa, ya in primitives.articulations:
        s = 0.22
        _add_closed_poly(
            blk,
            [(xa, ya + s), (xa + s, ya), (xa, ya - s), (xa - s, ya)],
            layer,
            30,
        )
    # Anchor text near the first body vertex
    if primitives.body_polys and primitives.body_polys[0]:
        tx, ty = primitives.body_polys[0][0]
        text = blk.add_text(
            label,
            dxfattribs={"layer": layer, "height": 0.45, "color": body_color},
        )
        text.dxf.insert = (tx, ty + 0.6)

    msp = doc.modelspace()
    insert = msp.add_blockref(blk_name, (0.0, 0.0), dxfattribs={"layer": layer})
    try:
        grp_name = blk_name
        k = 2
        while doc.groups.has_entry(grp_name):
            grp_name = _safe_group_name(f"{blk_name}_{k}")
            k += 1
        group = doc.groups.new(
            grp_name,
            description=f"Vehicle snapshot {label}",
            selectable=True,
        )
        group.set_data([insert])
    except Exception as exc:
        logger.warning("Could not create DXF GROUP %s: %s", blk_name, exc)
    return insert


def collect_vehicle_snapshots(
    positions: Sequence[tuple[float, float, float]],
    curves: Sequence[AlignmentCurve] | None,
    path_pts: Sequence[tuple[float, float]] | None = None,
    movements: Sequence[tuple[int, int]] | None = None,
    vehicle=None,
    segment_poses: Sequence[Sequence[tuple[float, float, float]]] | None = None,
) -> list[tuple[int, str]]:
    """Indices into ``positions``: start/end of each movement, plus curve midpoints.

    Curve snapshots place the vehicle so its body centroid sits on the
    midpoint of each alignment curve.
    """
    from .vehicle_draw import nearest_body_index, nearest_position_index

    if not positions:
        return []
    snaps: list[tuple[int, str]] = []
    seen: set[int] = set()

    def add(idx: int, label: str) -> None:
        idx = max(0, min(int(idx), len(positions) - 1))
        if idx in seen:
            return
        seen.add(idx)
        snaps.append((idx, label))

    multi = movements is not None and len(movements) > 1 and path_pts
    if multi:
        for mi, (a, b) in enumerate(movements, start=1):
            if 0 <= a < len(path_pts):
                add(nearest_position_index(positions, path_pts[a]), f"START{mi}")
            if 0 <= b < len(path_pts):
                add(nearest_position_index(positions, path_pts[b]), f"END{mi}")
    else:
        add(0, "START")
        if len(positions) > 1:
            add(len(positions) - 1, "END")

    if curves:
        for curve in curves:
            add(
                nearest_body_index(
                    positions, curve.midpoint, vehicle, segment_poses
                ),
                f"CURVE{curve.index}",
            )
    snaps.sort(key=lambda item: item[0])
    return snaps


def write_swept_layers(
    doc: "Drawing",
    prefix: str,
    outer_pts: list,
    inner_pts: list,
    positions: list,
    encroachment_pts: list | None = None,
    vehicle=None,
    segment_poses: Sequence[Sequence[tuple[float, float, float]]] | None = None,
    steer_angles: Sequence[float] | None = None,
    snapshots: Sequence[tuple[int, str]] | None = None,
    curves: Sequence[AlignmentCurve] | None = None,
    path_xy: Sequence[tuple[float, float]] | None = None,
    wheel_paths: Sequence[tuple[str, Sequence[tuple[float, float]]]] | None = None,
) -> None:
    """Write swept outer/inner, traces, true-arc turns, and vehicle GROUPs."""
    if ezdxf is None or doc is None:
        return
    msp = doc.modelspace()
    if curves:
        layer_arc = f"{prefix}alignment_arcs"
        _ensure_layer(doc, layer_arc, color=4)
        for curve in curves:
            sa = math.atan2(
                curve.start[1] - curve.center[1], curve.start[0] - curve.center[0]
            )
            ea = math.atan2(
                curve.end[1] - curve.center[1], curve.end[0] - curve.center[0]
            )
            sweep = math.radians(curve.included_angle_deg)
            # AutoCAD ARC is always CCW from start_angle to end_angle
            if sweep >= 0:
                start_deg, end_deg = math.degrees(sa), math.degrees(sa + sweep)
            else:
                start_deg, end_deg = math.degrees(sa + sweep), math.degrees(sa)
            msp.add_arc(
                center=curve.center,
                radius=curve.radius,
                start_angle=start_deg,
                end_angle=end_deg,
                dxfattribs={"layer": layer_arc, "color": 4},
            )
    if outer_pts:
        layer = f"{prefix}outer"
        _ensure_layer(doc, layer, color=1)
        outer_xyb = _as_xyb_closed(outer_pts)
        n_arc = sum(1 for _x, _y, b in outer_xyb if abs(b) > 1e-6)
        logger.info(
            "Swept outer: %d source pts -> %d bulge verts (%d arcs)",
            len(outer_pts),
            len(outer_xyb),
            n_arc,
        )
        msp.add_lwpolyline(
            outer_xyb,
            format="xyb",
            close=True,
            dxfattribs={"layer": layer, "color": 1},
        )
        if len(outer_xyb) >= 3:
            try:
                hatch = msp.add_hatch(color=2)
                hatch.dxf.layer = layer
                hatch.set_solid_fill()
                hatch.dxf.color = 2
                hatch.paths.add_polyline_path(outer_xyb, is_closed=True)
            except Exception:
                pass
    if wheel_paths:
        layer = f"{prefix}wheel_paths"
        _ensure_layer(doc, layer, color=3)
        for _label, pts in wheel_paths:
            if len(pts) >= 2:
                msp.add_lwpolyline(
                    [(float(x), float(y)) for x, y in pts],
                    dxfattribs={"layer": layer},
                )
    if inner_pts:
        layer = f"{prefix}inner"
        _ensure_layer(doc, layer)
        msp.add_lwpolyline(inner_pts, dxfattribs={"layer": layer})
    if encroachment_pts:
        layer = f"{prefix}encroachment"
        _ensure_layer(doc, layer)
        msp.add_lwpolyline(encroachment_pts, dxfattribs={"layer": layer})

    if vehicle and positions:
        from .vehicle_draw import vehicle_primitives_at

        if snapshots is None:
            snapshots = collect_vehicle_snapshots(positions, None)
        body_colors = {"START": 3, "END": 5}
        n_written = 0
        for si, (idx, label) in enumerate(snapshots):
            if idx < 0 or idx >= len(positions):
                continue
            x, y, h = positions[idx]
            row = (
                segment_poses[idx]
                if segment_poses is not None and idx < len(segment_poses)
                else None
            )
            steer = (
                float(steer_angles[idx])
                if steer_angles is not None and idx < len(steer_angles)
                else 0.0
            )
            prims = vehicle_primitives_at(
                vehicle,
                x,
                y,
                h,
                segment_poses_row=row,
                primary_steer_deg=steer,
                path_xy=path_xy,
            )
            key = label.upper()
            color = 6
            for prefix_key, col in body_colors.items():
                if key.startswith(prefix_key):
                    color = col
                    break
            write_vehicle_snapshot(doc, prefix, label, si, prims, color)
            n_written += 1
        logger.info(
            "Written %d grouped vehicle snapshot(s) on layer %svehicle_positions",
            n_written,
            prefix,
        )
    logger.info("Written swept layers with prefix %s", prefix)


def convert_dxf_to_dwg(dxf_path: str | Path) -> Path | None:
    """Best-effort DXF→DWG via ODA File Converter. Returns DWG path or None."""
    dxf_path = Path(dxf_path)
    if not dxf_path.is_file():
        return None
    converter = os.environ.get("ODA_FILE_CONVERTER")
    candidates = [
        converter,
        shutil.which("ODAFileConverter"),
        "/home/cameron/Apps/ODAFileConverter.AppImage",
        "/usr/bin/ODAFileConverter",
    ]
    exe = next((c for c in candidates if c and Path(c).exists()), None)
    if not exe:
        logger.info("ODA File Converter not found; skipping DWG export")
        return None
    out_dir = dxf_path.parent
    # ODAFileConverter in_dir out_dir version type recurse audit
    cmd = [
        str(exe),
        str(out_dir),
        str(out_dir),
        "ACAD2018",
        "DWG",
        "0",
        "1",
        dxf_path.name,
    ]
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=120,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        logger.warning("DWG conversion failed to start: %s", exc)
        return None
    dwg = dxf_path.with_suffix(".dwg")
    if dwg.is_file() and dwg.stat().st_mtime >= dxf_path.stat().st_mtime - 1:
        logger.info("Saved DWG: %s", dwg)
        return dwg
    logger.warning(
        "DWG conversion produced no file (exit %s): %s %s",
        proc.returncode,
        proc.stdout[-400:] if proc.stdout else "",
        proc.stderr[-400:] if proc.stderr else "",
    )
    return None


def write_vertical_profile_dxf(
    doc: "Drawing",
    path_sz: list[tuple[float, float]],
    prefix: str,
) -> None:
    """Add profile polylines (chainage, elevation); left-to-right = increasing X."""
    if ezdxf is None or doc is None:
        return
    layer_g = f"{prefix}profile_ground"
    if layer_g not in [l.dxf.name for l in doc.layers]:
        doc.layers.add(layer_g, color=3)
    msp = doc.modelspace()
    if len(path_sz) >= 2:
        msp.add_lwpolyline(path_sz, dxfattribs={"layer": layer_g})
    logger.info("Written vertical profile layer %s", layer_g)


def write_vertical_swept_extent_dxf(
    doc: "Drawing",
    extent_ring: list[tuple[float, float]],
    prefix: str,
) -> None:
    """Closed polyline: union of body profile over travel (vertical swept extent)."""
    if ezdxf is None or doc is None or len(extent_ring) < 3:
        return
    layer = f"{prefix}profile_extent"
    if layer not in [l.dxf.name for l in doc.layers]:
        doc.layers.add(layer, color=1)
    msp = doc.modelspace()
    msp.add_lwpolyline(extent_ring, close=True, dxfattribs={"layer": layer})
    logger.info("Written vertical swept extent layer %s", layer)
