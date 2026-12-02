"""Shapely parallel offset that stays usable when a bend collapses."""

from __future__ import annotations

import logging
import math

from shapely.geometry import LineString, Point

from .offset_join import join_offset_spans

logger = logging.getLogger(__name__)


def _pieces(geom) -> list:
    if geom is None or geom.is_empty:
        return []
    kind = geom.geom_type
    if kind == "LineString":
        return [geom]
    if kind == "MultiLineString":
        return [g for g in geom.geoms if not g.is_empty]
    if kind == "GeometryCollection":
        out: list = []
        for child in geom.geoms:
            out.extend(_pieces(child))
        return out
    return []


def _local_loop(coords, source: LineString) -> bool:
    if math.hypot(coords[0][0] - coords[-1][0], coords[0][1] - coords[-1][1]) > 1e-4:
        return False
    line = LineString(coords)
    samples = [source.project(line.interpolate(i / 6, normalized=True)) for i in range(7)]
    return max(samples) - min(samples) < 0.2 * max(source.length, 1e-6)


def _orient(coords, source: LineString):
    s0 = float(source.project(Point(coords[0])))
    s1 = float(source.project(Point(coords[-1])))
    if s1 < s0:
        return s1, s0, list(reversed(coords))
    return s0, s1, coords


def _warn(warns: list[str], msg: str) -> None:
    warns.append(msg)
    logger.warning("Path offset: %s", msg)


def offset_polyline(points, distance: float):
    """Return (points, warnings, applied). Positive distance is left of travel."""
    clean = [tuple(points[0])]
    for p in points[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-8:
            clean.append(tuple(p))
    if len(clean) < 2:
        return clean, ["Path is too short to offset."], False
    source = LineString(clean)
    try:
        raw = source.offset_curve(float(distance), quad_segs=8, join_style="round")
    except Exception as exc:
        logger.warning("offset_curve failed: %s", exc)
        return clean, [f"Could not build a parallel curve ({exc}). Original path used."], False
    warns: list[str] = []
    spans = []
    saw_loop = False
    for geom in _pieces(raw):
        coords = [(float(x), float(y)) for x, y in geom.coords]
        if len(coords) < 2 or geom.length < 1e-4:
            continue
        if _local_loop(coords, source):
            saw_loop = True
            continue
        spans.append(_orient(coords, source))
    if saw_loop:
        _warn(warns, "A reversed loop in the offset was removed.")
    if not spans:
        dist = abs(float(distance))
        _warn(
            warns,
            f"Offset of {float(distance):.2f} m collapsed (a bend is tighter than the "
            f"offset, or the path folds back within {2 * dist:.2f} m). The original path was used.",
        )
        return clean, warns, False
    merged = join_offset_spans(spans, source, distance, warns, _warn)
    return merged, warns, True
