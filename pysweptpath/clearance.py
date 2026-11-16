"""Encroachment polygon, area, max penetration. See PDR §2."""

import logging
from dataclasses import dataclass

logger = logging.getLogger(__name__)

try:
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    SHAPELY_OK = True
except ImportError:
    SHAPELY_OK = False


@dataclass
class ClearanceResult:
    encroachment_area_m2: float
    max_penetration_m: float
    has_encroachment: bool
    min_lateral_clearance_m: float | None  # when no encroachment


def _iter_vertices(geom):
    if geom.is_empty:
        return
    if geom.geom_type in ("MultiPolygon", "GeometryCollection", "MultiLineString"):
        for g in geom.geoms:
            yield from _iter_vertices(g)
        return
    if geom.geom_type == "Polygon":
        yield from geom.exterior.coords
        for ring in geom.interiors:
            yield from ring.coords
        return
    if hasattr(geom, "coords"):
        yield from geom.coords


def _max_vertex_distance(geom, target) -> float:
    """Largest distance from any vertex of ``geom`` to ``target`` (m)."""
    from shapely.geometry import Point

    best = 0.0
    for x, y in _iter_vertices(geom):
        best = max(best, float(target.distance(Point(x, y))))
    return best


def compute_clearance(swept_polygon, carriageway_polygon) -> ClearanceResult:
    """
    swept_polygon: Shapely polygon (or MultiPolygon) of swept area.
    carriageway_polygon: Shapely polygon of carriageway boundary.
    Returns encroachment area (m²), max penetration (m), pass/fail.
    """
    if not SHAPELY_OK or swept_polygon is None or carriageway_polygon is None:
        return ClearanceResult(0.0, 0.0, False, None)
    try:
        diff = swept_polygon.difference(carriageway_polygon)
        area = float(diff.area)
        if area < 1e-9:
            edge = getattr(carriageway_polygon, "exterior", None) or carriageway_polygon.boundary
            return ClearanceResult(0.0, 0.0, False, float(swept_polygon.distance(edge)))
        # Penetration = how far the encroaching area reaches beyond the
        # carriageway. (Distance from ``diff`` to the boundary is always 0,
        # because the encroachment polygon touches the edge it crossed.)
        try:
            max_pen = _max_vertex_distance(diff, carriageway_polygon)
        except Exception:
            max_pen = 0.0
        return ClearanceResult(
            encroachment_area_m2=area,
            max_penetration_m=max_pen,
            has_encroachment=True,
            min_lateral_clearance_m=None,
        )
    except Exception as e:
        logger.exception("Clearance computation failed: %s", e)
        return ClearanceResult(0.0, 0.0, False, None)
