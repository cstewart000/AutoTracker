"""Plan-view alignment: fillet sharp PIs into smooth circular curves."""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from typing import Sequence

logger = logging.getLogger(__name__)

MIN_DEFLECTION_DEG = 8.0
# Smaller PIs are still filleted (steering cannot change direction
# instantly) but are not reported as design curves / snapshot locations.
SMOOTH_DEFLECTION_DEG = 0.25
MAX_DESIGNED_BULGE_SWEEP_DEG = 150.0
MIN_DESIGNED_BULGE_SWEEP_DEG = 15.0


@dataclass
class AlignmentCurve:
    """One circular curve on a steering alignment (fillet, bulge or ARC)."""

    start: tuple[float, float]
    end: tuple[float, float]
    midpoint: tuple[float, float]
    center: tuple[float, float]
    radius: float
    included_angle_deg: float
    index: int


@dataclass
class SteeringAlignment:
    """Flattened steering path plus designed/filleted curves."""

    points: list[tuple[float, float]] = field(default_factory=list)
    curves: list[AlignmentCurve] = field(default_factory=list)
    movements: list[tuple[int, int]] = field(default_factory=list)


def _angle_sweep(start_rad: float, end_rad: float, ccw: bool) -> float:
    if ccw:
        sweep = end_rad - start_rad
        while sweep <= 0.0:
            sweep += 2.0 * math.pi
        return sweep
    sweep = end_rad - start_rad
    while sweep >= 0.0:
        sweep -= 2.0 * math.pi
    return sweep


def _wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _dist(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _hat(a: tuple[float, float], b: tuple[float, float]) -> tuple[float, float]:
    d = _dist(a, b)
    if d < 1e-12:
        return (1.0, 0.0)
    return ((b[0] - a[0]) / d, (b[1] - a[1]) / d)


def heading(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.atan2(b[1] - a[1], b[0] - a[0])


def extend_path_tangent(
    points: Sequence[tuple[float, float]],
    extension_m: float = 64.0,
) -> list[tuple[float, float]]:
    """Add straight runoff at both ends, tangent to the path."""
    if extension_m <= 0 or len(points) < 2:
        return list(points)
    x0, y0 = points[0]
    x1, y1 = points[1]
    dx, dy = x0 - x1, y0 - y1
    l0 = math.hypot(dx, dy)
    if l0 < 1e-12:
        return list(points)
    sx = x0 + dx / l0 * extension_m
    sy = y0 + dy / l0 * extension_m
    xn, yn = points[-1]
    xb, yb = points[-2]
    dx2, dy2 = xn - xb, yn - yb
    l1 = math.hypot(dx2, dy2)
    if l1 < 1e-12:
        return list(points)
    ex = xn + dx2 / l1 * extension_m
    ey = yn + dy2 / l1 * extension_m
    return [(sx, sy), *list(points), (ex, ey)]


def deflection_rad(
    a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]
) -> float:
    """Signed heading change at b (positive = left / CCW)."""
    return _wrap_pi(heading(b, c) - heading(a, b))


def designed_bulge_is_plan_curve(included_angle_deg: float) -> bool:
    """True if a DXF bulge is a reasonable plan curve (not a ~180° hairpin)."""
    ang = abs(included_angle_deg)
    return MIN_DESIGNED_BULGE_SWEEP_DEG <= ang <= MAX_DESIGNED_BULGE_SWEEP_DEG


@dataclass
class _Fillet:
    delta: float
    radius: float
    tangent: float


def preferred_turn_radius_m(
    *,
    min_turning_radius_m: float | None,
    wheelbase_m: float,
    max_steer_deg: float,
    default_m: float = 12.5,
) -> float:
    """Radius used to fillet sharp alignment corners.

    The steering path is traced by the front axle, whose tightest radius at
    full lock is ``wheelbase / sin(lock)`` (``/ tan`` is the rear-axle radius,
    which the front axle cannot follow).
    """
    if min_turning_radius_m is not None and min_turning_radius_m > 0.5:
        return float(min_turning_radius_m)
    if wheelbase_m > 0.1 and max_steer_deg > 1.0:
        return float(wheelbase_m / math.sin(math.radians(max_steer_deg)))
    return default_m


def fillet_polyline(
    verts: list[tuple[float, float]],
    *,
    preferred_radius_m: float,
    max_seg_m: float = 0.10,
    min_deflection_deg: float = MIN_DEFLECTION_DEG,
    smooth_deflection_deg: float = SMOOTH_DEFLECTION_DEG,
) -> SteeringAlignment:
    """Replace sharp PIs with circular fillets. Returns densified path + curves."""
    aln = SteeringAlignment()
    if len(verts) < 2:
        aln.points = list(verts)
        return aln
    if len(verts) == 2:
        aln.points = [verts[0], verts[1]]
        aln.movements = [(0, 1)]
        return aln

    n = len(verts)
    fillets: list[_Fillet | None] = [None] * n
    min_defl = math.radians(min_deflection_deg)
    smooth_defl = math.radians(min(smooth_deflection_deg, min_deflection_deg))
    minor = [False] * n
    for i in range(1, n - 1):
        delta = deflection_rad(verts[i - 1], verts[i], verts[i + 1])
        if abs(delta) < smooth_defl:
            continue
        minor[i] = abs(delta) < min_defl
        r = max(0.5, float(preferred_radius_m))
        t = r * math.tan(abs(delta) / 2.0)
        fillets[i] = _Fillet(delta=delta, radius=r, tangent=t)

    # Share each segment's length between the fillets at its two ends
    for i in range(n - 1):
        t_a = fillets[i].tangent if fillets[i] is not None else 0.0
        t_b = fillets[i + 1].tangent if fillets[i + 1] is not None else 0.0
        length = _dist(verts[i], verts[i + 1])
        need = t_a + t_b
        if need <= 1e-9 or need <= length * 0.96:
            continue
        scale = (length * 0.96) / need
        for idx, t0 in ((i, t_a), (i + 1, t_b)):
            f = fillets[idx]
            if f is None or t0 <= 1e-12:
                continue
            f.tangent = t0 * scale
            half = abs(f.delta) / 2.0
            f.radius = f.tangent / math.tan(half) if half > 1e-9 else f.radius

    pts: list[tuple[float, float]] = [verts[0]]
    curves: list[AlignmentCurve] = []

    for i in range(n - 1):
        nxt = fillets[i + 1]
        if nxt is None:
            pts.append(verts[i + 1])
            continue
        in_hat = _hat(verts[i], verts[i + 1])
        out_hat = _hat(verts[i + 1], verts[i + 2])
        pc = (
            verts[i + 1][0] - in_hat[0] * nxt.tangent,
            verts[i + 1][1] - in_hat[1] * nxt.tangent,
        )
        pt = (
            verts[i + 1][0] + out_hat[0] * nxt.tangent,
            verts[i + 1][1] + out_hat[1] * nxt.tangent,
        )
        # Centre: from PC, inside normal of incoming heading
        if nxt.delta >= 0.0:
            nx, ny = -in_hat[1], in_hat[0]
        else:
            nx, ny = in_hat[1], -in_hat[0]
        cx = pc[0] + nx * nxt.radius
        cy = pc[1] + ny * nxt.radius
        sa = math.atan2(pc[1] - cy, pc[0] - cx)
        sweep = _angle_sweep(
            sa, math.atan2(pt[1] - cy, pt[0] - cx), nxt.delta >= 0.0
        )
        # If numerical drift made the long way, snap sweep to deflection
        if abs(abs(sweep) - abs(nxt.delta)) > math.radians(5.0):
            sweep = nxt.delta
        mid_a = sa + 0.5 * sweep
        midpoint = (cx + nxt.radius * math.cos(mid_a), cy + nxt.radius * math.sin(mid_a))
        if not minor[i + 1]:
            curves.append(
                AlignmentCurve(
                    start=pc,
                    end=pt,
                    midpoint=midpoint,
                    center=(cx, cy),
                    radius=nxt.radius,
                    included_angle_deg=math.degrees(sweep),
                    index=len(curves) + 1,
                )
            )
        if _dist(pts[-1], pc) > 1e-6:
            pts.append(pc)
        arc_len = abs(sweep) * max(nxt.radius, 1e-9)
        n_arc = max(8, int(math.ceil(arc_len / max(max_seg_m, 1e-6))))
        for k in range(1, n_arc + 1):
            a = sa + sweep * (k / n_arc)
            pts.append((cx + nxt.radius * math.cos(a), cy + nxt.radius * math.sin(a)))

    aln.points = pts
    aln.curves = curves
    if len(pts) >= 2:
        aln.movements = [(0, len(pts) - 1)]
    logger.info(
        "Filleted alignment: %d PI curve(s), %d path points (R≈%.2f m)",
        len(curves),
        len(pts),
        preferred_radius_m,
    )
    return aln


def merge_designed_and_filleted(
    raw_xyb: list[tuple[float, float, float]],
    *,
    preferred_radius_m: float,
    max_seg_m: float,
    flatten_xyb_fn,
    bulge_included_deg_fn,
) -> SteeringAlignment:
    """Keep reasonable DXF bulges; fillet remaining sharp PIs."""
    if len(raw_xyb) < 2:
        aln = SteeringAlignment()
        aln.points = [(p[0], p[1]) for p in raw_xyb]
        return aln

    use_designed = False
    for i in range(len(raw_xyb) - 1):
        b = raw_xyb[i][2]
        if abs(b) < 1e-10:
            continue
        p1 = (raw_xyb[i][0], raw_xyb[i][1])
        p2 = (raw_xyb[i + 1][0], raw_xyb[i + 1][1])
        ang = bulge_included_deg_fn(p1, p2, b)
        if designed_bulge_is_plan_curve(ang):
            use_designed = True
            break

    if use_designed:
        aln = SteeringAlignment()
        aln.points = flatten_xyb_fn(raw_xyb, max_seg_m, aln.curves)
        if len(aln.points) >= 2:
            aln.movements = [(0, len(aln.points) - 1)]
        return aln

    verts = [(p[0], p[1]) for p in raw_xyb]
    return fillet_polyline(
        verts, preferred_radius_m=preferred_radius_m, max_seg_m=max_seg_m
    )


# Sampled polyline: treat sustained curvature as a gentle circular curve.
_MIN_KAPPA = 1.0 / 2500.0  # R ≤ 2500 m
_MIN_TURN_DEG = 6.0
_MIN_LEN_M = 25.0
_MIN_VERTS = 4
_MAX_R = 2500.0
_MIN_R = 8.0


def _circle_3pt(a, b, c) -> tuple[tuple[float, float], float] | None:
    ax, ay = a
    bx, by = b
    cx, cy = c
    d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-12:
        return None
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay)
          + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx)
          + (cx * cx + cy * cy) * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    if not (_MIN_R <= r <= _MAX_R):
        return None
    return (ux, uy), r


def _mid_by_length(pts: list, i0: int, i1: int) -> tuple[float, float]:
    acc, target = [0.0], 0.0
    for i in range(i0, i1):
        target += _dist(pts[i], pts[i + 1])
        acc.append(target)
    half = 0.5 * target
    for i, s in enumerate(acc):
        if s >= half:
            return pts[min(i0 + i, i1)]
    return pts[(i0 + i1) // 2]


def detect_sampled_curves(aln: SteeringAlignment) -> int:
    """Add circular curves from densified polylines (gentle arcs, not just sharp PIs)."""
    pts = aln.points
    n = len(pts)
    if n < _MIN_VERTS + 2:
        return 0
    runs: list[tuple[int, int]] = []
    i0 = None
    prev_s = 0
    for i in range(1, n - 1):
        ds = _dist(pts[i - 1], pts[i])
        kap = deflection_rad(pts[i - 1], pts[i], pts[i + 1]) / max(ds, 1e-9)
        s = 1 if kap > 0 else -1
        if abs(kap) < _MIN_KAPPA:
            if i0 is not None:
                runs.append((i0, i - 1))
            i0, prev_s = None, 0
            continue
        if i0 is None or s != prev_s:
            if i0 is not None:
                runs.append((i0, i - 1))
            i0, prev_s = i, s
    if i0 is not None:
        runs.append((i0, n - 2))

    added = 0
    for a, b in runs:
        if b - a + 1 < _MIN_VERTS:
            continue
        turn = sum(deflection_rad(pts[i - 1], pts[i], pts[i + 1]) for i in range(a, b + 1))
        length = sum(_dist(pts[i], pts[i + 1]) for i in range(a - 1, b))
        if abs(math.degrees(turn)) < _MIN_TURN_DEG and length < _MIN_LEN_M:
            continue
        i_s, i_e = max(a - 1, 0), min(b, n - 1)
        mid = _mid_by_length(pts, i_s, i_e)
        if any(_dist(mid, c.midpoint) < max(15.0, 0.25 * c.radius) for c in aln.curves):
            continue
        circ = _circle_3pt(pts[i_s], mid, pts[i_e])
        if circ is None:
            continue
        (cx, cy), r = circ
        sa = math.atan2(pts[i_s][1] - cy, pts[i_s][0] - cx)
        sweep = _angle_sweep(sa, math.atan2(pts[i_e][1] - cy, pts[i_e][0] - cx), turn >= 0)
        aln.curves.append(AlignmentCurve(
            start=pts[i_s], end=pts[i_e], midpoint=mid, center=(cx, cy),
            radius=r, included_angle_deg=math.degrees(sweep), index=len(aln.curves) + 1,
        ))
        added += 1
        logger.info("Sampled curve %d  R=%.0f m  Δ=%.1f°  L=%.0f m",
                    aln.curves[-1].index, r, math.degrees(sweep), length)
    return added
