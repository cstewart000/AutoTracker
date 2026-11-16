"""Swept envelope: body outline in vehicle coords, transform, union. See PDR §2."""

import math
from typing import Sequence

logger = __import__("logging").getLogger(__name__)

try:
    from shapely.geometry import MultiPoint, Polygon
    from shapely.ops import unary_union
    _SHAPELY = True
except ImportError:
    _SHAPELY = False


def body_outline_vehicle(
    vehicle, body: "Body | None" = None, segment_origin_m: float | None = None
) -> list[tuple[float, float]]:
    """Body polygon in segment-local coords (x=forward, y=left). If body is None, uses vehicle.body.
    When segment_origin_m is set and body has front/rear_longitudinal_pos, extents use that frame (same as axles)."""
    b = body if body is not None else vehicle.body
    if b.polygon and len(b.polygon) >= 2:
        return list(b.polygon)
    w2 = b.width / 2
    fl = getattr(b, "front_longitudinal_pos", None)
    rl = getattr(b, "rear_longitudinal_pos", None)
    if fl is not None and rl is not None and segment_origin_m is not None:
        x_front = fl - segment_origin_m
        x_rear = rl - segment_origin_m
        return [(x_rear, -w2), (x_front, -w2), (x_front, w2), (x_rear, w2)]
    f, r = b.front_overhang, b.rear_overhang
    return [(-r, -w2), (f, -w2), (f, w2), (-r, w2)]


def transform_outline(
    points: Sequence[tuple[float, float]],
    cx: float, cy: float, heading_rad: float,
) -> list[tuple[float, float]]:
    """Transform body outline from vehicle to world coords."""
    c, s = math.cos(heading_rad), math.sin(heading_rad)
    return [(cx + x * c - y * s, cy + x * s + y * c) for x, y in points]


# Coarse path-follow steps (about 2 m) leave each body edge in the union, which
# draws as a staircase. Stamp often enough that those teeth are only millimetres,
# then simplify the ring back to a clean polyline. Densify is independent of the
# follow step: 1° at ~10 m from a turntable is ~0.17 m of chord.
_ENVELOPE_MAX_STEP_M = 0.10
_ENVELOPE_MAX_TURN_RAD = math.radians(1.0)
_ENVELOPE_SIMPLIFY_M = 0.015
# DXF export fits circular bulges to the simplified ring. 25 mm keeps body
# corners while collapsing sampled turning envelopes to true CAD arcs.
_ARC_FIT_TOL_M = 0.025
_ARC_FIT_MAX_SWEEP_RAD = math.radians(160.0)
_ARC_FIT_CORNER_RAD = math.radians(28.0)
_ARC_FIT_KAPPA_STRAIGHT = 1.0 / 400.0
_ARC_FIT_KAPPA_CURVED = 1.0 / 200.0


def _wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _interp_pose(
    a: tuple[float, float, float], b: tuple[float, float, float], t: float
) -> tuple[float, float, float]:
    dh = _wrap_pi(b[2] - a[2])
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + dh * t)


def _subdiv_count(
    a: tuple[float, float, float],
    b: tuple[float, float, float],
    max_step_m: float,
    max_turn_rad: float,
) -> int:
    dist = math.hypot(b[0] - a[0], b[1] - a[1])
    turn = abs(_wrap_pi(b[2] - a[2]))
    n = 1
    if max_step_m > 1e-6:
        n = max(n, math.ceil(dist / max_step_m - 1e-9))
    if max_turn_rad > 1e-9:
        n = max(n, math.ceil(turn / max_turn_rad - 1e-9))
    return int(n)


def densify_poses(
    positions: Sequence[tuple[float, float, float]],
    segment_poses: Sequence[Sequence[tuple[float, float, float]]] | None = None,
    max_step_m: float = _ENVELOPE_MAX_STEP_M,
    max_turn_rad: float = _ENVELOPE_MAX_TURN_RAD,
) -> tuple[list[tuple[float, float, float]], list | None]:
    """Linearly fill poses so consecutive stamps stay within step and turn limits.

    Heading takes the short way across ±π. Segment rows are filled with the same
    parameter as the steering pose, using whichever unit moves the most.
    """
    poses = [tuple(p) for p in positions]
    if len(poses) < 2:
        segs = [tuple(row) for row in segment_poses] if segment_poses else None
        return poses, segs
    use_segs = (
        segment_poses is not None
        and len(segment_poses) == len(poses)
        and all(segment_poses)
    )
    out_p: list[tuple[float, float, float]] = [poses[0]]
    out_s: list | None = [tuple(segment_poses[0])] if use_segs else None
    for i in range(len(poses) - 1):
        n = _subdiv_count(poses[i], poses[i + 1], max_step_m, max_turn_rad)
        if use_segs:
            row_a, row_b = segment_poses[i], segment_poses[i + 1]
            nseg = min(len(row_a), len(row_b))
            for k in range(nseg):
                n = max(n, _subdiv_count(row_a[k], row_b[k], max_step_m, max_turn_rad))
        for s in range(1, n + 1):
            t = s / n
            out_p.append(_interp_pose(poses[i], poses[i + 1], t))
            if use_segs and out_s is not None:
                out_s.append(tuple(
                    _interp_pose(segment_poses[i][k], segment_poses[i + 1][k], t)
                    for k in range(min(len(segment_poses[i]), len(segment_poses[i + 1])))
                ))
    return out_p, out_s


def swept_envelope_polygon(
    positions: Sequence[tuple[float, float, float]],
    vehicle,
    segment_poses: Sequence[Sequence[tuple[float, float, float]]] | None = None,
) -> "Polygon | None":
    """Union of vehicle body at each position. segment_poses[t][k] = pose for segment k at step t."""
    if not _SHAPELY or not positions:
        return None
    positions, segment_poses = densify_poses(positions, segment_poses)
    outlines = [
        _world_outlines(vehicle, positions[i], segment_poses[i] if segment_poses else None)
        for i in range(len(positions))
    ]
    polys = []
    for i, parts in enumerate(outlines):
        nxt = outlines[i + 1] if i + 1 < len(outlines) else None
        for seg_idx, pts in enumerate(parts):
            if len(pts) < 3:
                continue
            if nxt is None or seg_idx >= len(nxt) or len(nxt[seg_idx]) < 3:
                polys.append(Polygon(pts))
                continue
            # Hull of this pose and the next. A bare stamp leaves each body
            # edge in the union, which is the staircase seen in the DXF.
            hull = MultiPoint(list(pts) + list(nxt[seg_idx])).convex_hull
            if hull.geom_type == "Polygon" and not hull.is_empty:
                polys.append(hull)
    if not polys:
        return None
    merged = unary_union(polys)
    return smooth_envelope(merged)


def _world_outlines(vehicle, pose, segment_row) -> list[list[tuple[float, float]]]:
    """Body outlines in world coordinates for one simulator step."""
    if segment_row:
        out = []
        for seg_idx, (xk, yk, hk) in enumerate(segment_row):
            body_k = vehicle.get_body_for_segment(seg_idx)
            origin_m = vehicle.get_origin_for_segment(seg_idx)
            outline = body_outline_vehicle(vehicle, body_k, segment_origin_m=origin_m)
            out.append(transform_outline(outline, xk, yk, hk))
        return out
    x, y, h = pose
    outline = body_outline_vehicle(vehicle, segment_origin_m=0.0)
    return [transform_outline(outline, x, y, h)]


def smooth_envelope(env, tolerance_m: float = _ENVELOPE_SIMPLIFY_M):
    """Drop collinear stamp vertices. Keep the swept shape within tolerance_m."""
    if env is None or getattr(env, "is_empty", True):
        return env
    try:
        cleaned = env.buffer(0)
        if cleaned.is_empty:
            cleaned = env
        return cleaned.simplify(tolerance_m, preserve_topology=True)
    except Exception as e:
        logger.debug("Envelope smooth failed: %s", e)
        return env


def _ring_xy(pts: Sequence[tuple[float, float]]) -> list[tuple[float, float]]:
    out = [(float(p[0]), float(p[1])) for p in pts]
    if len(out) >= 2 and math.hypot(out[0][0] - out[-1][0], out[0][1] - out[-1][1]) < 1e-9:
        out = out[:-1]
    return out


def _vertex_turn_rad(ring: Sequence[tuple[float, float]], i: int) -> float:
    n = len(ring)
    a, b, c = ring[(i - 1) % n], ring[i], ring[(i + 1) % n]
    ax, ay = b[0] - a[0], b[1] - a[1]
    bx, by = c[0] - b[0], c[1] - b[1]
    la, lb = math.hypot(ax, ay), math.hypot(bx, by)
    if la < 1e-12 or lb < 1e-12:
        return 0.0
    return abs(math.atan2(ax * by - ay * bx, ax * bx + ay * by))


def _circumcircle(
    p1: tuple[float, float], p2: tuple[float, float], p3: tuple[float, float]
) -> tuple[float, float, float] | None:
    ax, ay = p1
    bx, by = p2
    cx, cy = p3
    d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-18:
        return None
    a2 = ax * ax + ay * ay
    b2 = bx * bx + by * by
    c2 = cx * cx + cy * cy
    ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d
    uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    if r < 1e-6 or r > 1e6:
        return None
    return ux, uy, r


def _signed_sweep(
    center: tuple[float, float],
    p1: tuple[float, float],
    p2: tuple[float, float],
    interior: tuple[float, float],
) -> float:
    cx, cy = center
    a1 = math.atan2(p1[1] - cy, p1[0] - cx)
    a2 = math.atan2(p2[1] - cy, p2[0] - cx)
    ai = math.atan2(interior[1] - cy, interior[0] - cx)
    ccw_i = (ai - a1) % (2.0 * math.pi)
    cw_i = (a1 - ai) % (2.0 * math.pi)
    two_pi = 2.0 * math.pi
    if ccw_i <= cw_i:
        sweep = (a2 - a1) % two_pi
        return two_pi if sweep < 1e-15 else sweep
    sweep = (a1 - a2) % two_pi
    return -(two_pi if sweep < 1e-15 else sweep)


def _angle_on_sweep(start: float, sweep: float, ang: float, slack: float) -> bool:
    if sweep >= 0.0:
        t = (ang - start) % (2.0 * math.pi)
        return t <= sweep + slack
    t = (start - ang) % (2.0 * math.pi)
    return t <= -sweep + slack


def _bulge_from_arc_mid(
    p1: tuple[float, float], p2: tuple[float, float], arc_mid: tuple[float, float]
) -> float:
    """AutoCAD bulge: tan(included/4), positive to the right of p1→p2 (ezdxf)."""
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    chord = math.hypot(dx, dy)
    if chord < 1e-12:
        return 0.0
    mx, my = 0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1])
    rx, ry = dy / chord, -dx / chord
    sag = (arc_mid[0] - mx) * rx + (arc_mid[1] - my) * ry
    return 2.0 * sag / chord


def _signed_turn(
    a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]
) -> float:
    ax, ay = b[0] - a[0], b[1] - a[1]
    bx, by = c[0] - b[0], c[1] - b[1]
    return math.atan2(ax * by - ay * bx, ax * bx + ay * by)


def _kappas(seq: Sequence[tuple[float, float]]) -> list[float]:
    out: list[float] = []
    for i in range(1, len(seq) - 1):
        turn = _signed_turn(seq[i - 1], seq[i], seq[i + 1])
        ds = 0.5 * (
            math.hypot(seq[i][0] - seq[i - 1][0], seq[i][1] - seq[i - 1][1])
            + math.hypot(seq[i + 1][0] - seq[i][0], seq[i + 1][1] - seq[i][1])
        )
        if ds < 1e-9:
            continue
        out.append(turn / ds)
    return out


def _curvature_homogeneous(seq: Sequence[tuple[float, float]]) -> bool:
    """False if this run mixes a straight with a curve, or two different radii."""
    ks = _kappas(seq)
    if len(ks) < 2:
        return True
    n_straight = sum(1 for k in ks if abs(k) < _ARC_FIT_KAPPA_STRAIGHT)
    curved = [k for k in ks if abs(k) >= _ARC_FIT_KAPPA_CURVED]
    if curved and n_straight:
        return False
    if len(curved) >= 2:
        mean = sum(curved) / len(curved)
        if abs(mean) > 1e-9 and any(
            abs(k - mean) > 0.5 * abs(mean) + 0.01 for k in curved
        ):
            return False
    return True


def _try_fit_arc(
    seq: Sequence[tuple[float, float]], tolerance_m: float
) -> tuple[float, float, float] | None:
    """Return (bulge, max_err_m, |sweep_rad|) or None if this run is not one arc."""
    p1, p2 = seq[0], seq[-1]
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    chord = math.hypot(dx, dy)
    if chord < 1e-12:
        return None
    if not _curvature_homogeneous(seq):
        return None
    nx, ny = -dy / chord, dx / chord
    interiors = seq[1:-1]
    if not interiors:
        return 0.0, 0.0, 0.0
    dists = [((p[0] - p1[0]) * nx + (p[1] - p1[1]) * ny) for p in interiors]
    dmin, dmax = min(dists), max(dists)
    if dmin < -tolerance_m and dmax > tolerance_m:
        return None
    j = max(range(len(dists)), key=lambda t: abs(dists[t]))
    if abs(dists[j]) <= tolerance_m:
        return 0.0, max(abs(d) for d in dists), 0.0
    mid = interiors[j]
    circ = _circumcircle(p1, mid, p2)
    if circ is None:
        return 0.0, max(abs(d) for d in dists), 0.0
    cx, cy, r = circ
    err = max(abs(math.hypot(p[0] - cx, p[1] - cy) - r) for p in seq)
    sweep = _signed_sweep((cx, cy), p1, p2, mid)
    slack = min(0.05, tolerance_m / r + 1e-6)
    a1 = math.atan2(p1[1] - cy, p1[0] - cx)
    for p in interiors:
        if not _angle_on_sweep(a1, sweep, math.atan2(p[1] - cy, p[0] - cx), slack):
            return None
    mid_a = a1 + 0.5 * sweep
    arc_mid = (cx + r * math.cos(mid_a), cy + r * math.sin(mid_a))
    bulge = _bulge_from_arc_mid(p1, p2, arc_mid)
    return bulge, err, abs(sweep)


def arc_fit_closed_ring(
    pts: Sequence[tuple[float, float]],
    tolerance_m: float = _ARC_FIT_TOL_M,
) -> list[tuple[float, float, float]]:
    """Fit AutoCAD bulges to a closed ring. Returns (x, y, bulge) vertices.

    Sharp corners (body corners of the envelope) stay as vertices. Smooth
    sampled turning envelopes collapse to circular segments within tolerance_m.
    """
    ring = _ring_xy(pts)
    n = len(ring)
    if n < 3:
        return [(p[0], p[1], 0.0) for p in ring]
    sharp = [_vertex_turn_rad(ring, i) >= _ARC_FIT_CORNER_RAD for i in range(n)]
    out: list[tuple[float, float, float]] = []
    i = 0
    consumed = 0
    while consumed < n:
        best_k = 1
        best_bulge = 0.0
        for k in range(1, n - consumed + 1):
            if k >= n:
                break
            interior_sharp = False
            for t in range(1, k):
                if sharp[(i + t) % n]:
                    interior_sharp = True
                    break
            if interior_sharp:
                break
            if k == 1:
                best_k, best_bulge = 1, 0.0
                continue
            seq = [ring[(i + t) % n] for t in range(k + 1)]
            fit = _try_fit_arc(seq, tolerance_m)
            if fit is None:
                break
            bulge, err, sweep = fit
            if err > tolerance_m or sweep > _ARC_FIT_MAX_SWEEP_RAD:
                break
            best_k = k
            best_bulge = bulge
        out.append((ring[i][0], ring[i][1], best_bulge))
        i = (i + best_k) % n
        consumed += best_k
    n_arc = sum(1 for _x, _y, b in out if abs(b) > 1e-6)
    logger.debug(
        "Arc-fit envelope %d pts -> %d verts (%d bulge segments)",
        n,
        len(out),
        n_arc,
    )
    return out


def flatten_xyb_ring(
    xyb: Sequence[tuple[float, float, float]],
    max_seg_m: float = 0.05,
) -> list[tuple[float, float]]:
    """Sample a closed bulge ring back to XY points (no ezdxf)."""
    if not xyb:
        return []
    n = len(xyb)
    pts: list[tuple[float, float]] = []
    for i in range(n):
        x0, y0 = float(xyb[i][0]), float(xyb[i][1])
        b = float(xyb[i][2]) if len(xyb[i]) > 2 else 0.0
        x1, y1 = float(xyb[(i + 1) % n][0]), float(xyb[(i + 1) % n][1])
        pts.append((x0, y0))
        if abs(b) < 1e-12:
            continue
        dx, dy = x1 - x0, y1 - y0
        chord = math.hypot(dx, dy)
        if chord < 1e-12:
            continue
        sweep = 4.0 * math.atan(b)
        radius = chord * (1.0 + b * b) / (4.0 * abs(b))
        # Positive bulge: centre is to the left of p0→p1 (ezdxf / AutoCAD).
        dist = chord * (1.0 - b * b) / (4.0 * abs(b))
        mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        lx, ly = -dy / chord, dx / chord
        sign = 1.0 if b > 0.0 else -1.0
        cx, cy = mx + sign * dist * lx, my + sign * dist * ly
        sa = math.atan2(y0 - cy, x0 - cx)
        nseg = max(2, int(math.ceil(abs(sweep) * radius / max(max_seg_m, 1e-6))))
        for k in range(1, nseg):
            a = sa + sweep * (k / nseg)
            pts.append((cx + radius * math.cos(a), cy + radius * math.sin(a)))
    return pts


def wheel_tracks(
    positions: Sequence[tuple[float, float, float]],
    vehicle,
    segment_poses: Sequence[Sequence[tuple[float, float, float]]] | None = None,
    *,
    simplify_m: float = 0.01,
) -> list[tuple[str, list[tuple[float, float]]]]:
    """Outer tyre-edge trace of every wheel, as AutoTURN draws wheel paths.

    Returns ``[(label, polyline), ...]`` with labels such as ``"A0L"`` (axle 0,
    left). The trace is the tyre's outside edge (track/2 + tyre/2 from the axle
    centreline), which is what bounds the trafficked pavement.
    """
    if not positions or vehicle is None or not getattr(vehicle, "axles", None):
        return []
    rows = (
        segment_poses
        if segment_poses is not None and len(segment_poses) == len(positions)
        else None
    )
    out: list[tuple[str, list[tuple[float, float]]]] = []
    for ai, axle in enumerate(vehicle.axles):
        seg = vehicle.get_segment_for_axle(axle) if rows is not None else 0
        origin = vehicle.get_origin_for_segment(seg) if rows is not None else 0.0
        lx = axle.longitudinal_pos - origin
        half = 0.5 * float(axle.track_width) + 0.5 * float(axle.tyre_width or 0.0)
        left: list[tuple[float, float]] = []
        right: list[tuple[float, float]] = []
        for t, pose in enumerate(positions):
            if rows is not None and seg < len(rows[t]):
                x, y, h = rows[t][seg]
            else:
                x, y, h = pose
            c, s = math.cos(h), math.sin(h)
            ax_x, ax_y = x + lx * c, y + lx * s
            left.append((ax_x - half * s, ax_y + half * c))
            right.append((ax_x + half * s, ax_y - half * c))
        for side, pts in (("L", left), ("R", right)):
            if _SHAPELY and simplify_m > 0 and len(pts) > 2:
                from shapely.geometry import LineString

                pts = [
                    (float(px), float(py))
                    for px, py in LineString(pts).simplify(simplify_m).coords
                ]
            out.append((f"A{ai}{side}", pts))
    return out
