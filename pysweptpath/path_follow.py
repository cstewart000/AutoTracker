"""Follow a target polyline with steering saturation (pure pursuit + PID).

If the path is too tight for the vehicle max steer, the controller saturates
and the vehicle continues on max curvature while attempting to re-acquire.
PID control helps reduce lateral error to the target path.
"""

from __future__ import annotations

import logging
import math
from typing import Sequence

import numpy as np

logger = logging.getLogger(__name__)


class PIDController:
    """PID controller for lateral error correction."""

    def __init__(self, kp: float, ki: float, kd: float):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral = 0.0
        self.prev_error = 0.0

    def update(self, error: float, dt: float) -> float:
        """Update PID and return correction term."""
        self.integral += error * dt
        derivative = (error - self.prev_error) / max(dt, 1e-6)
        self.prev_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative

    def reset(self):
        """Reset integral and previous error."""
        self.integral = 0.0
        self.prev_error = 0.0


def _cum_dist(path: Sequence[tuple[float, float]]) -> list[float]:
    s = [0.0]
    for i in range(1, len(path)):
        x0, y0 = path[i - 1]
        x1, y1 = path[i]
        s.append(s[-1] + math.hypot(x1 - x0, y1 - y0))
    return s


def _nearest_idx(
    path: Sequence[tuple[float, float]],
    x: float,
    y: float,
    start: int,
    window: int | None = 80,
) -> int:
    if not path:
        return 0
    n = len(path)
    start = max(0, min(start, n - 1))
    if window is None or window >= n:
        lo, hi = 0, n
    else:
        lo = max(0, start - window)
        hi = min(n, start + window)
    if hi - lo <= 32:
        best_i, best_d2 = start, float("inf")
        for i in range(lo, hi):
            dx, dy = path[i][0] - x, path[i][1] - y
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                best_i, best_d2 = i, d2
        return best_i
    arr = _path_array(path)[lo:hi]
    d2 = (arr[:, 0] - x) ** 2 + (arr[:, 1] - y) ** 2
    return lo + int(np.argmin(d2))


_PATH_ARRAYS: dict[int, tuple[object, "np.ndarray"]] = {}


def _path_array(path: Sequence[tuple[float, float]]) -> "np.ndarray":
    """Cached (N, 2) float array for a path (keyed by identity; holds a ref)."""
    key = id(path)
    hit = _PATH_ARRAYS.get(key)
    if hit is not None and hit[0] is path and len(hit[1]) == len(path):
        return hit[1]
    if len(_PATH_ARRAYS) > 16:
        _PATH_ARRAYS.clear()
    arr = np.asarray(path, dtype=float).reshape(-1, 2)
    _PATH_ARRAYS[key] = (path, arr)
    return arr


def _unwrap_angle(angle_rad: float, prev_rad: float) -> float:
    """Return angle_rad adjusted to be within ±pi of prev_rad (no 180° flip)."""
    diff = (angle_rad - prev_rad + math.pi) % (2.0 * math.pi) - math.pi
    return prev_rad + diff


def _lateral_error(
    path: Sequence[tuple[float, float]],
    x: float,
    y: float,
    idx: int,
) -> float:
    """Calculate signed lateral error (m) from vehicle to path. Positive = left of path."""
    if idx >= len(path) - 1:
        idx = len(path) - 2
    x0, y0 = path[idx]
    x1, y1 = path[idx + 1]
    # Vector along path segment
    dx_seg = x1 - x0
    dy_seg = y1 - y0
    seg_len = math.hypot(dx_seg, dy_seg)
    if seg_len < 1e-9:
        return 0.0
    # Vector from path point to vehicle
    dx_veh = x - x0
    dy_veh = y - y0
    # Cross product gives signed distance (perpendicular to path)
    cross = dx_seg * dy_veh - dy_seg * dx_veh
    return cross / seg_len


def _wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _tractrix_heading(
    h_prev: float, x0: float, y0: float, x1: float, y1: float, L: float
) -> float:
    """Heading of a towed rod of length ``L`` after its head moves (x0,y0)→(x1,y1).

    The tail slides only along the rod (no lateral slip). For a straight chord
    the solution is closed form: tan(φ/2) = tan(φ0/2)·exp(-c/L), where φ is the
    rod angle relative to the chord. Exact for any step length.
    """
    c = math.hypot(x1 - x0, y1 - y0)
    if c < 1e-12 or L <= 1e-9:
        return h_prev
    u = math.atan2(y1 - y0, x1 - x0)
    phi0 = _wrap_pi(h_prev - u)
    if abs(abs(phi0) - math.pi) < 1e-9:
        return h_prev  # pushing straight back: unstable equilibrium
    phi1 = 2.0 * math.atan(math.tan(0.5 * phi0) * math.exp(-c / L))
    return _unwrap_angle(u + phi1, h_prev)



def _path_heading(path: Sequence[tuple[float, float]], idx: int) -> float:
    if len(path) < 2:
        return 0.0
    i0 = min(max(0, idx), len(path) - 2)
    dx = path[i0 + 1][0] - path[i0][0]
    dy = path[i0 + 1][1] - path[i0][1]
    if math.hypot(dx, dy) < 1e-9:
        return 0.0
    return math.atan2(dy, dx)


def steer_toward_path(
    path: Sequence[tuple[float, float]],
    x: float,
    y: float,
    heading_rad: float,
    *,
    lookahead_m: float = 4.0,
    max_deg: float = 35.0,
    start_idx: int = 0,
) -> float:
    """Steer angle (deg) that turns this axle toward the target line.

    Pure pursuit from the axle to a point ``lookahead_m`` ahead of the nearest
    path station. Independent calls at the front and rear of a trailer
    crab (same sign) when the body is offset parallel to the line and
    counter-steer (opposite signs) when it is rotated across the line.
    """
    if not path:
        return 0.0
    idx = _nearest_idx(path, x, y, start_idx, window=None)
    remain = max(float(lookahead_m), 0.8)
    j = idx
    xt, yt = path[j]
    while j < len(path) - 1 and remain > 1e-9:
        x0, y0 = path[j]
        x1, y1 = path[j + 1]
        ds = math.hypot(x1 - x0, y1 - y0)
        if ds < 1e-9:
            j += 1
            xt, yt = x1, y1
            continue
        if ds >= remain:
            t = remain / ds
            xt = x0 + t * (x1 - x0)
            yt = y0 + t * (y1 - y0)
            remain = 0.0
            break
        remain -= ds
        j += 1
        xt, yt = x1, y1
    dx, dy = xt - x, yt - y
    if math.hypot(dx, dy) < 1e-9:
        return 0.0
    alpha = _wrap_pi(math.atan2(dy, dx) - heading_rad)
    deg = math.degrees(alpha)
    if deg > max_deg:
        return max_deg
    if deg < -max_deg:
        return -max_deg
    return deg


def _path_groups_on_segment(vehicle, seg: int):
    """Map path-group id → axles on this segment, sorted front to rear."""
    from collections import defaultdict

    by_gid: dict[int, list] = defaultdict(list)
    for a in vehicle.axles:
        if vehicle.get_segment_for_axle(a) != seg:
            continue
        if not a.is_steering:
            continue
        gid = a.steering_group_id if a.steering_group_id is not None else 0
        g = vehicle._steering_group_by_id(gid) if hasattr(vehicle, "_steering_group_by_id") else None
        if g is None or (g.role or "").strip().lower() != "path":
            continue
        by_gid[gid].append(a)
    return {
        gid: sorted(axles, key=lambda a: a.longitudinal_pos, reverse=True)
        for gid, axles in by_gid.items()
    }


def _path_group_centres(
    vehicle,
    seg: int,
    hitch_x: float,
    hitch_y: float,
    heading: float,
    origin_m: float,
    path: Sequence[tuple[float, float]],
    start_idx: int,
) -> list[tuple[float, float, float, float]]:
    """(centre_long, wx, wy, mean_steer_deg) per path group, front to rear."""
    groups = _path_groups_on_segment(vehicle, seg)
    if not groups:
        return []
    c, s = math.cos(heading), math.sin(heading)
    out: list[tuple[float, float, float, float]] = []
    for axles in groups.values():
        longs: list[float] = []
        steers: list[float] = []
        for a in axles:
            lx = a.longitudinal_pos - origin_m
            wx = hitch_x + lx * c
            wy = hitch_y + lx * s
            maxd = float(a.max_steer_angle_deg if a.max_steer_angle_deg is not None else 35.0)
            steers.append(
                steer_toward_path(
                    path, wx, wy, heading, lookahead_m=4.0, max_deg=maxd, start_idx=start_idx
                )
            )
            longs.append(a.longitudinal_pos)
        cl = sum(longs) / len(longs)
        lx_c = cl - origin_m
        out.append((cl, hitch_x + lx_c * c, hitch_y + lx_c * s, sum(steers) / len(steers)))
    out.sort(key=lambda t: t[0], reverse=True)
    return out


def _heading_at_path_point(
    x: float,
    y: float,
    h_fallback: float,
    path: Sequence[tuple[float, float]],
    start_idx: int,
    *,
    far_m: float = 18.0,
    lat_m: float = 5.0,
) -> float:
    """Path tangent with modest lateral pull — the pin need not sit on the line."""
    i = _nearest_idx(path, x, y, start_idx, window=None)
    ph = _path_heading(path, i)
    lat = _lateral_error(path, x, y, i)
    px, py = path[i]
    if math.hypot(x - px, y - py) > far_m:
        return h_fallback
    return _wrap_pi(ph - math.atan2(lat, lat_m))


def _self_propelled_trailer_heading(
    h_prev: float,
    vehicle,
    seg: int,
    hitch_x: float,
    hitch_y: float,
    origin_m: float,
    path: Sequence[tuple[float, float]],
    start_idx: int,
    *,
    max_dpsi_deg: float = 5.0,
) -> float:
    """Rate-limited yaw from front and rear path-group centres toward the line."""
    centres = _path_group_centres(
        vehicle, seg, hitch_x, hitch_y, h_prev, origin_m, path, start_idx
    )
    if not centres:
        return h_prev
    if len(centres) == 1:
        _cl, wx, wy, _st = centres[0]
        h_des = _heading_at_path_point(wx, wy, h_prev, path, start_idx, far_m=12.0, lat_m=4.0)
    else:
        _fl, fx, fy, sf = centres[0]
        _rl, rx, ry, sr = centres[-1]
        hf = _heading_at_path_point(fx, fy, h_prev, path, start_idx, far_m=12.0, lat_m=4.0)
        hr = _heading_at_path_point(rx, ry, h_prev, path, start_idx, far_m=12.0, lat_m=4.0)
        # Rear group tracks the path; blend front to kill skew across the deck.
        h_des = _wrap_pi(hr + 0.35 * _wrap_pi(hf - hr))
        parallel_err = _wrap_pi(hf - hr)
        if abs(parallel_err) > math.radians(2.5):
            h_des = _wrap_pi(h_des + 0.45 * parallel_err)
        diff = sr - sf
        if abs(diff) > 1.5:
            h_des = _wrap_pi(h_des + math.radians(0.10 * diff))
    dh = _wrap_pi(h_des - h_prev)
    max_dh = math.radians(max_dpsi_deg)
    if dh > max_dh:
        dh = max_dh
    elif dh < -max_dh:
        dh = -max_dh
    return _wrap_pi(h_prev + dh)


def _rear_path_steer_rad(
    vehicle,
    seg: int,
    hitch_x: float,
    hitch_y: float,
    heading: float,
    origin_m: float,
    path: Sequence[tuple[float, float]],
    start_idx: int,
) -> float:
    """Rearmost path-group steer (rad) on this segment, or 0 if none.

    Hitch-constrained trailers yaw from the rear rolling constraint. Front
    groups still compute independently for drawing (crab vs counter-steer).
    """
    groups = _path_groups_on_segment(vehicle, seg)
    if not groups:
        return 0.0
    stats: list[tuple[float, float]] = []
    c, s = math.cos(heading), math.sin(heading)
    for axles in groups.values():
        steers: list[float] = []
        longs: list[float] = []
        for a in axles:
            lx = a.longitudinal_pos - origin_m
            wx = hitch_x + lx * c
            wy = hitch_y + lx * s
            maxd = float(a.max_steer_angle_deg if a.max_steer_angle_deg is not None else 35.0)
            steers.append(
                steer_toward_path(
                    path,
                    wx,
                    wy,
                    heading,
                    lookahead_m=4.0,
                    max_deg=maxd,
                    start_idx=start_idx,
                )
            )
            longs.append(a.longitudinal_pos)
        stats.append((sum(longs) / len(longs), sum(steers) / len(steers)))
    stats.sort(key=lambda t: t[0])  # rear (most negative long) first
    return math.radians(stats[0][1])


def _segment_tail_long(vehicle, seg: int) -> float | None:
    """Rearmost axle station on this segment, or None."""
    longs = [
        a.longitudinal_pos
        for a in vehicle.axles
        if vehicle.get_segment_for_axle(a) == seg
    ]
    if not longs:
        return None
    return min(longs)


def _segment_max_steer_deg(vehicle, seg: int) -> float:
    degs = [
        float(a.max_steer_angle_deg)
        for a in vehicle.axles
        if vehicle.get_segment_for_axle(a) == seg and a.max_steer_angle_deg is not None
    ]
    return max(degs) if degs else 35.0


def _self_propelled_tail_dpsi(
    hitch_x: float,
    hitch_y: float,
    h_prev: float,
    origin_m: float,
    tail_long: float,
    path: Sequence[tuple[float, float]],
    start_idx: int,
    delta_rad: float,
    *,
    max_dpsi_deg: float = 3.5,
) -> float:
    """Powered yaw that walks the tail onto the target line.

    Same sense as rear-axle path-steer (wheels and body agree). Does not
    yank toward a distant path origin while the trailer is still approaching.
    """
    L = abs(tail_long - origin_m)
    if L < 0.4 or not path:
        return 0.0
    c, s = math.cos(h_prev), math.sin(h_prev)
    lx = tail_long - origin_m
    tx = hitch_x + lx * c
    ty = hitch_y + lx * s
    idx = _nearest_idx(path, tx, ty, start_idx, window=None)
    px, py = path[idx]
    dist = math.hypot(tx - px, ty - py)
    lat = _lateral_error(path, tx, ty, idx)
    gain = 0.55 if dist < 12.0 else 0.08
    # Tail is behind the hitch: d(tail_left)/dh = −L, so dh = lat / L
    # brings a tail that is left of the line (lat > 0) to the right.
    dh = gain * lat / L
    # Rear steer toward the line is opposite in sign to this dh when rolling
    # forward (δ < 0 ⇒ yaw left ⇒ dh > 0). Skip if it would fight the wheels.
    if delta_rad * dh > 1e-8:
        return 0.0
    max_dh = math.radians(max_dpsi_deg)
    if dh > max_dh:
        return max_dh
    if dh < -max_dh:
        return -max_dh
    return dh


def _steered_hitch_heading(
    h_prev: float,
    dx: float,
    dy: float,
    seg_len: float,
    delta_rad: float,
    *,
    max_dpsi_deg: float = 8.0,
) -> float:
    """Trailer heading from hitch motion and rear-axle steer.

    No-slip at a rear axle steered by ``delta_rad`` relative to the body:
    ``dψ = [-dvx sin(h+δ) + dvy cos(h+δ)] / (L cos δ)``.
    ``δ = 0`` reduces to a passive hinge.
    """
    if seg_len <= 1e-6:
        return h_prev
    cδ = math.cos(delta_rad)
    if abs(cδ) < 0.2:
        cδ = 0.2 if cδ >= 0 else -0.2
    lat = -dx * math.sin(h_prev + delta_rad) + dy * math.cos(h_prev + delta_rad)
    dpsi = lat / (seg_len * cδ)
    max_dpsi = math.radians(max_dpsi_deg)
    if dpsi > max_dpsi:
        dpsi = max_dpsi
    elif dpsi < -max_dpsi:
        dpsi = -max_dpsi
    return _wrap_pi(h_prev + dpsi)


def _self_propelled_link_heading(
    art_x: float,
    art_y: float,
    h_beam: float,
    seg_len: float,
    path: Sequence[tuple[float, float]],
    start_idx: int,
    *,
    max_swing_deg: float = 1.5,
) -> float:
    """Drive a beam far-end around its circle toward the path (tighter radius).

    Passive link drag leaves the far hitch where inertia put it. A self-propelled
    trailer on that pin crabs the far end toward the target line so the
    combination is not stuck on the towed chord.
    """
    if seg_len <= 1e-6 or not path:
        return h_beam
    far_x = art_x - seg_len * math.cos(h_beam)
    far_y = art_y - seg_len * math.sin(h_beam)
    idx = _nearest_idx(path, far_x, far_y, start_idx, window=None)
    lat = _lateral_error(path, far_x, far_y, idx)
    px, py = path[idx]
    dist = math.hypot(far_x - px, far_y - py)
    # Full correction when the hitch is beside the line; light while still
    # approaching from behind so the beam cannot spin toward a distant start.
    gain = 0.30 if dist < 12.0 else 0.08
    # Increasing beam heading moves the far end to the right (d(far)/dh · left = −L).
    dh = gain * lat / seg_len
    max_dh = math.radians(max_swing_deg)
    if dh > max_dh:
        dh = max_dh
    elif dh < -max_dh:
        dh = -max_dh
    return _wrap_pi(h_beam + dh)


def _segment_limits_speed(vehicle, seg: int) -> bool:
    """Trailers and the tractor limit speed; a beam or drawbar rod does not."""
    if vehicle is None or not hasattr(vehicle, "get_body_for_segment"):
        return True
    try:
        body = vehicle.get_body_for_segment(seg)
    except Exception:
        return True
    role = (getattr(body, "role", None) or "").strip().lower()
    return role not in ("linkage", "rigid_body")


def _heading_error_to_path(
    x: float,
    y: float,
    h: float,
    path: Sequence[tuple[float, float]],
    start_idx: int,
) -> tuple[float, float]:
    """(|heading error to the line|, |lateral error|)."""
    if not path:
        return 0.0, 0.0
    i = _nearest_idx(path, x, y, start_idx, window=None)
    ph = _path_heading(path, i)
    lat = _lateral_error(path, x, y, i)
    h_des = _wrap_pi(ph - math.atan2(lat, 4.0))
    return abs(_wrap_pi(h_des - h)), abs(lat)


def _slowest_unit_factor(
    vehicle,
    prev_row: list[tuple[float, float, float]] | None,
    row: list[tuple[float, float, float]] | None,
    ds: float,
    speed_m_per_s: float,
    yaw_rate_deg_per_s: float,
    path: Sequence[tuple[float, float]] | None = None,
    start_idx: int = 0,
) -> float:
    """Scale factor in (min_factor, 1] so no unit exceeds target speed or yaw rate.

    Demand is the motion still needed to track the line (heading error and
    tail offset), not the already-capped increment. If the rear trailer must
    drive around, the tractor is slowed (factor < 1).
    """
    if not prev_row or not row or ds <= 1e-9 or speed_m_per_s <= 1e-9:
        return 1.0
    dt_budget = ds / speed_m_per_s
    yaw_rate = math.radians(max(float(yaw_rate_deg_per_s), 1.0))
    factor = 1.0
    for i in range(min(len(prev_row), len(row))):
        if not _segment_limits_speed(vehicle, i):
            continue
        px, py, ph = prev_row[i]
        x, y, h = row[i]
        travel = math.hypot(x - px, y - py)
        yaw_need = abs(_wrap_pi(h - ph))
        lat_need = 0.0
        if path:
            herr, lat = _heading_error_to_path(x, y, h, path, start_idx)
            yaw_need = max(yaw_need, herr)
            lat_need = max(lat_need, lat)
            if vehicle is not None:
                tail_long = _segment_tail_long(vehicle, i)
                origin = (
                    vehicle.get_origin_for_segment(i)
                    if hasattr(vehicle, "get_origin_for_segment")
                    else 0.0
                )
                if tail_long is not None:
                    off = tail_long - origin
                    tx = x + off * math.cos(h)
                    ty = y + off * math.sin(h)
                    herr_t, lat_t = _heading_error_to_path(tx, ty, h, path, start_idx)
                    yaw_need = max(yaw_need, herr_t)
                    lat_need = max(lat_need, lat_t)
        travel = max(travel, 0.4 * lat_need)
        t_need = travel / speed_m_per_s
        t_need = max(t_need, yaw_need / yaw_rate)
        if t_need > dt_budget:
            factor = min(factor, dt_budget / t_need)
    return max(factor, 0.15)


def _turntable_body_heading(
    h_prev: float,
    pin_x: float,
    pin_y: float,
    origin_m: float,
    vehicle,
    seg: int,
    path: Sequence[tuple[float, float]],
    start_idx: int,
    *,
    max_dpsi_deg: float = 5.0,
) -> float:
    """Centre-pin SP trailer: yaw from front/rear axle groups, not pin-on-path."""
    return _self_propelled_trailer_heading(
        h_prev,
        vehicle,
        seg,
        pin_x,
        pin_y,
        origin_m,
        path,
        start_idx,
        max_dpsi_deg=7.0,
    )


def _passive_axle_longs(vehicle, num_segments: int) -> list[float | None] | None:
    """Effective axle station per segment for unsteered, unpowered trailers."""
    if vehicle is None or not hasattr(vehicle, "effective_axle_long"):
        return None
    out: list[float | None] = [None] * num_segments
    for k in range(1, num_segments):
        if vehicle.segment_has_steering(k) or vehicle.is_self_propelled(k):
            continue
        out[k] = vehicle.effective_axle_long(k)
    return out


def _advance_segments(
    vehicle,
    xf: float,
    yf: float,
    yaw: float,
    arts: list[float],
    num_segments: int,
    rear_most_long: float,
    path_xy: Sequence[tuple[float, float]],
    idx: int,
    segment_poses: list[list[tuple[float, float, float]]] | None,
    prev_art_x: list[float],
    prev_art_y: list[float],
    passive_axle_long: Sequence[float | None] | None = None,
) -> tuple[list[tuple[float, float, float]], list[float], list[float]]:
    """One articulated chain update. Does not mutate prev hitch lists.

    ``passive_axle_long[k]`` is the effective axle station of an unpowered,
    unsteered segment k (axle-group centre). When given, that segment follows
    its hitch as an exact discrete tractrix about the effective axle.
    """
    row: list[tuple[float, float, float]] = [(xf, yf, yaw)]
    new_px = list(prev_art_x)
    new_py = list(prev_art_y)
    ax_cur, ay_cur = xf, yf
    h_cur = yaw
    parent_origin = 0.0
    for k in range(1, num_segments):
        hitch = arts[k - 1] if k - 1 < len(arts) else parent_origin
        offset = hitch - parent_origin
        art_x = ax_cur + offset * math.cos(h_cur)
        art_y = ay_cur + offset * math.sin(h_cur)
        if k < len(arts):
            seg_len = hitch - arts[k]
        else:
            seg_len = hitch - rear_most_long
        art_idx = k - 1
        jtype = "hinge"
        if vehicle is not None and hasattr(vehicle, "joint_type"):
            jtype = vehicle.joint_type(art_idx)
        if jtype == "rigid":
            h_k = h_cur
        elif (
            jtype == "link"
            and segment_poses
            and k < len(segment_poses[-1])
            and seg_len > 1e-6
        ):
            px, py, ph = segment_poses[-1][k]
            far_x = px - seg_len * math.cos(ph)
            far_y = py - seg_len * math.sin(ph)
            vx, vy = far_x - art_x, far_y - art_y
            n = math.hypot(vx, vy)
            if n < 1e-9:
                h_k = h_cur
            else:
                far_x = art_x + vx / n * seg_len
                far_y = art_y + vy / n * seg_len
                h_k = math.atan2(art_y - far_y, art_x - far_x)
            if (
                vehicle is not None
                and hasattr(vehicle, "is_self_propelled")
                and k + 1 < num_segments
                and vehicle.is_self_propelled(k + 1)
            ):
                h_k = _self_propelled_link_heading(
                    art_x, art_y, h_k, seg_len, path_xy, idx
                )
        elif jtype == "turntable" and segment_poses and k < len(segment_poses[-1]):
            # Centre pin: deck translates with the beam; heading tracks the
            # path. Pin slip must not yaw the axles.
            h_prev = segment_poses[-1][k][2]
            h_k = _turntable_body_heading(
                h_prev,
                art_x,
                art_y,
                hitch,
                vehicle,
                k,
                path_xy,
                idx,
            )
        elif (
            jtype == "hinge"
            and segment_poses
            and art_idx < len(prev_art_x)
            and passive_axle_long is not None
            and k < len(passive_axle_long)
            and passive_axle_long[k] is not None
            and hitch - passive_axle_long[k] > 1e-3
        ):
            # Unsteered trailer: its axle-group centre slides only along the
            # body axis, so it chases the hitch as a tractrix. Exact for the
            # chord the hitch travelled this step; no heading-rate clamp.
            h_prev = segment_poses[-1][k][2]
            L_eff = hitch - passive_axle_long[k]
            h_k = _tractrix_heading(
                h_prev, prev_art_x[art_idx], prev_art_y[art_idx], art_x, art_y, L_eff
            )
            art_angle = _wrap_pi(h_k - h_cur)
            art_angle = max(-math.pi / 2.0, min(math.pi / 2.0, art_angle))
            h_k = _wrap_pi(h_cur + art_angle)
        elif segment_poses and art_idx < len(prev_art_x) and seg_len > 1e-6:
            h_prev = segment_poses[-1][k][2]
            dx = art_x - prev_art_x[art_idx]
            dy = art_y - prev_art_y[art_idx]
            delta_rad = 0.0
            if vehicle is not None:
                delta_rad = _rear_path_steer_rad(
                    vehicle,
                    k,
                    art_x,
                    art_y,
                    h_prev,
                    hitch,
                    path_xy,
                    idx,
                )
            h_k = _steered_hitch_heading(h_prev, dx, dy, seg_len, delta_rad)
            self_prop = (
                vehicle is not None
                and hasattr(vehicle, "is_self_propelled")
                and vehicle.is_self_propelled(k)
            )
            if self_prop:
                tail_long = _segment_tail_long(vehicle, k)
                if tail_long is not None:
                    h_k = _wrap_pi(
                        h_k
                        + _self_propelled_tail_dpsi(
                            art_x,
                            art_y,
                            h_prev,
                            hitch,
                            tail_long,
                            path_xy,
                            idx,
                            delta_rad,
                        )
                    )
                centres = _path_group_centres(
                    vehicle, k, art_x, art_y, h_prev, hitch, path_xy, idx
                )
                if len(centres) >= 2:
                    _fl, fx, fy, sf = centres[0]
                    _rl, rx, ry, sr = centres[-1]
                    hf = _heading_at_path_point(fx, fy, h_prev, path_xy, idx, far_m=12.0, lat_m=4.0)
                    hr = _heading_at_path_point(rx, ry, h_prev, path_xy, idx, far_m=12.0, lat_m=4.0)
                    h_des = _wrap_pi(hr + 0.35 * _wrap_pi(hf - hr))
                    dh = _wrap_pi(h_des - h_k)
                    max_dh = math.radians(2.5)
                    if dh > max_dh:
                        dh = max_dh
                    elif dh < -max_dh:
                        dh = -max_dh
                    h_k = _wrap_pi(h_k + 0.3 * dh)
            art_angle = _wrap_pi(h_k - h_cur)
            art_angle = max(-math.pi / 2.0, min(math.pi / 2.0, art_angle))
            h_k = _wrap_pi(h_cur + art_angle)
        else:
            h_k = h_cur if not segment_poses else segment_poses[-1][k][2]
        row.append((art_x, art_y, h_k))
        if art_idx < len(new_px):
            new_px[art_idx] = art_x
            new_py[art_idx] = art_y
        ax_cur, ay_cur = art_x, art_y
        h_cur = h_k
        parent_origin = hitch
    return row, new_px, new_py


def follow_path(
    path_xy: Sequence[tuple[float, float]],
    wheelbase_m: float,
    step_m: float,
    lookahead_m: float,
    max_steer_deg: float,
    stop_lock_enabled: bool = True,
    rate_of_turn_deg_per_s: float = 15.0,
    speed_m_per_s: float = 1.39,  # ~5 km/h default
    pid_enabled: bool = False,
    pid_kp: float = 0.5,
    pid_ki: float = 0.0,
    pid_kd: float = 0.1,
    path_recovery_gain: float = 0.8,
    vehicle=None,
    tracking: str = "pursuit",
    report: dict | None = None,
) -> tuple[list[tuple[float, float, float]], list[float], list[list[tuple[float, float, float]]] | None]:
    """
    Return front-axle poses, steer degrees, and segment_poses (if articulated).
    segment_poses[t][k] = (x,y,heading) for segment k at step t; N+1 segments for N articulations.

    ``tracking="exact"`` delegates to :func:`follow_path_exact` (AutoTURN-style:
    the steering axle stays on the line). ``"pursuit"`` is the legacy
    pure-pursuit driver, which cuts inside curves by roughly
    lookahead²/(2R) and is kept for the self-propelled trailer tuning.
    """
    if (tracking or "pursuit").strip().lower() == "exact":
        return follow_path_exact(
            path_xy,
            wheelbase_m,
            step_m,
            max_steer_deg,
            stop_lock_enabled=stop_lock_enabled,
            rate_of_turn_deg_per_s=rate_of_turn_deg_per_s,
            speed_m_per_s=speed_m_per_s,
            vehicle=vehicle,
            report=report,
        )
    if len(path_xy) < 2:
        return [], [], None
    if wheelbase_m <= 1e-6:
        raise ValueError("wheelbase_m must be > 0")

    s = _cum_dist(path_xy)
    total = s[-1]
    max_steps = max(2, int(total / max(step_m, 1e-6)) + 1) * 4

    # Initial pose: front axle at first path point, heading along first segment
    x0, y0 = path_xy[0]
    x1, y1 = path_xy[1]
    yaw = math.atan2(y1 - y0, x1 - x0)
    xr = x0 - wheelbase_m * math.cos(yaw)
    yr = y0 - wheelbase_m * math.sin(yaw)

    poses_front: list[tuple[float, float, float]] = []
    segment_poses: list[list[tuple[float, float, float]]] | None = None
    steer_hist: list[float] = []
    idx = 0
    sat_count = 0
    current_steer_deg = 0.0

    arts = []
    if vehicle is not None:
        getter = getattr(vehicle, "_art_list", None)
        if callable(getter):
            arts = list(getter() or [])
        else:
            arts = list(getattr(vehicle, "articulation_positions_m", None) or [])
            if not arts and getattr(vehicle, "articulation_longitudinal_m", None) is not None:
                arts = [vehicle.articulation_longitudinal_m]
    has_articulation = bool(arts)
    num_segments = len(arts) + 1 if arts else 0
    if vehicle is not None and hasattr(vehicle, "num_segments") and arts:
        num_segments = max(num_segments, int(vehicle.num_segments()))
    # Rear-most longitudinal position (for last segment)
    rear_most_long = (
        min((a.longitudinal_pos for a in vehicle.axles), default=arts[-1] - 2.0)
        if vehicle and arts else -2.0
    )
    # Previous articulation positions per segment (for stable heading computation)
    prev_art_x: list[float] = [0.0] * max(1, len(arts))
    prev_art_y: list[float] = [0.0] * max(1, len(arts))
    passive_axle = _passive_axle_longs(vehicle, num_segments) if has_articulation else None

    # Rate limiting: max change per step (deg)
    if not stop_lock_enabled and speed_m_per_s > 1e-6:
        dt_per_step = step_m / speed_m_per_s
        max_delta_deg_per_step = rate_of_turn_deg_per_s * dt_per_step
    else:
        dt_per_step = step_m / max(speed_m_per_s, 1e-6)
        max_delta_deg_per_step = float("inf")  # No rate limit when stop_lock enabled

    # PID controller for lateral error
    pid = PIDController(pid_kp, pid_ki, pid_kd) if pid_enabled else None

    nstep = 0
    while nstep < max_steps:
        nstep += 1
        # Use steering axle (front) position for path tracking so we react as soon as it deviates
        xf = xr + wheelbase_m * math.cos(yaw)
        yf = yr + wheelbase_m * math.sin(yaw)
        idx = _nearest_idx(path_xy, xf, yf, idx)
        lat_err = _lateral_error(path_xy, xf, yf, idx)
        # Adaptive lookahead: when steering node is off path, shorten lookahead to aim back sooner
        if path_recovery_gain > 0:
            effective_lookahead = lookahead_m / (1.0 + path_recovery_gain * abs(lat_err))
            effective_lookahead = max(0.5, min(effective_lookahead, lookahead_m))
        else:
            effective_lookahead = lookahead_m
        target_s = min(total, s[idx] + effective_lookahead)
        j = idx
        while j < len(s) - 1 and s[j] < target_s:
            j += 1
        xt, yt = path_xy[j]

        # Pure pursuit: aim at target from rear axle (curvature from rear axle to target)
        dx, dy = xt - xr, yt - yr
        alpha = math.atan2(dy, dx) - yaw
        # wrap to [-pi, pi]
        alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
        k_cmd = 2.0 * math.sin(alpha) / max(effective_lookahead, 1e-6)
        steer_cmd_rad = math.atan(wheelbase_m * k_cmd)
        steer_cmd_deg = math.degrees(steer_cmd_rad)

        # PID correction for lateral error (steering axle)
        if pid is not None:
            pid_correction_deg = pid.update(lat_err, dt_per_step)
            steer_cmd_deg += pid_correction_deg

        # Apply steering limits
        if abs(steer_cmd_deg) > max_steer_deg:
            sat_count += 1
            steer_cmd_deg = max_steer_deg if steer_cmd_deg > 0 else -max_steer_deg

        # Apply rate limiting if stop_lock is off
        if not stop_lock_enabled:
            delta_deg = steer_cmd_deg - current_steer_deg
            if abs(delta_deg) > max_delta_deg_per_step:
                delta_deg = max_delta_deg_per_step if delta_deg > 0 else -max_delta_deg_per_step
            steer_deg = current_steer_deg + delta_deg
            current_steer_deg = steer_deg
        else:
            steer_deg = steer_cmd_deg
            current_steer_deg = steer_deg

        steer_rad = math.radians(steer_deg)
        k_curv = math.tan(steer_rad) / wheelbase_m
        xr0, yr0, yaw0 = xr, yr, yaw
        ds = step_m

        def _apply_ds(ds_use: float) -> tuple[float, float, float]:
            yaw_n = yaw0 + ds_use * k_curv
            xr_n = xr0 + ds_use * math.cos(yaw_n)
            yr_n = yr0 + ds_use * math.sin(yaw_n)
            xf_n = xr_n + wheelbase_m * math.cos(yaw_n)
            yf_n = yr_n + wheelbase_m * math.sin(yaw_n)
            return xr_n, yr_n, yaw_n, xf_n, yf_n

        xr, yr, yaw, xf, yf = _apply_ds(ds)
        row = None
        npx, npy = prev_art_x, prev_art_y
        if has_articulation and num_segments >= 1:
            if segment_poses is None:
                segment_poses = []
            row, npx, npy = _advance_segments(
                vehicle,
                xf,
                yf,
                yaw,
                arts,
                num_segments,
                rear_most_long,
                path_xy,
                idx,
                segment_poses,
                prev_art_x,
                prev_art_y,
                passive_axle_long=passive_axle,
            )
            prev_row = segment_poses[-1] if segment_poses else None
            fac = _slowest_unit_factor(
                vehicle,
                prev_row,
                row,
                ds,
                speed_m_per_s,
                rate_of_turn_deg_per_s,
                path_xy,
                idx,
            )
            if fac < 0.999 and prev_row is not None:
                ds = max(step_m * fac, step_m * 0.15)
                xr, yr, yaw, xf, yf = _apply_ds(ds)
                row, npx, npy = _advance_segments(
                    vehicle,
                    xf,
                    yf,
                    yaw,
                    arts,
                    num_segments,
                    rear_most_long,
                    path_xy,
                    idx,
                    segment_poses,
                    prev_art_x,
                    prev_art_y,
                    passive_axle_long=passive_axle,
                )

        poses_front.append((xf, yf, yaw))
        steer_hist.append(steer_deg)
        if has_articulation and num_segments >= 1 and row is not None:
            if segment_poses is None:
                segment_poses = []
            segment_poses.append(row)
            prev_art_x, prev_art_y = npx, npy

        idx_end = _nearest_idx(path_xy, xf, yf, idx)
        if s[idx_end] >= total - 0.5 * step_m and nstep >= 2:
            break

    if sat_count:
        logger.warning(
            "Steering saturated %d/%d steps at ±%.1f°",
            sat_count,
            len(poses_front),
            max_steer_deg,
        )
    return poses_front, steer_hist, segment_poses



# ---------------------------------------------------------------------------
# AutoTURN-style exact tracking
# ---------------------------------------------------------------------------


class _PathTrack:
    """Arc-length parameterised polyline with a smoothly blended tangent."""

    def __init__(self, path: Sequence[tuple[float, float]]):
        pts: list[tuple[float, float]] = []
        for p in path:
            q = (float(p[0]), float(p[1]))
            if not pts or math.hypot(q[0] - pts[-1][0], q[1] - pts[-1][1]) > 1e-9:
                pts.append(q)
        self.pts = pts
        self.s = _cum_dist(pts)
        self.total = self.s[-1] if self.s else 0.0
        n = len(pts)
        seg_h = [
            math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0])
            for i in range(n - 1)
        ]
        # Vertex tangents: bisector of adjacent chords (unwrapped), so the
        # tangent varies continuously instead of stepping at every vertex.
        vt: list[float] = []
        for i in range(n):
            if i == 0:
                vt.append(seg_h[0])
            elif i == n - 1:
                vt.append(_unwrap_angle(seg_h[-1], vt[-1]))
            else:
                a = _unwrap_angle(seg_h[i - 1], vt[-1])
                b = _unwrap_angle(seg_h[i], a)
                vt.append(0.5 * (a + b))
        self.vt = vt

    def _locate(self, s: float) -> tuple[int, float]:
        import bisect

        s = min(max(s, 0.0), self.total)
        i = bisect.bisect_right(self.s, s) - 1
        i = min(max(i, 0), len(self.pts) - 2)
        ds = self.s[i + 1] - self.s[i]
        t = 0.0 if ds < 1e-12 else (s - self.s[i]) / ds
        return i, t

    def point(self, s: float) -> tuple[float, float]:
        i, t = self._locate(s)
        (x0, y0), (x1, y1) = self.pts[i], self.pts[i + 1]
        return x0 + t * (x1 - x0), y0 + t * (y1 - y0)

    def tangent(self, s: float) -> float:
        i, t = self._locate(s)
        a = self.vt[i]
        b = _unwrap_angle(self.vt[i + 1], a)
        return _wrap_pi(a + t * (b - a))

    def project(self, x: float, y: float, s_hint: float, window_m: float = 30.0) -> tuple[float, float]:
        """(arc length, signed lateral offset; + = left) of the nearest point."""
        lo_s, hi_s = s_hint - window_m, s_hint + window_m
        best = (float("inf"), s_hint, 0.0)
        for i in range(len(self.pts) - 1):
            if self.s[i + 1] < lo_s or self.s[i] > hi_s:
                continue
            (x0, y0), (x1, y1) = self.pts[i], self.pts[i + 1]
            dx, dy = x1 - x0, y1 - y0
            l2 = dx * dx + dy * dy
            if l2 < 1e-18:
                continue
            t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / l2))
            px, py = x0 + t * dx, y0 + t * dy
            d2 = (x - px) ** 2 + (y - py) ** 2
            if d2 < best[0]:
                lat = (dx * (y - y0) - dy * (x - x0)) / math.sqrt(l2)
                best = (d2, self.s[i] + t * math.sqrt(l2), lat)
        return best[1], best[2]


def _bicycle_arc(
    xr: float, yr: float, yaw: float, wheelbase: float, steer_rad: float, ds: float
) -> tuple[float, float, float]:
    """Exact rear-axle arc for a constant steer over rear travel ``ds``."""
    k = math.tan(steer_rad) / wheelbase
    if abs(k) < 1e-9:
        return xr + ds * math.cos(yaw), yr + ds * math.sin(yaw), yaw
    yaw_n = yaw + k * ds
    xr_n = xr + (math.sin(yaw_n) - math.sin(yaw)) / k
    yr_n = yr - (math.cos(yaw_n) - math.cos(yaw)) / k
    return xr_n, yr_n, yaw_n


def follow_path_exact(
    path_xy: Sequence[tuple[float, float]],
    wheelbase_m: float,
    step_m: float,
    max_steer_deg: float,
    *,
    stop_lock_enabled: bool = True,
    rate_of_turn_deg_per_s: float = 15.0,
    speed_m_per_s: float = 1.39,
    vehicle=None,
    substep_m: float = 0.05,
    recovery_gain: float = 1.0,
    relock_tol_m: float = 0.005,
    report: dict | None = None,
) -> tuple[list[tuple[float, float, float]], list[float], list[list[tuple[float, float, float]]] | None]:
    """Steering axle stays on the path; everything behind follows by tractrix.

    This is the AutoTURN / Austroads template model: the front axle midpoint
    traces the drawn path exactly, so the steer angle is whatever the
    geometry demands. Where that exceeds full lock (or the steering rate
    limit when ``stop_lock_enabled`` is False) the step is run on the
    saturated bicycle model with a Stanley-style recovery law, and the
    tracker relocks once the axle is back within ``relock_tol_m``.

    ``report`` (optional dict) receives ``off_path_steps``, ``max_offtrack_m``
    and ``first_lock_s`` (chainage where full lock was first needed).
    """
    trk = _PathTrack(path_xy)
    if len(trk.pts) < 2 or trk.total <= 1e-9:
        return [], [], None
    if wheelbase_m <= 1e-6:
        raise ValueError("wheelbase_m must be > 0")
    max_steer = math.radians(max_steer_deg)
    if not stop_lock_enabled and speed_m_per_s > 1e-6:
        rate_per_m = math.radians(rate_of_turn_deg_per_s) / speed_m_per_s
    else:
        rate_per_m = float("inf")

    arts: list[float] = []
    if vehicle is not None and callable(getattr(vehicle, "_art_list", None)):
        arts = list(vehicle._art_list() or [])
    has_art = bool(arts)
    num_segments = 0
    passive_axle: list[float | None] | None = None
    rear_most_long = -2.0
    if has_art:
        num_segments = max(len(arts) + 1, int(vehicle.num_segments()))
        rear_most_long = min((a.longitudinal_pos for a in vehicle.axles), default=arts[-1] - 2.0)
        passive_axle = _passive_axle_longs(vehicle, num_segments)

    s_f = 0.0
    xf, yf = trk.point(0.0)
    yaw = trk.tangent(0.0)
    xr, yr = xf - wheelbase_m * math.cos(yaw), yf - wheelbase_m * math.sin(yaw)
    steer = 0.0
    on_path = True

    poses: list[tuple[float, float, float]] = []
    steer_hist: list[float] = []
    seg_poses: list[list[tuple[float, float, float]]] | None = [] if has_art else None
    prev_ax: list[float] = [0.0] * max(1, len(arts))
    prev_ay: list[float] = [0.0] * max(1, len(arts))
    off_steps = 0
    max_off = 0.0
    first_lock_s: float | None = None
    nsub = max(1, int(math.ceil(step_m / max(substep_m, 1e-3))))
    h = step_m / nsub
    max_steps = int(trk.total / max(step_m, 1e-6) * 4) + 10

    def record() -> None:
        nonlocal prev_ax, prev_ay
        poses.append((xf, yf, yaw))
        steer_hist.append(math.degrees(steer))
        if seg_poses is not None:
            row, npx, npy = _advance_segments(
                vehicle, xf, yf, yaw, arts, num_segments, rear_most_long,
                trk.pts, 0, seg_poses if seg_poses else None, prev_ax, prev_ay,
                passive_axle_long=passive_axle,
            )
            seg_poses.append(row)
            prev_ax, prev_ay = npx, npy

    record()
    for _ in range(max_steps):
        if on_path and s_f >= trk.total - 1e-9:
            break
        off_this_step = False
        for _sub in range(nsub):
            if on_path:
                s_n = min(trk.total, s_f + h)
                if s_n <= s_f + 1e-12:
                    break
                fx, fy = trk.point(s_n)
                yaw_n = _tractrix_heading(yaw, xf, yf, fx, fy, wheelbase_m)
                rx = fx - wheelbase_m * math.cos(yaw_n)
                ry = fy - wheelbase_m * math.sin(yaw_n)
                st_n = _wrap_pi(trk.tangent(s_n) - yaw_n)
                rate_ok = abs(st_n - steer) <= rate_per_m * h * 1.0001 + 1e-9
                if abs(st_n) <= max_steer + 1e-9 and rate_ok:
                    s_f, xf, yf, xr, yr, yaw, steer = s_n, fx, fy, rx, ry, yaw_n, st_n
                    continue
                on_path = False
                if first_lock_s is None:
                    first_lock_s = s_f
            # Saturated / recovering: kinematic bicycle with Stanley steering.
            s_p, lat = trk.project(xf, yf, s_f)
            head_err = _wrap_pi(trk.tangent(s_p) - yaw)
            cmd = head_err - math.atan(recovery_gain * lat)
            cmd = max(-max_steer, min(max_steer, cmd))
            if rate_per_m != float("inf"):
                lim = rate_per_m * h
                cmd = steer + max(-lim, min(lim, cmd - steer))
            steer = cmd
            # Front travel h ⇒ rear travel h·cos(δ).
            xr, yr, yaw = _bicycle_arc(xr, yr, yaw, wheelbase_m, steer, h * math.cos(steer))
            xf, yf = xr + wheelbase_m * math.cos(yaw), yr + wheelbase_m * math.sin(yaw)
            s_f, lat = trk.project(xf, yf, s_p)
            max_off = max(max_off, abs(lat))
            off_this_step = True
            if abs(lat) <= relock_tol_m and s_f < trk.total - h:
                # Relock only if exact tracking is achievable from here;
                # otherwise a saturated axle would creep back by snapping.
                sx, sy = trk.point(s_f)
                yaw_s = _tractrix_heading(yaw, xf, yf, sx, sy, wheelbase_m)
                fx, fy = trk.point(s_f + h)
                yaw_t = _tractrix_heading(yaw_s, sx, sy, fx, fy, wheelbase_m)
                st_t = _wrap_pi(trk.tangent(s_f + h) - yaw_t)
                if (
                    abs(st_t) <= max_steer - 1e-6
                    and abs(st_t - steer) <= rate_per_m * h
                ):
                    xf, yf, yaw = sx, sy, yaw_s
                    xr = xf - wheelbase_m * math.cos(yaw)
                    yr = yf - wheelbase_m * math.sin(yaw)
                    on_path = True
        if off_this_step:
            off_steps += 1
        record()
        if not on_path and s_f >= trk.total - 0.5 * step_m:
            break

    if off_steps:
        logger.warning(
            "Steering axle left the path for %d/%d steps (max %.2f m) — "
            "path is tighter than full lock %.1f°%s",
            off_steps, len(poses), max_off, max_steer_deg,
            "" if first_lock_s is None else f" from ch {first_lock_s:.1f} m",
        )
    if report is not None:
        report.update(
            off_path_steps=off_steps,
            max_offtrack_m=max_off,
            first_lock_s=first_lock_s,
        )
    return poses, steer_hist, seg_poses
