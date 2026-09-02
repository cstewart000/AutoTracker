"""World-space vehicle drawing primitives shared by PNG and DXF output."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Sequence

from .envelope import body_outline_vehicle, transform_outline


@dataclass
class VehiclePrimitives:
    """Drawable parts of a vehicle at one pose (world coordinates)."""

    body_polys: list[list[tuple[float, float]]] = field(default_factory=list)
    wheels: list[list[tuple[float, float]]] = field(default_factory=list)
    wheel_is_steering: list[bool] = field(default_factory=list)
    axles: list[tuple[float, float, bool]] = field(default_factory=list)
    articulations: list[tuple[float, float]] = field(default_factory=list)


def axle_positions_world(
    vehicle,
    steering_axle_x: float,
    steering_axle_y: float,
    heading_rad: float,
    segment_poses_row: Sequence[tuple[float, float, float]] | None = None,
) -> list[tuple[float, float, bool]]:
    """Return (x, y, is_steering) for each axle."""
    axles = []
    for axle in vehicle.axles:
        seg = vehicle.get_segment_for_axle(axle)
        origin_m = vehicle.get_origin_for_segment(seg)
        if segment_poses_row is not None and seg < len(segment_poses_row):
            xo, yo, ho = segment_poses_row[seg]
        else:
            xo, yo, ho = steering_axle_x, steering_axle_y, heading_rad
        ax_rel_x = axle.longitudinal_pos - origin_m
        ax_rel_y = 0.0
        c, s = math.cos(ho), math.sin(ho)
        ax_world_x = xo + ax_rel_x * c - ax_rel_y * s
        ax_world_y = yo + ax_rel_x * s + ax_rel_y * c
        axles.append((ax_world_x, ax_world_y, axle.is_steering))
    return axles


def wheel_centers(
    ax_x: float, ax_y: float, heading_rad: float, track_width: float
) -> tuple[tuple[float, float], tuple[float, float]]:
    """Left and right wheel centers. Vehicle +y is left."""
    half = track_width / 2
    dx = -math.sin(heading_rad) * half
    dy = math.cos(heading_rad) * half
    left = (ax_x + dx, ax_y + dy)
    right = (ax_x - dx, ax_y - dy)
    return left, right


def wheel_corners(
    x: float,
    y: float,
    heading_rad: float,
    steer_rad: float,
    tyre_width: float,
    is_steering: bool,
) -> list[tuple[float, float]]:
    """Closed rectangle corners for one wheel (center at x, y)."""
    wheel_length = tyre_width * 2.0
    wheel_width = tyre_width * 1.2
    wheel_angle = heading_rad + steer_rad if is_steering else heading_rad
    c_wheel, s_wheel = math.cos(wheel_angle), math.sin(wheel_angle)
    corners_rel = [
        (-wheel_length / 2, -wheel_width / 2),
        (wheel_length / 2, -wheel_width / 2),
        (wheel_length / 2, wheel_width / 2),
        (-wheel_length / 2, wheel_width / 2),
    ]
    return [
        (x + cx * c_wheel - cy * s_wheel, y + cx * s_wheel + cy * c_wheel)
        for cx, cy in corners_rel
    ]


def body_segments_world(
    vehicle,
    x: float,
    y: float,
    heading_rad: float,
    segment_poses_row: Sequence[tuple[float, float, float]] | None = None,
) -> list[list[tuple[float, float]]]:
    """Body outline polygons in world coords (one list of points per segment)."""
    if segment_poses_row is None:
        outline = body_outline_vehicle(vehicle, segment_origin_m=0.0)
        return [transform_outline(outline, x, y, heading_rad)]
    out = []
    for seg_idx in range(len(segment_poses_row)):
        xk, yk, hk = segment_poses_row[seg_idx]
        body_k = vehicle.get_body_for_segment(seg_idx)
        origin_m = vehicle.get_origin_for_segment(seg_idx)
        outline = body_outline_vehicle(vehicle, body_k, segment_origin_m=origin_m)
        out.append(transform_outline(outline, xk, yk, hk))
    return out


def vehicle_primitives_at(
    vehicle,
    x: float,
    y: float,
    heading_rad: float,
    *,
    segment_poses_row: Sequence[tuple[float, float, float]] | None = None,
    primary_steer_deg: float = 0.0,
    path_xy: Sequence[tuple[float, float]] | None = None,
) -> VehiclePrimitives:
    """Full vehicle (bodies, wheels, axles, articulations) at one pose."""
    bodies = body_segments_world(vehicle, x, y, heading_rad, segment_poses_row)
    axles = axle_positions_world(vehicle, x, y, heading_rad, segment_poses_row)
    wheels: list[list[tuple[float, float]]] = []
    wheel_steer: list[bool] = []
    for i, (ax_x, ax_y, is_steer) in enumerate(axles):
        axle_obj = vehicle.axles[i]
        seg = vehicle.get_segment_for_axle(axle_obj)
        if segment_poses_row is not None and seg < len(segment_poses_row):
            wheel_heading = segment_poses_row[seg][2]
        else:
            wheel_heading = heading_rad
        axle_steer_deg = vehicle.get_steer_angle_for_axle(i, primary_steer_deg)
        if path_xy is not None and hasattr(vehicle, "path_steer_deg"):
            ps = vehicle.path_steer_deg(i, ax_x, ax_y, wheel_heading, path_xy)
            if ps is not None:
                axle_steer_deg = ps
        wheel_steer_rad = math.radians(axle_steer_deg)
        left, right = wheel_centers(ax_x, ax_y, wheel_heading, axle_obj.track_width)
        for wx, wy in (left, right):
            wheels.append(
                wheel_corners(
                    wx, wy, wheel_heading, wheel_steer_rad, axle_obj.tyre_width, is_steer
                )
            )
            wheel_steer.append(bool(is_steer))
    articulations: list[tuple[float, float]] = []
    if segment_poses_row is not None and len(segment_poses_row) > 1:
        for seg_idx in range(1, len(segment_poses_row)):
            xa, ya, _ = segment_poses_row[seg_idx]
            articulations.append((float(xa), float(ya)))
    return VehiclePrimitives(
        body_polys=bodies,
        wheels=wheels,
        wheel_is_steering=wheel_steer,
        axles=axles,
        articulations=articulations,
    )


def nearest_position_index(
    positions: Sequence[tuple[float, float, float]],
    xy: tuple[float, float],
) -> int:
    """Index of the simulated pose whose steering axle is closest to xy."""
    if not positions:
        return 0
    tx, ty = xy
    best_i = 0
    best_d2 = float("inf")
    for i, (x, y, _h) in enumerate(positions):
        d2 = (x - tx) ** 2 + (y - ty) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    return best_i


def body_centroid(primitives: VehiclePrimitives) -> tuple[float, float] | None:
    pts = [p for poly in primitives.body_polys for p in poly]
    if not pts:
        return None
    return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))


def nearest_body_index(
    positions: Sequence[tuple[float, float, float]],
    xy: tuple[float, float],
    vehicle,
    segment_poses: Sequence[Sequence[tuple[float, float, float]]] | None = None,
) -> int:
    """Index whose vehicle body centroid is closest to xy (falls back to axle)."""
    if not positions or vehicle is None:
        return nearest_position_index(positions, xy)
    tx, ty = xy
    best_i = 0
    best_d2 = float("inf")
    for i, (x, y, h) in enumerate(positions):
        row = segment_poses[i] if segment_poses is not None and i < len(segment_poses) else None
        prims = vehicle_primitives_at(vehicle, x, y, h, segment_poses_row=row)
        c = body_centroid(prims)
        cx, cy = c if c is not None else (x, y)
        d2 = (cx - tx) ** 2 + (cy - ty) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    return best_i
