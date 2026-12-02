"""Signed lateral offset of a steering path before exact tracking."""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass

from .offset_geom import offset_polyline
from .vehicle_width import lateral_half_extent_m

logger = logging.getLogger(__name__)
_EDGE = {"edge", "kerb", "curb", "body", "wheel", "body_edge", "wheel_edge"}
_CENTRE = {"centreline", "centerline", "centre", "center", "steer", ""}


@dataclass
class PathOffset:
    points: list[tuple[float, float]]
    reference: str
    requested_m: float
    steer_shift_m: float
    warning: str
    note: str

    def report_fields(self) -> dict:
        out = {
            "path_reference": self.reference,
            "path_offset_m": self.requested_m,
            "steer_offset_m": self.steer_shift_m,
        }
        if self.note:
            out["path_offset_note"] = self.note
        if self.warning:
            out["path_offset_warning"] = self.warning
        return out

    def report_lines(self) -> list[str]:
        lines = [
            f"Path reference: {self.reference}",
            f"Path offset (m): {self.requested_m:.2f}",
            f"Steer offset (m): {self.steer_shift_m:.2f}",
        ]
        if self.note:
            lines.append(self.note)
        if self.warning:
            lines.append(f"Path offset warning: {self.warning}")
        return lines


def normalise_reference(raw: str | None) -> tuple[str, str]:
    key = (raw or "centreline").strip().lower()
    if key in _EDGE:
        return "edge", ""
    if key in _CENTRE:
        return "centreline", ""
    return "centreline", f"Unknown path reference '{raw}'; using centreline."


def apply_path_offset(points, offset_m, reference, vehicle=None) -> PathOffset:
    """Shift a plan path. Positive ``offset_m`` is left of the direction of travel.

    ``centreline`` moves the steer path by ``offset_m``. ``edge`` treats the
    line as a kerb or body/wheel edge and adds the vehicle half-width.
    """
    ref, ref_warn = normalise_reference(reference)
    requested = float(offset_m or 0.0)
    warns = [ref_warn] if ref_warn else []
    if abs(requested) > 30.0:
        warns.append(f"Offset {requested:.2f} m is outside ±30 m and was clamped.")
        requested = math.copysign(30.0, requested)
    half = lateral_half_extent_m(vehicle)
    if ref == "edge" and half < 1e-6:
        half = 1.25
        warns.append("No vehicle width for an edge path; assumed 2.50 m overall width.")
    side = 1.0 if requested >= 0.0 else -1.0
    shift = requested if ref != "edge" else side * (abs(requested) + half)
    pts = [(float(p[0]), float(p[1])) for p in points]
    note = ""
    applied = 0.0
    if abs(shift) >= 1e-9 and len(pts) >= 2:
        pts, geom_warns, did = offset_polyline(pts, shift)
        warns.extend(geom_warns)
        if did:
            applied = shift
    if ref == "edge" and abs(applied) >= 1e-9:
        which = "left" if applied >= 0 else "right"
        note = (
            f"Path is a kerb or body edge. Steer reference is {abs(applied):.2f} m "
            f"to the {which} ({abs(requested):.2f} m clearance + {half:.2f} m "
            "to the body or wheel edge)."
        )
    warning = "; ".join(w for w in warns if w)
    logger.info(
        "Path offset: reference=%s requested=%.3f m steer_shift=%.3f m points=%d",
        ref, requested, applied, len(pts),
    )
    if note:
        logger.info("Path offset: %s", note)
    return PathOffset(pts, ref, requested, applied, warning, note)
