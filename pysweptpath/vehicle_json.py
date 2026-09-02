"""Vehicle JSON (editor) ↔ Vehicle dataclass conversion."""

from __future__ import annotations

from typing import Any

from .vehicle import Axle, Body, Joint, SteeringGroup, Vehicle, VerticalProfile, normalize_joint_type


def body_to_dict(b: Body) -> dict[str, Any]:
    d: dict[str, Any] = {
        "width": float(b.width),
        "front_overhang": float(b.front_overhang),
        "rear_overhang": float(b.rear_overhang),
    }
    if b.front_longitudinal_pos is not None:
        d["front_longitudinal"] = float(b.front_longitudinal_pos)
    if b.rear_longitudinal_pos is not None:
        d["rear_longitudinal"] = float(b.rear_longitudinal_pos)
    if b.polygon:
        d["polygon"] = [[float(x), float(y)] for x, y in b.polygon]
    if getattr(b, "profile_polygon", None):
        d["profile_polygon"] = [[float(x), float(z)] for x, z in b.profile_polygon]
    if getattr(b, "role", None):
        d["role"] = str(b.role)
    if getattr(b, "hitch_end", None):
        d["hitch_end"] = str(b.hitch_end)
    if getattr(b, "self_propelled", False):
        d["self_propelled"] = True
    return d


def body_from_dict(d: dict[str, Any] | None) -> Body:
    if not d:
        return Body(width=2.6, front_overhang=1.2, rear_overhang=2.1)
    poly = d.get("polygon")
    polygon = None
    if poly and len(poly) >= 2:
        polygon = [(float(p[0]), float(p[1])) for p in poly]
    fl = d.get("front_longitudinal")
    rl = d.get("rear_longitudinal")
    ppoly = d.get("profile_polygon")
    profile_polygon = None
    if ppoly and len(ppoly) >= 3:
        profile_polygon = [(float(p[0]), float(p[1])) for p in ppoly]
    role = d.get("role")
    role_s = str(role).strip().lower() if role else None
    if role_s in ("link", "rod"):
        role_s = "linkage"
    elif role_s in ("rigid", "body"):
        role_s = "rigid_body"
    hitch = d.get("hitch_end")
    hitch_s = str(hitch).strip().lower() if hitch else None
    if hitch_s not in ("front", "rear"):
        hitch_s = None
    sp = d.get("self_propelled")
    self_propelled = sp is True or str(sp or "").strip().lower() in ("true", "1", "yes", "on")
    return Body(
        width=float(d.get("width", 2.6)),
        front_overhang=float(d.get("front_overhang", 1.2)),
        rear_overhang=float(d.get("rear_overhang", 2.1)),
        front_longitudinal_pos=float(fl) if fl is not None else None,
        rear_longitudinal_pos=float(rl) if rl is not None else None,
        polygon=polygon,
        profile_polygon=profile_polygon,
        role=role_s,
        hitch_end=hitch_s,
        self_propelled=self_propelled,
    )


def vehicle_to_dict(v: Vehicle) -> dict[str, Any]:
    """Serialize vehicle for the web editor."""
    axles = []
    for a in v.axles:
        ax: dict[str, Any] = {
            "index": a.index,
            "longitudinal_pos": float(a.longitudinal_pos),
            "is_steering": bool(a.is_steering),
            "track_width": float(a.track_width),
            "tyre_width": float(a.tyre_width),
        }
        if a.max_steer_angle_deg is not None:
            ax["max_steer_angle_deg"] = float(a.max_steer_angle_deg)
        if a.steering_group_id is not None:
            ax["steering_group"] = int(a.steering_group_id)
        axles.append(ax)

    arts = list(v.articulation_positions_m) if v.articulation_positions_m else []
    if not arts and v.articulation_longitudinal_m is not None:
        arts = [float(v.articulation_longitudinal_m)]
    joints = list(getattr(v, "joints", None) or [])
    if not joints and arts:
        joints = [Joint(longitudinal_pos=float(p), type="hinge") for p in arts]

    out: dict[str, Any] = {
        "name": v.name,
        "version": v.version or "1.0",
        "body": body_to_dict(v.body),
        "axles": axles,
        "articulation_positions_m": [float(a) for a in arts],
        "joints": [
            {"longitudinal_pos": float(j.longitudinal_pos), "type": j.type}
            for j in joints
        ],
    }
    if v.front_body is not None:
        out["front_body"] = body_to_dict(v.front_body)
    if v.rear_body is not None:
        out["rear_body"] = body_to_dict(v.rear_body)
    if v.body_segments:
        out["body_segments"] = [body_to_dict(b) for b in v.body_segments]
    if v.steering_groups:
        out["steering_groups"] = [
            {
                "id": int(g.id),
                "role": g.role,
                **({"ref": int(g.ref)} if g.ref is not None else {}),
                **({"inverse": True} if g.inverse else {}),
            }
            for g in v.steering_groups
        ]
    vp = v.vertical
    if vp is not None:
        out["vertical"] = {
            "wheel_radius_m": float(vp.wheel_radius_m),
            "ground_clearance_m": float(vp.ground_clearance_m),
            "body_depth_m": float(vp.body_depth_m),
            "trailer_tangent_window_m": float(vp.trailer_tangent_window_m),
            "body_height_m": float(getattr(vp, "body_height_m", 2.8) or 2.8),
        }

    # Editor convenience: overall dimensions
    xs = [a.longitudinal_pos for a in v.axles]
    if v.body.front_longitudinal_pos is not None:
        xs.append(v.body.front_longitudinal_pos)
    if v.body.rear_longitudinal_pos is not None:
        xs.append(v.body.rear_longitudinal_pos)
    if not xs:
        xs = [0.0]
    out["meta"] = {
        "x_min": min(xs) - float(v.body.rear_overhang or 0),
        "x_max": max(xs) + float(v.body.front_overhang or 0),
        "width": float(v.body.width),
        "num_axles": len(v.axles),
        "articulated": bool(arts),
    }
    return out


def vehicle_from_dict(data: dict[str, Any]) -> Vehicle:
    """Build Vehicle from editor JSON. Validates basics."""
    if not isinstance(data, dict):
        raise ValueError("Vehicle payload must be an object")
    name = str(data.get("name") or "Custom vehicle")
    version = str(data.get("version") or "1.0")
    body = body_from_dict(data.get("body") if isinstance(data.get("body"), dict) else data)

    # Allow flat width/overhangs at top level (simple editor form)
    if "body" not in data and ("width" in data or "front_overhang" in data):
        body = Body(
            width=float(data.get("width", body.width)),
            front_overhang=float(data.get("front_overhang", body.front_overhang)),
            rear_overhang=float(data.get("rear_overhang", body.rear_overhang)),
            front_longitudinal_pos=body.front_longitudinal_pos,
            rear_longitudinal_pos=body.rear_longitudinal_pos,
            polygon=body.polygon,
        )

    raw_axles = data.get("axles") or []
    if not raw_axles:
        raise ValueError("Vehicle needs at least one axle")
    axles: list[Axle] = []
    for i, a in enumerate(raw_axles):
        axles.append(
            Axle(
                index=int(a.get("index", i)),
                longitudinal_pos=float(a.get("longitudinal_pos", 0.0)),
                is_steering=bool(a.get("is_steering", i == 0)),
                track_width=float(a.get("track_width", 2.05)),
                tyre_width=float(a.get("tyre_width", 0.35)),
                max_steer_angle_deg=(
                    float(a["max_steer_angle_deg"])
                    if a.get("max_steer_angle_deg") is not None
                    else None
                ),
                steering_group_id=(
                    int(a["steering_group"])
                    if a.get("steering_group") is not None
                    else None
                ),
            )
        )
    # Ensure at least one steering axle
    if not any(a.is_steering for a in axles):
        axles[0].is_steering = True

    arts = [float(x) for x in (data.get("articulation_positions_m") or [])]
    if not arts and data.get("articulation_longitudinal_m") is not None:
        arts = [float(data["articulation_longitudinal_m"])]
    joints_raw = data.get("joints") or []
    joints = []
    if joints_raw:
        for j in joints_raw:
            if isinstance(j, dict):
                pos = float(j.get("longitudinal_pos", j.get("pos", 0.0)))
                joints.append(Joint(longitudinal_pos=pos, type=normalize_joint_type(j.get("type"))))
            else:
                joints.append(Joint(longitudinal_pos=float(j), type="hinge"))
        if not arts:
            arts = [j.longitudinal_pos for j in joints]
    elif arts:
        joints = [Joint(longitudinal_pos=p, type="hinge") for p in arts]
    art_single = arts[0] if len(arts) == 1 else None

    front_body = body_from_dict(data.get("front_body")) if data.get("front_body") else None
    rear_body = body_from_dict(data.get("rear_body")) if data.get("rear_body") else None
    segs_raw = data.get("body_segments")
    body_segments = None
    if segs_raw:
        body_segments = [body_from_dict(s) for s in segs_raw]

    steering_groups = None
    sg_raw = data.get("steering_groups")
    if sg_raw:
        steering_groups = []
        for g in sg_raw:
            if not isinstance(g, dict):
                continue
            ref = g.get("ref")
            steering_groups.append(
                SteeringGroup(
                    id=int(g.get("id", 0)),
                    role=str(g.get("role") or "primary"),
                    ref=int(ref) if ref is not None else None,
                    inverse=bool(g.get("inverse")),
                )
            )

    vertical = None
    if isinstance(data.get("vertical"), dict):
        vd = data["vertical"]
        vertical = VerticalProfile(
            wheel_radius_m=float(vd.get("wheel_radius_m", 0.45)),
            ground_clearance_m=float(vd.get("ground_clearance_m", 0.25)),
            body_depth_m=float(vd.get("body_depth_m", 0.35)),
            trailer_tangent_window_m=float(vd.get("trailer_tangent_window_m", 4.0)),
            body_height_m=float(vd.get("body_height_m", 2.8)),
        )

    v = Vehicle(
        name=name,
        version=version,
        body=body,
        axles=axles,
        articulation_longitudinal_m=art_single,
        articulation_positions_m=arts,
        joints=joints,
        front_body=front_body,
        rear_body=rear_body,
        body_segments=body_segments,
        steering_groups=steering_groups,
        vertical=vertical,
    )
    if v.body_segments or (v.front_body and v.rear_body):
        from .vehicle import _build_segments_from_legacy

        v.segments = _build_segments_from_legacy(v)
    return v


def editor_outline(v: Vehicle) -> dict[str, Any]:
    """Plan-view geometry for canvas (vehicle frame: x forward, y left)."""
    from .envelope import body_outline_vehicle

    bodies = []
    n = v.num_segments()
    for seg in range(n):
        body = v.get_body_for_segment(seg)
        origin = v.get_origin_for_segment(seg)
        outline = body_outline_vehicle(v, body, segment_origin_m=origin)
        # Convert segment-local to global vehicle frame
        global_pts = [(x + origin, y) for x, y in outline]
        bodies.append({"segment": seg, "outline": global_pts, "origin_m": origin})

    axles = [
        {
            "index": a.index,
            "x": a.longitudinal_pos,
            "track_width": a.track_width,
            "is_steering": a.is_steering,
            "tyre_width": a.tyre_width,
            "segment": int(v.get_segment_for_axle(a)),
        }
        for a in v.axles
    ]
    arts = list(v.articulation_positions_m) if v.articulation_positions_m else []
    if not arts and v.articulation_longitudinal_m is not None:
        arts = [v.articulation_longitudinal_m]
    joints = [
        {"longitudinal_pos": float(j.longitudinal_pos), "type": j.type}
        for j in (getattr(v, "joints", None) or [])
    ]
    return {
        "name": v.name,
        "bodies": bodies,
        "axles": axles,
        "articulations": arts,
        "joints": joints,
        "profile": editor_profile(v),
    }


def editor_profile(v: Vehicle) -> dict[str, Any]:
    """Side elevation (x forward, z up) for the library profile canvas."""
    from .vehicle import VerticalProfile

    vp = v.vertical if v.vertical is not None else VerticalProfile()
    r = float(vp.wheel_radius_m)
    gc = float(vp.ground_clearance_m)
    # Body sits on the axle line by default (z = wheel centre).
    sill = r
    default_h = float(getattr(vp, "body_height_m", 2.8) or 2.8)
    wheels = [
        {
            "x": float(a.longitudinal_pos),
            "r": r,
            "is_steering": bool(a.is_steering),
            "tyre_width": float(a.tyre_width),
        }
        for a in v.axles
    ]
    bodies = []
    n = v.num_segments()
    for seg in range(n):
        body = v.get_body_for_segment(seg)
        origin = v.get_origin_for_segment(seg)
        fl = body.front_longitudinal_pos
        rl = body.rear_longitudinal_pos
        if fl is None:
            fl = origin + float(body.front_overhang or 0.0)
        if rl is None:
            rl = origin - float(body.rear_overhang or 0.0)
        top = default_h
        if seg == 0:
            top = min(default_h, 3.2)
        elif body.width >= 4.5:
            top = max(default_h, 3.2)
        bodies.append(
            {
                "segment": seg,
                "x0": float(min(rl, fl)),
                "x1": float(max(rl, fl)),
                "z0": float(sill),
                "z1": float(top),
                "width": float(body.width),
            }
        )
    hitch = [{"x": float(p), "z": r} for p in v._art_list()]
    return {
        "wheels": wheels,
        "bodies": bodies,
        "hitch": hitch,
        "ground_z": 0.0,
        "wheel_radius_m": r,
        "ground_clearance_m": gc,
        "body_height_m": default_h,
    }
