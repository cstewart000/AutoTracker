"""Vehicle XML loader and dataclass. See PDR §3.1."""

import logging
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

logger = logging.getLogger(__name__)


def _write_body_fields(parent: ET.Element, b: "Body", polygon_origin: str = "segment") -> None:
    ET.SubElement(parent, "width").text = str(b.width)
    if (
        getattr(b, "front_longitudinal_pos", None) is not None
        and getattr(b, "rear_longitudinal_pos", None) is not None
    ):
        ET.SubElement(parent, "front_longitudinal").text = str(b.front_longitudinal_pos)
        ET.SubElement(parent, "rear_longitudinal").text = str(b.rear_longitudinal_pos)
    else:
        ET.SubElement(parent, "front_overhang").text = str(b.front_overhang)
        ET.SubElement(parent, "rear_overhang").text = str(b.rear_overhang)
    if b.polygon:
        poly = ET.SubElement(parent, "polygon", origin=polygon_origin)
        for x, y in b.polygon:
            ET.SubElement(poly, "point", x=str(x), y=str(y))
    if getattr(b, "profile_polygon", None):
        ppoly = ET.SubElement(parent, "profile_polygon")
        for x, z in b.profile_polygon:
            ET.SubElement(ppoly, "point", x=str(x), z=str(z))


def _segment_xml_attrs(idx: int, b: "Body") -> dict[str, str]:
    attrs = {"index": str(idx)}
    role = getattr(b, "role", None)
    if role:
        attrs["role"] = str(role)
    hitch_end = getattr(b, "hitch_end", None)
    if hitch_end:
        attrs["hitch_end"] = str(hitch_end)
    if getattr(b, "self_propelled", False):
        attrs["self_propelled"] = "true"
    return attrs


def write_vehicle(vehicle: "Vehicle", path: str | Path) -> None:
    """Write vehicle to XML file (PDR §3.1 format)."""
    path = Path(path)
    existing_meta = None
    if path.is_file():
        try:
            existing_meta = ET.parse(path).getroot().find("metadata")
        except ET.ParseError:
            existing_meta = None
    root = ET.Element("vehicle", name=vehicle.name, version=vehicle.version)
    if existing_meta is not None:
        from copy import deepcopy

        root.append(deepcopy(existing_meta))
    else:
        meta = ET.SubElement(root, "metadata")
        ET.SubElement(meta, "source").text = "pySweptPath"
        ET.SubElement(meta, "units").text = "metres"
    arts = getattr(vehicle, "articulation_positions_m", None) or (
        [vehicle.articulation_longitudinal_m] if vehicle.articulation_longitudinal_m is not None else []
    )
    segs = getattr(vehicle, "body_segments", None)
    if segs:
        segments_el = ET.SubElement(root, "body_segments")
        for idx, b in enumerate(segs):
            seg_el = ET.SubElement(segments_el, "segment", **_segment_xml_attrs(idx, b))
            _write_body_fields(seg_el, b, polygon_origin="segment")
    elif arts and (vehicle.front_body or vehicle.rear_body):
        segments_el = ET.SubElement(root, "body_segments")
        if vehicle.front_body:
            front_el = ET.SubElement(segments_el, "front")
            _write_body_fields(front_el, vehicle.front_body, polygon_origin="steering_axle")
        if vehicle.rear_body:
            rear_el = ET.SubElement(segments_el, "rear")
            _write_body_fields(rear_el, vehicle.rear_body, polygon_origin="articulation")
    else:
        body_el = ET.SubElement(root, "body")
        _write_body_fields(body_el, vehicle.body, polygon_origin="steering_axle")
    axles_el = ET.SubElement(root, "axles")
    for i, a in enumerate(vehicle.axles):
        ax = ET.SubElement(axles_el, "axle", index=str(i))
        ET.SubElement(ax, "longitudinal_pos").text = str(a.longitudinal_pos)
        ET.SubElement(ax, "is_steering").text = "true" if a.is_steering else "false"
        ET.SubElement(ax, "track_width").text = str(a.track_width)
        ET.SubElement(ax, "tyre_width").text = str(a.tyre_width)
        if a.max_steer_angle_deg is not None:
            ET.SubElement(ax, "max_steer_angle_deg").text = str(a.max_steer_angle_deg)
        if getattr(a, "steering_group_id", None) is not None:
            ET.SubElement(ax, "steering_group").text = str(a.steering_group_id)
    if getattr(vehicle, "steering_groups", None):
        sg_el = ET.SubElement(root, "steering_groups")
        for g in vehicle.steering_groups:
            gr = ET.SubElement(sg_el, "group", id=str(g.id), role=g.role)
            if g.ref is not None:
                gr.set("ref", str(g.ref))
            if g.inverse:
                gr.set("inverse", "true")
    joints = getattr(vehicle, "joints", None) or []
    if joints:
        arts_el = ET.SubElement(root, "articulations")
        for j in joints:
            el = ET.SubElement(arts_el, "longitudinal_pos")
            el.text = str(j.longitudinal_pos)
            if j.type and j.type != "hinge":
                el.set("type", j.type)
    elif getattr(vehicle, "articulation_positions_m", None):
        arts_el = ET.SubElement(root, "articulations")
        for pos in vehicle.articulation_positions_m:
            ET.SubElement(arts_el, "longitudinal_pos").text = str(pos)
    elif getattr(vehicle, "articulation_longitudinal_m", None) is not None:
        art = ET.SubElement(root, "articulation")
        ET.SubElement(art, "longitudinal_pos").text = str(vehicle.articulation_longitudinal_m)
    vp = getattr(vehicle, "vertical", None)
    if vp is not None:
        vp_el = ET.SubElement(root, "vertical_profile")
        ET.SubElement(vp_el, "wheel_radius_m").text = str(vp.wheel_radius_m)
        ET.SubElement(vp_el, "ground_clearance_m").text = str(vp.ground_clearance_m)
        ET.SubElement(vp_el, "body_depth_m").text = str(vp.body_depth_m)
        ET.SubElement(vp_el, "trailer_tangent_window_m").text = str(vp.trailer_tangent_window_m)
        ET.SubElement(vp_el, "body_height_m").text = str(getattr(vp, "body_height_m", 2.8) or 2.8)
    tree = ET.ElementTree(root)
    ET.indent(tree, space="  ")
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tree.write(tmp, encoding="utf-8", xml_declaration=True, default_namespace=None)
    tmp.replace(path)
    logger.info("Wrote vehicle to %s", path)


@dataclass
class SteeringGroup:
    """Steering group: primary (tracks path), subordinate (follows a primary), or path (axle tracks the line)."""
    id: int  # group id, used in axle steering_group
    role: str  # "primary" | "subordinate" | "path"
    ref: int | None = None  # for subordinate: primary group id
    inverse: bool = False  # for subordinate: steer opposite to primary


@dataclass
class Axle:
    index: int
    longitudinal_pos: float  # m, 0 = steering axle
    is_steering: bool
    track_width: float  # m
    tyre_width: float = 0.35
    max_steer_angle_deg: float | None = None
    steering_group_id: int | None = None  # which steering group (default 0 = primary)


@dataclass
class VerticalProfile:
    """Longitudinal profile / vertical-plane simulation (chainage vs elevation)."""
    wheel_radius_m: float = 0.45  # tyre outer radius (m)
    ground_clearance_m: float = 0.25  # min required chord–terrain margin (m)
    body_depth_m: float = 0.35  # body sill below wheel-centre line for drawing (m)
    trailer_tangent_window_m: float = 4.0  # secant half-width at central axle — smooth pitch (no vertex snap)
    body_height_m: float = 2.80  # overall body top above ground for library profile view


@dataclass
class Body:
    width: float
    front_overhang: float = 0.0  # fallback when longitudinal not set
    rear_overhang: float = 0.0
    front_longitudinal_pos: float | None = None  # same frame as axles (0 = steering)
    rear_longitudinal_pos: float | None = None
    polygon: list[tuple[float, float]] | None = None  # (x,y) rel to segment origin
    profile_polygon: list[tuple[float, float]] | None = None  # (x, z) vehicle frame, z up
    role: str | None = None  # "linkage" | "rigid_body" (editor)
    hitch_end: str | None = None  # "front" | "rear" — which end of a linkage articulates
    self_propelled: bool = False  # powered trailer: can crab / swing off a towed chord


@dataclass
class Joint:
    """Connection between two body segments, at a longitudinal station (m).

    type:
      hinge — conventional trailer pivot (default)
      rigid — bolted / beam-set: child heading locked to parent
      link  — rigid rod of fixed length; both ends may rotate (turntable beam)
      turntable — pin on a trailer deck; child heading is independent of the beam
    """

    longitudinal_pos: float
    type: str = "hinge"


def normalize_joint_type(raw: str | None) -> str:
    t = (raw or "hinge").strip().lower()
    if t in ("rigid", "locked", "fixed", "bolt"):
        return "rigid"
    if t in ("link", "rod", "beam", "bar"):
        return "link"
    if t in ("turntable", "fifth", "kingpin", "slew"):
        return "turntable"
    return "hinge"


@dataclass
class Segment:
    """A vehicle segment: axles and a body. Body can extend beyond articulations and overlap other segments."""
    axles: list[Axle]  # axles in this segment (longitudinal_pos in global vehicle coords)
    body: Body  # body attached to this segment (extents in global longitudinal coords)


@dataclass
class Vehicle:
    name: str
    version: str
    body: Body  # Default/legacy body (used if no segments defined)
    axles: list[Axle] = field(default_factory=list)
    articulation_longitudinal_m: float | None = None  # first/legacy single pivot (backward compat)
    articulation_positions_m: list[float] = field(default_factory=list)  # all pivots front-to-rear (e.g. [-3.8, -10.8])
    joints: list[Joint] = field(default_factory=list)  # typed connections; positions match articulation_positions_m
    front_body: Body | None = None  # Front segment (single articulation)
    rear_body: Body | None = None   # Rear segment (single articulation)
    body_segments: list[Body] | None = None  # N+1 segments for N articulations (multi-articulation)
    steering_groups: list[SteeringGroup] | None = None  # primary/subordinate steering groups
    segments: list[Segment] | None = None  # segment-based view: each segment has axles + body (optional)
    vertical: VerticalProfile | None = None  # optional profile-mode geometry

    @property
    def steering_axle(self) -> Axle | None:
        """First steering axle in a primary group (or first steering axle if no groups)."""
        groups = self.steering_groups or []
        primary_ids = {g.id for g in groups if g.role == "primary"}
        for a in self.axles:
            if not a.is_steering:
                continue
            gid = a.steering_group_id if a.steering_group_id is not None else 0
            if not groups or gid in primary_ids:
                return a
        for a in self.axles:
            if a.is_steering:
                return a
        return None

    def _steering_group_by_id(self, gid: int) -> SteeringGroup | None:
        for g in self.steering_groups or []:
            if g.id == gid:
                return g
        return None

    def get_steer_angle_for_axle(self, axle_index: int, primary_steer_deg: float) -> float:
        """Steer angle (deg) for this axle given primary group steer. Non-steering axles return 0."""
        if axle_index < 0 or axle_index >= len(self.axles):
            return 0.0
        axle = self.axles[axle_index]
        if not axle.is_steering:
            return 0.0
        gid = axle.steering_group_id if axle.steering_group_id is not None else 0
        group = self._steering_group_by_id(gid)
        if group is None:
            return primary_steer_deg  # default: same as primary
        if group.role == "path":
            return 0.0  # independent; use path_steer_deg() with pose + path
        if group.role == "primary":
            return primary_steer_deg
        if group.inverse:
            return -primary_steer_deg
        return primary_steer_deg

    def path_steer_deg(
        self,
        axle_index: int,
        wx: float,
        wy: float,
        heading_rad: float,
        path_xy,
        lookahead_m: float = 4.0,
    ) -> float | None:
        """Steer this axle toward the target line, or None if it is not a path group.

        Front and rear groups on the same trailer compute independently, so they
        crab (same sign) when the body is offset parallel to the line and
        counter-steer (opposite signs) when it is rotated across the line.
        """
        if axle_index < 0 or axle_index >= len(self.axles):
            return None
        axle = self.axles[axle_index]
        if not axle.is_steering:
            return None
        gid = axle.steering_group_id if axle.steering_group_id is not None else 0
        group = self._steering_group_by_id(gid)
        if group is None or (group.role or "").strip().lower() != "path":
            return None
        from .path_follow import steer_toward_path

        max_deg = float(axle.max_steer_angle_deg if axle.max_steer_angle_deg is not None else 35.0)
        return steer_toward_path(
            path_xy, wx, wy, heading_rad, lookahead_m=lookahead_m, max_deg=max_deg
        )

    def _art_list(self) -> list[float]:
        """Canonical list of articulation positions (front to rear)."""
        if self.joints:
            return [j.longitudinal_pos for j in self.joints]
        if self.articulation_positions_m:
            return self.articulation_positions_m
        if self.articulation_longitudinal_m is not None:
            return [self.articulation_longitudinal_m]
        return []

    def joint_type(self, index: int) -> str:
        """Type of the joint in front of segment index+1 (hinge, rigid, or link)."""
        if self.joints and 0 <= index < len(self.joints):
            return normalize_joint_type(self.joints[index].type)
        return "hinge"

    def num_segments(self) -> int:
        """Number of body/pose segments (1 + number of articulations)."""
        if self.segments:
            return len(self.segments)
        n = len(self._art_list())
        return max(1, n + 1) if n else 1

    def get_segment_for_axle(self, axle: Axle) -> int:
        """Segment index (0=front) for this axle."""
        if self.segments:
            for i, seg in enumerate(self.segments):
                if axle in seg.axles:
                    return i
            return 0
        return _segment_index_for_pos(
            axle.longitudinal_pos, self._art_list(), self.body_segments
        )

    def get_origin_for_segment(self, seg: int) -> float:
        """Longitudinal origin (m) for segment seg. Segment 0 = 0, segment k = arts[k-1]."""
        arts = self._art_list()
        if seg <= 0 or not arts:
            return 0.0
        if seg <= len(arts):
            return arts[seg - 1]
        return arts[-1]

    def get_body_for_segment(self, seg: int) -> Body:
        """Body for segment seg. Uses segments[seg].body when segments set, else body_segments/front_body/rear_body."""
        if self.segments and 0 <= seg < len(self.segments):
            return self.segments[seg].body
        if self.body_segments and 0 <= seg < len(self.body_segments):
            return self.body_segments[seg]
        arts = self._art_list()
        if len(arts) == 1:
            return self.front_body if seg == 0 and self.front_body else (self.rear_body if seg == 1 and self.rear_body else self.body)
        return self.body

    def get_body_for_axle(self, axle: Axle) -> Body:
        """Return the body segment that should be used for a given axle."""
        return self.get_body_for_segment(self.get_segment_for_axle(axle))

    def effective_axle_long(self, seg: int, group_gap_m: float = 2.5) -> float | None:
        """Longitudinal station of the effective (non-steered) rear axle on ``seg``.

        Closely spaced axles (tandem / tri-axle, gaps <= ``group_gap_m``) roll
        about the centre of the group, which is the effective wheelbase used by
        Austroads AP-G34 templates and AutoTURN. Returns the centre of the
        rearmost such group, or None when the segment has no fixed axles.
        """
        longs = sorted(
            (
                a.longitudinal_pos
                for a in self.axles
                if not a.is_steering and self.get_segment_for_axle(a) == seg
            ),
            reverse=True,
        )
        if not longs:
            return None
        group = [longs[-1]]
        for p in reversed(longs[:-1]):
            if p - group[-1] <= group_gap_m + 1e-9:
                group.append(p)
            else:
                break
        return sum(group) / len(group)

    def design_wheelbase_m(self) -> float:
        """Effective wheelbase of the lead unit: steer axle → fixed-axle group centre."""
        steer = self.steering_axle
        front = steer.longitudinal_pos if steer is not None else 0.0
        seg0 = self.get_segment_for_axle(steer) if steer is not None else 0
        eff = self.effective_axle_long(seg0)
        if eff is not None:
            return max(0.1, front - eff)
        arts = self._art_list()
        if arts:
            return max(0.1, front - arts[0])
        rear = min((a.longitudinal_pos for a in self.axles), default=front - 4.0)
        return max(0.1, front - rear)

    def min_lock_steer_deg(self, fallback: float = 42.0) -> float:
        degs = [
            a.max_steer_angle_deg
            for a in self.axles
            if a.is_steering and a.max_steer_angle_deg is not None
        ]
        return min(degs) if degs else fallback

    def segment_has_steering(self, seg: int) -> bool:
        return any(
            a.is_steering and self.get_segment_for_axle(a) == seg for a in self.axles
        )

    def is_self_propelled(self, seg: int) -> bool:
        """True if this segment can drive itself (crab / swing off a towed chord)."""
        try:
            body = self.get_body_for_segment(seg)
        except Exception:
            return False
        return bool(getattr(body, "self_propelled", False))


def _parse_float(elem: ET.Element | None, default: float = 0.0) -> float:
    if elem is None or elem.text is None:
        return default
    try:
        return float(elem.text.strip())
    except ValueError:
        return default


def _segment_index_for_pos(
    pos: float,
    arts: list[float],
    body_segments: list | None = None,
) -> int:
    """Segment index for an axle at longitudinal position pos.

    Prefer the body that contains the axle (so a turntable at mid-trailer does
    not put the front half of the bogie on the beam). Hitch fallback: an axle
    on the hitch belongs to the child.
    """
    if body_segments:
        hits: list[int] = []
        for i, b in enumerate(body_segments):
            fl = getattr(b, "front_longitudinal_pos", None)
            rl = getattr(b, "rear_longitudinal_pos", None)
            if fl is None or rl is None:
                continue
            lo, hi = (min(fl, rl), max(fl, rl))
            if lo - 1e-6 <= pos <= hi + 1e-6:
                hits.append(i)
        if hits:
            def _score(i: int) -> tuple[int, int]:
                role = (getattr(body_segments[i], "role", None) or "").strip().lower()
                # Trailer decks beat the overlapping beam / linkage.
                prefer = 0 if role in ("linkage", "rigid_body") else 1
                return (prefer, i)

            hits.sort(key=_score)
            return hits[-1]
    if not arts:
        return 0
    for k, a in enumerate(arts):
        if pos > a + 1e-9:
            return k
    return len(arts)


def _build_segments_from_legacy(vehicle: "Vehicle") -> list[Segment]:
    """Build segment list from flat axles + body_segments/front_body/rear_body + articulations."""
    arts = vehicle._art_list()
    num_seg = max(1, len(arts) + 1) if arts else 1
    if vehicle.body_segments:
        num_seg = max(num_seg, len(vehicle.body_segments))
    bodies = vehicle.body_segments
    out: list[Segment] = []
    for seg_idx in range(num_seg):
        seg_axles = [
            a
            for a in vehicle.axles
            if _segment_index_for_pos(a.longitudinal_pos, arts, bodies) == seg_idx
        ]
        body = vehicle.get_body_for_segment(seg_idx)
        out.append(Segment(axles=seg_axles, body=body))
    return out


def load_vehicle(path: str | Path) -> Vehicle:
    path = Path(path)
    logger.info("Loading vehicle from %s", path)
    tree = ET.parse(path)
    root = tree.getroot()
    name = root.get("name", "unknown")
    version = root.get("version", "1.0")

    def _parse_body(elem: ET.Element | None) -> Body | None:
        """Parse body: prefers front_longitudinal/rear_longitudinal (same frame as axles)."""
        if elem is None:
            return None
        width = _parse_float(elem.find("width"), 2.6)
        front_oh = _parse_float(elem.find("front_overhang"), 1.2)
        rear_oh = _parse_float(elem.find("rear_overhang"), 2.1)
        fl, rl = elem.find("front_longitudinal"), elem.find("rear_longitudinal")
        front_long = None
        rear_long = None
        if fl is not None and fl.text:
            try:
                front_long = float(fl.text.strip())
            except ValueError:
                pass
        if rl is not None and rl.text:
            try:
                rear_long = float(rl.text.strip())
            except ValueError:
                pass
        poly_el = elem.find("polygon")
        polygon = None
        if poly_el is not None:
            polygon = []
            for pt in poly_el.findall("point"):
                try:
                    x = float(pt.get("x") or 0)
                    y = float(pt.get("y") or 0)
                except ValueError:
                    continue
                polygon.append((x, y))
        ppoly_el = elem.find("profile_polygon")
        profile_polygon = None
        if ppoly_el is not None:
            profile_polygon = []
            for pt in ppoly_el.findall("point"):
                try:
                    x = float(pt.get("x") or 0)
                    z = float(pt.get("z") or pt.get("y") or 0)
                except ValueError:
                    continue
                profile_polygon.append((x, z))
        role_el = elem.find("role")
        role = (elem.get("role") or (role_el.text if role_el is not None else None) or "").strip().lower() or None
        if role in ("link", "rod"):
            role = "linkage"
        elif role in ("rigid", "body"):
            role = "rigid_body"
        hitch_el = elem.find("hitch_end")
        hitch_end = (
            elem.get("hitch_end") or (hitch_el.text if hitch_el is not None else None) or ""
        ).strip().lower() or None
        if hitch_end not in ("front", "rear"):
            hitch_end = None
        sp_el = elem.find("self_propelled")
        sp_raw = elem.get("self_propelled") or (sp_el.text if sp_el is not None else None)
        self_propelled = str(sp_raw or "").strip().lower() in ("true", "1", "yes", "on")
        return Body(
            width=width,
            front_overhang=front_oh,
            rear_overhang=rear_oh,
            front_longitudinal_pos=front_long,
            rear_longitudinal_pos=rear_long,
            polygon=polygon,
            profile_polygon=profile_polygon,
            role=role,
            hitch_end=hitch_end,
            self_propelled=self_propelled,
        )
    
    # Articulation positions: multiple <articulations> or single <articulation>
    articulation_positions_m: list[float] = []
    joints: list[Joint] = []
    multi_arts_el = root.find("articulations")
    if multi_arts_el is not None:
        for el in multi_arts_el.findall("longitudinal_pos"):
            if el.text:
                try:
                    pos = float(el.text.strip())
                except ValueError:
                    continue
                articulation_positions_m.append(pos)
                joints.append(Joint(longitudinal_pos=pos, type=normalize_joint_type(el.get("type"))))
        for el in multi_arts_el.findall("joint"):
            pos_el = el.find("longitudinal_pos")
            if pos_el is None or not pos_el.text:
                continue
            try:
                pos = float(pos_el.text.strip())
            except ValueError:
                continue
            articulation_positions_m.append(pos)
            joints.append(Joint(longitudinal_pos=pos, type=normalize_joint_type(el.get("type"))))
    art_m = None
    art_el = root.find("articulation/longitudinal_pos")
    if art_el is not None and art_el.text:
        try:
            art_m = float(art_el.text.strip())
        except ValueError:
            pass
    if not articulation_positions_m and art_m is not None:
        articulation_positions_m = [art_m]
        jtype = normalize_joint_type(root.find("articulation").get("type") if root.find("articulation") is not None else None)
        joints = [Joint(longitudinal_pos=art_m, type=jtype)]
    if not joints and articulation_positions_m:
        joints = [Joint(longitudinal_pos=p, type="hinge") for p in articulation_positions_m]

    # Check for body_segments (articulated) first
    segments_el = root.find("body_segments")
    front_body = None
    rear_body = None
    body_segments: list[Body] | None = None
    if segments_el is not None:
        front_body = _parse_body(segments_el.find("front"))
        rear_body = _parse_body(segments_el.find("rear"))
        # Multiple segments: <segment index="0">, <segment index="1">, ...
        seg_list = sorted(segments_el.findall("segment"), key=lambda e: int(e.get("index", 0)))
        if seg_list:
            body_segments = []
            for seg_el in seg_list:
                b = _parse_body(seg_el)
                if b:
                    body_segments.append(b)

    # Parse default body (legacy or fallback)
    body_el = root.find("body")
    if body_el is None and segments_el is None:
        raise ValueError("Vehicle XML must have <body> or <body_segments>")
    body = _parse_body(body_el) if body_el is not None else Body(width=2.6, front_overhang=1.2, rear_overhang=2.1, polygon=None)

    # Steering groups: <steering_groups><group id="0" role="primary"/><group id="1" role="subordinate" ref="0" inverse="true"/></steering_groups>
    steering_groups: list[SteeringGroup] | None = None
    sg_root = root.find("steering_groups")
    if sg_root is not None:
        steering_groups = []
        for g_el in sg_root.findall("group"):
            gid = int(g_el.get("id", 0))
            role = (g_el.get("role") or "primary").strip().lower()
            ref_attr = g_el.get("ref")
            ref = int(ref_attr) if ref_attr is not None else None
            inv = (g_el.get("inverse") or "").strip().lower() in ("true", "1", "yes")
            steering_groups.append(SteeringGroup(id=gid, role=role, ref=ref, inverse=inv))

    axles = []
    for i, ax_el in enumerate(root.findall("axles/axle")):
        pos = _parse_float(ax_el.find("longitudinal_pos"), 0.0)
        steer_el = ax_el.find("is_steering")
        is_steer = (steer_el.text or "").strip().lower() == "true" if steer_el is not None else (i == 0)
        track = _parse_float(ax_el.find("track_width"), 2.05)
        tyre = _parse_float(ax_el.find("tyre_width"), 0.35)
        max_steer = ax_el.find("max_steer_angle_deg")
        max_steer_deg = float(max_steer.text) if max_steer is not None and max_steer.text else None
        sg_el = ax_el.find("steering_group")
        steering_group_id = None
        if sg_el is not None and sg_el.text:
            try:
                steering_group_id = int(sg_el.text.strip())
            except ValueError:
                pass
        axles.append(
            Axle(
                index=i,
                longitudinal_pos=pos,
                is_steering=is_steer,
                track_width=track,
                tyre_width=tyre,
                max_steer_angle_deg=max_steer_deg,
                steering_group_id=steering_group_id,
            )
        )
    art_single = articulation_positions_m[0] if len(articulation_positions_m) == 1 else None
    vp_el = root.find("vertical_profile")
    vertical: VerticalProfile | None = None
    if vp_el is not None:
        vertical = VerticalProfile(
            wheel_radius_m=_parse_float(vp_el.find("wheel_radius_m"), 0.45),
            ground_clearance_m=_parse_float(vp_el.find("ground_clearance_m"), 0.25),
            body_depth_m=_parse_float(vp_el.find("body_depth_m"), 0.35),
            trailer_tangent_window_m=_parse_float(vp_el.find("trailer_tangent_window_m"), 4.0),
            body_height_m=_parse_float(vp_el.find("body_height_m"), 2.80),
        )

    v = Vehicle(
        name=name,
        version=version,
        body=body,
        axles=axles,
        articulation_longitudinal_m=art_single,
        articulation_positions_m=articulation_positions_m,
        joints=joints,
        front_body=front_body,
        rear_body=rear_body,
        body_segments=body_segments,
        steering_groups=steering_groups,
        segments=None,
        vertical=vertical,
    )
    if v.body_segments or (v.front_body and v.rear_body):
        v.segments = _build_segments_from_legacy(v)
    return v
