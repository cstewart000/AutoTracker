"""100×100 m paved pad + C-shaped steering path, 15 m inset, four R15 corners."""

from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "input models" / "paved_100x100_c.dxf"
TEMPLATE = ROOT / "input models" / "rectangle_20x60.dxf"

PAD = 100.0
INSET = 15.0
RADIUS = 15.0
BULGE_90 = math.tan(math.pi / 8.0)

# Path 15 m inside the pad. C opens to the east. Four left-hand R15 corners.
lo, hi, r = INSET, PAD - INSET, RADIUS
STEERING = [
    (hi, hi - r, BULGE_90),  # (85, 70) NE arc → (70, 85)
    (hi - r, hi, 0.0),
    (lo + r, hi, BULGE_90),  # (30, 85) NW arc → (15, 70)
    (lo, hi - r, 0.0),
    (lo, lo + r, BULGE_90),  # (15, 30) SW arc → (30, 15)
    (lo + r, lo, 0.0),
    (hi - r, lo, BULGE_90),  # (70, 15) SE arc → (85, 30)
    (hi, lo + r, 0.0),
]
CARRIAGEWAY = [(0.0, 0.0), (PAD, 0.0), (PAD, PAD), (0.0, PAD)]


def _lwpoly(layer: str, verts: list[tuple[float, float, float]], handle: str) -> str:
    lines = [
        "  0",
        "LWPOLYLINE",
        "  5",
        handle,
        "330",
        "17",
        "100",
        "AcDbEntity",
        "  8",
        layer,
        "100",
        "AcDbPolyline",
        " 90",
        str(len(verts)),
        " 70",
        "0",
    ]
    for x, y, bulge in verts:
        lines += [" 10", f"{x:.3f}", " 20", f"{y:.3f}"]
        if abs(bulge) > 1e-12:
            lines += [" 42", f"{bulge:.15f}"]
    return "\n".join(lines)


def _hatch(layer: str, ring: list[tuple[float, float]], handle: str) -> str:
    lines = [
        "  0",
        "HATCH",
        "  5",
        handle,
        "330",
        "17",
        "100",
        "AcDbEntity",
        "  8",
        layer,
        " 62",
        "2",
        "100",
        "AcDbHatch",
        " 10",
        "0.0",
        " 20",
        "0.0",
        " 30",
        "0.0",
        "210",
        "0.0",
        "220",
        "0.0",
        "230",
        "1.0",
        "  2",
        "SOLID",
        " 70",
        "1",
        " 71",
        "0",
        " 91",
        "1",
        " 92",
        "3",
        " 72",
        "0",
        " 73",
        "1",
        " 93",
        str(len(ring)),
    ]
    for x, y in ring:
        lines += [" 10", f"{x:.1f}", " 20", f"{y:.1f}"]
    lines += [" 97", "0", " 75", "0", " 76", "1", " 98", "0"]
    return "\n".join(lines)


def write_dxf(path: Path) -> None:
    try:
        import ezdxf

        doc = ezdxf.new("R2000")
        msp = doc.modelspace()
        doc.layers.add("Steering_Centreline", color=1)
        msp.add_lwpolyline(STEERING, format="xyb", dxfattribs={"layer": "Steering_Centreline"})
        doc.layers.add("Carriageway_Boundary", color=2)
        hatch = msp.add_hatch(color=2, dxfattribs={"layer": "Carriageway_Boundary"})
        hatch.paths.add_polyline_path(CARRIAGEWAY, is_closed=True)
        path.parent.mkdir(parents=True, exist_ok=True)
        doc.saveas(str(path))
        return
    except ImportError:
        pass

    if not TEMPLATE.is_file():
        print(f"Need ezdxf or template {TEMPLATE}", file=sys.stderr)
        sys.exit(1)
    src = TEMPLATE.read_text(encoding="utf-8", errors="replace")
    marker = "SECTION\n  2\nENTITIES"
    i = src.find(marker)
    if i < 0:
        print("Template DXF has no ENTITIES section", file=sys.stderr)
        sys.exit(1)
    rest = src[i + len(marker) :]
    end = rest.find("\nENDSEC")
    if end < 0:
        print("Template DXF ENTITIES section is not closed", file=sys.stderr)
        sys.exit(1)
    tail = rest[end:]  # starts with \nENDSEC
    entities = (
        marker
        + "\n"
        + _lwpoly("Steering_Centreline", STEERING, "30")
        + "\n"
        + _hatch("Carriageway_Boundary", CARRIAGEWAY, "32")
        + tail
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(src[:i] + entities, encoding="utf-8")


if __name__ == "__main__":
    import sys
    sys.path.insert(0, str(ROOT))
    write_dxf(OUT)
    from pysweptpath.dxf_io import extend_steering_dxf

    extend_steering_dxf(OUT, 64.0)
    print(
        f"Created {OUT} (100×100 m pad, C-path inset {INSET} m, four R{RADIUS:.0f} corners, +64 m runoff)"
    )
