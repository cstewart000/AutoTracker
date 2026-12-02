"""CLI: config.xml support and path-offset overrides."""

import argparse
import logging
import sys
from dataclasses import replace
from pathlib import Path

from . import __version__
from .analysis import run_analysis
from .config import load_config

logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s %(message)s")
logger = logging.getLogger(__name__)


def apply_cli_overrides(cfg, path_offset_m=None, path_reference=None):
    """Apply optional path-offset flags onto a loaded project config."""
    if path_offset_m is None and path_reference is None:
        return cfg
    sim = cfg.simulation
    sim = replace(
        sim,
        path_offset_m=sim.path_offset_m if path_offset_m is None else float(path_offset_m),
        path_reference=sim.path_reference if path_reference is None else path_reference,
    )
    logger.info(
        "CLI path offset: %.3f m reference=%s",
        sim.path_offset_m,
        sim.path_reference,
    )
    return replace(cfg, simulation=sim)


def run(
    config_path: str,
    dxf_out: str | None = None,
    animation: bool | None = None,
    path_offset_m: float | None = None,
    path_reference: str | None = None,
) -> int:
    try:
        cfg = apply_cli_overrides(
            load_config(config_path), path_offset_m, path_reference
        )
        result = run_analysis(
            config_path,
            cfg=cfg,
            dxf_out=dxf_out,
            animation=animation,
            write_files=True,
        )
        return 0 if result.ok else 1
    except Exception as e:
        logger.exception("Analysis failed: %s", e)
        return 1


def main() -> int:
    p = argparse.ArgumentParser(description="pySweptPath – Ackermann swept path simulator")
    p.add_argument("--config", "-c", default="config.xml", help="Project config.xml")
    p.add_argument("--dxf-out", help="Output DXF path (overrides config)")
    p.add_argument(
        "--animation",
        action="store_true",
        help="Generate animation GIF (overrides config)",
    )
    p.add_argument(
        "--no-animation",
        action="store_true",
        help="Skip animation (overrides config)",
    )
    p.add_argument(
        "--path-offset",
        type=float,
        default=None,
        help="Signed lateral offset in metres (positive = left of travel)",
    )
    p.add_argument(
        "--path-reference",
        choices=("centreline", "edge"),
        default=None,
        help="centreline (steer reference) or edge (kerb / body edge; offset is clearance)",
    )
    p.add_argument("--version", action="version", version=__version__)
    args = p.parse_args()
    if not Path(args.config).exists():
        logger.error("Config not found: %s", args.config)
        return 1
    anim = True if args.animation else False if args.no_animation else None
    return run(
        args.config, dxf_out=args.dxf_out, animation=anim,
        path_offset_m=args.path_offset, path_reference=args.path_reference,
    )


if __name__ == "__main__":
    sys.exit(main())
