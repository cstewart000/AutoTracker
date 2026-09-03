"""Add 64 m tangent runoff to every steering centreline in input models/."""

from __future__ import annotations

import logging
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from pysweptpath.dxf_io import PATH_RUNOUT_M, extend_steering_dxf

logging.basicConfig(level=logging.INFO, format="%(message)s")
logger = logging.getLogger(__name__)


def main() -> None:
    models = ROOT / "input models"
    for path in sorted(models.glob("*.dxf")):
        n = extend_steering_dxf(path, PATH_RUNOUT_M)
        logger.info("%s: %d steering polyline(s) extended by %.0f m", path.name, n, PATH_RUNOUT_M)


if __name__ == "__main__":
    main()
