"""Newton closed-loop suspension linkage solver, verification, and cache API.

Pure-NumPy geometry and cache-reading helpers (`geometry`, `api`) can be imported
without `newton` or `warp` installed (for USD rig driving and local validation).
The Newton `SolverXPBD` modules (`solver`, `verify_joints`, `solve_cache`) import
`newton` and `warp` lazily when invoked inside the `/env/joint` environment.
"""

from .api import LinkageCache, load_links_frame, sample_links, validate_linkage_cache
from .geometry import (
    CORNERS,
    CarGeometry,
    CornerGeometry,
    LinkGeometry,
    load_car_geometry,
    load_manifest_geometries,
)

__all__ = [
    "CORNERS",
    "CarGeometry",
    "CornerGeometry",
    "LinkGeometry",
    "LinkageCache",
    "load_car_geometry",
    "load_links_frame",
    "load_manifest_geometries",
    "sample_links",
    "validate_linkage_cache",
]
