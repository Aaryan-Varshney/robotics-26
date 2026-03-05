from __future__ import annotations
from typing import List
from dataclasses import dataclass
import math
import numpy as np

# ============================================================
# Angle utilities
# ============================================================

def wrap_angle(a: float) -> float:
    """Wrap angle to (-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi

def wrap_angle_vec(v: np.ndarray, angle_indices: List[int]) -> np.ndarray:
    """Wrap selected indices (angles) of a vector."""
    out = v.copy()
    for idx in angle_indices:
        out[idx] = wrap_angle(float(out[idx]))
    return out

def angle_mean(values: np.ndarray, weights: np.ndarray) -> float:
    """Circular mean of angles in radians."""
    s = float(np.sum(weights * np.sin(values)))
    c = float(np.sum(weights * np.cos(values)))
    return math.atan2(s, c)

def ensure_spd(P: np.ndarray, eps: float = 1e-9) -> np.ndarray:
    """Make matrix symmetric and (numerically) SPD by adding a small diagonal."""
    P = 0.5 * (P + P.T)
    return P + np.eye(P.shape[0]) * eps

# ============================================================
# Student Robotics integration helpers (no hard dependency)
# ============================================================

def extract_wall_markers(markers) -> list:
    """Filter SR camera markers down to wall markers only."""
    return [m for m in markers if m.id in range(20)]

@dataclass(frozen=True)
class SRMarkerObs:
    """
    Minimal, UKF-friendly view of an SR camera marker.

    All angles are radians.
    distance_m is metres.
    """
    id: int
    distance_m: float
    bearing_rad: float        # marker.position.horizontal_angle
    yaw_rad: float            # marker.orientation.yaw

def _require_attr(obj, path: str):
    """
    Get a nested attribute like "position.distance" from obj.
    Raises a clear error if missing.
    """
    cur = obj
    for part in path.split("."):
        if not hasattr(cur, part):
            raise AttributeError(
                f"SR marker object missing attribute '{path}'. "
                f"Missing '{part}' on object of type {type(cur)}"
            )
        cur = getattr(cur, part)
    return cur

def sr_marker_to_obs(
    marker,
    *,
    distance_scale: float = 1.0 / 1000.0,  # SR often reports mm; convert to metres
) -> SRMarkerObs:
    """
    Convert an SR marker object to a clean observation.

    Uses SR fields:
      marker.id
      marker.position.distance
      marker.position.horizontal_angle
      marker.orientation.yaw
    """
    mid = int(_require_attr(marker, "id"))

    dist_raw = float(_require_attr(marker, "position.distance"))
    bearing = float(_require_attr(marker, "position.horizontal_angle"))
    yaw = float(_require_attr(marker, "orientation.yaw"))

    # Convert distance to metres (default assumes raw is mm)
    dist_m = dist_raw * float(distance_scale)

    return SRMarkerObs(
        id=mid,
        distance_m=dist_m,
        bearing_rad=wrap_angle(bearing),
        yaw_rad=wrap_angle(yaw),
    )

def adapt_sr_markers(
    markers,
    *,
    wall_only: bool = True,
    wall_ids=range(20),
    distance_scale: float = 1.0 / 1000.0,
) -> List[SRMarkerObs]:
    """
    Convert a list of SR marker objects into a list of SRMarkerObs.

    - wall_only=True filters to ids in wall_ids (default 0..19)
    - distance_scale converts SR distance units to metres
    """
    if wall_only:
        markers = extract_wall_markers(markers)

    obs: List[SRMarkerObs] = []
    for m in markers:
        # If any marker is malformed, fail loudly with a useful message
        obs.append(sr_marker_to_obs(m, distance_scale=distance_scale))

    return obs

def count_wall_markers(markers) -> int:
    """Convenience: number of wall markers currently visible."""
    return len(extract_wall_markers(markers))