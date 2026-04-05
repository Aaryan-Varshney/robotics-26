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

def ensure_spd(P: np.ndarray, eps: float = 1e-8) -> np.ndarray:
    P = np.asarray(P, dtype=float)
    P = 0.5 * (P + P.T)

    # Fast path: Cholesky succeeds only for positive-definite matrices, and is
    # ~3x cheaper than a full eigendecomposition for small matrices (5x5 here).
    try:
        np.linalg.cholesky(P)
        return P
    except np.linalg.LinAlgError:
        pass

    # Fallback: fix eigenvalues to enforce positive-definiteness.
    eigvals, eigvecs = np.linalg.eigh(P)
    eigvals = np.maximum(eigvals, eps)
    P = eigvecs @ np.diag(eigvals) @ eigvecs.T
    return 0.5 * (P + P.T)

# ============================================================
# Student Robotics integration helpers (no hard dependency)
# ============================================================

def extract_wall_markers(markers) -> list:
    """Filter SR camera markers down to wall markers only."""
    return [m for m in markers if m.id < 20]

@dataclass(frozen=True)
class SRMarkerObs:
    """
    Minimal, UKF-friendly view of an SR camera marker.

    All angles are radians.
    distance_m is metres.
    """
    id: int
    distance_m: float
    horz_angle: float        # marker.position.horizontal_angle
    yaw: float            # marker.orientation.yaw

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
    mid = marker.id

    dist_raw = marker.position.distance
    horz_angle = marker.position.horizontal_angle
    yaw = marker.orientation.yaw

    # Convert distance to metres (default assumes raw is mm)
    dist_m = dist_raw * float(distance_scale)

    return SRMarkerObs(
        id=mid,
        distance_m=dist_m,
        horz_angle=wrap_angle(horz_angle),
        yaw=wrap_angle(yaw),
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

# ============================================================
# Motor calibration helpers
# ============================================================

# Calibration data (from linear regression):
#   Linear velocity  (both motors equal):  v = 1.38915 * p - 0.11375   (m/s)
#   Angular velocity (spin on spot, ±p):   ω = 7.18647 * p - 0.648571  (rad/s)
_V_SLOPE     =  1.38915
_V_INTERCEPT = -0.11375
_W_SLOPE     =  7.18647
_W_INTERCEPT = -0.648571

def motor_to_cmd(power_left: float, power_right: float) -> tuple:
    """
    Convert left/right motor powers to (linear_velocity m/s, angular_velocity rad/s).
    Accounts for the deadzone in both calibration curves.
    """
    p_avg  = (power_left + power_right) / 2.0
    p_diff = (power_left - power_right) / 2.0

    abs_avg = abs(p_avg)
    lin = max(0.0, _V_SLOPE * abs_avg + _V_INTERCEPT)
    linear_velocity = math.copysign(lin, p_avg) if p_avg != 0.0 else 0.0

    abs_diff = abs(p_diff)
    ang = max(0.0, _W_SLOPE * abs_diff + _W_INTERCEPT)
    angular_velocity = math.copysign(ang, p_diff) if p_diff != 0.0 else 0.0

    return linear_velocity, angular_velocity