# ukf_slam_student_robotics.py
from __future__ import annotations
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple, Callable
import numpy as np


# -----------------------------
# Utilities
# -----------------------------
def wrap_angle(a: float) -> float:
    """Wrap to (-pi, pi]."""
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def wrap_angle_vec(v: np.ndarray, angle_indices: List[int]) -> np.ndarray:
    out = v.copy()
    for i in angle_indices:
        out[i] = wrap_angle(float(out[i]))
    return out


def angle_mean(values: np.ndarray, weights: np.ndarray) -> float:
    """Circular mean of angles in radians."""
    s = np.sum(weights * np.sin(values))
    c = np.sum(weights * np.cos(values))
    return np.arctan2(s, c)


def ensure_spd(P: np.ndarray, eps: float = 1e-9) -> np.ndarray:
    """Make covariance numerically SPD-ish."""
    P = 0.5 * (P + P.T)
    # Add tiny jitter to diagonal if needed
    return P + np.eye(P.shape[0]) * eps

# -----------------------------
# Data Models
# -----------------------------
@dataclass
class ControlInput:
    uL: float  # left motor power [-1..1]
    uR: float  # right motor power [-1..1]
    dt: float  # seconds


@dataclass
class WallMarkerObs:
    """
    A single wall-marker detection. Depending on your vision:
    - either provides relative marker pose in camera/robot frame
    - or can yield a global robot pose correction.
    We'll support both via measurement models.
    """
    marker_id: int
    z: np.ndarray      # measurement vector (k,)
    R: np.ndarray      # noise (k,k)
    timestamp: float = 0.0


@dataclass
class TriangulationObs:
    """Direct robot pose measurement z = [x, y, theta]."""
    z: np.ndarray      # shape (3,)
    R: np.ndarray      # shape (3,3)
    timestamp: float = 0.0


@dataclass
class BoxMarkerObs:
    """
    Observed marker on a box face.
    z is typically relative pose of the face marker wrt robot (or camera):
      e.g. z = [dx, dy, dtheta]
    T_face is known transform from box frame -> face marker frame.
    """
    marker_id: int         # marker ID seen on the box
    z: np.ndarray          # measurement vector (k,)
    R: np.ndarray          # measurement noise (k,k)
    face_index: int        # which face (0..5) if you can infer from roll etc.
    timestamp: float = 0.0
    quality: float = 1.0


@dataclass
class BoxTrack:
    """Logical lifecycle/identity tracking per box."""
    marker_id: int
    slot: int                 # box slot in state vector (0..N-1)
    seen_count: int = 0
    missed_count: int = 0
    last_seen_ts: float = 0.0
    confidence: float = 1.0   # can be used for pruning
