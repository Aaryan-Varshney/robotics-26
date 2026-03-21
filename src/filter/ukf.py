from __future__ import annotations
from dataclasses import dataclass
from typing import Callable, List, Tuple
import numpy as np

from src.filter.kf_utils import *

# ============================================================
# UKF Core
# ============================================================

class UKF:
    """
    Unscented Kalman Filter core utilities.
    """

    def __init__(self, alpha: float = 1e-2, beta: float = 2.0, kappa: float = 0.0):
        self.alpha = float(alpha)
        self.beta = float(beta)
        self.kappa = float(kappa)

    def sigma_points(self, x: np.ndarray, P: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        Returns:
            X: (2n+1, n) sigma points
            Wm: (2n+1,) weights for mean
            Wc: (2n+1,) weights for covariance
        """
        x = np.asarray(x, dtype=float).reshape(-1)
        n = x.shape[0]

        lam = self.alpha**2 * (n + self.kappa) - n
        c = n + lam

        P = ensure_spd(P)
        try:
            S = np.linalg.cholesky(c * P)
        except np.linalg.LinAlgError:
            # add more jitter if covariance got numerically ugly
            S = np.linalg.cholesky(ensure_spd(c * P, eps=1e-6))

        X = np.zeros((2 * n + 1, n), dtype=float)
        X[0] = x
        for i in range(n):
            col = S[:, i]
            X[1 + i] = x + col
            X[1 + n + i] = x - col

        Wm = np.full(2 * n + 1, 1.0 / (2.0 * c), dtype=float)
        Wc = np.full(2 * n + 1, 1.0 / (2.0 * c), dtype=float)
        Wm[0] = lam / c
        Wc[0] = lam / c + (1.0 - self.alpha**2 + self.beta)

        return X, Wm, Wc

    def unscented_mean_cov(
        self,
        X: np.ndarray,
        Wm: np.ndarray,
        Wc: np.ndarray,
        angle_indices: List[int],
    ) -> Tuple[np.ndarray, np.ndarray]:
        """
        Compute mean and covariance of sigma points, with circular mean on angle dims.
        """
        X = np.asarray(X, dtype=float)
        Wm = np.asarray(Wm, dtype=float).reshape(-1)
        Wc = np.asarray(Wc, dtype=float).reshape(-1)
        n = X.shape[1]

        x_mean = np.zeros(n, dtype=float)
        ang = set(angle_indices)
        lin_idx = [i for i in range(n) if i not in ang]

        if lin_idx:
            x_mean[lin_idx] = np.sum(X[:, lin_idx] * Wm[:, None], axis=0)

        for j in angle_indices:
            x_mean[j] = angle_mean(X[:, j], Wm)

        P = np.zeros((n, n), dtype=float)
        for i in range(X.shape[0]):
            dx = wrap_angle_vec(X[i] - x_mean, angle_indices)
            P += Wc[i] * np.outer(dx, dx)

        return x_mean, ensure_spd(P)

    def update(
        self,
        x: np.ndarray,
        P: np.ndarray,
        z: np.ndarray,
        R: np.ndarray,
        h: Callable[[np.ndarray], np.ndarray],
        x_angle_indices: List[int],
        z_angle_indices: List[int],
    ) -> Tuple[np.ndarray, np.ndarray]:
        """
        Generic UKF measurement update.
        """
        x = np.asarray(x, dtype=float).reshape(-1)
        P = np.asarray(P, dtype=float)
        z = np.asarray(z, dtype=float).reshape(-1)
        R = np.asarray(R, dtype=float)

        X, Wm, Wc = self.sigma_points(x, P)

        Zsig = np.array([h(Xi) for Xi in X], dtype=float)  # (2n+1, m)
        m = Zsig.shape[1]

        if R.shape != (m, m):
            raise ValueError(f"R must be shape ({m},{m}), got {R.shape}")

        # predicted measurement mean
        z_pred = np.zeros(m, dtype=float)
        angz = set(z_angle_indices)
        linz = [i for i in range(m) if i not in angz]
        if linz:
            z_pred[linz] = np.sum(Zsig[:, linz] * Wm[:, None], axis=0)
        for j in z_angle_indices:
            z_pred[j] = angle_mean(Zsig[:, j], Wm)

        # innovation covariance S and cross covariance Pxz
        S = np.zeros((m, m), dtype=float)
        Pxz = np.zeros((x.shape[0], m), dtype=float)

        for i in range(Zsig.shape[0]):
            dz = wrap_angle_vec(Zsig[i] - z_pred, z_angle_indices)
            dx = wrap_angle_vec(X[i] - x, x_angle_indices)
            S += Wc[i] * np.outer(dz, dz)
            Pxz += Wc[i] * np.outer(dx, dz)

        S = ensure_spd(S + R)
        K = Pxz @ np.linalg.inv(S)

        innovation = wrap_angle_vec(z - z_pred, z_angle_indices)
        x_new = x + K @ innovation
        P_new = ensure_spd(P - K @ S @ K.T)

        x_new = wrap_angle_vec(x_new, x_angle_indices)
        return x_new, P_new

# ============================================================
# Localiser configuration / observations
# ============================================================

@dataclass
class LocaliserConfig:
    # UKF parameters (good defaults for robotics)
    alpha: float = 0.3
    beta: float = 2.0
    kappa: float = 0.0

    # Process noise standard deviations (per tick, roughly)
    # Tune these! Start conservative (bigger) then reduce.
    # Increased slightly to prevent over-confidence, but velocity clamping prevents runaway
    sigma_x: float = 0.08     # m (increased from 0.06)
    sigma_y: float = 0.08     # m (increased from 0.06)
    sigma_theta: float = 0.10 # rad (increased from 0.08)
    sigma_v: float = 0.50     # m/s (increased from 0.45) - but clamped in motion_model
    sigma_omega: float = 1.20 # rad/s (increased from 1.00) - but clamped in motion_model

    # Simple motor model gains
    # v_cmd ≈ k_v * (uL+uR)/2
    # omega_cmd ≈ k_om * (uR-uL)
    k_v: float = 1.0
    k_om: float = 3.0

    # First-order smoothing of commanded velocities into v/omega
    # (0..1): higher = track command faster (more responsive, noisier)
    # INCREASED to make velocities decay faster when motors are 0, preventing runaway
    v_cmd_smoothing: float = 0.50  # was 0.25 - faster decay to 0 when motor stops
    om_cmd_smoothing: float = 0.50 # was 0.35 - faster decay to 0 when motor stops

    # Measurement noise “floors” for pose sensors (triangulation & wall-pose)
    # You can override per measurement based on quality/marker count.
    meas_sigma_x: float = 0.12      # m
    meas_sigma_y: float = 0.12      # m
    meas_sigma_theta: float = 0.18  # rad

    # If you want to trust triangulation more than wall-pose, you can scale its R down:
    triangulation_R_scale: float = 0.3   # <1 means "trust more"
    wallpose_R_scale: float = 0.7        # ~1 means baseline


@dataclass
class PoseMeasurement:
    """
    A direct pose measurement z = [x, y, theta] in arena frame.
    """
    z: np.ndarray   # shape (3,)
    R: np.ndarray   # shape (3,3)
    source: str = "pose"

def pose_to_measurement(
    pose_xytheta,
    *,
    source: str = "pose",
    base_std_xy: float = 0.08,         # metres (tune)
    base_std_theta: float = 0.25,      # radians (tune)
    marker_count: int | None = None,
    R_scale: float = 1.0,
):
    """
    Build a ukf.PoseMeasurement from a pose (x, y, theta).

    - base_std_xy / base_std_theta define your baseline uncertainty.
    - marker_count (if provided) reduces uncertainty as you see more markers.
      (We scale variances ~ 1 / max(1, marker_count).)
    - R_scale lets you trust a source more/less (e.g. triangulation vs wallpose).

    Returns:
        PoseMeasurement (from ukf.py) if available, else a (z, R, source) tuple.
    """
    x, y, th = pose_xytheta
    z = np.array([float(x), float(y), wrap_angle(float(th))], dtype=float)

    n = 1 if marker_count is None else max(1, int(marker_count))
    var_scale = 1.0 / n

    sx2 = (float(base_std_xy) ** 2) * var_scale * float(R_scale)
    sy2 = (float(base_std_xy) ** 2) * var_scale * float(R_scale)
    sth2 = (float(base_std_theta) ** 2) * var_scale * float(R_scale)

    R = np.diag([sx2, sy2, sth2]).astype(float)

    return PoseMeasurement(z=z, R=R, source=str(source))
