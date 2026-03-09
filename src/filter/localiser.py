from __future__ import annotations
from typing import Optional, Tuple
import math
import numpy as np

from src.filter.kf_utils import *
from src.filter.ukf import *

# ============================================================
# UKF Localiser (NO SLAM)
# ============================================================

class UKFLocaliser:
    """
    Lightweight UKF localisation.

    State order:
        0 px
        1 py
        2 theta
        3 v
        4 omega
    """
    IX, IY, ITH, IV, IOM = 0, 1, 2, 3, 4

    def __init__(self, config: Optional[LocaliserConfig] = None):
        self.cfg = config or LocaliserConfig()
        self.ukf = UKF(alpha=self.cfg.alpha, beta=self.cfg.beta, kappa=self.cfg.kappa)

        # Initial mean and covariance (tune to your start conditions)
        self.x = np.array([0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)
        self.P = np.diag([0.20, 0.20, 0.35, 0.50, 1.00])**2  # initial uncertainty
        self.P = ensure_spd(self.P)

        # Process noise covariance Q (fixed; could be dt-scaled if you want)
        self.Q = np.diag([
            self.cfg.sigma_x,
            self.cfg.sigma_y,
            self.cfg.sigma_theta,
            self.cfg.sigma_v,
            self.cfg.sigma_omega,
        ])**2

        self.x[self.ITH] = wrap_angle(float(self.x[self.ITH]))
        self.x_angle_indices = [self.ITH]

    # ------------------------
    # Motor model + motion model
    # ------------------------

    def motor_to_cmd(self, uL: float, uR: float) -> Tuple[float, float]:
        """
        Convert motor powers to desired (v_cmd, omega_cmd).

        This is the placeholder you will replace once you fit a function from data.
        """
        average_power = (uL + uR) / 2
        power_diff = uR - uL
        lin_vel_est = lin_velocity_function(average_power)
        ang_vel_est = 0
        
        return lin_vel_est, ang_vel_est

    def motion_model(self, x: np.ndarray, uL: float, uR: float, dt: float) -> np.ndarray:
        """
        Propagate state forward.
        """
        x2 = x.copy()

        px, py, th = float(x2[self.IX]), float(x2[self.IY]), float(x2[self.ITH])
        v, om = float(x2[self.IV]), float(x2[self.IOM])

        v_cmd, om_cmd = self.motor_to_cmd(uL, uR)

        # smooth commanded speeds into v/omega (very cheap "dynamics")
        a = self.cfg.v_cmd_smoothing
        b = self.cfg.om_cmd_smoothing
        v = (1.0 - a) * v + a * v_cmd
        om = (1.0 - b) * om + b * om_cmd

        # integrate pose
        th = wrap_angle(th + om * dt)
        px = px + v * math.cos(th) * dt
        py = py + v * math.sin(th) * dt

        x2[self.IX] = px
        x2[self.IY] = py
        x2[self.ITH] = th
        x2[self.IV] = v
        x2[self.IOM] = om
        return x2

    def predict(self, uL: float, uR: float, dt: float) -> None:
        """
        UKF prediction step.
        """
        Xsig, Wm, Wc = self.ukf.sigma_points(self.x, self.P)
        Xp = np.array([self.motion_model(Xi, uL, uR, dt) for Xi in Xsig], dtype=float)

        x_pred, P_pred = self.ukf.unscented_mean_cov(Xp, Wm, Wc, self.x_angle_indices)

        self.x = x_pred
        self.P = ensure_spd(P_pred + self.Q)

    # ------------------------
    # Pose measurement update
    # ------------------------

    def update_pose(self, meas: PoseMeasurement) -> None:
        """
        Update with z=[x,y,theta].
        Works for both triangulation and your wall-pose solver.
        """
        z = np.asarray(meas.z, dtype=float).reshape(3)
        R = np.asarray(meas.R, dtype=float).reshape(3, 3)

        def h(x: np.ndarray) -> np.ndarray:
            return np.array([x[self.IX], x[self.IY], x[self.ITH]], dtype=float)

        self.x, self.P = self.ukf.update(
            self.x, self.P, z, R,
            h=h,
            x_angle_indices=self.x_angle_indices,
            z_angle_indices=[2],
        )

    # ------------------------
    # Convenience: build R from "quality"
    # ------------------------

    def make_pose_R(self, sigma_x: float, sigma_y: float, sigma_theta: float, scale: float = 1.0) -> np.ndarray:
        return np.diag([sigma_x, sigma_y, sigma_theta])**2 * float(scale)

    def make_R_from_wall_marker_count(self, n_markers: int) -> np.ndarray:
        """
        Cheap heuristic: more markers => more confident.
        Adjust numbers after testing.
        """
        # baseline sigmas
        sx, sy, sth = self.cfg.meas_sigma_x, self.cfg.meas_sigma_y, self.cfg.meas_sigma_theta

        if n_markers <= 0:
            return self.make_pose_R(999.0, 999.0, 999.0)  # effectively "ignore"
        if n_markers == 1:
            # one marker pose is weak: very noisy heading in particular
            return self.make_pose_R(sx * 2.2, sy * 2.2, sth * 2.8, scale=self.cfg.wallpose_R_scale)
        if n_markers == 2:
            return self.make_pose_R(sx * 1.4, sy * 1.4, sth * 1.6, scale=self.cfg.wallpose_R_scale)
        # 3+ markers
        return self.make_pose_R(sx * 0.9, sy * 0.9, sth * 0.9, scale=self.cfg.wallpose_R_scale)

    def make_R_triangulation_default(self) -> np.ndarray:
        """
        Default triangulation covariance. Often you can trust this more than 1-marker pose.
        """
        return self.make_pose_R(
            self.cfg.meas_sigma_x,
            self.cfg.meas_sigma_y,
            self.cfg.meas_sigma_theta,
            scale=self.cfg.triangulation_R_scale,
        )

    # ------------------------
    # Outputs
    # ------------------------

    def pose(self) -> Tuple[float, float, float]:
        return float(self.x[self.IX]), float(self.x[self.IY]), float(self.x[self.ITH])

    def velocities(self) -> Tuple[float, float]:
        return float(self.x[self.IV]), float(self.x[self.IOM])

    def state(self) -> np.ndarray:
        return self.x.copy()

    def covariance(self) -> np.ndarray:
        return self.P.copy()

def localisation_tick(
    localiser: UKFLocaliser,
    *,
    uL: float,
    uR: float,
    dt: float,
    triangulation_pose: Optional[Tuple[float, float, float]] = None,
    wall_pose: Optional[Tuple[float, float, float]] = None,
    wall_marker_count: int = 0,
) -> None:
    """
    Typical per-tick sequence:
        1) predict with motor powers
        2) if triangulation pose available: update
        3) if wall pose available: update

    Note: if both poses are derived from the same camera data, you may prefer:
        - if triangulation available, skip wall_pose that tick (avoid double counting).
    """
    localiser.predict(uL, uR, dt)

    # 1) Triangulation update (if available)
    if triangulation_pose is not None:
        z = np.array(triangulation_pose, dtype=float)
        R = localiser.make_R_triangulation_default()
        localiser.update_pose(PoseMeasurement(z=z, R=R, source="triangulation"))

    # 2) Wall-pose update (if available)
    if wall_pose is not None:
        z = np.array(wall_pose, dtype=float)
        R = localiser.make_R_from_wall_marker_count(wall_marker_count)
        localiser.update_pose(PoseMeasurement(z=z, R=R, source="wall_pose"))



if __name__ == "__main__":
    # Tiny sanity run (no SR): simulate a few ticks with fake measurements
    loc = UKFLocaliser()
    dt = 0.05

    for k in range(100):
        uL, uR = 0.4, 0.45
        tri = None
        wall = None

        # pretend every 10 ticks we get a pose fix
        if k % 10 == 0:
            px, py, th = loc.pose()
            # fake "measured" pose near current estimate
            tri = (px + np.random.randn() * 0.03, py + np.random.randn() * 0.03, wrap_angle(th + np.random.randn() * 0.05))

        localisation_tick(loc, uL=uL, uR=uR, dt=dt, triangulation_pose=tri, wall_pose=wall, wall_marker_count=3)

    print("Final pose:", loc.pose())
    print("Final v,omega:", loc.velocities())
    print("Final P diag:", np.diag(loc.covariance()))