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


# -----------------------------
# UKF Core
# -----------------------------
class UKF:
    """
    Generic UKF helpers: sigma points + recombination + update.
    Handles angle dimensions by using circular mean for those indices.
    """

    def __init__(self, alpha: float = 1e-3, beta: float = 2.0, kappa: float = 0.0):
        self.alpha = alpha
        self.beta = beta
        self.kappa = kappa

    def sigma_points(self, x: np.ndarray, P: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        Returns sigma points X (2n+1, n) and weights Wm, Wc.
        """
        n = x.shape[0]
        lam = self.alpha**2 * (n + self.kappa) - n
        c = n + lam

        P = ensure_spd(P)
        try:
            S = np.linalg.cholesky(c * P)
        except np.linalg.LinAlgError:
            # fallback: eigen-jitter
            Pj = ensure_spd(P, eps=1e-6)
            S = np.linalg.cholesky(c * Pj)

        X = np.zeros((2 * n + 1, n))
        X[0] = x
        for i in range(n):
            X[1 + i] = x + S[:, i]
            X[1 + n + i] = x - S[:, i]

        Wm = np.full(2 * n + 1, 1.0 / (2.0 * c))
        Wc = np.full(2 * n + 1, 1.0 / (2.0 * c))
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
        Recombine sigma points into mean/cov, using circular mean on angle dims.
        """
        n = X.shape[1]
        x = np.zeros(n)

        # linear dims mean
        all_idx = set(range(n))
        ang_idx = set(angle_indices)
        lin_idx = sorted(list(all_idx - ang_idx))

        if lin_idx:
            x[lin_idx] = np.sum(X[:, lin_idx] * Wm[:, None], axis=0)

        # angular dims mean
        for j in angle_indices:
            x[j] = angle_mean(X[:, j], Wm)

        # covariance
        P = np.zeros((n, n))
        for i in range(X.shape[0]):
            dx = X[i] - x
            dx = dx.astype(float)
            dx = wrap_angle_vec(dx, angle_indices)
            P += Wc[i] * np.outer(dx, dx)

        return x, ensure_spd(P)

    def update(
        self,
        x: np.ndarray,
        P: np.ndarray,
        z: np.ndarray,
        R: np.ndarray,
        h: Callable[[np.ndarray], np.ndarray],
        x_angle_indices: List[int],
        z_angle_indices: List[int],
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        UKF measurement update with measurement function h(x).
        Returns (x_new, P_new, innovation).
        """
        X, Wm, Wc = self.sigma_points(x, P)
        Zsig = np.array([h(Xi) for Xi in X])  # (2n+1, k)
        k = Zsig.shape[1]

        # predicted measurement mean (handle angular components)
        z_pred = np.zeros(k)
        all_k = set(range(k))
        ang_k = set(z_angle_indices)
        lin_k = sorted(list(all_k - ang_k))
        if lin_k:
            z_pred[lin_k] = np.sum(Zsig[:, lin_k] * Wm[:, None], axis=0)
        for j in z_angle_indices:
            z_pred[j] = angle_mean(Zsig[:, j], Wm)

        # innovation covariance S, cross-cov Pxz
        S = np.zeros((k, k))
        Pxz = np.zeros((x.shape[0], k))
        for i in range(Zsig.shape[0]):
            dz = Zsig[i] - z_pred
            dz = wrap_angle_vec(dz, z_angle_indices)

            dx = X[i] - x
            dx = wrap_angle_vec(dx, x_angle_indices)

            S += Wc[i] * np.outer(dz, dz)
            Pxz += Wc[i] * np.outer(dx, dz)

        S = ensure_spd(S + R)

        # Kalman gain
        K = Pxz @ np.linalg.inv(S)

        innovation = z - z_pred
        innovation = wrap_angle_vec(innovation, z_angle_indices)

        x_new = x + K @ innovation
        x_new = wrap_angle_vec(x_new, x_angle_indices)

        P_new = P - K @ S @ K.T
        P_new = ensure_spd(P_new)

        return x_new, P_new, innovation


# -----------------------------
# UKF-SLAM for your plan
# -----------------------------
class UKFSLAM:
    """
    Implements your Student Robotics UKF-SLAM design:

    State:
      robot: [x, y, theta, v, w]  (NR=5)
      boxes: each [Xi, Yi, psi]   (NB=3)

    Full x = [robot, box1, box2, ...]
    P is full covariance.

    Dynamic add/remove of boxes via marker ID association.
    """

    # indices in robot state
    RX, RY, RTH, RV, RW = 0, 1, 2, 3, 4

    def __init__(
        self,
        alpha: float = 1e-3,
        beta: float = 2.0,
        kappa: float = 0.0,
        wheel_base: float = 0.30,
        max_speed: float = 1.0,     # m/s at motor power=1 (rough)
        max_omega: float = 6.0,     # rad/s at differential=2 (rough)
    ):
        self.ukf = UKF(alpha=alpha, beta=beta, kappa=kappa)

        self.NR = 5
        self.NB = 3  # per box

        # full state mean and covariance
        self.x = np.zeros(self.NR)
        self.P = np.eye(self.NR) * 1e-3

        # box tracking: marker_id -> BoxTrack
        self.boxes: Dict[int, BoxTrack] = {}

        # tuning / physical approximations
        self.wheel_base = wheel_base
        self.max_speed = max_speed
        self.max_omega = max_omega

        # noise: process
        # Robot process noise (on [x,y,theta,v,w] per tick); tune!
        self.Qr = np.diag([0.02**2, 0.02**2, (2*np.pi/180)**2, 0.2**2, 0.5**2])

        # Box "stationary" process noise per tick; tune!
        self.Qb = np.diag([0.01**2, 0.01**2, (3*np.pi/180)**2])

        # Angle indices in full state (robot theta + each box psi)
        # computed dynamically by method self.state_angle_indices()

        # known wall markers map (marker_id -> marker pose in world)
        # pose as [Xw, Yw, yaw_w]
        self.wall_markers: Dict[int, np.ndarray] = {}

        # known per-face transforms from box frame -> face marker frame
        # face_index -> [dx, dy, dpsi] in box frame
        self.box_face_T: Dict[int, np.ndarray] = {}

        # lifecycle parameters
        self.max_missed = 30           # ticks before removal
        self.min_confidence = 0.2

    # -----------------------------
    # Public API
    # -----------------------------
    def set_wall_markers(self, marker_map: Dict[int, np.ndarray]) -> None:
        self.wall_markers = {k: np.array(v, dtype=float) for k, v in marker_map.items()}

    def set_box_face_transforms(self, face_T: Dict[int, np.ndarray]) -> None:
        self.box_face_T = {k: np.array(v, dtype=float) for k, v in face_T.items()}

    def robot_pose(self) -> Tuple[float, float, float]:
        return float(self.x[self.RX]), float(self.x[self.RY]), float(self.x[self.RTH])

    def tick(
        self,
        u: ControlInput,
        wall_obs: List[WallMarkerObs],
        tri_obs: Optional[TriangulationObs],
        box_obs: List[BoxMarkerObs],
    ) -> None:
        # 1) prediction
        self.predict(u)

        # 2) updates: triangulation (if available and trusted)
        if tri_obs is not None:
            self.update_triangulation(tri_obs)

        # 3) wall markers
        for obs in wall_obs:
            self.update_wall_marker(obs)

        # 4) box markers (with association + possible init)
        for obs in box_obs:
            self.update_box_marker(obs)

        # 5) lifecycle housekeeping
        self._lifecycle_post_tick(now_ts=self._best_timestamp(wall_obs, tri_obs, box_obs))

    # -----------------------------
    # Prediction
    # -----------------------------
    def predict(self, u: ControlInput) -> None:
        x, P = self.x, self.P
        angle_idx = self.state_angle_indices()

        def f(xi: np.ndarray) -> np.ndarray:
            return self._motion_model(xi, u)

        # propagate sigma points through f
        X, Wm, Wc = self.ukf.sigma_points(x, P)
        Xp = np.array([f(Xi) for Xi in X])

        x_pred, P_pred = self.ukf.unscented_mean_cov(Xp, Wm, Wc, angle_indices=angle_idx)

        # inject process noise into relevant blocks
        P_pred = self._add_process_noise(P_pred, u)

        self.x, self.P = x_pred, P_pred

    def _motion_model(self, x_full: np.ndarray, u: ControlInput) -> np.ndarray:
        """
        Robot motion model driven by motor power.
        Robot state is [x, y, theta, v, w]
        Boxes assumed stationary in prediction (process noise handles drift).
        """
        x = x_full.copy()
        dt = float(u.dt)

        # map motor power -> v,w (simple approximation)
        # v proportional to average power; w proportional to difference
        v_cmd = self.max_speed * 0.5 * (u.uL + u.uR)
        w_cmd = self.max_omega * 0.5 * (u.uR - u.uL)

        # current
        px, py, th = x[self.RX], x[self.RY], x[self.RTH]

        # update v,w in state (short-term motion)
        x[self.RV] = v_cmd
        x[self.RW] = w_cmd

        # integrate pose using commanded velocities
        px = px + v_cmd * dt * np.cos(th)
        py = py + v_cmd * dt * np.sin(th)
        th = wrap_angle(th + w_cmd * dt)

        x[self.RX], x[self.RY], x[self.RTH] = px, py, th

        # boxes unchanged here
        return x

    def _add_process_noise(self, P: np.ndarray, u: ControlInput) -> np.ndarray:
        Pn = P.copy()

        # robot block
        Pn[:self.NR, :self.NR] += self.Qr

        # each box block
        for bslot in range(self.num_boxes()):
            start = self.NR + bslot * self.NB
            Pn[start:start + self.NB, start:start + self.NB] += self.Qb

        return ensure_spd(Pn)

    # -----------------------------
    # Measurement updates
    # -----------------------------
    def update_triangulation(self, obs: TriangulationObs) -> None:
        """
        z = [x, y, theta] directly measures robot pose.
        """
        angle_x = self.state_angle_indices()
        z = obs.z.astype(float)
        R = obs.R.astype(float)

        def h(x_full: np.ndarray) -> np.ndarray:
            return np.array([x_full[self.RX], x_full[self.RY], x_full[self.RTH]], dtype=float)

        self.x, self.P, _innov = self.ukf.update(
            self.x, self.P, z, R, h,
            x_angle_indices=angle_x,
            z_angle_indices=[2]
        )

    def update_wall_marker(self, obs: WallMarkerObs) -> None:
        """
        Two common choices:
        A) If your vision gives relative marker pose (marker in robot frame), and you know marker world pose:
           measurement relates robot pose to marker pose.
        B) If your pipeline already converts wall markers -> absolute robot pose, then this is just like triangulation.

        Here we implement (A) using a simple planar relative pose model:
          z = [dx, dy, dtheta] where (marker pose in robot frame) = robot^-1 ⊕ marker_world
        """
        if obs.marker_id not in self.wall_markers:
            return

        mw = self.wall_markers[obs.marker_id]  # [Xw, Yw, yaw_w]
        z = obs.z.astype(float)
        R = obs.R.astype(float)

        angle_x = self.state_angle_indices()

        def h(x_full: np.ndarray) -> np.ndarray:
            rx, ry, rth = x_full[self.RX], x_full[self.RY], x_full[self.RTH]
            Xw, Yw, yaww = mw

            # marker position relative to robot:
            dxw = Xw - rx
            dyw = Yw - ry

            c, s = np.cos(-rth), np.sin(-rth)
            dx = c * dxw - s * dyw
            dy = s * dxw + c * dyw

            dth = wrap_angle(yaww - rth)
            return np.array([dx, dy, dth], dtype=float)

        self.x, self.P, _innov = self.ukf.update(
            self.x, self.P, z, R, h,
            x_angle_indices=angle_x,
            z_angle_indices=[2]
        )

    def update_box_marker(self, obs: BoxMarkerObs) -> None:
        """
        z_b,i,j = h_b(x_r, x_b,i, T_j).
        We treat each box as a landmark with state [X, Y, psi].

        Data association:
          - marker_id -> box slot if exists, else initialise a new box.
        """
        if obs.marker_id not in self.boxes:
            self._init_new_box_from_obs(obs)

        track = self.boxes.get(obs.marker_id)
        if track is None:
            return

        # gating can go here (innovation check) after a tentative update,
        # but for a clean baseline we update directly.

        z = obs.z.astype(float)
        R = obs.R.astype(float)
        angle_x = self.state_angle_indices()

        face_T = self.box_face_T.get(obs.face_index, np.zeros(3))

        def h(x_full: np.ndarray) -> np.ndarray:
            # predict relative pose of the face marker in robot frame
            rx, ry, rth = x_full[self.RX], x_full[self.RY], x_full[self.RTH]
            bX, bY, bpsi = self._get_box_state(x_full, track.slot)

            # compute face marker pose in world: box ⊕ T_face
            dx_b, dy_b, dpsi_b = face_T
            c, s = np.cos(bpsi), np.sin(bpsi)
            mx = bX + c * dx_b - s * dy_b
            my = bY + s * dx_b + c * dy_b
            mpsi = wrap_angle(bpsi + dpsi_b)

            # convert marker world -> robot frame (robot^-1 ⊕ marker)
            dxw = mx - rx
            dyw = my - ry
            c2, s2 = np.cos(-rth), np.sin(-rth)
            dx = c2 * dxw - s2 * dyw
            dy = s2 * dxw + c2 * dyw
            dth = wrap_angle(mpsi - rth)

            return np.array([dx, dy, dth], dtype=float)

        x_new, P_new, innov = self.ukf.update(
            self.x, self.P, z, R, h,
            x_angle_indices=angle_x,
            z_angle_indices=[2]
        )

        # Innovation-based rejection (simple)
        # If innovation is huge, treat as mismatch and don't apply.
        if np.linalg.norm(innov[:2]) > 2.0:  # meters (tune)
            track.missed_count += 1
            track.confidence *= 0.95
            return

        self.x, self.P = x_new, P_new

        track.seen_count += 1
        track.missed_count = 0
        track.last_seen_ts = obs.timestamp
        track.confidence = min(1.0, track.confidence + 0.05)

    # -----------------------------
    # Box init / remove (dynamic state)
    # -----------------------------
    def _init_new_box_from_obs(self, obs: BoxMarkerObs) -> None:
        """
        Initialise box pose from current robot pose + relative measurement z (face marker),
        then invert face transform to estimate box pose.

        Assumes z = [dx, dy, dtheta] is face marker pose in robot frame.
        """
        # Must have face transform to get box pose; else assume marker at box origin.
        face_T = self.box_face_T.get(obs.face_index, np.zeros(3))
        dx_b, dy_b, dpsi_b = face_T

        rx, ry, rth = self.robot_pose()

        # face marker pose in world: robot ⊕ z
        dx, dy, dth = obs.z.astype(float)
        c, s = np.cos(rth), np.sin(rth)
        mx = rx + c * dx - s * dy
        my = ry + s * dx + c * dy
        mpsi = wrap_angle(rth + dth)

        # Now estimate box pose as: box = marker ⊕ inverse(T_face)
        # Inverse of (dx_b, dy_b, dpsi_b) in 2D:
        inv_dpsi = -dpsi_b
        c2, s2 = np.cos(inv_dpsi), np.sin(inv_dpsi)
        inv_dx = -(c2 * dx_b - s2 * dy_b)
        inv_dy = -(s2 * dx_b + c2 * dy_b)

        # box pose
        bpsi = wrap_angle(mpsi + inv_dpsi)
        c3, s3 = np.cos(mpsi), np.sin(mpsi)
        bX = mx + c3 * inv_dx - s3 * inv_dy
        bY = my + s3 * inv_dx + c3 * inv_dy

        # Append to state
        slot = self.num_boxes()
        self.x = np.concatenate([self.x, np.array([bX, bY, bpsi], dtype=float)], axis=0)

        # Expand covariance
        Pold = self.P
        n_old = Pold.shape[0]
        n_new = n_old + self.NB
        Pnew = np.zeros((n_new, n_new), dtype=float)
        Pnew[:n_old, :n_old] = Pold

        # Initial uncertainty for a new box (tune)
        Pb0 = np.diag([0.5**2, 0.5**2, (25*np.pi/180)**2])
        Pnew[n_old:, n_old:] = Pb0

        self.P = ensure_spd(Pnew)

        self.boxes[obs.marker_id] = BoxTrack(marker_id=obs.marker_id, slot=slot, last_seen_ts=obs.timestamp)

    def _remove_box(self, marker_id: int) -> None:
        """
        Remove a box by shrinking state and covariance, and shifting slots above it.
        """
        track = self.boxes.get(marker_id)
        if track is None:
            return
        slot = track.slot

        # Indices to remove in state vector
        start = self.NR + slot * self.NB
        end = start + self.NB

        # Remove from x
        self.x = np.concatenate([self.x[:start], self.x[end:]], axis=0)

        # Remove from P
        mask = np.ones(self.P.shape[0], dtype=bool)
        mask[start:end] = False
        self.P = ensure_spd(self.P[np.ix_(mask, mask)])

        # Delete and shift remaining box slots
        del self.boxes[marker_id]
        for tid, tr in self.boxes.items():
            if tr.slot > slot:
                tr.slot -= 1

    # -----------------------------
    # State slicing helpers
    # -----------------------------
    def num_boxes(self) -> int:
        return len(self.boxes)

    def state_angle_indices(self) -> List[int]:
        """
        Angle dims in full state: robot theta and each box psi.
        """
        idx = [self.RTH]
        # box psi is the 3rd element of each box block
        for bslot in range(self.num_boxes()):
            idx.append(self.NR + bslot * self.NB + 2)
        return idx

    def _get_box_state(self, x_full: np.ndarray, slot: int) -> Tuple[float, float, float]:
        start = self.NR + slot * self.NB
        bX = float(x_full[start + 0])
        bY = float(x_full[start + 1])
        bpsi = float(x_full[start + 2])
        return bX, bY, bpsi

    # -----------------------------
    # Lifecycle management
    # -----------------------------
    def _lifecycle_post_tick(self, now_ts: float) -> None:
        to_remove: List[int] = []
        for mid, tr in self.boxes.items():
            # if not seen this tick, missed_count was incremented by update gating or external logic;
            # for now we just age it if last_seen is old.
            if now_ts > 0.0 and (now_ts - tr.last_seen_ts) > 0.5:
                tr.missed_count += 1
                tr.confidence *= 0.98

            if tr.missed_count > self.max_missed or tr.confidence < self.min_confidence:
                to_remove.append(mid)

        for mid in to_remove:
            self._remove_box(mid)

    def _best_timestamp(
        self,
        wall_obs: List[WallMarkerObs],
        tri_obs: Optional[TriangulationObs],
        box_obs: List[BoxMarkerObs],
    ) -> float:
        # pick the most recent timestamp in this tick if available
        ts = 0.0
        if tri_obs is not None:
            ts = max(ts, tri_obs.timestamp)
        for o in wall_obs:
            ts = max(ts, o.timestamp)
        for o in box_obs:
            ts = max(ts, o.timestamp)
        return ts


# -----------------------------
# Example usage
# -----------------------------
if __name__ == "__main__":
    slam = UKFSLAM()

    # Example: known wall markers in arena frame
    slam.set_wall_markers({
        10: np.array([0.0, 0.0, 0.0]),
        11: np.array([8.0, 0.0, 0.0]),
        12: np.array([8.0, 8.0, np.pi/2]),
        13: np.array([0.0, 8.0, np.pi]),
    })

    # Example: per-face transforms (box -> face marker), in meters/radians
    # You MUST set these to match your physical box geometry & marker placement.
    slam.set_box_face_transforms({
        0: np.array([0.10, 0.00, 0.0]),
        1: np.array([-0.10, 0.00, np.pi]),
        2: np.array([0.00, 0.10, np.pi/2]),
        3: np.array([0.00, -0.10, -np.pi/2]),
        4: np.array([0.00, 0.00, 0.0]),   # placeholder
        5: np.array([0.00, 0.00, 0.0]),   # placeholder
    })

    # One tick
    u = ControlInput(uL=0.3, uR=0.35, dt=0.05)

    wall_obs = [
        WallMarkerObs(marker_id=10, z=np.array([2.0, 1.0, 0.1]), R=np.diag([0.1**2, 0.1**2, (5*np.pi/180)**2]), timestamp=1.0)
    ]

    tri_obs = TriangulationObs(z=np.array([1.0, 1.0, 0.0]), R=np.diag([0.05**2, 0.05**2, (2*np.pi/180)**2]), timestamp=1.0)

    box_obs = [
        BoxMarkerObs(marker_id=200, z=np.array([1.2, 0.2, 0.05]), R=np.diag([0.1**2, 0.1**2, (6*np.pi/180)**2]),
                     face_index=0, timestamp=1.0)
    ]

    slam.tick(u=u, wall_obs=wall_obs, tri_obs=tri_obs, box_obs=box_obs)
    print("Robot pose:", slam.robot_pose())
    print("Boxes tracked:", list(slam.boxes.keys()))
