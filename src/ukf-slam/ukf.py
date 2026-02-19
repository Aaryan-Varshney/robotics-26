import numpy as np
from sr.robot3 import *
from kf_utils import *

class UKF:
    def __init__(self, alpha: float = 1e-3, beta: float = 2.0, kappa: float = 0.0):
        """
        alpha : spread scaling parameter, controls how for the sigma points are placed from the mean
        beta : distribution shape parameter, encodes prior knowledge about the distribution (2 means gaussian)
        kappa : secondary scaling parameter, adjusts how sigma points are spaced relative to dimension n
        """
        self.alpha = alpha
        self.beta = beta
        self.kappa = kappa
    
    def sigma_points(self, x : np.ndarray, P : np.ndarray):
        """
        Returns sigma points X (2n+1, n) and weights Wm, Wc.
        x : state mean vector, represents best estimate of:
        position, heading, linear and angular velocities, and all other measureables
        P : state covariance matrix, represents uncertainty in your state
        Diagonal entries - variances (how uncertain each variable is)
        Off-diagonals - correlations (how linked each variable is)
        """
        n = x.shape(0)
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
        angle_indices : List[int],
    ) -> Tuple[np.ndarray, np.ndarray]:
        """
        Recombine sigma points into mean/cov using ciruclar mean or angle dims
        """
        n = X.shape(1)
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
        Zsig = np.array([h(Xi) for Xi in X]) # Shape (2n+1,k)
        k = Zsig.shape[1]
        
        #predicted measurement mean (handle angular components)
        z_pred = np.zeros(k)
        all_k = set(range(k))
        ang_k = set(z_angle_indices)
        lin_k = sorted(list(all_k - ang_k))
        if lin_k:
            z_pred[lin_k] = np.sum(Zsig[:, lin_k] * Wm[:, None], axis=0)
        for j in z_angle_indices:
            z_pred[j] = angle_mean(Zsig[:, j], Wm)

        # innovatoin covariance S, cross-cos Pxz
        S = np.zeros((k, k))
        Pxz = np.zeros(x.shape[0], k)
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
        
        P_new = P - k @ S @ K.T
        P_new = ensure_spd(P_new)
        
        return x_new, P_new, innovation       
        