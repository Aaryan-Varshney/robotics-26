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
        