from kf_utils import *
from ukf import *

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
    
    # indices in robot state: robotx, roboty, robot-heading, linear velocit, angular velocity
    RX, RY, RTH, RV, RW = 0, 1, 2, 3, 4