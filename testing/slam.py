from dataclasses import dataclass
import numpy as np

@dataclass
class RobotState:
    x : float
    y : float
    theta : float
    lin_vel : float
    ang_vel : float

@dataclass
class BoxState:
    x : float
    y : float

