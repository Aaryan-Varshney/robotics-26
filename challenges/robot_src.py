from sr.robot3 import *
from constants import *
import numpy as np

def robust_mean(data: np.array):
    """Calculate mean values from a set of data points, using the median absolute deviation to discard outliers."""
    
    medians = np.median(data, axis=0)
    # calculates the median absolute deviation
    mad = np.median(np.absolute(data - medians), axis=0)

    cleaned_data = []
    for values in data:
        # if any values in a set of values deviate from the median by more than MAD_THRESHOLD times the median absolute
        # deviation, the entire set is discarded
        if np.all(np.absolute(values - medians) <= MAD_THRESHOLD * mad):
            cleaned_data.append(values)

    return np.mean(np.array(cleaned_data), axis=0)

def pose_estimation(markers):
    """
    Calculates the position of the robot from an individual marker
    using the marker's position, distance from robot, yaw, and horizontal angle to robot.
    
    :param markers: output of robot.camera.see()
    """

    def rotate_line(line, angle, centre):
        """
        Rotates a line Ax + By = C by angle (radians) anticlockwise
        about a point centre:(X, Y)
        """
        a, b, c = line
        X, Y = centre

        A = a*np.cos(angle) + b*np.sin(angle)
        B = -a*np.sin(angle) + b*np.cos(angle)
        C = c - a*X - b*Y + A*X + B*Y

        return (A, B, C)
    
    markers = [m for m in markers if m.id in WALLS.WALL_MARKER_IDS]

    x_pos = []
    y_pos = []
    thetas = []

    for marker in markers:
        x_m, y_m = WALLS.WALL_MARKER_POSITIONS[marker.id]
        psi = marker.orientation.yaw
        alpha = marker.position.horizontal_angle
        d = marker.position.distance / 1000

        # Circle is defined as (A, B, C) where (x-A)^2 + (y-B)^2 = C^2
        circle = (x_m, y_m, d)
        # Straight line is defined as (A, B, C) where Ax + By = C
        match marker.id:
            case i if i in range(0, 5):
                wall_line = (0, 1, -2.2875)
                theta_wall = np.pi /2
            case i if i in range(5, 10):
                wall_line = (1, 0, -2.2875)
                theta_wall = 0
            case i if i in range(10, 15):
                wall_line = (0, 1, 2.2875)
                theta_wall = -np.pi / 2
            case i if i in range(15, 20):
                wall_line = (1, 0, 2.2875)
                theta_wall = np.pi
            case _: continue

        thetas.append(
            theta_wall + psi - alpha
        )
        
        # Rotate wall line by yaw, to get line parallel to robot, going through marker
        par_line = rotate_line(wall_line, psi, (x_m, y_m))
        # Rotate parallel line by -horizontal_angle (as anti-clockwise), to get the tangent line shifted to go through the marker
        tan_line = rotate_line(par_line, -alpha, (x_m, y_m))

        # Solve for point(s) on circle with same gradient as tangent line
        m = -tan_line[0] / tan_line[1]
        k =  -1 / m

        # Quadratic coefficients
        Aq = 1 + k**2
        Bq = -2 * circle[0] * (1 + k**2)
        Cq = circle[0]**2 * (1 + k**2) - circle[2]**2

        x_vals = np.roots([Aq, Bq, Cq])
        y_vals = map(
            lambda x: circle[1] + k * (x - circle[0]),
            x_vals
        )
        points = list(zip(x_vals, y_vals))
        points = ((points[1][0], points[0][1]), (points[0][0], points[1][1]))
        inside = next(p for p in points if abs(p[0]) <= 2.2875 and abs(p[1]) <= 2.2875)

        x_pos.append(inside[0])
        y_pos.append(inside[1])

    x = robust_mean(x_pos)
    y = robust_mean(y_pos)
    theta = robust_mean(thetas)
    
    return (x, y, theta)

def power_sigmoid(distance : float)-> float:
    """
    Calculates the power to apply to the motors to drive the robot towards a target.
    Args:
        distance (float): The distance to the target.
    Returns:
        float: The power to apply to the motors.
    """
    distance = distance / 1000 # converts mm to metres
    a, b = MOTORS.POWER_SIGMOID_ARGUMENTS

    power = a/(1 + np.exp(-b*distance)) - a/2 # y = a/(1 + e^(-b*x)) - a/2

    return power

def angle_sigmoid(angle: float)-> tuple[float, float]:
    """
    Calculates the power to apply to the motors to turn the robot towards a target.
    Args:
        angle (float): The angle to turn by.
    Returns:
        tuple: A tuple containing the power to apply to the left and right motors.
    """
    acceptance_range = 0.005
    angle = round(angle, 4)
    abs_angle = abs(angle)
    
    left_power = 0
    right_power = 0

    if abs_angle > acceptance_range:
        a, b = MOTORS.ANGLE_SIGMOID_ARGUMENTS
        adjustment = a/(1 + np.exp(-b*abs_angle)) - a/2 # y = a/(1 + e^(-b*x)) - a/2

        if angle < 0:
            right_power = adjustment
            left_power = -adjustment
        else:
            right_power = -adjustment
            left_power = adjustment
    
    return left_power, right_power

def calculate_motor_power(angle:float = 0, distance:float = 0)->tuple[float, float]:
    drive_power = power_sigmoid(distance)
    left_turn, right_turn = angle_sigmoid(angle)

    mult = 0.5
    left_power = drive_power + left_turn * mult
    right_power = drive_power + right_turn * mult

    left_power = round(left_power, 3)
    right_power = round(right_power, 3)

    return left_power, right_power

def calculate_turn_time(theta : float):
    """
    Calculates the time it takes to turn a certain angle
    Parameters:
        - theta : angle to turn to (radians)
    Returns:
        - time : time to turn the angle (s)    
    """
    theta = abs(theta)

    # Time to accelerate form 0 to ANGULAR_VELOCITY
    t_accel = MOTORS.ANGULAR_VELOCITY / MOTORS.ANGULAR_ACCELERATION
    theta_accel = 0.5 * MOTORS.ANGULAR_ACCELERATION * t_accel**2

    # Time to decelerate from ANGULAR_VELOCITY to 0
    t_decel = MOTORS.ANGULAR_VELOCITY / MOTORS.ANGULAR_DECELERATION
    theta_decel = 0.5 * MOTORS.ANGULAR_DECELERATION * t_decel**2

    if theta_accel + theta_decel > theta:
        # If the turn is too short to reach max velocity, use kinematic equation to solve for time
        t_total = np.sqrt(2 * theta / (MOTORS.ANGULAR_ACCELERATION + MOTORS.ANGULAR_DECELERATION))
    else:
        # Remaining angle to be turned at constant velocity
        theta_constant = theta - (theta_accel + theta_decel)
        t_constant = theta_constant / MOTORS.ANGULAR_VELOCITY
        
        # Total time is sum of all phases
        t_total = t_accel + t_constant + t_decel
    
    return t_total

def calculate_drive_time(distance : float, power_built : bool = False):
    distance = abs(distance)
    distance /= 1000 # Convert mm to m

    if power_built: # Don't need to account for distance travelled in acceleration process since power is already built
        t_accel = 0
        d_accel = 0
    else:
        # Time to accelerate from 0 to LINEAR_VELOCITY
        t_accel = MOTORS.LINEAR_VELOCITY / MOTORS.LINEAR_ACCELERATION
        d_accel = 0.5 * MOTORS.LINEAR_ACCELERATION * t_accel**2

    # Time to decelerate from LINEAR_VELOCITY to 0
    t_decel = MOTORS.LINEAR_VELOCITY / MOTORS.LINEAR_DECELERATION
    d_decel = 0.5 * MOTORS.LINEAR_DECELERATION * t_decel**2

    if d_accel + d_decel > distance:
        # If the distance is too short to reach max velocity, use kinematic equation to solve for time
        t_total = np.sqrt(2 * distance / (MOTORS.LINEAR_ACCELERATION + MOTORS.LINEAR_DECELERATION))
    else:
        # Remaining distance to be traveled at constant velocity
        d_constant = distance - (d_accel + d_decel)
        t_constant = d_constant / MOTORS.LINEAR_VELOCITY

        # Total time is sum of all phases
        t_total = t_accel + t_constant + t_decel

    return t_total

robot = Robot()

MOTOR_BOARD_NAME = 'SR0TEA'

def drive_to_marker(robot, separation, marker_id):
    markers = robot.camera.see()
    print(markers)
    # robot.camera.capture(save = 'CAMMM.png')
    target = markers[0] if markers else None
    left_motor = robot.motor_board.motors[0]
    right_motor = robot.motor_board.motors[1]

    if target:
        angle = target.position.horizontal_angle
        distance = target.position.distance
    else:
        print('DID NOT SEE THE DAMN MARKER')
        start = robot.time()
        while robot.time() - start < 1:
            left_motor.power = -0.2
            right_motor.power = -0.2
        quit()

    pic_ticker = 0
    not_seen_counter = 0
    while distance > separation:
        robot.camera.capture(save = f'pic{pic_ticker}.png')
        pose_est = pose_estimation(markers)
        print(pose_est, pic_ticker)
        angle = target.position.horizontal_angle
        distance = target.position.distance
        print(distance, angle)
        left_power, right_power = calculate_motor_power(angle, distance)
        left_motor.power = left_power
        right_motor.power = right_power
        pic_ticker += 1

        markers = robot.camera.see()
        if markers:
            target = markers[0]
            not_seen_counter = 0
        else:
            not_seen_counter += 1
            if not_seen_counter >= 3:
                print('Target not seen for 3 iterations, exiting loop.')
                break
            continue

drive_to_marker(robot, 0, 400)

