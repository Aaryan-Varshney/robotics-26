from numpy import array, pi




MAD_THRESHOLD = 5
"""Number of median absolute deviations away from the median which will cause values to be rejected when calculating a robust mean"""

DISTANCE_STUCKNESS_THRESHOLD = 25 # mm
"""Distance which is considered to be stuck"""

ANGLE_STUCKNESS_THRESHOLD = 0.05 # rad
"""Angle which is considered to be stuck"""

"""Constants for camera"""
class CAMERA:
    
    ACCEPTANCE_RANGE = 0.1 # rad
    """Angle in radians which is considered to be straight ahead"""

    CAMERA_HEIGHT = 280 # mm
    """Height of the camera above the ground"""

    CAMERA_DECLINE = 0 # rad
    """Angle of the camera relative to the horizontal"""

    CAMERA_FOV = 0.42 # rad
    """Field of view of the camera"""

    CAMERA_CORRECTION = 0.0807 # rad
    """Correction factor for the camera angle"""

"""Constants for robot"""
class ROBOT:

    ROBOT_HALF_WIDTH = 165 # mm
    """Approximate half width of the robot"""

    ROBOT_SIDE_TOLERANCE = 180 # mm
    """Space to leave on the sides of the robot to avoid collisions"""

"""Constants for motors"""
class MOTORS:

    MOTOR_BOARD_NAME = "SR0TEA"
    
    MOTOR_CONSTANT = 0.4
    """Maximum power given to the motors"""

    MAX_POWER_CHANGE = 0.25

    LINEAR_VELOCITY = 0.430 # m/s
    """Linear velocity of the robot when power in both motors is 0.40 (update MOTOR_CONSTANT accordingly)"""

    LINEAR_ACCELERATION = 1.25 # m/s^2
    LINEAR_DECELERATION = 1.25 # m/s^2
    """Linear acceleration/deceleration of the robot"""

    # ANGULAR_VELOCITY = 10 * np.pi /9.5 # rad/s
    ANGULAR_VELOCITY = 3.45 # rad/s
    """Estimated angular velocity of the robot, trying to account for deceleration"""

    ANGULAR_ACCELERATION = 55 # rad/s^2
    ANGULAR_DECELERATION = 55 # rad/s^2
    """Angular acceleration/deceleration of the robot"""

    ULTRASOUND_MOTOR_CONSTANT = 0.20
    """Motor power for both motors when driving with ultrasound"""

    SLOW_MOTOR_CONSTANT = 0.25
    SLOW_LINEAR_VELOCITY = 2 / 7.80
    """Values for slow driving for distances less than 500mm"""

    LEFT_MOTOR_CORRECTION = 1
    RIGHT_MOTOR_CORRECTION = 0.90
    """Correction factors for the left and right motors"""

    ULTRASOUND_STOPPING_DISTANCE = 35 # mm
    """The distance that the front ultrasound should read to signal
    that the robot is ready to pick up the pallet"""

    ALIGNMENT_DISTANCE = 1000 # mm
    """The distance away from a pallet the robot should stop to align to the pallet, before driving with ultrasound only"""

    ALIGNMENT_POWER = 0.105
    """Power to use on each motor when aligning to a pallet"""

    MOTOR_CONSTANT_DISTANCE = 1
    MAX_ANGLE_POWER = 0.25
    MAX_ANGLE = 0.42
    """Arguments for the sigmoid function used to calculate motor power"""

    BUILD_DISTANCE = 500 # mm
    """Distance that the robot travels when building power to MOTOR CONSTANT"""


"""Constants for Servos"""
class SERVO:
    pass


"""Constants for arena"""
class ARENA:
    
    ARENA_HALF_EDGE = 2.2875 # m
    """Half the length of the arena"""

"""Constants for markers"""
class WALLS:

    WALL_MARKER_POSITIONS = array(
        [
            [1.525, -2.2875],
            [0.7625, -2.2875],
            [0.0, -2.2875],
            [-0.7625, -2.2875],
            [-1.525, -2.2875],
            [-2.2875, -1.525],
            [-2.2875, -0.7625],
            [-2.2875, 0.0],
            [-2.2875, 0.7625],
            [-2.2875, 1.525],
            [-1.525, 2.2875],
            [-0.7625, 2.2875],
            [0.0, 2.2875],
            [0.7625, 2.2875],
            [1.525, 2.2875],
            [2.2875, 1.525],
            [2.2875, 0.7625],
            [2.2875, 0.0],
            [2.2875, -0.7625],
            [2.2875, -1.525]
        ]
    )
    """
    Positions of the wall markers (WALL_MARKERS[MARKER_ID])
    (x, y)
    """

    WALL_MARKER_IDS = list(range(0, 20))
    """List of ids of markers found on walls"""



"""Constants for Zones"""
class ZONES:

    BOUNDARIES = array([
        [(2.2875, -2.2875), (1.2875, -0.2875)],
        [(-2.2875, -2.2875), (-0.2875, -1.2875)],
        [(-2.2875, 2.2875), (-1.2875, 0.2875)],
        [(2.2875, 2.2875), (-1.2875, 0.2875)]
    ])


"""Constants for Centre"""
class CENTRE:

    HEIGHT = 0.18 # metres
    LENGTH = 1.220 # metres, side lengths form a square
    CORNERS = array([
        (0.61, -0.61),
        (-0.61, -0.61),
        (-0.61, 0.61),
        (0.61, 0.61)
    ])


"""Constants for Samples"""
class SAMPLES:

    ACIDIC_IDS = list(range(100, 140)) # red
    BASIC_IDS = list(range(140, 180)) # blue
    SAMPLE_IDS = list(range(100, 180)) # all
    
    ACIDIC_POSITIONS = array([
        (1,-1), (-1, -1), (-1,1), (1,1), (0.5, 0), (0, 0.5), (-0.5, 0), (0, -0.5)
    ])

    BASIC_POSITIONS = array([
        (1, 0), (0, 1), (0, -1), (-1, 0), (0.5, 0.5), (-0.5, -0.5), (0.5, -0.5), (-0.5, 0.5)
    ])
    

"""Constants for the Rapidly Exploring Random Trees algorithm"""
class RRT:

    CELL_SIZE = 0.05 # metres, size of blocks to split RRT grid into
    ACCEPTANCE_RANGE = 0.25 # metres, radius of 'target zone' around target coordinates
    
    STEP_SIZE = 0.15 # metres, how far tree extends towards a random sample each iteration
    MAX_ITERATIONS = 4000

    GOAL_SAMPLE_RATE = 0.07 # x100%, percentage of time the goal is sampled instead of a random point
    EDGE_CHECK_RESOLUTION = 0.025 # metres, how oftwen an edge is sampled when checking it
        
    SEARCH_RADIUS = 0.5 # metres, radius around a node to search for nearby nodes to connect to when adding a new node

# motor_constant = 3 / 4

# arena_length = 4575 # mm
# arena_half_length = arena_length / 2 # mm
# m_dist = 0.7625
# m2_dist = 2*m_dist

# m_length = arena_half_length / 1000 # meter

# wall_marker_positions = array([
#     [m2_dist, m_length],
#     [m_dist, m_length],
#     [0.00, m_length],
#     [-m_dist, m_length],
#     [-m2_dist, m_length],
#     [-m_length, -m2_dist],
#     [-m_length, -m_dist],
#     [-m_length, 0.00],
#     [-m_length, m_dist],
#     [-m_length, m2_dist],
#     [m2_dist, -m_length],
#     [m_dist, -m_length],
#     [0.00, -m_length],
#     [-m_dist, -m_length],
#     [-m2_dist, -m_length],
#     [m_length, -m2_dist],
#     [m_length, -m_dist],
#     [m_length, 0.00],
#     [m_length, m_dist],
#     [m_length, m2_dist],
#     ])

# wall_marker_ids = list(range(0,20))

# zone_boundaries = array([
#     [(m_length, m_length), (m_length - 1, m_length - 2)],
#     [(-m_length, m_length), (-m_length + 1, m_length - 2)],
#     [(-m_length, -m_length), (-m_length + 1, -m_length + 2)],
#     [(m_length, -m_length), (m_length - 1, -m_length + 2)],
# ])

# central_height = 0.18 # metres
# central_side_length = 1.220 # metres, each side is a square
# c_length = central_side_length / 2 # metres, half side length
# central_corners = array([[c_length, c_length], [c_length, -c_length], [-c_length, -c_length], [-c_length, c_length]])

# acidic_markers = list(range(100,140)) # red
# basic_markers = list(range(140,180)) # blue

# acidic_sample_positions = array([(1,-1), (-1, -1), (-1,1), (1,1), (0.5, 0), (0, 0.5), (-0.5, 0), (0, -0.5)]) # metres red samples
# basic_sample_positions = array([(1, 0), (0, 1), (0, -1), (-1, 0), (0.5, 0.5), (-0.5, -0.5), (0.5, -0.5), (-0.5, 0.5)]) # metres blue samples
#     