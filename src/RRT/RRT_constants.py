import numpy as np

class RRT:

    # TODO: MAKE STEP_SIZE EQUAL HOW MUCH ROBOT MOVES PER TICK // DO THIS AUTOMATICALLY
    CELL_SIZE = 0.05 # metres, size of blocks to split RRT grid into
    ACCEPTANCE_RANGE = 0.25 # metres, radius of 'target zone' around target coordinates
    
    STEP_SIZE = 0.15 # metres, how far tree extends towards a random sample each iteration
    MAX_ITERATIONS = 4000

    GOAL_SAMPLE_RATE = 0.07 # x100%, percentage of time the goal is sampled instead of a random point
    EDGE_CHECK_RESOLUTION = 0.025 # metres, how oftwen an edge is sampled when checking it
        
    SEARCH_RADIUS = 0.5 # metres, radius around a node to search for nearby nodes to connect to when adding a new node

class ROBOT:

    ROBOT_HALF_WIDTH = 165 # mm
    """Approximate half width of the robot"""

    ROBOT_SIDE_TOLERANCE = 180 # mm
    """Space to leave on the sides of the robot to avoid collisions"""

    
class ARENA:
    
    ARENA_HALF_EDGE = 2.2875 # m
    """Half the length of the arena"""

    
class CENTRE:

    HEIGHT = 0.18 # metres
    LENGTH = 1.220 # metres, side lengths form a square
    CORNERS = np.array([
        (0.61, -0.61),
        (-0.61, -0.61),
        (-0.61, 0.61),
        (0.61, 0.61)
    ])

def distance(p1, p2):
    """Gets the distance between two points in 2D space"""
    return np.hypot(p1[0] - p2[0], p1[1] - p2[1])


def calculate_object_coords(robot_coordinates, object_distance, object_angle):
    """Calculates the position of an object using its relative data from the robot, and the
    robot's position"""

    object_distance = object_distance / 1000 # convert to m

    x_r, y_r, theta_r = robot_coordinates

    theta_object = theta_r - object_angle

    x_obj = x_r + object_distance * np.cos(theta_object)
    y_obj = y_r + object_distance * np.sin(theta_object)

    return x_obj, y_obj

def initialise_RRT_grid(RRT_cell_size):
    """
    Creates an occupancy grid for the arena.

    Grid convention:
      - Returned array 'grid' has shape (rows, cols) where rows == cols == N.
      - grid[row, col] == 1 -> blocked; 0 -> free.
      - row index 0 corresponds to the top wall (y = +ARENA.HALF_EDGE - cell_size/2).
      - col index 0 corresponds to the leftmost wall (x = -ARENA_HALF_EDGE + cell_size/2).
      - x increases to the right (cols), y increases upward in world coords.

    """

    side_length = ARENA.ARENA_HALF_EDGE * 2
    num_cells = int(np.ceil(side_length / RRT_cell_size))

    x_centers = (-ARENA.ARENA_HALF_EDGE - 0.25) + (np.arange(num_cells) + 0.5) * RRT_cell_size
    y_centers = (ARENA.ARENA_HALF_EDGE + 0.25) - (np.arange(num_cells) + 0.5) * RRT_cell_size

    grid = np.zeros((num_cells, num_cells), dtype=int)
    XX, YY = np.meshgrid(x_centers, y_centers)

    # TODO: will the restriction mean that the robot may want to ride along edge of centre?
    # --> Inflate restrictions to add leeway
    central_area_mask = (np.abs(XX) <= (CENTRE.LENGTH / 2)) & (np.abs(YY) <= (CENTRE.LENGTH / 2))
    grid[central_area_mask] = 1

    return grid

def update_RRT_grid(RRT_cell_size, current_grid, current_coordinates, objects):

    side_length = ARENA.ARENA_HALF_EDGE * 2
    num_cells = int(np.ceil(side_length / RRT_cell_size))
    
    x_centers = (-ARENA.ARENA_HALF_EDGE) + (np.arange(num_cells) + 0.5) * RRT_cell_size
    y_centers = (ARENA.ARENA_HALF_EDGE) - (np.arange(num_cells) + 0.5) * RRT_cell_size
    XX, YY = np.meshgrid(x_centers, y_centers)
    
    for obj in objects:#.values():

        position = calculate_object_coords(current_coordinates, obj.position.distance, obj.position.horizontal_angle)

        object_mask = (distance(position, (XX, YY)) <= ((ROBOT.ROBOT_HALF_WIDTH * (2**0.5)) / 1000))
        current_grid[object_mask] = 1

    return current_grid

def convert_RRT(RRT_cell_size, coordinates=None, indices=None):
    """
    Converts between coordinates used in the arena, and indices of the 2D Array grid in the RRT algorithm
    - Depends on whichever is specified, returns the other
    """

    side_length = ARENA.ARENA_HALF_EDGE * 2
    num_cells = int(np.ceil(side_length / RRT_cell_size))

    if coordinates is not None:
        x, y = coordinates

        col = int((x + ARENA.ARENA_HALF_EDGE) // RRT_cell_size)
        row = int((ARENA.ARENA_HALF_EDGE - y) // RRT_cell_size)

        return row, col

    if indices is not None:
        row, col = indices

        x = -ARENA.ARENA_HALF_EDGE + (col + 0.5) * RRT_cell_size
        y =  ARENA.ARENA_HALF_EDGE - (row + 0.5) * RRT_cell_size

        return x, y
    
class Position:
    def __init__(self, distance, angle):
        self.distance = distance
        self.horizontal_angle = angle

class obj:
    def __init__(self, distance, angle):
        self.position = Position(distance, angle)

#e.g.
objects = [obj(0.5, 1), obj(0.6, 3.14/2)]


""" TABLE OF VARIABLES:

IN TERMS OF INDICES:
- Node.m / Node.n: row/col index of a node in the RRT grid
- Self.start / self.goal: row/col index of start/goal node in RRT grid
- self.length: number of rows/columns in the RRT grid (square grid)



IN TERMS OF COORDINATES:
- Self.step_size: how far the tree extends towards a random sample each iteration, in metres
- self.goal_region_radius: radius of 'target zone' around target coordinates, in metres
- self.search_radius: radius around a node to search for nearby nodes to connect to, in metres
- self.RRT_cell_size: size of blocks to split RRT grid into, in metres
- Node.cost: cost to reach a node from the start node, in metres (distance along the path)


TODO:

- Test convert_RRT function
- Test obstacle function
- Use debugger to test path planning


DONE:
- In init, self.start / goal puts coordinates into node -> need to convert to indices 
- In steer, uses step_size with indices -> need to convert to coordinates, then back to indices
- In find_neighbours, uses search_radius with indices -> need to convert to coordinates, then back to indices
- In reached_goal, uses goal_region_radius with indices -> need to convert to coordinates, then back to indices


NOT NECESSARY:
- In choose parent, uses cost with indices -> need to convert to coordinates, then back to indices
    - Does the same thing in rewire


"""