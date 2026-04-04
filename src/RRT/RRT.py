import numpy as np

# Node class representing a point (of indices) in the grid
class Node:
    def __init__(self, m, n):
        self.m = m
        self.n = n
        self.parent = None
        self.cost = 0

# RRT* algorithm
class RRTStar:

    def __init__(self, start, goal, grid, step_size, max_iterations, acceptance_range, search_radius, goal_sample_rate, RRT_cell_size):

        self.grid = grid
        self.step_size = step_size
        self.max_iter = max_iterations
        self.goal_region_radius = acceptance_range
        self.search_radius = search_radius
        self.goal_sample_rate = goal_sample_rate
        self.RRT_cell_size = RRT_cell_size

        self.start = Node(*self.convert_RRT(coordinates=(start[0], start[1])))
        self.goal = Node(*self.convert_RRT(coordinates=goal))
        self.node_list = [self.start]

        self.robot_x = start[0]
        self.robot_y = start[1]
        self.robot_theta = start[2]

        self.path = None
        self.goal_reached = False

        self.length = len(grid)

    def plan(self):
        """Main RRT* planning loop"""
        for i in range(self.max_iter):
            rand_node = self.get_random_node()
            nearest_node = self.get_nearest_node(self.node_list, rand_node)
            new_node = self.steer(nearest_node, rand_node)

            if not self.is_collision_free(nearest_node, new_node):
                continue

            neighbours = self.find_neighbours(new_node)
            if neighbours:
                new_node = self.choose_parent(neighbours, nearest_node, new_node)
                self.node_list.append(new_node)
                self.rewire(new_node, neighbours)
            else: continue

            if self.reached_goal(new_node):
                self.path = self.generate_final_path(new_node)
                self.goal_reached = True
                return True

        return False

    # Helper Functions

    def get_random_node(self):
        """Generate a random node in the map"""
        # Will sample the goal at the goal sample rate
        if np.random.rand() < self.goal_sample_rate:
            return Node(self.goal.m, self.goal.n)
        
        if np.random.rand() < 0.7:  # 70% of the time bias forward
            angle = self.robot_theta + np.random.uniform(-np.pi/4, np.pi/4)  # forward cone
            distance = np.random.uniform(0, self.search_radius)

            x = self.robot_x + distance * np.cos(angle)
            y = self.robot_y + distance * np.sin(angle)

            row, col = self.convert_RRT(coordinates=(x, y))
            return Node(row, col)

        # Otherwise uniform random
        return Node(
            np.random.randint(0, self.length),
            np.random.randint(0, self.length)
        )


    def steer(self, from_node, to_node):
        """Steer from one node to another"""

        from_x, from_y = self.convert_RRT(indices=(from_node.m, from_node.n))
        to_x, to_y = self.convert_RRT(indices=(to_node.m, to_node.n))

        theta = np.atan2(to_y - from_y, to_x - from_x)

        new_x = from_x + self.step_size * np.cos(theta)
        new_y = from_y + self.step_size * np.sin(theta)

        row, col = self.convert_RRT(coordinates=(new_x, new_y))

        new_node = Node(row, col)
        new_node.cost = from_node.cost + self.step_size
        new_node.parent = from_node

        return new_node

    def is_collision_free(self, node1, node2):
        """Check if the path between nodes is collision free with respect to obstacles"""
        m1, n1 = node1.m, node1.n
        m2, n2 = node2.m, node2.n

        dm = m2 - m1
        dn = n2 - n1

        # direction of step
        step_m = 1 if dm > 0 else -1 if dm < 0 else 0
        step_n = 1 if dn > 0 else -1 if dn < 0 else 0

        m, n = m1, n1
        if 0 <= m < self.length and 0 <= n < self.length and self.grid[m, n]: # = 1 -> obstacle
            return False

        if dm != 0:
            next_m_boundary = m + 0.5 * step_m
            t_max_m = (next_m_boundary - m1) / dm
            t_delta_m = abs(1 / dm)
        else:
            t_max_m = float('inf')
            t_delta_m = float('inf')

        if dn != 0:
            next_n_boundary = n + 0.5 * step_n
            t_max_n = (next_n_boundary - n1) / dn
            t_delta_n = abs(1 / dn)
        else:
            t_max_n = float('inf')
            t_delta_n = float('inf')

        while (m, n) != (m2, n2):
            if t_max_m < t_max_n:
                m += step_m
                t_max_m += t_delta_m
            elif t_max_m > t_max_n:
                n += step_n
                t_max_n += t_delta_n
            else:
                m += step_m
                t_max_m += t_delta_m
                n += step_n
                t_max_n += t_delta_n


            if 0 <= m < self.length and 0 <= n < self.length and self.grid[m, n]: # = 1 -> obstacle
                return False

        return True

    def convert_RRT(self, coordinates=None, indices=None):
        """
        Converts between coordinates used in the arena, and indices of the 2D Array grid in the RRT algorithm
        - Depends on whichever is specified, returns the other
        """

        if coordinates is not None:
            x, y = coordinates

            col = int((x + ARENA.ARENA_HALF_EDGE) // self.RRT_cell_size)
            row = int((ARENA.ARENA_HALF_EDGE - y) // self.RRT_cell_size)

            return row, col

        if indices is not None:
            row, col = indices

            x = -ARENA.ARENA_HALF_EDGE + (col + 0.5) * self.RRT_cell_size
            y =  ARENA.ARENA_HALF_EDGE - (row + 0.5) * self.RRT_cell_size

            return x, y

    def convert_RRT_distance(self, coord_distance=None, index_distance=None):
        """
        Converts between coordinate-space distance and grid index distance
        used by the RRT grid.
        Specify one and the function returns the other.
        """

        if coord_distance is not None:
            return coord_distance / self.RRT_cell_size

        if index_distance is not None:
            return index_distance * self.RRT_cell_size

    def find_neighbours(self, new_node):
        """Find nearby nodes within the search radius"""
        return [
            node for node in self.node_list
            if self.convert_RRT_distance(index_distance=np.linalg.norm([node.m - new_node.m, node.n - new_node.n])) < self.search_radius
        ]

    def get_nearest_node(self, node_list, rand_node):
        """Finds the nearest node in the tree to the random node"""
        distances = [np.linalg.norm([node.m - rand_node.m, node.n - rand_node.n]) for node in node_list]
        nearest_node = node_list[np.argmin(distances)]
        return nearest_node

    def choose_parent(self, neighbours, nearest_node, new_node):
        """Choose the best parent for the new node - based on cost"""
        min_cost = nearest_node.cost + np.linalg.norm([new_node.m - nearest_node.m, new_node.n - nearest_node.n])
        best_node = nearest_node

        for neighbour in neighbours:
            cost = neighbour.cost + np.linalg.norm([new_node.m - neighbour.m, new_node.n - neighbour.n])

            if cost < min_cost and self.is_collision_free(neighbour, new_node):
                best_node = neighbour
                min_cost = cost

        new_node.cost = min_cost
        new_node.parent = best_node
        return new_node

    def rewire(self, new_node, neighbours):
        """Rewire the tree by checking if any neighbour should adopt the new node as its parent"""
        # Avoids self-referencing / cycles as the cost would be higher, so will never happen
        for neighbour in neighbours:
            cost = new_node.cost + np.linalg.norm([neighbour.m - new_node.m, neighbour.n - new_node.n])
            if cost < neighbour.cost and self.is_collision_free(neighbour, new_node):
                neighbour.parent = new_node
                neighbour.cost = cost

    def reached_goal(self, node):
        """Checks if the goal has been reached"""
        return bool(
            self.convert_RRT_distance(index_distance=np.linalg.norm([node.m - self.goal.m, node.n - self.goal.n])) <= self.goal_region_radius
        )

    def generate_final_path(self, goal_node):
        """Generates final path by backtracking from goal to start, then smooths it."""
        path = []
        node = goal_node
        while node is not None:
            path.append(self.convert_RRT(indices=(node.m, node.n)))
            node = node.parent
        raw_path = path[::-1]
        return self.smooth_path(raw_path)

    def smooth_path(self, path):
        if len(path) < 3:
            return path

        smoothed = [path[0]]
        anchor = 0

        while anchor < len(path) - 1:
            furthest = anchor + 1
            for lookahead in range(anchor + 2, len(path)):
                anchor_node    = Node(*self.convert_RRT(coordinates=path[anchor]))
                lookahead_node = Node(*self.convert_RRT(coordinates=path[lookahead]))

                # Euclidean distance in coordinate space between the two waypoints
                dx = path[lookahead][0] - path[anchor][0]
                dy = path[lookahead][1] - path[anchor][1]
                segment_length = np.sqrt(dx**2 + dy**2)

                if segment_length <= self.step_size and self.is_collision_free(anchor_node, lookahead_node):
                    furthest = lookahead

            smoothed.append(path[furthest])
            anchor = furthest

        return smoothed


class ARENA:
    
    ARENA_HALF_EDGE = 2.2875 # m
    """Half the length of the arena"""