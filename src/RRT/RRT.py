import numpy as np

# TODO: Thoughts:
    # - Surely if our grid is made of integer points, not coordinates, we need step_size, search_radius, etc. to be integers
        # (in terms of indices not coordinates)

# Node class representing a point (of indices) in the grid
class Node:
    def __init__(self, m, n):
        self.m = m
        self.n = n
        self.parent = None
        self.cost = 0

# RRT* algorithm
class RRTStar:

    def __init__(self, start, goal, grid, step_size, max_iterations, acceptance_range, search_radius, goal_sample_rate):
        self.start = Node(start[0], start[1])
        self.goal = Node(goal[0], goal[1])
        self.grid = grid
        self.step_size = step_size
        self.max_iter = max_iterations
        self.node_list = [self.start]
        self.goal_region_radius = acceptance_range
        self.search_radius = search_radius
        self.goal_sample_rate = goal_sample_rate

        self.path = None
        self.goal_reached = False

        self.length = len(grid)

    def plan(self):
        """Main RRT* planning loop"""
        for i in range(self.max_iter):
            rand_node = self.get_random_node()
            nearest_node = self.get_nearest_node(self.node_list, rand_node)
            new_node = self.steer(nearest_node, rand_node)

            if self.is_collision_free(new_node):
                neighbours = self.find_neighbours(new_node)
                new_node = self.choose_parent(neighbours, nearest_node, new_node)
                self.node_list.append(new_node)
                self.rewire(new_node, neighbours)

            if self.reached_goal(new_node):
                self.path = self.generate_final_path(new_node)
                self.goal_reached = True
                return
            
    # Helper Functions

    def get_random_node(self):
        """Generate a random node in the map"""
        # Will sample the goal at the goal sample rate
        if np.random.rand() > self.goal_sample_rate:
            rand_node = Node(np.random.randint(low=0, high=self.length),
                             np.random.randint(low=0, high=self.length))
            
        else: rand_node = Node(self.goal.m, self.goal.n)

        return rand_node
    
    def steer(self, from_node, to_node):
        """Steer from one node to another, step-by-step"""
        theta = np.atan2(to_node.n - from_node.n, to_node.m - from_node.m)
        new_node = Node(from_node.m + self.step_size * np.cos(theta),
                        from_node.n + self.step_size * np.sin(theta))
        new_node.cost = from_node.cost + self.step_size
        new_node.parent = from_node

        return new_node
    
    def is_collision_free(self, node):
        """Check if the node is collision free with respect to obstacles"""
        # TODO: Complete
        return 
    
    def find_neighbours(self, new_node):
        """Find nearby nodes within the search radius"""
        return [
            node for node in self.node_list
            if np.linalg.norm([node.m - new_node.m, node.n - new_node.n]) < self.search_radius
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

            if cost < min_cost and self.is_collision_free(neighbour):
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
            if cost < neighbour.cost and self.is_collision_free(neighbour):
                neighbour.parent = new_node
                neighbour.cost = cost
            
    def reached_goal(self, node):
        """Checks if the goal has been reached"""
        return bool(
            np.linalg.norm([node.m - self.goal.m, node.n - self.goal.n]) <= self.goal_region_radius
        )
    
    def generate_final_path(self, goal_node):
        """Generates final path by backtracking from goal to start"""
        path = []
        node = goal_node
        while node is not None:
            path.append([node.m, node.n])
            node = node.parent
        return path[::-1] # reverses