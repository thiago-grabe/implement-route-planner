"""
A* Path Planning Algorithm Implementation
"""
import math


class PathPlanner:
    """Construct a PathPlanner Object"""
    
    def __init__(self, M, start=None, goal=None):
        """Initialize the PathPlanner with a map, start and goal nodes."""
        self.map = M
        self.start = start
        self.goal = goal
        self.closedSet = self.create_closedSet() if goal is not None and start is not None else None
        self.openSet = self.create_openSet() if goal is not None and start is not None else None
        self.cameFrom = self.create_cameFrom() if goal is not None and start is not None else None
        self.gScore = self.create_gScore() if goal is not None and start is not None else None
        self.fScore = self.create_fScore() if goal is not None and start is not None else None
        self.path = self.run_search() if self.map and self.start is not None and self.goal is not None else None
    
    def reconstruct_path(self, current):
        """Reconstructs path after search"""
        total_path = [current]
        while current in self.cameFrom.keys():
            current = self.cameFrom[current]
            total_path.append(current)
        return total_path
    
    def _reset(self):
        """Private method used to reset the closedSet, openSet, cameFrom, gScore, fScore, and path attributes"""
        self.closedSet = None
        self.openSet = None
        self.cameFrom = None
        self.gScore = None
        self.fScore = None
        self.path = self.run_search() if self.map and self.start and self.goal else None

    def run_search(self):
        """Run the A* search algorithm"""
        if self.map is None:
            raise ValueError("Must create map before running search. Try running PathPlanner.set_map(start_node)")
        if self.goal is None:
            raise ValueError("Must create goal node before running search. Try running PathPlanner.set_goal(start_node)")
        if self.start is None:
            raise ValueError("Must create start node before running search. Try running PathPlanner.set_start(start_node)")

        self.closedSet = self.closedSet if self.closedSet is not None else self.create_closedSet()
        self.openSet = self.openSet if self.openSet is not None else self.create_openSet()
        self.cameFrom = self.cameFrom if self.cameFrom is not None else self.create_cameFrom()
        self.gScore = self.gScore if self.gScore is not None else self.create_gScore()
        self.fScore = self.fScore if self.fScore is not None else self.create_fScore()

        while not self.is_open_empty():
            current = self.get_current_node()

            if current == self.goal:
                self.path = [x for x in reversed(self.reconstruct_path(current))]
                return self.path
            else:
                self.openSet.remove(current)
                self.closedSet.add(current)

            for neighbor in self.get_neighbors(current):
                if neighbor in self.closedSet:
                    continue    # Ignore the neighbor which is already evaluated.

                if neighbor not in self.openSet:    # Discover a new node
                    self.openSet.add(neighbor)
                
                # The distance from start to a neighbor
                if self.get_tentative_gScore(current, neighbor) >= self.get_gScore(neighbor):
                    continue        # This is not a better path.

                # This path is the best until now. Record it!
                self.record_best_path_to(current, neighbor)
        
        print("No Path Found")
        self.path = None
        return False

    # Data structure creation methods
    def create_closedSet(self):
        """Creates and returns a data structure suitable to hold the set of nodes already evaluated"""
        return set()
    
    def create_openSet(self):
        """Creates and returns a data structure suitable to hold the set of currently discovered nodes 
        that are not evaluated yet. Initially, only the start node is known."""
        if self.start is not None:
            # Return a set containing the start node - sets provide O(1) membership checks
            return {self.start}
        raise ValueError("Must create start node before creating an open set.")
    
    def create_cameFrom(self):
        """Creates and returns a data structure that shows which node can most efficiently be reached from another"""
        # Return an empty dictionary - will store {node: previous_node} pairs
        return {}
    
    def create_gScore(self):
        """Creates and returns a data structure that holds the cost of getting from the start node to that node"""
        # Initialize all nodes with infinity cost, except the start node which has cost 0
        gScore = {node: float('inf') for node in self.map.intersections.keys()}
        gScore[self.start] = 0
        return gScore
    
    def create_fScore(self):
        """Creates and returns a data structure that holds the total cost of getting from start to goal via each node"""
        # Initialize all nodes with infinity, except start node which uses heuristic estimate
        fScore = {node: float('inf') for node in self.map.intersections.keys()}
        fScore[self.start] = self.heuristic_cost_estimate(self.start)
        return fScore

    # Setter methods
    def set_map(self, M):
        """Method used to set map attribute"""
        self._reset()
        self.start = None
        self.goal = None
        self.map = M
    
    def set_start(self, start):
        """Method used to set start attribute"""
        self._reset()
        self.start = start
    
    def set_goal(self, goal):
        """Method used to set goal attribute"""
        self._reset()
        self.goal = goal

    # Node information methods
    def is_open_empty(self):
        """Returns True if the open set is empty. False otherwise."""
        return len(self.openSet) == 0
    
    def get_current_node(self):
        """Returns the node in the open set with the lowest value of f(node)."""
        return min(self.openSet, key=lambda node: self.fScore[node])
    
    def get_neighbors(self, node):
        """Returns the neighbors of a node"""
        return self.map.roads[node]

    # Scoring methods
    def get_gScore(self, node):
        """Returns the g Score of a node"""
        return self.gScore[node]
    
    def distance(self, node_1, node_2):
        """Computes the Euclidean L2 Distance"""
        x1, y1 = self.map.intersections[node_1]
        x2, y2 = self.map.intersections[node_2]
        return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
    
    def get_tentative_gScore(self, current, neighbor):
        """Returns the tentative g Score of a node"""
        return self.get_gScore(current) + self.distance(current, neighbor)
    
    def heuristic_cost_estimate(self, node):
        """Returns the heuristic cost estimate of a node (Euclidean distance to goal)"""
        # This is admissible because straight-line distance never overestimates
        return self.distance(node, self.goal)
    
    def calculate_fscore(self, node):
        """Calculate the f score of a node. f(n) = g(n) + h(n)"""
        return self.get_gScore(node) + self.heuristic_cost_estimate(node)
    
    def record_best_path_to(self, current, neighbor):
        """Record the best path to a node by updating cameFrom, gScore, and fScore"""
        self.cameFrom[neighbor] = current
        self.gScore[neighbor] = self.get_tentative_gScore(current, neighbor)
        self.fScore[neighbor] = self.calculate_fscore(neighbor)

