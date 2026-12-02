import numpy as np
import matplotlib.pyplot as plt
from math import sqrt
import time, csv
 
 
class Node:
    """
        A node class for A* Pathfinding
        parent is parent of the current Node
        position is current position of the Node in the maze
        g is cost from start to current Node
        h is heuristic based estimated cost for current Node to end Node
        f is total cost of present node i.e. :  f = g + h
    """
 
    def __init__(self, parent=None, position=None):
        self.parent = parent
        self.position = position
 
        self.g = 0
        self.h = 0
        self.f = 0
 
    def __eq__(self, other):
        return self.position == other.position
 
# This function return the path of the search
 
 
def return_path(current_node, maze):
    path = []
    no_rows, no_columns = np.shape(maze)
    # here we create the initialized result maze with -1 in every position
    result = [[-1 for i in range(no_columns)] for j in range(no_rows)]
    current = current_node
    while current is not None:
        path.append(current.position)
        current = current.parent
    # Return reversed path as we need to show from start to end path
    path = path[::-1]
    start_value = 0
    # we update the path of start to end found by A-star serch with every step incremented by 1
    for i in range(len(path)):
        result[path[i][0]][path[i][1]] = start_value
        start_value += 1
 
    return path
 
# Function to find the estimated distance given the type of heuristic
def heuristic_distance(position, goal, heuristic):
 
    dx = abs(position[0] - goal[0])
    dy = abs(position[1] - goal[1])
 
    if heuristic == "manhattan":
        return dx + dy
 
    elif heuristic == "euclidean":
        return sqrt(dx**2 + dy**2)
 
def search(maze, start, end, heuristic = "euclidean"):
 
    print("searching ....")
 
    # Logging: start the stopwatch and the expanded-node counter
    t0 = time.perf_counter()
    expanded = 0
 
    maze = maze.T
 
    """
        Returns a list of tuples as a path from the given start to the given end in the given maze
        :param maze:
        :param cost
        :param start:
        :param end:
        :return:
    """
 
    # TODO PART 4 Create start and end node with initized values for g, h and f
    # Use None as parent if not defined
 
    # Start node has no parent and no accumulated travel cost
    start_node = Node(None, start)
    start_node.g = 0     # cost from start Node
 
    # distance to end goal given the heuristic
    start_node.h = heuristic_distance(start, end, heuristic)
 
    # Total estimated cost of the start node
    start_node.f = start_node.g + start_node.h
 
    # Initialize goal node with unknown travel cost
    end_node = Node(None, end)
    end_node.g = float('inf')       # set a large value if not defined
 
    # Distance from the goal to itself is zero
    end_node.h = 0                  # heuristic estimated cost to end Node
    end_node.f = end_node.g + end_node.h  
 
    # Initialize both yet_to_visit and visited dictionary
    # in this dict we will put all node that are yet_to_visit for exploration.
    # From here we will find the lowest cost node to expand next
    yet_to_visit_dict = {}  # key is the position (tuple), value is the node
    # in this list we will put all node those already explored so that we don't explore it again
    # key is the position (tuple), value is True (boolean)
    visited_dict = {}
 
    # Add the start node
    yet_to_visit_dict[start_node.position] = start_node
 
    # Adding a stop condition. This is to avoid any infinite loop and stop
    # execution after some reasonable number of steps
    outer_iterations = 0
    max_iterations = (len(maze) // 2) ** 10
 
    # TODO PART 4 what squares do we search . serarch movement is left-right-top-bottom
    # (4 or 8 movements) from every positon
    move = [[0, -1],   # go up
            [-1, 0],   # go left
            [0, 1],    # go down
            [1, 0],    # go right
            [-1, -1],  # go up left
            [-1, 1],   # go down left
            [1, -1],   # go up right
            [1, 1]]    # go down right
 
    """
        1) We first get the current node by comparing all f cost and selecting the lowest cost node for further expansion
        2) Check max iteration reached or not . Set a message and stop execution
        3) Remove the selected node from yet_to_visit dict and add this node to visited dict
        4) Perofmr Goal test and return the path else perform below steps
        5) For selected node find out all children (use move to find children)
            a) get the current postion for the selected node (this becomes parent node for the children)
            b) check if a valid position exist (boundary will make few nodes invalid)
            c) if any node is a wall then ignore that
            d) add to valid children node list for the selected parent
            
            For all the children node
                a) if child in visited dict then ignore it and try next node
                b) calculate child node g, h and f values
                c) if child in yet_to_visit dict then ignore it
                d) else move the child to yet_to_visit dict
    """
    # TODO PART 4 find maze has got how many rows and columns
    no_rows, no_columns = np.shape(maze)
 
    # Check that the start and goal are within the map
    for position in [start, end]:
 
        if (position[0] < 0 or position[0] >= no_rows or position[1] < 0 or position[1] >= no_columns):
            print("Start or goal is outside the map!")
            return None
 
            # Check whether the position is occupied
        if maze[position[0], position[1]] > 0.8:
            print("Start or goal is inside an obstacle!")
            return None
 
        
    # Loop until you find the end
 
    while len(yet_to_visit_dict) > 0:
 
        # Every time any node is referred from yet_to_visit list, counter of limit operation incremented
        outer_iterations += 1
 
        # Get the current node with the lowest f value
        current_node = None
        current_fscore = None
        for position, node in yet_to_visit_dict.items():
            if current_fscore is None or node.f < current_fscore:
                current_fscore = node.f
                current_node = node
 
        # if we hit this point return the path such as it may be no solution or
        # computation cost is too high
        if outer_iterations > max_iterations:
            print("giving up on pathfinding too many iterations")
            return return_path(current_node, maze)
 
        # Pop current node out off yet_to_visit dict, add to visited list
        yet_to_visit_dict.pop(current_node.position)
        visited_dict[current_node.position] = True
        expanded += 1   # logging: one more node expanded
 
        # test if goal is reached or not, if yes then return the path
        if current_node == end_node:
 
            path = return_path(current_node, maze)
 
            # Logging: save one row of stats for this run
            with open("astar_stats.csv", "a") as f:
                csv.writer(f).writerow([heuristic, start, end, expanded,
                                        round(time.perf_counter() - t0, 4),
                                        len(path), round(current_node.g, 2)])
            return path
 
        # Generate children from all adjacent squares
        children = []
 
        for new_position in move:
 
            # TODO PART 4 Get node position
            node_position = (current_node.position[0] + new_position[0], current_node.position[1] + new_position[1])
 
            # TODO PART 4 Make sure within range (check if within maze boundary)
            if (node_position[0] < 0 or node_position[0] >= no_rows or node_position[1] < 0 or node_position[1] >= no_columns):
                continue
 
            # Make sure walkable terrain
            if maze[node_position[0], node_position[1]] > 0.8:
                continue
 
            # Prevent Diagonal Corner Cutting
            if new_position[0] != 0 and new_position[1] != 0:
 
                x, y = current_node.position
                dx, dy = new_position
 
                if (maze[x + dx, y] > 0.8 or maze[x, y + dy] > 0.8):
                    continue
 
            # Create new node
            new_node = Node(current_node, node_position)
 
            # Append
            children.append(new_node)
 
        # Loop through children
 
        for child in children:
 
            # TODO PART 4 Child is on the visited dict (use get method to check if child is in visited dict, if not found then default value is False)
 
            # Skip nodes that have already been visited
            if (visited_dict.get(child.position, False)):
                continue
 
            # TODO PART 4 Create the f, g, and h values
 
            # Calculate accumulated travel cost
            child.g = current_node.g + sqrt((child.position[0] - current_node.position[0])**2 + (child.position[1] - current_node.position[1])**2)
 
            # Heuristic costs calculated here
            child.h = heuristic_distance(child.position, end_node.position, heuristic)
 
            #Calculate total estimated cost
            child.f = child.g + child.h
 
            # Child is already in the yet_to_visit list and g cost is already lower
            child_node_in_yet_to_visit = yet_to_visit_dict.get(
                child.position, False)
            if (child_node_in_yet_to_visit is not False) and (child.g >= child_node_in_yet_to_visit.g):
                continue
 
            # Add the child to the yet_to_visit list
            yet_to_visit_dict[child.position] = child
 