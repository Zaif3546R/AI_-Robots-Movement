import sys
import os
from collections import deque

# ==========================================
# 1. DATA STRUCTURES
# ==========================================

class Robot:
    def __init__(self, id, priority, energy, start, goal, checkpoints):
        self.id = id
        self.priority = priority
        self.energy = energy
        self.start = start  # (x, y)
        self.goal = goal    # (x, y)
        self.checkpoints = checkpoints # List of (x, y)
        self.path = None    # Will store list of (x, y)
        self.status = "Pending" # Pending, Success, Error

# ==========================================
# 2. INPUT PARSING
# ==========================================

def parse_input(filename):
    """
    Reads input.txt and returns grid dimensions, grid data, and robot list.
    Handles the coordinate system conversion (Input is top-down, Grid is bottom-up).
    """
    with open(filename, 'r') as f:
        lines = [line.strip() for line in f.readlines() if line.strip()]
    
    iterator = iter(lines)
    
    # 1. Grid Dimensions
    try:
        n_m = next(iterator).split()
        N, M = int(n_m[0]), int(n_m[1])
    except StopIteration:
        return None, None, None

    # 2. Grid Data
    # Input Line 1 -> y = N-1 (Top)
    # Input Line N -> y = 0 (Bottom)
    # We store grid as grid[y][x] for easier access
    grid = [['' for _ in range(M)] for _ in range(N)]
    
    for i in range(N):
        line = next(iterator)
        y = N - 1 - i  # Convert input line index to coordinate y
        for x, char in enumerate(line):
            grid[y][x] = char

    # 3. Robots
    try:
        R = int(next(iterator))
    except StopIteration:
        return (N, M), grid, []

    robots = []
    for _ in range(R):
        r_id, priority, energy = map(int, next(iterator).split())
        start_x, start_y = map(int, next(iterator).split())
        goal_x, goal_y = map(int, next(iterator).split())
        
        K = int(next(iterator))
        checkpoints = []
        for _ in range(K):
            cp_x, cp_y = map(int, next(iterator).split())
            checkpoints.append((cp_x, cp_y))
            
        robots.append(Robot(r_id, priority, energy, (start_x, start_y), (goal_x, goal_y), checkpoints))

    return (N, M), grid, robots

# ==========================================
# 3. CORE LOGIC (MOVEMENT & CONSTRAINTS)
# ==========================================

def get_valid_moves(x, y, grid, N, M):
    """
    Returns list of valid (next_x, next_y) based on grid constraints.
    Includes 'Wait' action (staying in place).
    Respects One-Way cells (^, v, <, >).
    """
    moves = []
    
    # Check bounds
    if not (0 <= x < M and 0 <= y < N):
        return []
        
    cell = grid[y][x]
    
    # Define potential moves based on one-way constraints
    # If cell is '.', can go any direction + wait
    # If cell is '^', MUST go Up (y+1)
    # If cell is 'v', MUST go Down (y-1)
    # If cell is '<', MUST go Left (x-1)
    # If cell is '>', MUST go Right (x+1)
    
    potential = []
    
    if cell == '.':
        potential = [(x, y+1), (x, y-1), (x-1, y), (x+1, y), (x, y)] # Include Wait
    elif cell == '^':
        potential = [(x, y+1), (x, y)] # Must go Up, or Wait (Wait is usually allowed on any cell)
    elif cell == 'v':
        potential = [(x, y-1), (x, y)]
    elif cell == '<':
        potential = [(x-1, y), (x, y)]
    elif cell == '>':
        potential = [(x+1, y), (x, y)]
    elif cell == 'X':
        return [] # Should not happen if start/checkpoints are valid
    else:
        potential = [(x, y)] # Fallback to wait

    # Filter valid moves
    for nx, ny in potential:
        # Check Bounds
        if not (0 <= nx < M and 0 <= ny < N):
            continue
        # Check Obstacle
        if grid[ny][nx] == 'X':
            continue
        # Note: We do NOT check collisions here (done in BFS)
        moves.append((nx, ny))
        
    return moves

def is_collision_free(curr_x, curr_y, next_x, next_y, t, reservations, edge_reservations):
    """
    Checks if the next move is collision-free against higher-priority robots.
    Prevents both vertex collisions and edge-swap collisions.
    """
    if (next_x, next_y, t) in reservations:
        return False
    # Edge swap conflict: another robot moves (next -> current) at same time.
    if (next_x, next_y, curr_x, curr_y, t) in edge_reservations:
        return False
    return True

# ==========================================
# 4. SEARCH ALGORITHM (BFS)
# ==========================================

def bfs_plan(robot, grid, N, M, reservations, edge_reservations):
    """
    Implements Breadth-First Search to find the shortest path.
    State: (x, y, checkpoint_index, time)
    """
    start_pos = robot.start
    goal_pos = robot.goal
    checkpoints = robot.checkpoints
    max_energy = robot.energy
    
    # Initial State: (x, y, next_checkpoint_index, time)
    # We start at time 0 at start position
    initial_state = (start_pos[0], start_pos[1], 0, 0)

    # Start cell cannot already be occupied at time 0 by a higher-priority robot.
    if (start_pos[0], start_pos[1], 0) in reservations:
        robot.status = "Error"
        return False
    
    # Queue for BFS: stores (state, path_so_far)
    # path_so_far is list of (x, y)
    queue = deque()
    queue.append((initial_state, [start_pos]))
    
    # Visited set to prevent cycles: (x, y, cp_idx, time)
    # Note: Including time in visited is crucial for time-dependent obstacles
    visited = set()
    visited.add(initial_state)
    
    while queue:
        (cx, cy, c_cp_idx, c_time), path = queue.popleft()
        
        # Check Energy Constraint
        # Current path length (edges) is c_time. 
        # If we move, new time will be c_time + 1.
        if c_time > max_energy:
            continue
            
        # Check Goal Condition
        # Goal is reached if at goal_pos AND all checkpoints visited
        if (cx, cy) == goal_pos and c_cp_idx == len(checkpoints):
            robot.path = path
            robot.status = "Success"
            return True
        
        # Generate Neighbors
        moves = get_valid_moves(cx, cy, grid, N, M)
        
        for nx, ny in moves:
            new_time = c_time + 1
            
            # 1. Check Collision with higher priority robots
            if not is_collision_free(cx, cy, nx, ny, new_time, reservations, edge_reservations):
                continue
            
            # 2. Update Checkpoint Index
            new_cp_idx = c_cp_idx
            if c_cp_idx < len(checkpoints):
                if (nx, ny) == checkpoints[c_cp_idx]:
                    new_cp_idx += 1
            
            # 3. Create New State
            new_state = (nx, ny, new_cp_idx, new_time)
            
            # 4. Check Visited
            if new_state not in visited:
                visited.add(new_state)
                new_path = path + [(nx, ny)]
                queue.append((new_state, new_path))
                
    # If queue empty and no path found
    robot.status = "Error"
    return False

# ==========================================
# 5. MAIN EXECUTION
# ==========================================

def main():
    base_dir = os.path.dirname(os.path.abspath(__file__))
    input_path = os.path.join(base_dir, 'input.txt')
    output_path = os.path.join(base_dir, 'output.txt')

    # 1. Parse Input
    dimensions, grid, robots = parse_input(input_path)
    if not grid:
        print("Error reading input file.")
        return

    N, M = dimensions
    
    # 2. Sort Robots by Priority (Descending)
    # Higher priority robots plan first and reserve space
    robots.sort(key=lambda r: r.priority, reverse=True)
    
    # 3. Global Reservations Set (x, y, t)
    global_reservations = set()
    global_edge_reservations = set()
    
    # 4. Plan Paths Sequentially
    for robot in robots:
        # Run BFS for this robot
        success = bfs_plan(robot, grid, N, M, global_reservations, global_edge_reservations)
        
        # If successful, add its path to reservations
        if success:
            for t, (x, y) in enumerate(robot.path):
                global_reservations.add((x, y, t))
            for t in range(1, len(robot.path)):
                px, py = robot.path[t - 1]
                cx, cy = robot.path[t]
                global_edge_reservations.add((px, py, cx, cy, t))
    
    # 5. Sort Robots by ID for Output (Ascending)
    robots.sort(key=lambda r: r.id)
    
    # 6. Write Output
    with open(output_path, 'w') as f:
        for robot in robots:
            f.write(f"Robot {robot.id}:\n")
            if robot.status == "Success":
                # Format Path: (x0,y0)->(x1,y1)->...
                path_str = "->".join([f"({x},{y})" for x, y in robot.path])
                f.write(f"Path: {path_str}\n")
                
                # Time = Steps = Len(Path) - 1
                total_time = len(robot.path) - 1
                # Energy = Time (1 unit per move/wait)
                total_energy = total_time
                
                f.write(f"Total Time: {total_time} Total Energy: {total_energy}\n")
            else:
                f.write(f"Error: No valid path found for Robot {robot.id}\n")
            
            f.write("\n") # Blank line between robots

if __name__ == "__main__":
    main()