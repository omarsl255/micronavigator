from config.settings import OBSTACLE, ROBOT_WIDTH, ROBOT_HEIGHT

def inflate_obstacles(grid, robot_width=None, robot_height=None):
    """
    Inflates obstacles to account for robot's rectangular shape.

    The robot is treated as a rectangle of size (robot_height x robot_width).
    We inflate obstacles so that planning can treat the robot as a point.

    Args:
        grid: 2D list representing the occupancy grid
        robot_width: width of robot in grid cells (default from settings)
        robot_height: height of robot in grid cells (default from settings)

    Returns:
        inflated_grid: new grid with inflated obstacles
    """
    if robot_width is None:
        robot_width = ROBOT_WIDTH
    if robot_height is None:
        robot_height = ROBOT_HEIGHT

    rows = len(grid)
    cols = len(grid[0])

    # Create a copy of the grid
    inflated_grid = [row[:] for row in grid]

    # Calculate inflation to match collision checking
    # The collision checker treats the robot center at (r, c) as occupying cells:
    #   rows: [r - half_h, r + (robot_height - half_h))
    #   cols: [c - half_w, c + (robot_width - half_w))
    # For an obstacle at (obs_r, obs_c), we need to inflate all cells (r, c) where
    # the robot centered at (r, c) would overlap with (obs_r, obs_c)
    half_h = robot_height // 2
    half_w = robot_width // 2
    
    # For a robot centered at (r, c) to overlap with obstacle at (obs_r, obs_c):
    #   r - half_h <= obs_r < r + (robot_height - half_h)
    #   c - half_w <= obs_c < c + (robot_width - half_w)
    # Solving for (r, c):
    #   r - half_h <= obs_r < r + (robot_height - half_h)
    #   => obs_r - (robot_height - half_h) < r <= obs_r + half_h
    #   => r can be in range(obs_r - (robot_height - half_h) + 1, obs_r + half_h + 1)
    # Similarly for c

    # Find all obstacle cells
    obstacles = []
    for r in range(rows):
        for c in range(cols):
            if grid[r][c] == OBSTACLE:
                obstacles.append((r, c))

    # Inflate each obstacle
    # Mark all cells (r, c) where a robot centered at (r, c) would overlap with the obstacle
    for obs_r, obs_c in obstacles:
        # Calculate the range of robot center positions that would cause overlap
        r_min = obs_r - (robot_height - half_h) + 1
        r_max = obs_r + half_h + 1
        c_min = obs_c - (robot_width - half_w) + 1
        c_max = obs_c + half_w + 1
        
        for r in range(r_min, r_max):
            for c in range(c_min, c_max):
                # Check bounds
                if 0 <= r < rows and 0 <= c < cols:
                    # Only inflate free cells (don't overwrite start/goal)
                    if inflated_grid[r][c] == 0:
                        inflated_grid[r][c] = OBSTACLE

    return inflated_grid


def check_robot_collision(grid, position, robot_width=None, robot_height=None):
    """
    Checks if a robot at the given position would collide with obstacles.

    Args:
        grid: 2D list representing the occupancy grid
        position: (row, col) tuple - center of the robot
        robot_width: width of robot in grid cells
        robot_height: height of robot in grid cells

    Returns:
        True if collision detected, False otherwise
    """
    if robot_width is None:
        robot_width = ROBOT_WIDTH
    if robot_height is None:
        robot_height = ROBOT_HEIGHT

    r, c = position
    rows = len(grid)
    cols = len(grid[0])

    # Calculate robot bounds
    # For a robot of size WxH, if centered at (r, c), it occupies H cells in row direction and W cells in col direction
    # We check cells from the top-left corner of the robot's occupied area
    half_h = robot_height // 2
    half_w = robot_width // 2
    
    # For a 2x2 robot centered at (r, c), it should occupy cells:
    # If robot_height=2, half_h=1, we check cells from (r-half_h) to (r+half_h-1) = (r-1) to (r), which is 2 cells
    # This gives us the correct 2x2 area
    row_start = r - half_h
    row_end = r + (robot_height - half_h)  # For 2x2: r + (2-1) = r+1
    col_start = c - half_w
    col_end = c + (robot_width - half_w)   # For 2x2: c + (2-1) = c+1

    # Check all cells the robot occupies
    for nr in range(row_start, row_end):
        for nc in range(col_start, col_end):
            # Out of bounds = collision
            if not (0 <= nr < rows and 0 <= nc < cols):
                return True

            # Obstacle = collision
            if grid[nr][nc] == OBSTACLE:
                return True

    return False
