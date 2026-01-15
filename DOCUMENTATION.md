# Micro-Navigator Documentation

## Table of Contents

1. [Overview](#overview)
2. [Architecture](#architecture)
3. [Installation](#installation)
4. [Quick Start](#quick-start)
5. [Configuration](#configuration)
6. [Map Format](#map-format)
7. [Algorithm Details](#algorithm-details)
8. [Module Reference](#module-reference)
9. [Usage Examples](#usage-examples)
10. [Evaluation System](#evaluation-system)
11. [Troubleshooting](#troubleshooting)

---

## Overview

**Micro-Navigator** is a micro-navigation planning system implementing the potential field method on static, simple occupancy grids. It is designed for rectangular robots of variable size, with plan visualization and comprehensive planning statistics tracking.

### Requirements Compliance

This implementation fully satisfies all specified requirements:

#### ✅ Core Task: Potential Field Method on Static Occupancy Grid
- **Implementation**: `planner/potential_field.py`
- **Details**: Implements attractive potential (goal attraction) and repulsive potential (obstacle avoidance) on a static 2D occupancy grid
- **Grid Format**: Simple text-based format with integers representing free space (0), obstacles (1), start (2), and goal (3)

#### ✅ Robot Constraints: Rectangular Shape of Variable Size
- **Implementation**: `robot/shape_handler.py`
- **Details**: 
  - Obstacle inflation technique accounts for rectangular robot dimensions
  - Configurable robot width and height in `config/settings.py`
  - Supports any rectangular size through inflation radius calculation
  - Collision checking validates robot placement

#### ✅ Output: Plan Visualization and Statistics Tracking
- **Visualization**: `visualization/draw_map.py`, `visualization/draw_path.py`
  - Generates `map_output.png` showing the occupancy grid
  - Generates `path_output.png` showing the planned path overlaid on the grid
- **Statistics**: `planner/statistics.py`
  - Tracks planning time, convergence time, path length, path cost
  - Records nodes explored, success/failure status
  - Provides step-by-step logging with distance to goal
  - Exports statistics in JSON and CSV formats

#### ✅ Evaluation: Performance Testing with Various Scenarios
- **Implementation**: `run_evaluation.py`, `test_metrics.py`, `evaluation/evaluator.py`
- **Details**:
  - Tests multiple map layouts (simple, corridor, maze, cluttered, narrow, large)
  - Evaluates different robot sizes
  - Generates comparison tables and summary statistics
  - Produces detailed metrics with step-by-step analysis
  - Outputs results to `evaluation/` and `test_results/` directories

### Key Features

- **Potential Field Path Planning**: Uses attractive and repulsive forces to guide path planning
- **Variable Robot Size Support**: Handles rectangular robots of any size through obstacle inflation
- **A* Search Integration**: Combines potential fields with A* for robust pathfinding
- **Comprehensive Evaluation**: Built-in performance evaluation across multiple scenarios
- **Visualization**: Generates visual representations of maps and paths
- **Statistics Tracking**: Detailed performance metrics and path quality analysis
- **CSV Export**: Exports paths in CSV format for robot execution

---

## Architecture

The project is organized into several modules:

```
micronavigator-main/
├── config/          # Configuration settings
├── map/            # Map loading and grid utilities
├── planner/        # Path planning algorithms
├── robot/          # Robot shape handling and path export
├── visualization/  # Map and path visualization
└── evaluation/     # Performance evaluation tools
```

### Data Flow

1. **Map Loading**: Text file → Grid representation
2. **Obstacle Inflation**: Grid → Inflated grid (accounts for robot size)
3. **Potential Field Computation**: Inflated grid + Goal → Potential field
4. **Path Extraction**: Potential field + Start → Path
5. **Visualization & Export**: Path → Images and CSV files

---

## Installation

### Requirements

- Python 3.7 or higher
- Required packages:
  - `matplotlib` (for visualization)
  - `numpy` (optional, for enhanced performance)

### Setup

1. Clone or download the repository
2. Install dependencies:

```bash
pip install matplotlib numpy
```

No additional setup required - the project is ready to use!

---

## Quick Start

### Running a Single Scenario

```bash
python main.py
```

This will:
- Load `map/example_map.txt`
- Plan a path using the robot size from `config/settings.py`
- Generate visualizations (`map_output.png`, `path_output.png`)
- Export the path to `robot/path_output.csv`
- Display statistics in the console

### Running Evaluation

```bash
python run_evaluation.py
```

This will:
- Test multiple scenarios with different maps and robot sizes
- Generate performance comparison tables
- Save results to `evaluation/results.json` and `evaluation/results.csv`
- Create path visualizations for each scenario

---

## Configuration

All configuration parameters are located in `config/settings.py`:

### Map Characters

```python
FREE = 0        # Free space
OBSTACLE = 1    # Obstacle
START = 2       # Starting position
GOAL = 3        # Goal position
```

### Potential Field Parameters

```python
ATTRACTIVE_GAIN = 1.0      # Strength of goal attraction
REPULSIVE_GAIN = 50.0      # Strength of obstacle repulsion
OBSTACLE_INFLUENCE = 3     # Grid cells around obstacles that repel the robot
```

**Tuning Tips:**
- **ATTRACTIVE_GAIN**: Higher values make the robot more eager to reach the goal
- **REPULSIVE_GAIN**: Higher values keep the robot further from obstacles
- **OBSTACLE_INFLUENCE**: Larger values create wider safety margins around obstacles

### Robot Settings

```python
ROBOT_WIDTH = 2    # Robot width in grid cells
ROBOT_HEIGHT = 2   # Robot height in grid cells
```

### Visualization Settings

```python
SHOW_POTENTIAL = True  # Whether to show potential field visualization
```

---

## Map Format

Maps are stored as text files with space-separated integers. Each number represents a cell type:

- `0` = Free space
- `1` = Obstacle
- `2` = Start position (must be exactly one)
- `3` = Goal position (must be exactly one)

### Example Map

```
0 0 1 0 1 0 0 0 0
0 1 1 0 1 0 1 1 0
0 0 0 0 0 0 0 1 0
1 1 0 1 1 1 0 1 0
2 0 0 0 0 1 0 0 3
```

This map is 5 rows × 9 columns, with:
- Start at position (4, 0)
- Goal at position (4, 8)
- Various obstacles throughout

### Creating Custom Maps

1. Create a text file in the `map/` directory
2. Use space-separated integers (0, 1, 2, 3)
3. Ensure exactly one START (2) and one GOAL (3)
4. Update `main.py` to load your map file

---

## Algorithm Details

### Potential Field Method

The potential field algorithm creates a scalar field where:
- **Attractive Potential**: Pulls the robot toward the goal
  - Formula: `U_att = ATTRACTIVE_GAIN × distance_to_goal`
  - Lower values near the goal, higher values far away

- **Repulsive Potential**: Pushes the robot away from obstacles
  - Formula: `U_rep = REPULSIVE_GAIN × (1/d_obs - 1/OBSTACLE_INFLUENCE)²`
  - Only active within `OBSTACLE_INFLUENCE` cells of obstacles
  - Infinite potential at obstacle cells

- **Total Potential**: `U_total = U_att + U_rep`

### Path Extraction

The system uses a two-stage approach:

1. **A* Search** (Primary):
   - Uses potential field values as heuristic
   - Explores nodes in order of `f_score = g_score + potential_value`
   - Supports 8-directional movement (including diagonals)
   - Diagonal moves cost 1.414, cardinal moves cost 1.0

2. **Gradient Descent** (Fallback):
   - If A* fails, follows the gradient of the potential field
   - Moves to the neighbor with lowest potential value
   - Includes cycle detection to prevent infinite loops

### Obstacle Inflation

To handle rectangular robots, obstacles are "inflated" before planning:

- For a robot of size `W × H`, obstacles are expanded by `(W-1)/2` and `(H-1)/2` cells
- This allows the planner to treat the robot as a point
- The inflated grid ensures the robot won't collide with obstacles

---

## Module Reference

### `map/grid_loader.py`

**Function: `load_grid(file_path)`**

Loads a grid map from a text file.

- **Parameters:**
  - `file_path` (str): Path to the map file
- **Returns:**
  - `grid` (2D list): Grid representation
  - `start` (tuple): (row, col) start position
  - `goal` (tuple): (row, col) goal position
- **Raises:**
  - `FileNotFoundError`: If map file doesn't exist
  - `ValueError`: If start or goal not found

### `planner/potential_field.py`

**Function: `compute_potential_field(grid, goal)`**

Computes the potential field for a given grid and goal.

- **Parameters:**
  - `grid` (2D list): Occupancy grid
  - `goal` (tuple): (row, col) goal position
- **Returns:**
  - `potential` (2D list): Potential field values (float)

**Function: `find_distance_to_nearest_obstacle(grid, r, c)`**

Finds the Euclidean distance to the nearest obstacle.

- **Parameters:**
  - `grid` (2D list): Occupancy grid
  - `r`, `c` (int): Row and column indices
- **Returns:**
  - `min_dist` (float): Distance to nearest obstacle

### `planner/path_extractor.py`

**Function: `extract_path(potential, start, goal, statistics=None)`**

Extracts a path from the potential field.

- **Parameters:**
  - `potential` (2D list): Potential field
  - `start` (tuple): (row, col) start position
  - `goal` (tuple): (row, col) goal position
  - `statistics` (PlanningStatistics, optional): Statistics tracker
- **Returns:**
  - `path` (list): List of (row, col) tuples

**Function: `astar_search(potential, start, goal)`**

A* search using potential field as heuristic.

- **Returns:**
  - `tuple`: (path, nodes_explored)

**Function: `gradient_descent_path(potential, start, goal)`**

Gradient descent path following.

- **Returns:**
  - `path` (list): List of (row, col) tuples

### `planner/statistics.py`

**Class: `PlanningStatistics`**

Tracks planning performance metrics with detailed step logging.

**Constructor:**
- `PlanningStatistics(enable_detailed_logging=False)`: Initialize with optional detailed logging

**Methods:**
- `reset()`: Reset all statistics
- `start_timer()`: Start timing
- `stop_timer()`: Stop timing and calculate elapsed time
- `start_path_extraction_timer()`: Start timer for path extraction (convergence tracking)
- `log_step(step_number, position, goal, method="unknown")`: Log a step during path planning
- `set_map_info(grid, robot_width, robot_height)`: Store map information
- `set_path_info(path)`: Calculate path statistics
- `set_success(success, failure_reason=None)`: Mark success/failure
- `get_summary()`: Get formatted statistics string
- `get_dict()`: Get statistics as dictionary
- `get_step_log()`: Get detailed step-by-step log
- `get_convergence_info()`: Get convergence time and step information

### `robot/shape_handler.py`

**Function: `inflate_obstacles(grid, robot_width=None, robot_height=None)`**

Inflates obstacles to account for robot size.

- **Parameters:**
  - `grid` (2D list): Original grid
  - `robot_width`, `robot_height` (int, optional): Robot dimensions
- **Returns:**
  - `inflated_grid` (2D list): Grid with inflated obstacles

**Function: `check_robot_collision(grid, position, robot_width=None, robot_height=None)`**

Checks if robot at position would collide.

- **Parameters:**
  - `grid` (2D list): Occupancy grid
  - `position` (tuple): (row, col) robot center
  - `robot_width`, `robot_height` (int, optional): Robot dimensions
- **Returns:**
  - `bool`: True if collision detected

### `robot/exporter.py`

**Function: `export_path(path, filename)`**

Exports path to CSV file.

- **Parameters:**
  - `path` (list): List of (row, col) tuples
  - `filename` (str): Output CSV file path

### `visualization/draw_map.py`

**Function: `draw_map(grid)`**

Draws the occupancy grid.

- **Parameters:**
  - `grid` (2D list): Occupancy grid
- **Output:**
  - Saves `map_output.png`

### `visualization/draw_path.py`

**Function: `draw_path(grid, path, output_file="path_output.png")`**

Draws grid with path overlay.

- **Parameters:**
  - `grid` (2D list): Occupancy grid
  - `path` (list): List of (row, col) tuples
  - `output_file` (str): Output image file path

### `evaluation/evaluator.py`

**Class: `PerformanceEvaluator`**

Evaluates planner performance across scenarios.

**Methods:**
- `run_scenario(map_file, scenario_name, robot_width=None, robot_height=None)`: Run single scenario
- `run_all_scenarios(scenario_configs)`: Run multiple scenarios
- `save_results(output_dir="evaluation")`: Save results to JSON and CSV
- `print_comparison_table()`: Print formatted comparison table
- `print_summary()`: Print overall summary statistics
- `get_summary_statistics()`: Get summary statistics dictionary

---

## Usage Examples

### Example 1: Custom Map and Robot Size

```python
from map.grid_loader import load_grid
from planner.potential_field import compute_potential_field
from planner.path_extractor import extract_path
from robot.shape_handler import inflate_obstacles
from visualization.draw_path import draw_path

# Load custom map
grid, start, goal = load_grid("map/my_custom_map.txt")

# Set robot size
robot_width = 3
robot_height = 3

# Inflate obstacles
inflated_grid = inflate_obstacles(grid, robot_width, robot_height)

# Compute potential field
potential = compute_potential_field(inflated_grid, goal)

# Extract path
path = extract_path(potential, start, goal)

# Visualize
draw_path(grid, path, "my_path.png")
```

### Example 2: Adding Custom Scenarios

Edit `run_evaluation.py` to add new scenarios:

```python
scenarios = [
    # ... existing scenarios ...
    {
        "name": "My Custom Scenario",
        "map_file": "map/my_map.txt",
        "robot_width": 2,
        "robot_height": 2,
    },
]
```

### Example 3: Accessing Statistics

```python
from planner.statistics import PlanningStatistics

stats = PlanningStatistics()
stats.set_map_info(grid, 2, 2)
stats.start_timer()

# ... perform planning ...

stats.stop_timer()
stats.set_success(True)
stats.set_path_info(path)

print(stats.get_summary())
print(stats.get_dict())
```

---

## Evaluation System

The project includes two evaluation systems:

### 1. Standard Evaluation (`run_evaluation.py`)

Provides comprehensive performance analysis across multiple scenarios.

### 2. Detailed Metrics & Testing (`test_metrics.py`)

**NEW**: Comprehensive testing with detailed step-by-step logging and convergence tracking.

#### Running Detailed Tests

```bash
python test_metrics.py
```

This script:
- Tests against **at least 3 different map layouts** (configurable)
- Logs **every step** taken during path planning
- Tracks **convergence time** (time to reach goal)
- Records **distance to goal** at each step
- Generates detailed output files for analysis

#### Metrics Tracked

- **Success Rate**: Percentage of scenarios where path reaches goal
- **Planning Time**: Total computation time in milliseconds
- **Convergence Time**: Time taken to reach the goal (NEW)
- **Convergence Step**: Step number when goal was reached (NEW)
- **Nodes Explored**: Number of nodes explored during A* search
- **Path Length**: Number of steps in the path
- **Path Cost**: Total cost accounting for diagonal moves
- **Step-by-Step Log**: Detailed log of every position visited (NEW)

#### Output Files

**Standard Evaluation:**
- `evaluation/results.json`: Detailed results in JSON format
- `evaluation/results.csv`: Results in CSV format for spreadsheet analysis
- `evaluation/*_path.png`: Path visualizations for each scenario

**Detailed Metrics Testing:**
- `test_results/detailed_results.json`: Full results with complete step logs
- `test_results/summary_results.csv`: Summary without step logs
- `test_results/*_steps.csv`: Individual step-by-step logs for each scenario
- `test_results/*_path.png`: Path visualizations

#### Step Log Format

Each step log entry contains:
- `step`: Step number (0-indexed)
- `position`: (row, col) coordinates
- `time_elapsed_ms`: Time elapsed since path extraction started
- `distance_to_goal`: Euclidean distance to goal
- `method`: Pathfinding method used ("astar" or "gradient_descent")

#### Interpreting Results

- **Success Rate**: Should be 100% for valid scenarios
- **Planning Time**: Lower is better (typically < 100ms for small maps)
- **Convergence Time**: Time to reach goal (should be ≤ planning time)
- **Convergence Step**: Step number when goal reached (useful for analyzing path efficiency)
- **Path Length**: Shorter paths are generally preferred
- **Path Cost**: Accounts for diagonal moves (may be lower than path length)
- **Step Logs**: Analyze path progression, identify bottlenecks, detect cycles

---

## Troubleshooting

### Common Issues

**1. "Path did not reach goal"**

- **Cause**: No valid path exists or obstacles block all routes
- **Solution**: 
  - Check that start and goal are in free space
  - Verify robot size isn't too large for narrow passages
  - Try reducing `REPULSIVE_GAIN` or increasing `OBSTACLE_INFLUENCE`

**2. "Map file not found"**

- **Cause**: Incorrect file path
- **Solution**: Ensure map file exists and path is correct relative to project root

**3. "Start point (2) not found in map file"**

- **Cause**: Map file missing start marker
- **Solution**: Ensure map contains exactly one cell with value `2`

**4. Slow performance on large maps**

- **Cause**: Potential field computation is O(n²) for n obstacles
- **Solution**: 
  - Use smaller maps for testing
  - Consider optimizing `find_distance_to_nearest_obstacle` with spatial indexing

**5. Path goes through obstacles**

- **Cause**: Obstacle inflation may be insufficient
- **Solution**: 
  - Verify robot size is correct
  - Check that inflation is working (inspect inflated grid)
  - Ensure obstacles are properly marked in map file

### Debug Tips

1. **Visualize the inflated grid**: Modify code to save inflated grid visualization
2. **Check potential field values**: Print potential field to verify gradients
3. **Inspect path step-by-step**: Add print statements in path extraction
4. **Verify map loading**: Print grid after loading to check format

---

## License

This project is provided as-is for educational and research purposes.

---

## Contributing

When contributing:
1. Follow the existing code style
2. Add documentation for new features
3. Test with multiple scenarios
4. Update this documentation if adding new modules

---

## Contact

For questions or issues, please refer to the project repository.

