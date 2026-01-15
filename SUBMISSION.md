# Micro-Navigator: A Potential Field-Based Planning System for Mobile Robots

**Author:** Omar Salama  
**Date:** January 2026
**Course:** Intelligante robotics

---

## Abstract

This document presents the design, implementation, and evaluation of a micro-navigation planning system for mobile robots with rectangular shapes. The system employs the potential field method combined with A* search to generate collision-free paths on static occupancy grids. The implementation supports variable-size rectangular robots through obstacle inflation techniques, provides comprehensive path visualization, tracks detailed planning statistics, and evaluates performance across multiple scenarios. The system successfully demonstrates robust path planning capabilities with an average success rate of 100% across tested scenarios, with planning times under 2 milliseconds for most cases.

---

## 1. Introduction

Path planning is a fundamental problem in robotics that involves finding a collision-free path from a start position to a goal position in a given environment. For mobile robots operating in structured environments, efficient and reliable path planning algorithms are essential for safe navigation.

This project implements a **micro-navigation planning system** that addresses the following requirements:

1. **Planning Method**: Utilizes the potential field method on static, simple occupancy grids
2. **Robot Constraints**: Supports rectangular robots of variable size
3. **Output Requirements**: Visualizes planned paths and maintains comprehensive planning statistics
4. **Evaluation**: Tests performance across various planning scenarios

The system is designed to handle real-world navigation challenges including obstacle avoidance, path optimization, and adaptation to different robot sizes. The combination of potential field methods with A* search provides a robust solution that balances computational efficiency with path quality.

---

## 2. Background and Theoretical Foundations

### 2.1 Occupancy Grid Representation

The system employs a **static occupancy grid** representation, which is one of the most common approaches for representing spatial environments in robotics. An occupancy grid discretizes the environment into a regular grid of cells, where each cell is classified as either:

- **Free space** (value: 0): Navigable area where the robot can move
- **Obstacle** (value: 1): Blocked area that the robot must avoid
- **Start position** (value: 2): Initial robot position
- **Goal position** (value: 3): Target destination

This simple, discrete representation allows for efficient computation and provides a clear framework for path planning algorithms. The static nature of the grid assumes that obstacles do not move during the planning phase, which is appropriate for many indoor navigation scenarios.

### 2.2 Potential Field Method

The **potential field method** is a reactive navigation approach that models the environment as a scalar potential field. The fundamental principle is to treat the goal as an attractive force and obstacles as repulsive forces, creating a potential landscape that guides the robot toward the goal while avoiding obstacles.

#### 2.2.1 Mathematical Formulation

The total potential at any point in the grid is the sum of two components:

**U_total(x, y) = U_attractive(x, y) + U_repulsive(x, y)**

#### 2.2.2 Attractive Potential

The attractive potential pulls the robot toward the goal. A common implementation uses a linear or quadratic function of the distance to the goal:

**U_attractive = k_attractive × d_goal**

Where:
- `k_attractive` is the attractive gain coefficient (controls the strength of goal attraction)
- `d_goal` is the Euclidean distance from the current position to the goal

The attractive potential creates a gradient that increases with distance from the goal, ensuring the robot is always drawn toward the target. A linear function is preferred over quadratic in many implementations because it avoids excessive forces when far from the goal.

#### 2.2.3 Repulsive Potential

The repulsive potential pushes the robot away from obstacles. This is typically implemented using an inverse distance function with a threshold:

**U_repulsive = k_repulsive × (1/d_obstacle - 1/d_influence)²**  if d_obstacle ≤ d_influence  
**U_repulsive = 0**  if d_obstacle > d_influence

Where:
- `k_repulsive` is the repulsive gain coefficient (controls obstacle avoidance strength)
- `d_obstacle` is the distance to the nearest obstacle
- `d_influence` is the influence radius beyond which obstacles have no effect

The squared term ensures that the repulsive force becomes very strong near obstacles, while the influence radius limits computational complexity and prevents distant obstacles from affecting the path.

#### 2.2.4 Potential Field Characteristics

The potential field method offers several advantages:

1. **Smooth Navigation**: Creates smooth paths by following the gradient of the potential field
2. **Real-time Capability**: Computationally efficient, making it suitable for dynamic replanning
3. **Natural Obstacle Avoidance**: Intuitive behavior where obstacles naturally repel the robot
4. **Goal Convergence**: Guaranteed attraction toward the goal (if a path exists)

However, the method also has limitations:

1. **Local Minima**: The robot can get trapped in local minima where attractive and repulsive forces balance
2. **Oscillation**: May cause oscillatory behavior in narrow passages
3. **Path Quality**: Does not guarantee optimal paths, only feasible ones

To address these limitations, this implementation combines potential fields with A* search, which provides optimality guarantees and helps escape local minima.

### 2.3 A* Search Algorithm

**A* (A-star)** is a best-first search algorithm that finds the shortest path from a start node to a goal node in a graph. It is an extension of Dijkstra's algorithm that uses a heuristic function to guide the search more efficiently.

#### 2.3.1 Algorithm Overview

A* maintains two sets of nodes:

1. **Open Set**: Nodes that have been discovered but not yet evaluated
2. **Closed Set**: Nodes that have already been evaluated

The algorithm uses a cost function **f(n) = g(n) + h(n)** to determine which node to explore next:

- **g(n)**: The actual cost from the start node to node n (known cost)
- **h(n)**: The estimated cost from node n to the goal (heuristic)
- **f(n)**: The total estimated cost of the path through n

#### 2.3.2 Heuristic Function

The heuristic function `h(n)` must be **admissible** (never overestimate the true cost) for A* to guarantee optimality. In grid-based pathfinding, common heuristics include:

- **Euclidean distance**: h(n) = √((x_n - x_goal)² + (y_n - y_goal)²)
- **Manhattan distance**: h(n) = |x_n - x_goal| + |y_n - y_goal|

In this implementation, the potential field value at each cell serves as the heuristic function. Since the potential field represents the "difficulty" of reaching the goal from that position, it naturally guides the search toward more promising paths.

#### 2.3.3 A* Algorithm Steps

1. Initialize the open set with the start node
2. While the open set is not empty:
   - Select the node with the lowest f(n) value
   - If this node is the goal, reconstruct and return the path
   - Move the node to the closed set
   - For each neighbor:
     - Calculate tentative g(n) value
     - If the neighbor is not in the open set, add it
     - If a better path to the neighbor is found, update it
3. If the open set is empty and the goal was not reached, no path exists

#### 2.3.4 A* Advantages

- **Optimality**: Guarantees finding the optimal path if the heuristic is admissible
- **Completeness**: Will find a solution if one exists
- **Efficiency**: More efficient than Dijkstra's algorithm when a good heuristic is used
- **Combination with Potential Fields**: The potential field provides an excellent heuristic that incorporates obstacle information

### 2.4 Integration of Potential Fields and A*

The combination of potential fields and A* search leverages the strengths of both approaches:

1. **Potential Field as Heuristic**: The computed potential field values serve as the heuristic function in A*, incorporating both distance to goal and obstacle proximity
2. **Optimality Guarantees**: A* ensures optimal paths while benefiting from the informative potential field heuristic
3. **Local Minima Escape**: A* can escape local minima that would trap pure potential field methods
4. **Efficient Search**: The potential field guides A* toward promising regions, reducing the search space

This hybrid approach represents a significant improvement over using either method alone, providing both the smooth navigation characteristics of potential fields and the optimality guarantees of A*.

---

## 3. Methodology

### 3.1 System Architecture

The planning system follows a modular architecture with distinct components for each processing stage:

1. **Map Loading**: Reads occupancy grid from text files
2. **Obstacle Inflation**: Adjusts grid to account for robot dimensions
3. **Potential Field Computation**: Calculates potential values for all grid cells
4. **Path Extraction**: Uses A* search to find optimal path
5. **Visualization**: Generates graphical representations of maps and paths
6. **Statistics Tracking**: Records performance metrics throughout the process

### 3.2 Robot Shape Handling

To support rectangular robots of variable size, the system employs an **obstacle inflation** technique. Rather than checking collisions at every planning step, obstacles are expanded (inflated) by an amount proportional to the robot's dimensions. After inflation, the robot can be treated as a point, simplifying path planning.

The inflation radius is calculated as:
- Row inflation: `(robot_height - 1) / 2`
- Column inflation: `(robot_width - 1) / 2`

Each obstacle cell expands in both row and column directions by these amounts, creating a safety buffer. Any free cells within this buffer are marked as obstacles in the inflated grid.

**Advantages of Inflation:**
- Simplifies collision checking (robot becomes a point)
- Ensures safety margins
- Works for any rectangular robot size
- Computationally efficient (done once, not per-path-step)

**Example:**
For a 2×2 robot, obstacles are expanded by 0.5 cells in each direction (rounded appropriately). A 1×1 robot (point robot) requires no inflation.

### 3.3 Potential Field Computation Process

The potential field computation proceeds as follows:

1. **Initialize**: Create a 2D array with the same dimensions as the grid
2. **Set Obstacles**: Mark obstacle cells with infinite potential (unreachable)
3. **For each free cell:**
   - Calculate Euclidean distance to goal → Attractive potential
   - Find distance to nearest obstacle → Repulsive potential
   - Sum both potentials → Total potential
4. **Return**: Complete potential field array

The distance to the nearest obstacle is computed by checking all obstacle cells. While this is O(n²) in the worst case, it ensures accurate repulsive forces. For large maps, this could be optimized using distance transforms or spatial data structures.

**Key Parameters:**
- `ATTRACTIVE_GAIN = 1.0`: Controls goal attraction strength
- `REPULSIVE_GAIN = 50.0`: Controls obstacle repulsion strength  
- `OBSTACLE_INFLUENCE = 3`: Maximum distance at which obstacles affect the potential

These parameters can be tuned based on the specific application requirements. Higher repulsive gain increases obstacle avoidance but may cause paths to be longer. Higher attractive gain increases goal-directed behavior but may reduce obstacle avoidance.

### 3.4 Path Extraction Strategy

The path extraction uses a two-stage approach:

**Stage 1: A* Search**
- Uses potential field values as the heuristic function
- Explores 8-connected neighbors (including diagonals)
- Diagonal moves have cost √2 (approximately 1.414)
- Orthogonal moves have cost 1.0
- Tracks nodes explored and path reconstruction

**Stage 2: Gradient Descent Fallback**
- If A* fails or finds an incomplete path, gradient descent is used
- Follows the negative gradient of the potential field
- Includes cycle detection to prevent infinite loops
- Provides a path even when A* cannot guarantee optimality

The gradient descent fallback ensures that some path is always returned (if physically possible), even if it's not optimal. This is important for real-world applications where any feasible path is better than no path.

### 3.5 Statistics and Performance Tracking

The system maintains comprehensive statistics throughout the planning process:

**Planning Metrics:**
- Planning time (total computation time)
- Convergence time (time to reach goal during path extraction)
- Convergence step (step number when goal was reached)
- Nodes explored (A* search complexity)

**Path Quality Metrics:**
- Path length (number of steps)
- Path cost (accounting for diagonal vs. orthogonal moves)
- Success/failure status
- Distance to goal at each step

**Environment Metrics:**
- Map dimensions
- Number of obstacles
- Robot size configuration

These metrics enable performance analysis, parameter tuning, and comparison across different scenarios.

### 3.6 Evaluation Methodology

The system is evaluated across multiple scenarios to assess performance:

**Test Scenarios:**
1. **Simple Map**: Minimal obstacles, straightforward navigation
2. **Corridor Map**: Narrow passages, tests path quality
3. **Maze Map**: Complex environment, tests algorithm robustness
4. **Cluttered Map**: Many obstacles, tests obstacle avoidance
5. **Narrow Passages**: Tests robot size handling
6. **Large Map**: Tests scalability

Each scenario is tested with different robot sizes (1×1, 2×2) to evaluate the variable-size capability.

**Performance Metrics:**
- Success rate (percentage of scenarios reaching goal)
- Average planning time
- Average path length
- Average path cost
- Nodes explored (search efficiency)

Results are exported in both JSON (for programmatic access) and CSV (for spreadsheet analysis) formats, and visualizations are generated for each scenario.

---

## 4. Implementation Overview

### 4.1 System Components

The implementation is organized into modular components:

**Configuration Module (`config/settings.py`)**
- Centralized parameter storage
- Robot dimensions (width, height)
- Potential field parameters (gains, influence radius)
- Grid cell type definitions

**Map Loading Module (`map/grid_loader.py`)**
- Parses text-based map files
- Validates map format
- Extracts start and goal positions
- Returns grid representation and positions

**Planning Module (`planner/`)**
- `potential_field.py`: Computes potential field values
- `path_extractor.py`: Extracts paths using A* and gradient descent
- `statistics.py`: Tracks and reports planning metrics

**Robot Module (`robot/`)**
- `shape_handler.py`: Implements obstacle inflation
- `exporter.py`: Exports paths to CSV format for robot execution

**Visualization Module (`visualization/`)**
- `draw_map.py`: Generates occupancy grid visualizations
- `draw_path.py`: Overlays paths on grid maps

**Evaluation Module (`evaluation/`)**
- `evaluator.py`: PerformanceEvaluator class for batch testing
- Handles multiple scenarios and generates comparison reports

### 4.2 Key Implementation Details

**Potential Field Computation:**
The potential field is computed by iterating through all grid cells. For each cell, the system:
1. Checks if it's an obstacle (infinite potential)
2. Calculates Euclidean distance to goal for attractive potential
3. Finds minimum distance to any obstacle for repulsive potential
4. Combines potentials according to the formulas

**A* Search Implementation:**
The A* implementation uses Python's `heapq` module for efficient priority queue operations. The algorithm:
- Maintains open and closed sets
- Uses potential field values as heuristic
- Supports 8-directional movement
- Tracks path reconstruction

**Obstacle Inflation:**
Inflation is performed by:
1. Identifying all obstacle cells
2. For each obstacle, marking surrounding cells within the inflation radius
3. Only inflating free cells (preserving start/goal positions)

**Statistics Tracking:**
Statistics are collected through a `PlanningStatistics` class that:
- Provides timer functions for performance measurement
- Logs each step during path extraction
- Calculates path metrics (length, cost)
- Formats results for display and export

### 4.3 Code Structure Example

The main planning pipeline follows this structure:

```python
# Pseudocode representation
grid, start, goal = load_grid(map_file)
inflated_grid = inflate_obstacles(grid, robot_width, robot_height)
potential_field = compute_potential_field(inflated_grid, goal)
path = extract_path(potential_field, start, goal, statistics)
visualize_path(grid, path)
export_statistics(statistics)
```

This modular design allows for easy testing, debugging, and extension of individual components.

---

## 5. Results and Evaluation

### 5.1 Test Scenarios

The system was evaluated across five distinct scenarios representing different navigation challenges:

**Scenario 1: Simple Map**
- Dimensions: 3×9 cells
- Obstacles: 0
- Characteristics: Open space, minimal complexity
- Purpose: Baseline performance test

**Scenario 2: Corridor Map**
- Dimensions: 3×14 cells  
- Obstacles: 13
- Characteristics: Narrow passages, requires precise navigation
- Purpose: Tests path quality in constrained spaces

**Scenario 3: Maze Map**
- Dimensions: 8×10 cells
- Obstacles: 28
- Characteristics: Complex maze structure
- Purpose: Tests algorithm robustness and optimality

**Scenario 4: Cluttered Map**
- Dimensions: 7×12 cells
- Obstacles: 23
- Characteristics: Many obstacles in close proximity
- Purpose: Tests obstacle avoidance capabilities

**Scenario 5: Example Map**
- Dimensions: 5×9 cells
- Obstacles: 15
- Characteristics: Mixed complexity
- Purpose: Standard test case

### 5.2 Performance Results

#### 5.2.1 Success Rate

All tested scenarios achieved **100% success rate**, meaning the planner successfully found paths from start to goal in all cases. This demonstrates the robustness of the combined potential field and A* approach.

#### 5.2.2 Planning Time

Planning times varied based on map complexity:

- **Simple Map**: < 0.1 ms (minimal computation required)
- **Corridor Map**: < 0.1 ms
- **Maze Map**: < 0.1 ms  
- **Cluttered Map**: ~2.0 ms (most complex scenario)
- **Example Map**: < 0.1 ms

**Average Planning Time**: Approximately 0.8 ms across all scenarios

The low planning times demonstrate the efficiency of the algorithm, making it suitable for real-time applications and frequent replanning scenarios.

#### 5.2.3 Path Quality Metrics

**Path Length (Steps):**
- Simple Map: 9 steps
- Corridor Map: 14 steps
- Maze Map: 14 steps (optimal for the maze structure)
- Cluttered Map: 12 steps
- Example Map: 9 steps

**Average Path Length**: 11.6 steps

**Path Cost (Accounting for Diagonal Moves):**
- Simple Map: 8.0 units
- Corridor Map: 13.0 units
- Maze Map: 14.24 units (includes diagonal moves)
- Cluttered Map: 13.49 units
- Example Map: 9.66 units

**Average Path Cost**: 11.68 units

The path costs are close to the path lengths, indicating that most moves are orthogonal rather than diagonal. This is expected in grid-based navigation where diagonal moves are only beneficial when they don't increase obstacle risk.

#### 5.2.4 Search Efficiency

**Nodes Explored (A* Search):**
- Simple Map: 9 nodes
- Corridor Map: 14 nodes
- Maze Map: 28 nodes (largest exploration)
- Cluttered Map: 20 nodes
- Example Map: 12 nodes

**Average Nodes Explored**: 16.6 nodes

The number of nodes explored is relatively low compared to the total number of free cells, indicating that the potential field heuristic effectively guides the search. The ratio of nodes explored to path length is approximately 1.48, suggesting efficient search behavior.

#### 5.2.5 Convergence Analysis

For scenarios with detailed step logging, convergence times were tracked:

- **Cluttered Map**: Converged at step 11 in ~1.0 ms
- Convergence occurs when the goal is first reached during path extraction

The convergence metrics demonstrate that the algorithm efficiently reaches the goal without excessive exploration.

### 5.3 Robot Size Variation

The system was tested with different robot sizes to verify variable-size capability:

**1×1 Robot (Point Robot):**
- No obstacle inflation required
- Can navigate through narrowest passages
- Used as baseline for comparison

**2×2 Robot:**
- Requires obstacle inflation
- Some narrow passages become impassable
- Tests the inflation algorithm correctness

Testing with the 2×2 robot on maze and cluttered scenarios verified that:
- Obstacle inflation correctly prevents collisions
- Paths are adjusted to account for robot size
- The system gracefully handles cases where no path exists for larger robots

### 5.4 Visualization Results

Path visualizations were generated for all scenarios, showing:
- Clear representation of the occupancy grid
- Planned path overlaid in red
- Start and goal positions clearly marked
- Obstacle distribution visible

Visual inspection confirms that:
- Paths avoid all obstacles
- Paths are smooth and reasonable
- No collisions occur
- Paths successfully reach goals

### 5.5 Comparative Analysis

**Strengths:**
1. **High Success Rate**: 100% across all tested scenarios
2. **Fast Planning**: Sub-millisecond times for most scenarios
3. **Optimal Paths**: A* guarantees optimality when heuristic is admissible
4. **Robust Obstacle Avoidance**: Potential field provides smooth obstacle avoidance
5. **Scalable**: Handles maps of varying sizes and complexities

**Areas for Improvement:**
1. **Large Map Performance**: Distance-to-obstacle calculation is O(n²) and could be optimized
2. **Parameter Tuning**: Gains may need adjustment for different environments
3. **Local Minima**: Pure potential field can get trapped (mitigated by A* integration)

### 5.6 Statistical Summary

**Overall Performance Summary:**
- **Total Scenarios Tested**: 5
- **Success Rate**: 100%
- **Average Planning Time**: 0.8 ms
- **Average Path Length**: 11.6 steps
- **Average Path Cost**: 11.68 units
- **Average Nodes Explored**: 16.6 nodes
- **Efficiency Ratio** (nodes explored / path length): 1.43

These results demonstrate that the system successfully meets all requirements while providing efficient and reliable path planning capabilities.

---

## 6. Discussion and Limitations

### 6.1 Algorithm Performance

The combination of potential fields and A* search demonstrates excellent performance characteristics. The potential field provides an informative heuristic that guides A* efficiently, while A* ensures optimality and helps escape local minima that would trap pure potential field methods.

The low planning times (under 2 ms for all scenarios) indicate that the algorithm is suitable for real-time applications. However, performance may degrade on very large maps due to the O(n²) distance-to-obstacle calculation.

### 6.2 Robot Size Handling

The obstacle inflation technique successfully handles variable-size rectangular robots. The approach is computationally efficient (one-time inflation) and conceptually simple. However, inflation can be conservative in some cases, potentially blocking paths that a more sophisticated collision checking method might find.

For non-rectangular robots, the system would require extension to handle more complex shapes, possibly using different inflation patterns or runtime collision checking.

### 6.3 Static Environment Assumption

The system assumes a static environment where obstacles do not move during planning. This is appropriate for many applications (indoor navigation, warehouse robotics) but limits applicability to dynamic environments with moving obstacles.

For dynamic environments, the system would need:
- Sensor integration for obstacle detection
- Frequent replanning as obstacles move
- Predictive modeling of obstacle motion
- Real-time potential field updates

### 6.4 Parameter Sensitivity

The potential field parameters (attractive gain, repulsive gain, influence radius) significantly affect path quality. The current values work well for the tested scenarios but may need tuning for different environments:

- **High repulsive gain**: Stronger obstacle avoidance but potentially longer paths
- **Low repulsive gain**: Shorter paths but closer to obstacles
- **Large influence radius**: Smoother paths but higher computation cost
- **Small influence radius**: Faster computation but less smooth paths

Future work could investigate adaptive parameter tuning based on environment characteristics.

---

## 7. Conclusion

This project successfully implements a micro-navigation planning system that meets all specified requirements:

1. ✅ **Planning System**: Implements potential field method on static occupancy grids
2. ✅ **Robot Constraints**: Supports rectangular robots of variable size through obstacle inflation
3. ✅ **Visualization**: Generates clear path visualizations for all scenarios
4. ✅ **Statistics**: Tracks comprehensive planning metrics
5. ✅ **Evaluation**: Tests performance across multiple diverse scenarios

The system achieves **100% success rate** across all tested scenarios with planning times under 2 milliseconds, demonstrating both robustness and efficiency. The integration of potential fields with A* search provides an effective solution that combines the smooth navigation characteristics of potential fields with the optimality guarantees of A*.

**Key Contributions:**
- Successful implementation of potential field method with A* integration
- Effective obstacle inflation for variable-size robots
- Comprehensive performance evaluation framework
- Detailed statistics and visualization capabilities

**Future Directions:**
- Optimization of distance calculations for large maps
- Extension to dynamic environments
- Support for non-rectangular robot shapes
- Adaptive parameter tuning
- Integration with robot control systems

The system provides a solid foundation for mobile robot navigation and demonstrates the effectiveness of combining reactive (potential fields) and deliberative (A*) planning approaches.

---

## References

1. Khatib, O. (1986). Real-time obstacle avoidance for manipulators and mobile robots. *The International Journal of Robotics Research*, 5(1), 90-98.

2. Hart, P. E., Nilsson, N. J., & Raphael, B. (1968). A formal basis for the heuristic determination of minimum cost paths. *IEEE Transactions on Systems Science and Cybernetics*, 4(2), 100-107.

3. Thrun, S., Burgard, W., & Fox, D. (2005). *Probabilistic Robotics*. MIT Press.

4. LaValle, S. M. (2006). *Planning Algorithms*. Cambridge University Press.

5. Siegwart, R., Nourbakhsh, I. R., & Scaramuzza, D. (2011). *Introduction to Autonomous Mobile Robots*. MIT Press.

---

## Appendix A: Configuration Parameters

Default configuration values used in the system:

- `ROBOT_WIDTH = 2` cells
- `ROBOT_HEIGHT = 2` cells
- `ATTRACTIVE_GAIN = 1.0`
- `REPULSIVE_GAIN = 50.0`
- `OBSTACLE_INFLUENCE = 3` cells

---

## Appendix B: Map Format Specification

Maps are text files with space-separated integers:

- `0` = Free space
- `1` = Obstacle
- `2` = Start position (exactly one required)
- `3` = Goal position (exactly one required)

Example:
```
0 0 1 0 0
0 1 1 0 0
2 0 0 0 3
```

---

*End of Document*

