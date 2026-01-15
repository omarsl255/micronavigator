# 🤖 Micro-Navigator

A micro-navigation planning system implementing the potential field method on static occupancy grids for rectangular robots of variable size.

## ✨ Features

- 🧭 **Potential Field Path Planning**: Combines attractive and repulsive forces for intelligent pathfinding
- 📏 **Variable Robot Size Support**: Handles rectangular robots of any size through obstacle inflation
- 🔍 **A* Search Integration**: Robust pathfinding with potential field heuristics
- 🎬 **Live Robot Visualization**: Interactive simulator showing robot movement in real-time
- 📊 **Path Visualization**: Generates visual representations of maps and planned paths
- 📈 **Performance Evaluation**: Comprehensive benchmarking across multiple scenarios
- 📉 **Detailed Statistics**: Tracks planning time, convergence, path length, and step-by-step analysis

## 📁 Project Structure

```
micronavigator-main/
├── config/          # Configuration settings (robot size, potential field parameters)
├── map/            # Map loading utilities and example scenarios
├── planner/        # Path planning algorithms (potential field, A*, path extraction)
├── robot/          # Robot shape handling and path export
├── visualization/  # Map, path, and live robot visualization tools
└── evaluation/     # Performance evaluation and benchmarking
```

## 🚀 Quick Start

### Prerequisites

- Python 3.7 or higher
- Required packages: `matplotlib`, `numpy` (optional)

### Installation

```bash
pip install matplotlib numpy
```

### Running Path Planning

Run a single scenario with live visualization:

```bash
python main.py
```

This will:
- Load the map from `map/example_map.txt`
- Plan a path using robot size from `config/settings.py`
- Generate static visualizations (`map_output.png`, `path_output.png`)
- Export path to `robot/path_output.csv`
- Launch **live robot simulator** showing animated path execution
- Display comprehensive planning statistics

### Running Evaluation

**Standard Evaluation** - Benchmark the planner across multiple scenarios with live visualization:

```bash
python run_evaluation.py
```

This will:
- Test all 8 scenarios (including different robot sizes)
- Show live robot simulator for each successful scenario
- Generate comparison tables and summary statistics
- Save results to `evaluation/results.json` and `evaluation/results.csv`

**Detailed Metrics & Testing** - Comprehensive testing with step-by-step logging:

```bash
python test_metrics.py
```

Features:
- Tests multiple map layouts with detailed logging
- Records every step taken during path planning
- Tracks convergence time and distance to goal at each step
- Generates detailed CSV logs for analysis
- Outputs results to `test_results/` directory

**Visualize All Scenarios** - Generate static visualizations for all scenarios:

```bash
python visualize_all_scenarios.py
```

Generates map and path visualizations for all scenarios, saved to `visualizations/` directory.

## ⚙️ Configuration

Edit `config/settings.py` to customize:

### Robot Dimensions
```python
ROBOT_WIDTH = 2    # Robot width in grid cells
ROBOT_HEIGHT = 2   # Robot height in grid cells
```

### Potential Field Parameters
```python
ATTRACTIVE_GAIN = 1.0      # Strength of goal attraction
REPULSIVE_GAIN = 50.0      # Strength of obstacle repulsion
OBSTACLE_INFLUENCE = 3     # Grid cells around obstacles that repel the robot
```

## 🎬 Live Visualization

The system includes an interactive robot simulator that displays real-time robot movement:

- **Animated Path Execution**: Watch the robot move step-by-step along the planned path
- **Visual Feedback**: See the robot (yellow rectangle), planned path (blue dashed line), and visited path (red line)
- **Progress Tracking**: Real-time display of position, step count, and progress percentage
- **Automatic Launch**: Simulator starts automatically after path planning

The simulator window shows:
- Map with obstacles (black), start position (green), and goal (red)
- Robot position as it moves along the path
- Complete path visualization with progress indicators

Close the simulator window to continue to the next scenario or complete execution.

## 🗺️ Map Format

Maps are text files with space-separated integers:
- `0` = Free space
- `1` = Obstacle
- `2` = Start position (exactly one required)
- `3` = Goal position (exactly one required)

Example:
```
0 0 1 0 1 0 0 0 0
0 1 1 0 1 0 1 1 0
0 0 0 0 0 0 0 1 0
1 1 0 1 1 1 0 1 0
2 0 0 0 0 1 0 0 3
```

## 🔬 Algorithm Overview

The system uses a **potential field method** combined with **A* search**:

1. **Obstacle Inflation**: Expands obstacles to account for robot size (ensures collision-free paths)
2. **Potential Field Computation**: Creates attractive (goal) and repulsive (obstacle) forces
3. **Path Extraction**: Uses A* search with potential field as heuristic, falls back to gradient descent
4. **Path Validation**: Ensures path reaches goal and avoids obstacles
5. **Collision Checking**: Validates robot placement accounting for rectangular shape

## 📊 Output Files

### Visualization Files
- `map_output.png` - Visual representation of the occupancy grid
- `path_output.png` - Grid with planned path overlaid
- `evaluation/*_path.png` - Path visualizations for evaluation scenarios
- `visualizations/*_map.png` - Map visualizations for all scenarios
- `visualizations/*_path.png` - Path visualizations for all scenarios

### Data Files
- `robot/path_output.csv` - Path coordinates for robot execution
- `evaluation/results.json` - Detailed evaluation results (JSON)
- `evaluation/results.csv` - Evaluation results (CSV format)
- `test_results/detailed_results.json` - Detailed test results with step logs
- `test_results/summary_results.csv` - Test summary (CSV format)
- `test_results/*_steps.csv` - Step-by-step logs for each scenario

## 📚 Documentation

- **[DOCUMENTATION.md](DOCUMENTATION.md)**: Complete technical documentation including:
  - Architecture overview and design decisions
  - Algorithm details and theoretical foundations
  - Module reference with API documentation
  - Usage examples and code snippets
  - Performance tuning tips

- **[REQUIREMENTS.md](REQUIREMENTS.md)**: Requirements verification mapping each requirement to implementation details

- **[TASK_VERIFICATION.md](TASK_VERIFICATION.md)**: Detailed task verification and testing results

## 🐛 Troubleshooting

**Path doesn't reach goal?**
- Check that start/goal are in free space
- Verify robot size fits through passages (try smaller robot size)
- Try adjusting `REPULSIVE_GAIN` or `OBSTACLE_INFLUENCE` in `config/settings.py`

**Robot goes through obstacles?**
- Ensure robot size matches the scenario requirements
- Check that obstacle inflation is working correctly (inspect inflated grid)
- Verify collision checking is enabled

**Map file not found?**
- Ensure file path is correct relative to project root
- Check that map file exists in `map/` directory

**Simulator not displaying?**
- Install an interactive matplotlib backend: `pip install tk` (for TkAgg) or `pip install PyQt5` (for Qt5Agg)
- On headless systems, static visualizations will still be generated

See [DOCUMENTATION.md](DOCUMENTATION.md) for more troubleshooting tips.

## ✅ Requirements Compliance

This implementation fully meets all specified requirements:

- ✅ **Core Task**: Potential field method on static occupancy grid
- ✅ **Robot Constraints**: Rectangular shape with variable size support (correctly handles 2x2 robots)
- ✅ **Output**: Plan visualization (static and live) and planning statistics tracking
- ✅ **Evaluation**: Performance testing using various planning scenarios

## 📝 License

This project is provided as-is for educational and research purposes.
