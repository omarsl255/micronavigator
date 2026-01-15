import matplotlib
# Use interactive backend for live visualization
# Fall back to Agg if interactive backend is not available
try:
    import tkinter
    matplotlib.use("TkAgg")
except ImportError:
    try:
        matplotlib.use("Qt5Agg")
    except ImportError:
        print("Warning: No interactive backend available, using non-interactive mode")
        matplotlib.use("Agg")

from map.grid_loader import load_grid
from planner.potential_field import compute_potential_field
from planner.path_extractor import extract_path
from planner.statistics import PlanningStatistics
from visualization.draw_map import draw_map
from visualization.draw_path import draw_path
from visualization.simulator import RobotSimulator
from robot.exporter import export_path
from robot.shape_handler import inflate_obstacles
from config.settings import ROBOT_WIDTH, ROBOT_HEIGHT

def main():
    print("\n" + "="*60)
    print(" MICRO-NAVIGATOR - SINGLE SCENARIO RUN")
    print("="*60)

    # Initialize statistics tracker with detailed logging enabled
    stats = PlanningStatistics(enable_detailed_logging=True)

    # 1) Load the map
    grid, start, goal = load_grid("map/example_map.txt")
    print(f"Start: {start}, Goal: {goal}")
    print(f"Robot Size: {ROBOT_HEIGHT} x {ROBOT_WIDTH} cells")

    # Set map info for statistics
    stats.set_map_info(grid, ROBOT_WIDTH, ROBOT_HEIGHT)

    # 2) Show the map
    draw_map(grid)

    # 3) Inflate obstacles to account for robot shape
    print("\nInflating obstacles for robot shape...")
    inflated_grid = inflate_obstacles(grid, ROBOT_WIDTH, ROBOT_HEIGHT)

    # 4) Compute potential field
    print("Computing potential field...")
    stats.start_timer()
    potential = compute_potential_field(inflated_grid, goal)

    # 5) Extract path
    print("Extracting path...")
    path = extract_path(potential, start, goal, statistics=stats)
    stats.stop_timer()

    # 6) Check success
    if path and path[-1] == goal:
        stats.set_success(True)
        stats.set_path_info(path)
        print(f"Path found! Length: {len(path)} steps")
        
        # Display convergence information
        convergence_info = stats.get_convergence_info()
        if convergence_info["convergence_time_ms"]:
            print(f"Converged at step {convergence_info['convergence_step']} in {convergence_info['convergence_time_ms']:.2f} ms")
    else:
        stats.set_success(False, "Did not reach goal")
        print("Warning: Path did not reach goal")

    # 7) Save static visualizations
    draw_path(grid, path)
    print("Path visualization saved to path_output.png")

    # 8) Export path for the robot
    export_path(path, "robot/path_output.csv")
    print("Path exported to robot/path_output.csv")

    # 9) Print statistics
    print("\n" + stats.get_summary())
    
    # 10) Start live robot simulator
    print("\n" + "="*60)
    print("Starting Live Robot Simulator...")
    print("="*60)
    print("Close the simulator window when done viewing.\n")
    
    simulator = RobotSimulator(
        grid=grid,
        path=path,
        start=start,
        goal=goal,
        robot_width=ROBOT_WIDTH,
        robot_height=ROBOT_HEIGHT,
        speed=0.15  # Animation speed in seconds per step
    )
    simulator.run()

if __name__ == "__main__":
    main()
