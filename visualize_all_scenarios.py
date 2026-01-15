"""
Visualize All Scenarios Script

This script generates visualizations for all available map scenarios.
Creates visualizations showing the map and planned paths for each scenario.
"""

import matplotlib
matplotlib.use("Agg")
import os

from map.grid_loader import load_grid
from planner.potential_field import compute_potential_field
from planner.path_extractor import extract_path
from planner.statistics import PlanningStatistics
from robot.shape_handler import inflate_obstacles
from visualization.draw_map import draw_map
from visualization.draw_path import draw_path
from config.settings import ROBOT_WIDTH, ROBOT_HEIGHT


def visualize_scenario(map_file, scenario_name, robot_width=1, robot_height=1, output_dir="visualizations"):
    """
    Generate visualization for a single scenario.
    
    Args:
        map_file: Path to map file
        scenario_name: Name of the scenario
        robot_width: Robot width in grid cells
        robot_height: Robot height in grid cells
        output_dir: Directory to save visualizations
    """
    print(f"\n{'='*60}")
    print(f"Visualizing: {scenario_name}")
    print(f"Map: {map_file}")
    print(f"Robot Size: {robot_height} x {robot_width}")
    print(f"{'='*60}")
    
    try:
        # Load the map
        grid, start, goal = load_grid(map_file)
        print(f"Map size: {len(grid)} x {len(grid[0])}")
        print(f"Start: {start}, Goal: {goal}")
        
        # Inflate obstacles for robot shape
        inflated_grid = inflate_obstacles(grid, robot_width, robot_height)
        
        # Compute potential field
        print("Computing potential field...")
        potential = compute_potential_field(inflated_grid, goal)
        
        # Extract path
        print("Extracting path...")
        stats = PlanningStatistics(enable_detailed_logging=True)
        stats.start_timer()
        path = extract_path(potential, start, goal, statistics=stats)
        stats.stop_timer()
        
        # Check success
        if path and path[-1] == goal:
            stats.set_success(True)
            stats.set_path_info(path)
            print(f"✓ Path found! Length: {len(path)} steps")
        else:
            stats.set_success(False, "Path did not reach goal")
            print(f"✗ Path failed or incomplete (length: {len(path) if path else 0})")
        
        # Create output directory
        os.makedirs(output_dir, exist_ok=True)
        
        # Generate visualizations
        safe_name = scenario_name.replace(' ', '_').replace(':', '_').replace('(', '').replace(')', '')
        
        # 1. Map visualization
        map_file_path = os.path.join(output_dir, f"{safe_name}_map.png")
        draw_map(grid, map_file_path)
        print(f"  Map visualization: {map_file_path}")
        
        # 2. Path visualization
        path_file_path = os.path.join(output_dir, f"{safe_name}_path.png")
        path_to_viz = path if path else []
        draw_path(grid, path_to_viz, path_file_path)
        print(f"  Path visualization: {path_file_path}")
        
        return True
        
    except Exception as e:
        print(f"✗ ERROR: {e}")
        return False


def main():
    """
    Generate visualizations for all available scenarios.
    """
    print("\n" + "="*70)
    print(" MICRO-NAVIGATOR - VISUALIZE ALL SCENARIOS")
    print("="*70)
    
    # Define all scenarios
    scenarios = [
        {
            "name": "Example Map",
            "map_file": "map/example_map.txt",
            "robot_width": 2,
            "robot_height": 2,
        },
        {
            "name": "Scenario 1: Simple",
            "map_file": "map/scenario1_simple.txt",
            "robot_width": 1,
            "robot_height": 1,
        },
        {
            "name": "Scenario 2: Corridor",
            "map_file": "map/scenario2_corridor.txt",
            "robot_width": 1,
            "robot_height": 1,
        },
        {
            "name": "Scenario 3: Maze",
            "map_file": "map/scenario3_maze.txt",
            "robot_width": 1,
            "robot_height": 1,
        },
        {
            "name": "Scenario 4: Cluttered",
            "map_file": "map/scenario4_cluttered.txt",
            "robot_width": 1,
            "robot_height": 1,
        },
        {
            "name": "Scenario 5: Narrow",
            "map_file": "map/scenario5_narrow.txt",
            "robot_width": 1,
            "robot_height": 1,
        },
        {
            "name": "Scenario 6: Large",
            "map_file": "map/scenario6_large.txt",
            "robot_width": 1,
            "robot_height": 1,
        },
        # Additional scenarios with different robot sizes
        {
            "name": "Scenario 3: Maze (2x2 Robot)",
            "map_file": "map/scenario3_maze.txt",
            "robot_width": 2,
            "robot_height": 2,
        },
        {
            "name": "Scenario 4: Cluttered (2x2 Robot)",
            "map_file": "map/scenario4_cluttered.txt",
            "robot_width": 2,
            "robot_height": 2,
        },
    ]
    
    print(f"\nTotal scenarios to visualize: {len(scenarios)}")
    print(f"Output directory: visualizations/")
    print("="*70)
    
    # Generate visualizations for all scenarios
    success_count = 0
    failed_count = 0
    
    for i, scenario in enumerate(scenarios, 1):
        print(f"\n>>> Processing {i}/{len(scenarios)}")
        if visualize_scenario(
            map_file=scenario["map_file"],
            scenario_name=scenario["name"],
            robot_width=scenario.get("robot_width", 1),
            robot_height=scenario.get("robot_height", 1)
        ):
            success_count += 1
        else:
            failed_count += 1
    
    # Summary
    print("\n" + "="*70)
    print(" VISUALIZATION SUMMARY")
    print("="*70)
    print(f"Total scenarios: {len(scenarios)}")
    print(f"Successfully visualized: {success_count}")
    print(f"Failed: {failed_count}")
    print(f"\nVisualizations saved to: visualizations/")
    print("  - *_map.png: Map visualization")
    print("  - *_path.png: Path visualization")
    print("="*70)


if __name__ == "__main__":
    main()

