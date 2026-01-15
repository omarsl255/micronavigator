"""
Comprehensive Metrics & Testing Script

This script runs the path planner against multiple map layouts with detailed logging
of steps taken, convergence time, and performance metrics.
"""

import matplotlib
matplotlib.use("Agg")
import os
import json
import csv
import time
from datetime import datetime

from map.grid_loader import load_grid
from planner.potential_field import compute_potential_field
from planner.path_extractor import extract_path
from planner.statistics import PlanningStatistics
from robot.shape_handler import inflate_obstacles
from visualization.draw_path import draw_path
from config.settings import ROBOT_WIDTH, ROBOT_HEIGHT


def run_test_scenario(map_file, scenario_name, robot_width=None, robot_height=None, output_dir="test_results"):
    """
    Run a single test scenario with detailed logging.
    
    Args:
        map_file: Path to map file
        scenario_name: Name of the scenario
        robot_width: Robot width (default from settings)
        robot_height: Robot height (default from settings)
        output_dir: Directory to save results
        
    Returns:
        Dictionary with test results
    """
    if robot_width is None:
        robot_width = ROBOT_WIDTH
    if robot_height is None:
        robot_height = ROBOT_HEIGHT
    
    print("\n" + "="*80)
    print(f"TESTING SCENARIO: {scenario_name}")
    print("="*80)
    print(f"Map File: {map_file}")
    print(f"Robot Size: {robot_height} x {robot_width} cells")
    print("-"*80)
    
    # Initialize statistics with detailed logging enabled
    stats = PlanningStatistics(enable_detailed_logging=True)
    
    try:
        # Load the map
        print("\n[STEP 1] Loading map...")
        grid, start, goal = load_grid(map_file)
        stats.set_map_info(grid, robot_width, robot_height)
        print(f"  ✓ Map loaded: {len(grid)} x {len(grid[0])} cells")
        print(f"  ✓ Start position: {start}")
        print(f"  ✓ Goal position: {goal}")
        print(f"  ✓ Obstacles: {stats.num_obstacles}")
        
        # Inflate obstacles
        print("\n[STEP 2] Inflating obstacles for robot shape...")
        inflated_grid = inflate_obstacles(grid, robot_width, robot_height)
        inflated_obstacles = sum(row.count(1) for row in inflated_grid)
        print(f"  ✓ Obstacles after inflation: {inflated_obstacles}")
        
        # Compute potential field
        print("\n[STEP 3] Computing potential field...")
        stats.start_timer()
        potential_start = time.time()
        potential = compute_potential_field(inflated_grid, goal)
        potential_time = (time.time() - potential_start) * 1000
        print(f"  ✓ Potential field computed in {potential_time:.2f} ms")
        
        # Extract path with detailed logging
        print("\n[STEP 4] Extracting path (with detailed step logging)...")
        path = extract_path(potential, start, goal, statistics=stats)
        stats.stop_timer()
        
        # Check success
        if path and path[-1] == goal:
            stats.set_success(True)
            stats.set_path_info(path)
            print(f"  ✓ Path found! Length: {len(path)} steps")
        else:
            stats.set_success(False, "Path did not reach goal")
            print(f"  ✗ Path extraction failed or did not reach goal")
            if path:
                print(f"  - Path length: {len(path)} steps")
                print(f"  - Final position: {path[-1]}")
                print(f"  - Goal position: {goal}")
        
        # Get convergence info
        convergence_info = stats.get_convergence_info()
        if convergence_info["convergence_time_ms"]:
            print(f"\n[CONVERGENCE]")
            print(f"  ✓ Converged at step {convergence_info['convergence_step']}")
            print(f"  ✓ Convergence time: {convergence_info['convergence_time_ms']:.2f} ms")
        
        # Print step-by-step summary
        step_log = stats.get_step_log()
        if step_log:
            print(f"\n[STEP LOGGING]")
            print(f"  ✓ Total steps logged: {len(step_log)}")
            if len(step_log) > 0:
                print(f"  - First step: {step_log[0]['position']} at {step_log[0]['time_elapsed_ms']:.2f} ms")
                print(f"  - Last step: {step_log[-1]['position']} at {step_log[-1]['time_elapsed_ms']:.2f} ms")
                if len(step_log) > 1:
                    avg_time_per_step = step_log[-1]['time_elapsed_ms'] / len(step_log)
                    print(f"  - Average time per step: {avg_time_per_step:.2f} ms")
        
        # Save visualization for ALL scenarios (even failed ones)
        os.makedirs(output_dir, exist_ok=True)
        vis_file = os.path.join(output_dir, f"{scenario_name.replace(' ', '_').replace(':', '_')}_path.png")
        # Use path if available (even if incomplete), otherwise empty list
        path_to_viz = path if path else []
        draw_path(grid, path_to_viz, vis_file)
        print(f"\n[OUTPUT] Visualization saved: {vis_file}")
        
        # Prepare result dictionary
        result = {
            "scenario_name": scenario_name,
            "map_file": map_file,
            "timestamp": datetime.now().isoformat(),
            **stats.get_dict(),
            "step_log": step_log  # Include full step log
        }
        
        # Print statistics summary
        print("\n" + stats.get_summary())
        
        return result
        
    except Exception as e:
        stats.stop_timer()
        stats.set_success(False, str(e))
        print(f"\n✗ ERROR: {e}")
        
        # Try to save visualization even on error (if we have grid data)
        try:
            if 'grid' in locals():
                os.makedirs(output_dir, exist_ok=True)
                vis_file = os.path.join(output_dir, f"{scenario_name.replace(' ', '_').replace(':', '_')}_path.png")
                draw_path(grid, [], vis_file)
                print(f"[OUTPUT] Error visualization saved: {vis_file}")
        except:
            pass
        
        return {
            "scenario_name": scenario_name,
            "map_file": map_file,
            "timestamp": datetime.now().isoformat(),
            **stats.get_dict(),
            "step_log": []
        }


def save_detailed_results(results, output_dir="test_results"):
    """
    Save detailed test results including step logs.
    """
    os.makedirs(output_dir, exist_ok=True)
    
    # Save full results with step logs as JSON
    json_file = os.path.join(output_dir, "detailed_results.json")
    with open(json_file, "w") as f:
        json.dump(results, f, indent=2)
    print(f"\n[SAVED] Detailed results (with step logs): {json_file}")
    
    # Save summary CSV (without step logs for readability)
    csv_file = os.path.join(output_dir, "summary_results.csv")
    if results:
        # Prepare summary data (exclude step_log)
        summary_data = []
        for result in results:
            summary = {k: v for k, v in result.items() if k != "step_log"}
            summary_data.append(summary)
        
        with open(csv_file, "w", newline="") as f:
            if summary_data:
                writer = csv.DictWriter(f, fieldnames=summary_data[0].keys())
                writer.writeheader()
                writer.writerows(summary_data)
        print(f"[SAVED] Summary results (CSV): {csv_file}")
    
    # Save step logs separately for each scenario
    for result in results:
        if result.get("step_log"):
            scenario_name = result["scenario_name"].replace(" ", "_")
            step_log_file = os.path.join(output_dir, f"{scenario_name}_steps.csv")
            
            with open(step_log_file, "w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=["step", "row", "col", "time_elapsed_ms", 
                                                       "distance_to_goal", "method"])
                writer.writeheader()
                for step in result["step_log"]:
                    writer.writerow({
                        "step": step["step"],
                        "row": step["position"][0],
                        "col": step["position"][1],
                        "time_elapsed_ms": f"{step['time_elapsed_ms']:.2f}",
                        "distance_to_goal": f"{step['distance_to_goal']:.2f}",
                        "method": step["method"]
                    })
            print(f"[SAVED] Step log: {step_log_file}")


def print_comparison_table(results):
    """
    Print a comparison table of all test results.
    """
    if not results:
        print("No results to display.")
        return
    
    print("\n" + "="*100)
    print("METRICS COMPARISON TABLE")
    print("="*100)
    
    # Header
    header = (f"{'Scenario':<25} {'Status':<10} {'Time (ms)':<12} {'Conv Time':<12} "
              f"{'Conv Step':<12} {'Nodes':<10} {'Path Len':<12} {'Steps Logged':<12}")
    print(header)
    print("-"*100)
    
    # Data rows
    for result in results:
        status = "SUCCESS" if result["success"] else "FAILED"
        time_ms = f"{result['planning_time_ms']:.2f}"
        conv_time = f"{result.get('convergence_time_ms', 'N/A'):.2f}" if result.get('convergence_time_ms') else "N/A"
        conv_step = str(result.get('convergence_step', 'N/A'))
        nodes = result['nodes_explored']
        path_len = result['path_length'] if result['success'] else "N/A"
        steps_logged = result.get('total_steps_logged', 0)
        
        row = (f"{result['scenario_name']:<25} {status:<10} {time_ms:<12} {conv_time:<12} "
               f"{conv_step:<12} {nodes:<10} {str(path_len):<12} {steps_logged:<12}")
        print(row)
    
    print("="*100)


def main():
    """
    Main test function - runs tests against at least 3 different map layouts.
    """
    import time
    
    print("\n" + "="*80)
    print(" MICRO-NAVIGATOR - COMPREHENSIVE METRICS & TESTING")
    print("="*80)
    print("Testing against multiple map layouts with detailed step logging")
    print("="*80)
    
    # Define test scenarios (at least 3 different map layouts)
    test_scenarios = [
        {
            "name": "Simple Map",
            "map_file": "map/scenario1_simple.txt",
            "robot_width": 1,
            "robot_height": 1,
        },
        {
            "name": "Corridor Map",
            "map_file": "map/scenario2_corridor.txt",
            "robot_width": 1,
            "robot_height": 1,
        },
        {
            "name": "Maze Map",
            "map_file": "map/scenario3_maze.txt",
            "robot_width": 1,
            "robot_height": 1,
        },
        {
            "name": "Cluttered Map",
            "map_file": "map/scenario4_cluttered.txt",
            "robot_width": 1,
            "robot_height": 1,
        },
        {
            "name": "Example Map",
            "map_file": "map/example_map.txt",
            "robot_width": 2,
            "robot_height": 2,
        },
    ]
    
    print(f"\nTotal test scenarios: {len(test_scenarios)}")
    print("="*80)
    
    # Run all test scenarios
    results = []
    for i, scenario in enumerate(test_scenarios, 1):
        print(f"\n>>> Running Test {i}/{len(test_scenarios)}")
        result = run_test_scenario(
            map_file=scenario["map_file"],
            scenario_name=scenario["name"],
            robot_width=scenario.get("robot_width"),
            robot_height=scenario.get("robot_height")
        )
        results.append(result)
    
    # Print comparison table
    print_comparison_table(results)
    
    # Calculate summary statistics
    successful = [r for r in results if r["success"]]
    failed = [r for r in results if not r["success"]]
    
    print("\n" + "="*80)
    print("TEST SUMMARY")
    print("="*80)
    print(f"Total Scenarios: {len(results)}")
    print(f"Successful: {len(successful)}")
    print(f"Failed: {len(failed)}")
    print(f"Success Rate: {len(successful)/len(results)*100:.1f}%")
    
    if successful:
        avg_time = sum(r["planning_time_ms"] for r in successful) / len(successful)
        avg_conv_time = sum(r.get("convergence_time_ms", 0) for r in successful if r.get("convergence_time_ms")) / len([r for r in successful if r.get("convergence_time_ms")])
        avg_path_len = sum(r["path_length"] for r in successful) / len(successful)
        avg_steps_logged = sum(r.get("total_steps_logged", 0) for r in successful) / len(successful)
        
        print(f"\nAverage Metrics (Successful Tests):")
        print(f"  - Planning Time: {avg_time:.2f} ms")
        if avg_conv_time > 0:
            print(f"  - Convergence Time: {avg_conv_time:.2f} ms")
        print(f"  - Path Length: {avg_path_len:.2f} steps")
        print(f"  - Steps Logged: {avg_steps_logged:.1f}")
    
    # Save detailed results
    save_detailed_results(results)
    
    print("\n" + "="*80)
    print(" TESTING COMPLETE")
    print("="*80)
    print(f"Results saved to: test_results/")
    print("  - detailed_results.json (full results with step logs)")
    print("  - summary_results.csv (summary without step logs)")
    print("  - *_steps.csv (individual step logs for each scenario)")


if __name__ == "__main__":
    main()

