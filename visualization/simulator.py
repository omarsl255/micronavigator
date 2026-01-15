"""
Live Robot Simulator

Provides real-time visualization of the robot navigating along the planned path.
"""
import matplotlib
# Ensure we're using an interactive backend
backend = matplotlib.get_backend()
if backend == 'Agg':
    # Try to switch to an interactive backend
    try:
        import tkinter
        matplotlib.use("TkAgg")
    except ImportError:
        try:
            matplotlib.use("Qt5Agg")
        except ImportError:
            pass  # Will handle error later if still Agg

import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.animation import FuncAnimation
import time
from config.settings import FREE, OBSTACLE, START, GOAL, ROBOT_WIDTH, ROBOT_HEIGHT


class RobotSimulator:
    """
    Live visualization simulator for robot path planning.
    Shows the robot moving along the planned path in real-time.
    """
    
    def __init__(self, grid, path, start, goal, robot_width=None, robot_height=None, speed=0.1):
        """
        Initialize the robot simulator.
        
        Args:
            grid: 2D occupancy grid
            path: List of (row, col) tuples representing the path
            start: Starting position (row, col)
            goal: Goal position (row, col)
            robot_width: Robot width in grid cells (default from settings)
            robot_height: Robot height in grid cells (default from settings)
            speed: Delay between animation frames in seconds (default 0.1)
        """
        self.grid = grid
        self.path = path if path else []
        self.start = start
        self.goal = goal
        self.robot_width = robot_width if robot_width is not None else ROBOT_WIDTH
        self.robot_height = robot_height if robot_height is not None else ROBOT_HEIGHT
        self.speed = speed
        
        # Create the figure and axis
        self.fig, self.ax = plt.subplots(figsize=(12, 10))
        
        # Color map for grid visualization
        self.color_map = {
            FREE: 1.0,        # white
            OBSTACLE: 0.0,    # black
            START: 0.5,       # gray
            GOAL: 0.7         # light gray
        }
        
        # Convert grid to image
        self.image = [[self.color_map[cell] for cell in row] for row in grid]
        
        # Display the grid
        self.ax.imshow(self.image, cmap="gray", origin="upper", interpolation='nearest')
        
        # Draw the full path as a line (lighter color)
        if len(self.path) > 1:
            y_coords = [p[1] for p in self.path]  # column = x axis
            x_coords = [p[0] for p in self.path]  # row = y axis
            self.ax.plot(y_coords, x_coords, color="blue", linewidth=1.5, alpha=0.5, 
                        linestyle="--", label="Planned Path")
        
        # Mark start and goal
        self.ax.plot(start[1], start[0], 'go', markersize=15, markeredgecolor='darkgreen',
                    markeredgewidth=2, label="Start", zorder=5)
        self.ax.plot(goal[1], goal[0], 'ro', markersize=15, markeredgecolor='darkred',
                    markeredgewidth=2, label="Goal", zorder=5)
        
        # Robot representation
        self.robot_patch = None
        self.visited_path_line = None
        self.visited_x = []
        self.visited_y = []
        
        # Current position index in path
        self.current_index = 0
        
        # Setup plot appearance
        self.ax.set_title("Robot Path Planning Simulator - Live Visualization", 
                         fontsize=14, fontweight='bold')
        self.ax.set_xlabel("Column (X)", fontsize=12)
        self.ax.set_ylabel("Row (Y)", fontsize=12)
        self.ax.legend(loc='upper right', fontsize=10)
        self.ax.grid(True, alpha=0.3, color='gray', linestyle=':')
        
        # Set equal aspect ratio
        self.ax.set_aspect('equal')
        
    def _draw_robot(self, position):
        """
        Draw the robot at the given position.
        
        Args:
            position: (row, col) position of the robot
        """
        # Remove previous robot patch if it exists
        if self.robot_patch:
            self.robot_patch.remove()
        
        row, col = position
        
        # Draw robot as a rectangle
        # Note: matplotlib's Rectangle uses (x, y, width, height) where (x,y) is bottom-left
        # In our grid: row is y (vertical), col is x (horizontal)
        # For imshow with origin='upper', we need to adjust coordinates
        rect = patches.Rectangle(
            (col - self.robot_width/2, row - self.robot_height/2),
            self.robot_width,
            self.robot_height,
            linewidth=2,
            edgecolor='red',
            facecolor='yellow',
            alpha=0.7,
            zorder=10
        )
        self.robot_patch = self.ax.add_patch(rect)
        
    def _update_visited_path(self):
        """Update the visited path line as robot moves."""
        if len(self.visited_x) > 1:
            if self.visited_path_line:
                self.visited_path_line.remove()
            
            self.visited_path_line, = self.ax.plot(
                self.visited_y, self.visited_x,
                color="red", linewidth=2.5, alpha=0.8,
                label="Robot Path", zorder=3
            )
    
    def animate_step(self, frame):
        """
        Animation function called for each frame.
        
        Args:
            frame: Frame number (unused, we use current_index instead)
        """
        if self.current_index < len(self.path):
            current_pos = self.path[self.current_index]
            
            # Update visited path
            self.visited_x.append(current_pos[0])
            self.visited_y.append(current_pos[1])
            
            # Draw robot at current position
            self._draw_robot(current_pos)
            
            # Update visited path visualization
            self._update_visited_path()
            
            # Update title with current status
            progress = (self.current_index + 1) / len(self.path) * 100
            status = "✓ REACHED GOAL!" if current_pos == self.goal else "Moving..."
            self.ax.set_title(
                f"Robot Path Planning Simulator - {status}\n"
                f"Position: {current_pos} | Step: {self.current_index + 1}/{len(self.path)} | Progress: {progress:.1f}%",
                fontsize=13, fontweight='bold'
            )
            
            # Move to next position
            self.current_index += 1
        
        return []
    
    def run(self):
        """
        Start the live simulation animation.
        """
        if not self.path:
            print("Warning: No path to simulate!")
            self.ax.set_title("Robot Path Planning Simulator - No Path Found!", 
                            fontsize=14, fontweight='bold', color='red')
            try:
                plt.tight_layout()
                plt.show()
            except Exception as e:
                print(f"Error displaying simulator: {e}")
                print("Note: An interactive matplotlib backend is required for live visualization.")
                print("Install tkinter or PyQt5 for GUI support.")
            return
        
        # Check if we have an interactive backend
        if matplotlib.get_backend() == 'Agg':
            print("Warning: Non-interactive backend detected. Cannot show live visualization.")
            print("Please use an interactive backend (TkAgg, Qt5Agg) for live visualization.")
            print("Saving static visualization instead...")
            # Save a static image showing the final state
            self._draw_final_state()
            plt.savefig("robot_simulation_static.png")
            plt.close()
            print("Static visualization saved to robot_simulation_static.png")
            return
        
        print(f"\n{'='*60}")
        print("Starting Robot Simulator...")
        print(f"Path length: {len(self.path)} steps")
        print(f"Robot size: {self.robot_height} x {self.robot_width} cells")
        print(f"Animation speed: {self.speed:.2f}s per step")
        print(f"{'='*60}\n")
        
        # Create animation
        # interval is in milliseconds
        interval_ms = self.speed * 1000
        
        # We need one frame per path step, plus a few extra to show final state
        frames = len(self.path) + 5
        
        try:
            self.animation = FuncAnimation(
                self.fig,
                self.animate_step,
                frames=frames,
                interval=interval_ms,
                repeat=False,
                blit=False
            )
            
            # Show the plot (this blocks until window is closed)
            plt.tight_layout()
            plt.show()
        except Exception as e:
            print(f"Error running animation: {e}")
            print("Falling back to static visualization...")
            self._draw_final_state()
            plt.savefig("robot_simulation_static.png")
            plt.close()
    
    def _draw_final_state(self):
        """Draw the final state with robot at goal position."""
        # Draw robot at final position
        if self.path:
            final_pos = self.path[-1]
            self._draw_robot(final_pos)
            
            # Draw full path
            if len(self.path) > 1:
                y_coords = [p[1] for p in self.path]
                x_coords = [p[0] for p in self.path]
                self.ax.plot(y_coords, x_coords, color="red", linewidth=2.5, alpha=0.8)
            
            self.ax.set_title(
                f"Robot Path Planning - Final State\n"
                f"Path Length: {len(self.path)} steps",
                fontsize=13, fontweight='bold'
            )
    
    def save_animation(self, filename="robot_simulation.gif", fps=10):
        """
        Save the animation as a GIF file.
        
        Args:
            filename: Output filename
            fps: Frames per second for the animation
        """
        if not self.path:
            print("Warning: No path to simulate!")
            return
        
        print(f"Saving animation to {filename}...")
        
        # Reset for saving
        self.current_index = 0
        self.visited_x = []
        self.visited_y = []
        if self.robot_patch:
            self.robot_patch.remove()
            self.robot_patch = None
        if self.visited_path_line:
            self.visited_path_line.remove()
            self.visited_path_line = None
        
        frames = len(self.path) + 5
        self.animation = FuncAnimation(
            self.fig,
            self.animate_step,
            frames=frames,
            interval=1000/fps,  # Convert fps to interval
            repeat=False,
            blit=False
        )
        
        # Save using Pillow writer
        try:
            self.animation.save(filename, writer='pillow', fps=fps)
            print(f"Animation saved successfully to {filename}")
        except Exception as e:
            print(f"Error saving animation: {e}")
            print("Note: Pillow is required for GIF export. Install with: pip install pillow")


def run_simulator(grid, path, start, goal, robot_width=None, robot_height=None, speed=0.1):
    """
    Convenience function to quickly start a robot simulation.
    
    Args:
        grid: 2D occupancy grid
        path: List of (row, col) tuples representing the path
        start: Starting position (row, col)
        goal: Goal position (row, col)
        robot_width: Robot width in grid cells (default from settings)
        robot_height: Robot height in grid cells (default from settings)
        speed: Delay between animation frames in seconds (default 0.1)
    """
    simulator = RobotSimulator(grid, path, start, goal, robot_width, robot_height, speed)
    simulator.run()
