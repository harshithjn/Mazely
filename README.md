# Mazely: ROS 2 Maze Solver Visualization

Mazely is a ROS 2 project designed for visualizing autonomous maze-solving algorithms in a 2D "offline" environment using RViz2. It simulates a robot's exploration process through a configurable grid-based maze, publishing real-time occupancy grids and visualization markers.

## Features

- **Offline Simulation**: Run and visualize maze solving without needing a physical robot or heavy simulators like Gazebo.
- **Dynamic Visualization**:
  - **OccupancyGrid**: Publishes the maze layout to the `/map` topic.
  - **Marker Visualization**: 
    - **Walls**: Rendered as 3D cubes on the `/walls` topic.
    - **Scan/FoV**: A simulated field of view rendered as a triangle list on the `/scan` topic.
  - **TF Broadcasting**: Real-time tracking of the robot's position from `map` to `base_link`.
- **Configurable Maze**: Easily define your own maze layout in a simple Python list within `maze.py`.
- **Pathfinding & Exploration**:
  - **DFS Exploration**: The default solver uses a stack-based Depth-First Search for exploration.
  - **A* Algorithm**: An implementation of A* is available in `astar.py` for optimal pathfinding.

## Technology Stack

- **ROS 2 (Humble)**: Middleware for node communication and visualization.
- **Python 3**: Core logic and algorithm implementation.
- **RViz2**: Primary visualization tool for the occupancy grid and markers.

## Project Structure

The package `maze_solver` includes:

- `maze_solver/solver_node.py`: The main ROS 2 node that runs the exploration logic and publishes markers.
- `maze_solver/maze.py`: Defines the `maze` grid (0 for path, 1 for wall) and `start`/`goal` positions.
- `maze_solver/astar.py`: A* search implementation for pathfinding.
- `maze_solver/robot.urdf`: Robot physical description (can be loaded in RViz for a better visual representation).

## Getting Started

### Prerequisites

- ROS 2 (Humble or newer recommended)
- `colcon` build tool
- RViz2

### Installation

1. Navigate to the root of your workspace:
   ```bash
   cd maze_ws
   ```
2. Build the workspace using `colcon`:
   ```bash
   colcon build
   ```
3. Source the install environment:
   ```bash
   source install/setup.bash
   ```

### Execution

To launch the maze solver node:
```bash
ros2 run maze_solver solver
```

### Visualization

To see the robot in action, open RViz2 and configure the following:

1. **Global Options**: Set `Fixed Frame` to `map`.
2. **Map Display**: Add a Map display and set the topic to `/map`.
3. **MarkerArray Display**: Add a MarkerArray display and set the topic to `/walls`.
4. **Marker Display**: Add a Marker display and set the topic to `/scan`.
5. **TF Display**: Enable to see the `base_link` frame moving through the map.

The robot will start moving immediately, exploring the maze from the starting point to the goal.
