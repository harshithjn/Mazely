# Autonomous Maze Solving Robot

This repository contains a ROS 2 package for an autonomous, differential-drive robot designed to successfully navigate and solve a configured maze using 2D LiDAR sensors. The project demonstrates core principles of autonomous robotics, including sensor processing, reactive state machines, and environmental simulation.

## Core Technologies

- **ROS 2 (Humble)**: The primary middleware framework. It handles all node communication, including subscribing to `/scan` (laser scan data) and publishing to `/cmd_vel` (velocity commands).
- **Gazebo Simulator**: A robust 3D physical simulator used to model the custom robot and the walled maze environment.
- **Python**: Used for writing the robotic control algorithms and high-level launch files.
- **URDF / xacro**: Defines the physical specifications, joints, and sensor frames of the robot.

## Project Structure

The package `maze_bot` includes:

- `urdf/maze_bot.urdf`: Definition of the physical robot (chassis, differential drive wheels, caster wheel, and Lidar sensor plugin).
- `worlds/maze.world`: A minimalist physics environment structured as an enclosed maze.
- `maze_bot/maze_solver.py`: The autonomous navigation logic. At its core, the node utilizes a state machine combined with the "Right-Hand Rule" (Wall Follower). It reads 360-degree LiDAR slices, divides them into distinct reactive regions (front, front-left, front-right, left, right), and dynamically calculates turning angular velocities to maintain a specific offset from the walls.
- `launch/maze.launch.py`: A unified launch file that handles bringing up the Gazebo server, rendering the GUI, spawning the robot entity, initializing the `robot_state_publisher`, and starting the autonomous `maze_solver` node simultaneously.

## Execution Requirements

To run the simulation locally on a Linux environment equipped with ROS 2 Humble:

1. Navigate to the root of this workspace.
2. Build the workspace using `colcon`:
   ```bash
   colcon build
   ```
3. Source the install environment:
   ```bash
   source install/setup.bash
   ```
4. Launch the simulation and solver stack:
   ```bash
   ros2 launch maze_bot maze.launch.py
   ```

Upon launching, the Gazebo visualizer will boot showing the robot within the walled maze. The Python node will take over `/cmd_vel` immediately, independently driving the virtual robot throughout the environment.
