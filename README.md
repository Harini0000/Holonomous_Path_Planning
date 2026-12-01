
# Holonomic Robot Path Planning & Benchmarking (ROS 2 + Gazebo)

A modular ROS 2 framework implementing and benchmarking four classic path planning algorithms — **Dijkstra, A*, RRT, and RRT*** — from scratch in Python for a custom holonomic mobile robot in Gazebo.

Instead of relying on black-box navigation stacks, this project builds the entire pipeline from the ground up: Configuration Space (C-Space) obstacle inflation, runtime-selectable planners, dynamic collision-free goal patrolling, holonomic world-to-local velocity frame transformations, and a 100-trial statistical benchmarking suite.

---

## Repository Architecture

The workspace is split into three decoupled ROS 2 packages:

```text
src/
├── my_robot_description/   # Holonomic robot URDF (LiDAR, Camera, IMU, Planar Move) & Gazebo slalom world
├── my_robot_navigation/    # Dijkstra, A*, RRT, RRT*, dynamic goal patrol, and holonomic controller
└── my_robot_plots/         # Live trajectory plotter (/planned_path vs /odom) & 100-trial benchmark suite
```

## Key Features

- **Runtime Algorithm Selection:** Switch between `dijkstra`, `astar`, `rrt`, and `rrt_star` via ROS 2 parameters.
- **Dynamic Goal Patrolling:** Continuously samples collision-free goals across the map (`auto_patrol:=true`) or accepts manual targets via RViz's **2D Goal Pose** (`/goal_pose`).
- **Holonomic Kinematics:** Uses a 2D rotation matrix with `/odom` yaw to transform world-frame velocity vectors into the robot's local frame, allowing omnidirectional strafing regardless of heading.
- **C-Space Obstacle Inflation:** Inflates all 5 Gazebo slalom obstacles by `0.35 m` on a `0.2 m` resolution occupancy grid to guarantee collision-free clearance.
- **Automated Benchmarking:** Evaluates all four planners on 100 identical dynamic `(start, goal)` pairs, exporting raw data to CSV and generating 4 publication-ready charts.

---

## Prerequisites & Build

- **OS / ROS:** Ubuntu 22.04 / Pop!_OS with ROS 2 (Humble) & Gazebo Classic.
- **Python Dependencies:** `matplotlib`.

Clone the repository into your ROS 2 workspace `src/` folder, then build and source:

```bash
colcon build
source install/setup.bash
```

---

## Usage

### 1. Launch Gazebo Simulation

Spawns the holonomic robot into the 5-obstacle  world:

```bash
ros2 launch my_robot_description gazebo.launch.py
```

### 2. Run Dynamic Path Planning

In a second terminal, launch the planner with your chosen algorithm (`astar`, `dijkstra`, `rrt`, or `rrt_star`).

**Auto-patrol mode:** Continuously navigates to random collision-free goals.

```bash
ros2 run my_robot_navigation path_planner --ros-args -p algorithm:=astar -p auto_patrol:=true
```

**Manual mode:** Send goals using RViz2's "2D Goal Pose" on `/goal_pose`.

```bash
ros2 run my_robot_navigation path_planner --ros-args -p algorithm:=rrt_star -p auto_patrol:=false
```

### 3. Live Trajectory Plotting (Optional)

Record and compare `/planned_path` against actual `/odom` in real time. Press `Ctrl+C` when finished to display the plot:

```bash
ros2 run my_robot_plots plotter --ros-args -p label:=astar_run
```

### 4. Run the 100-Trial Benchmark (Standalone)

Runs 100 dynamic trials across all 4 algorithms offline and saves `benchmark_results.csv` plus 4 charts into `benchmark_outputs/`:

```bash
ros2 run my_robot_plots benchmark
```

---

## Benchmark Results (100 Dynamic Trials)

All four algorithms were evaluated on **100 identical, collision-free `(start, goal)` pairs** (`seed=42`, minimum separation `2.0 m`).

Sampling-based planners were configured with:
- `max_iter = 1000`
- `step_size = 0.3 m`
- `10%` goal bias
- `0.8 m` rewiring radius for RRT*

| Algorithm | Feasibility (%) | Computation Time (ms) | Path Length (m) | Efficiency Ratio |
|---|---:|---:|---:|---:|
| **Dijkstra** | 100.0% | 1.27 ± 0.50 | 4.68 ± 1.48 | 1.280 |
| **A*** | 100.0% | 0.42 ± 0.34 | 4.68 ± 1.48 | 1.280 |
| **RRT** | 96.0% | 7.77 ± 10.65 | 6.64 ± 2.71 | 1.830 |
| **RRT*** | 96.0% | 105.14 ± 25.78 | 4.91 ± 1.74 | 1.368 |

## Visualizations

Add the generated PNG files to your repository so they render directly on GitHub.

| Feasibility | Computation Time |
|---|---|
| ![Feasibility](benchmark_outputs/feasibility.png) | ![Computation Time](benchmark_outputs/computation_time.png) |

| Path Efficiency Ratio | Slalom Course Overlay |
|---|---|
| ![Path Efficiency](benchmark_outputs/path_efficiency.png) | ![Slalom Overlay](benchmark_outputs/slalom_overlay.png) |

---

## Key Takeaways

- **A* vs. Dijkstra:** Both deterministic grid planners achieved **100% feasibility** and identical optimal path lengths (`4.68 m`), but A*'s Euclidean heuristic reduced computation time by approximately **3x** (`0.42 ms` vs. `1.27 ms`).
- **RRT vs. RRT*:** Adding local parent selection and tree rewiring in RRT* reduced average path length by approximately **26%** over standard RRT (`4.91 m` vs. `6.64 m`), at the cost of a **13.5x increase in computation time** (`105.14 ms` vs. `7.77 ms`).
- **Continuous Space Advantage:** On the cross-map slalom route from `(0.0, 0.0)` to `(4.2, 1.8)`, **RRT* (`6.12 m`) outperformed both A* and Dijkstra (`6.33 m`)** because continuous-space sampling is not restricted to 8-directional grid steps.
- **Narrow-Passage Limits:** Both sampling-based planners failed on **4% of trials** (`96.0%` feasibility) when random sampling struggled to navigate tight obstacle corridors within 1,000 iterations.

---

## Future Improvements

- Integrate SLAM for mapping and localization in unknown environments.
- Implement visual tracking to maintain a desired robot orientation while navigating.
- Extend benchmarking to include additional environments and obstacle configurations.
- Evaluate planner performance under different map resolutions and sampling parameters.
