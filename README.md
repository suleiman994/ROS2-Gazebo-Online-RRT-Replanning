# ROS2 Gazebo Online RRT Replanning

<p align="center">
  <img src="results/online_rrt_obstacle_test_02_animation.gif" width="700">
</p>

This project implements **online RRT replanning** for a TurtleBot3 mobile robot in Gazebo using ROS2 Humble.

The user can:

* Set the goal interactively from RViz using `2D Goal Pose`
* Add dynamic obstacles interactively using `Publish Point`
* Watch the robot replan online when the path becomes blocked
* Record trajectory, velocity commands, LiDAR safety distance, replanning events, plots, and GIF animation

This project does **not** use Nav2.

It uses a custom online RRT replanner and a Pure Pursuit path follower.

---

## Project Idea

Previous projects implemented offline planners.

Offline planning means:

```text
map + start + goal
        ↓
planner
        ↓
path
        ↓
execute once
```

This project implements online replanning:

```text
robot moves
        ↓
user adds obstacle
        ↓
current path becomes blocked
        ↓
RRT replans from current robot pose
        ↓
robot follows new path
        ↓
repeat until goal is reached
```

The main objective is to simulate a more realistic navigation problem where the environment can change while the robot is moving.

---

## System Architecture

```text
Gazebo + TurtleBot3
        ↓
/odom gives robot pose
        ↓
User sends goal from RViz
        ↓
Online RRT computes path
        ↓
Pure Pursuit follows path
        ↓
/cmd_vel moves robot
        ↓
User adds obstacle from RViz
        ↓
Path is checked
        ↓
If blocked → RRT replans online
        ↓
Results saved
```

---

## What This Project Does

This project:

```text
Loads a known occupancy map
Receives a goal from RViz
Receives user-added obstacles from RViz
Runs RRT online from the robot's current pose to the goal
Checks whether the current path is blocked
Replans when a new obstacle is added
Follows the path using Pure Pursuit
Publishes /cmd_vel to TurtleBot3
Records /odom, /scan, and /cmd_vel
Saves plots, CSV files, summary files, and GIF animation
```

---

## What This Project Is Not

This project is not:

```text
Nav2
SLAM
MPC
CBF
Full local costmap navigation
Dynamic obstacle tracking from perception
```

The map is already known.

Dynamic obstacles are added manually by the user through RViz.

---

## ROS2 Topics Used

| Topic                 | Type                             | Purpose                         |
| --------------------- | -------------------------------- | ------------------------------- |
| `/odom`               | `nav_msgs/Odometry`              | Robot pose feedback             |
| `/scan`               | `sensor_msgs/LaserScan`          | Minimum obstacle distance       |
| `/cmd_vel`            | `geometry_msgs/Twist`            | Velocity command to TurtleBot3  |
| `/goal_pose`          | `geometry_msgs/PoseStamped`      | Goal selected from RViz         |
| `/clicked_point`      | `geometry_msgs/PointStamped`     | User-added obstacle position    |
| `/online_rrt/path`    | `nav_msgs/Path`                  | Current planned path            |
| `/online_rrt/markers` | `visualization_msgs/MarkerArray` | Goal and obstacle visualization |

---

## User Interaction

### 1. Setting the Goal

The goal is selected in RViz using:

```text
2D Goal Pose
```

This publishes a message to:

```text
/goal_pose
```

When a goal is received, the node prints something like:

```text
New goal received: [ 0.725 -0.575]
Replan #1 reason=new_goal planning=10.89 ms nodes=25 path=3.222 m
```

This means the planner received the goal and generated the first RRT path.

---

### 2. Adding Obstacles

Obstacles are added using RViz:

```text
Publish Point
```

This publishes a point to:

```text
/clicked_point
```

The replanner converts the clicked point into a circular dynamic obstacle.

Example log:

```text
Added dynamic obstacle at x=-0.461, y=-0.026, r=0.300
Replan #2 reason=new_obstacle planning=5.98 ms nodes=21 path=3.632 m
```

This means:

```text
A new obstacle was added
The old path was updated
RRT replanned from the current robot pose
The robot continued toward the goal
```

---

## Main Components

---

# 1. Online RRT Replanner

The online replanner is responsible for planning and replanning.

It uses the robot's current pose as the new start state whenever replanning is needed.

```text
current robot pose → RRT → new path to goal
```

A replan can happen because of:

```text
new_goal
new_obstacle
path_blocked
periodic_update
```

In the final clean experiment, periodic replanning can be disabled using:

```text
replan_period_s = 999.0
```

This makes the system easier to understand because replanning happens mainly when a goal or obstacle is added.

---

# 2. RRT Planner

RRT stands for:

```text
Rapidly-exploring Random Tree
```

RRT builds a tree through the free space.

Each iteration:

```text
1. Sample a random point q_rand.
2. Find the nearest tree node q_near.
3. Steer from q_near toward q_rand.
4. Create q_new.
5. Check collision between q_near and q_new.
6. If safe, add q_new to the tree.
7. If close to goal, connect to goal.
```

Mathematically:

```text
q_near = argmin ||q_i - q_rand||
```

and:

```text
q_new = q_near + step_size * (q_rand - q_near) / ||q_rand - q_near||
```

The edge is accepted only if:

```text
segment(q_near, q_new) is collision-free
```

---

# 3. Dynamic Planning World

The planner uses:

```text
static occupancy map
+
user-added circular obstacles
```

Each obstacle is represented as:

```text
center = [x, y]
radius = r
```

A point is considered unsafe if it is inside any dynamic obstacle.

A path segment is considered blocked if any sampled point along the segment intersects an obstacle.

---

# 4. Path Blockage Detection

The current path is repeatedly checked.

If the path intersects a dynamic obstacle:

```text
Current path blocked. Replanning.
```

Then RRT tries to find a new path from the robot's current pose to the goal.

---

# 5. Pure Pursuit Controller

RRT only gives a path.

It does not move the robot directly.

Gazebo needs velocity commands:

```text
linear velocity  v
angular velocity omega
```

So this project uses a Pure Pursuit path follower:

```text
planned path → Pure Pursuit → /cmd_vel → TurtleBot3
```

Pure Pursuit chooses a lookahead point on the path and turns the robot toward it.

---

## Why Online Replanning Is Important

In real robotics, the environment can change.

Examples:

```text
A person appears in front of the robot
A chair is moved into the path
A box blocks the corridor
A door closes
The robot discovers a new obstacle
```

A robot that only plans once may fail.

Online replanning allows the robot to react while moving.

---

## Experimental Behavior

During testing, the system showed three important behaviors.

---

### Case 1: Goal Only

The user selected a goal from RViz.

The planner generated an RRT path and the robot reached the goal.

Example log:

```text
New goal received: [-1.525  0.225]
Replan #1 reason=new_goal planning=13.72 ms nodes=23 path=3.217 m
Goal reached.
Saved results in results
```

This confirms:

```text
Goal selection works
RRT planning works
Pure Pursuit execution works
Result saving works
```

---

### Case 2: Successful Online Replanning

The user added obstacles while the robot was moving.

Example:

```text
Added dynamic obstacle at x=-0.461, y=-0.026, r=0.300
Replan #2 reason=new_obstacle planning=5.98 ms nodes=21 path=3.632 m
```

Then another obstacle:

```text
Added dynamic obstacle at x=-0.654, y=0.669, r=0.300
Replan #3 reason=new_obstacle planning=12.92 ms nodes=23 path=3.220 m
```

This confirms:

```text
Publish Point works
Dynamic obstacle insertion works
Online replanning works
The robot can continue after obstacle insertion
```

---

### Case 3: Replanning Failure in a Critical Region

When a third obstacle was added too close to the current path or in a constrained region, replanning failed.

Example:

```text
Added dynamic obstacle at x=0.498, y=-0.413, r=0.300
Replanning failed. reason=new_obstacle
Current path blocked. Replanning.
Replanning failed. reason=path_blocked
```

This is an important result.

It shows a real limitation:

```text
If the user places an obstacle in a critical region,
or too close to the robot, goal, or narrow passage,
RRT may fail to find a feasible path.
```

This is not a bug.

It is a realistic limitation of online replanning.

---

## Key Lesson From the Failure Case

The failure case shows:

```text
Online replanning is not guaranteed to succeed if the free space becomes too constrained.
```

A shorter explanation:

```text
If the obstacle blocks the only feasible passage, no planner can solve it.
```

Or:

```text
If a path exists but the space is narrow, RRT may need more iterations, smaller step size, or better sampling.
```

---

## Important Parameters

### Dynamic Obstacle Radius

```text
dynamic_obstacle_radius
```

Controls the size of the user-added obstacle.

A larger radius makes the obstacle more difficult to avoid.

Example:

```text
0.30 m = bigger obstacle
0.20 m = easier obstacle
```

---

### Step Size

```text
step_size
```

Controls how far RRT extends the tree at each step.

```text
Large step size:
    faster exploration
    harder in narrow passages

Small step size:
    more accurate
    better in narrow passages
    slower
```

---

### Maximum Iterations

```text
max_iter
```

Controls how many attempts RRT has to find a path.

```text
Higher max_iter:
    more chance to find path
    slower planning

Lower max_iter:
    faster
    more failures
```

---

### Goal Sample Rate

```text
goal_sample_rate
```

This makes RRT sample the goal directly sometimes.

Example:

```text
goal_sample_rate = 0.20
```

means:

```text
20% of samples are the goal
```

This helps the tree grow toward the goal.

---

### Replanning Period

```text
replan_period_s
```

Controls periodic replanning.

For clear experiments:

```text
replan_period_s = 999.0
```

This disables frequent periodic replanning.

For continuous online adaptation:

```text
replan_period_s = 2.0
```

This replans every 2 seconds.

---

## Recommended Stable Parameters

For easier experiments:

```text
dynamic_obstacle_radius = 0.20
replan_period_s = 999.0
goal_sample_rate = 0.25
max_iter = 6000
step_size = 0.18
failed_replan_cooldown_s = 2.0
```

These settings give RRT more chances to find a path in constrained regions.

---

## Visual Results

### Online RRT Replanning Animation

<p align="center">
  <img src="results/online_rrt_obstacle_test_02_animation.gif" width="700">
</p>

The animation shows the executed robot trajectory as the robot moves toward the goal while obstacles are added and replanning events occur.

---

### Executed Trajectory

<p align="center">
  <img src="results/online_rrt_obstacle_test_02_trajectory.png" width="700">
</p>

The trajectory plot shows:

```text
robot path
start position
final position
goal position
user-added obstacles
replanning positions
```

Replanning points are marked on the trajectory.

---

### Command Velocity

<p align="center">
  <img src="results/online_rrt_obstacle_test_02_cmd_vel.png" width="700">
</p>

The command velocity plot shows the Pure Pursuit output:

```text
linear velocity v
angular velocity omega
```

Abrupt changes may happen when replanning changes the path.

---

### Minimum LiDAR Range

<p align="center">
  <img src="results/online_rrt_obstacle_test_02_min_scan.png" width="700">
</p>

The minimum LiDAR range is recorded from `/scan`.

It represents the closest detected obstacle distance during execution.

This is a safety-related metric.

---

## Recorded Metrics

The project records:

```text
success
replan_count
executed_path_length_m
minimum_lidar_range_m
final_goal_error_m
cmd_smoothness
avg_replan_time_ms
dynamic_obstacles
samples
```

Metric meaning:

| Metric                   | Meaning                               |
| ------------------------ | ------------------------------------- |
| `success`                | Whether the robot reached the goal    |
| `replan_count`           | Total number of replanning events     |
| `executed_path_length_m` | Actual traveled distance              |
| `minimum_lidar_range_m`  | Closest obstacle distance from LiDAR  |
| `final_goal_error_m`     | Final distance to goal                |
| `cmd_smoothness`         | Smoothness of velocity commands       |
| `avg_replan_time_ms`     | Average replanning computation time   |
| `dynamic_obstacles`      | Number of user-added obstacles        |
| `samples`                | Number of recorded trajectory samples |

---

## Output Files

The project generates:

```text
results/online_rrt_obstacle_test_02_summary.txt
results/online_rrt_obstacle_test_02_trajectory.csv
results/online_rrt_obstacle_test_02_replans.csv
results/online_rrt_obstacle_test_02_trajectory.png
results/online_rrt_obstacle_test_02_cmd_vel.png
results/online_rrt_obstacle_test_02_min_scan.png
results/online_rrt_obstacle_test_02_animation.gif
```

---

## Project Structure

```text
ros2-gazebo-online-rrt-replanning/
│
├── README.md
├── requirements.txt
├── .gitignore
│
├── src/
│   └── online_rrt_replanning/
│       ├── package.xml
│       ├── setup.py
│       └── online_rrt_replanning/
│           ├── __init__.py
│           ├── map_loader.py
│           ├── dynamic_world.py
│           ├── rrt_planner.py
│           ├── pure_pursuit.py
│           ├── plot_results.py
│           └── online_rrt_replanner.py
│
└── results/
    ├── online_rrt_obstacle_test_02_animation.gif
    ├── online_rrt_obstacle_test_02_trajectory.png
    ├── online_rrt_obstacle_test_02_cmd_vel.png
    ├── online_rrt_obstacle_test_02_min_scan.png
    ├── online_rrt_obstacle_test_02_summary.txt
    ├── online_rrt_obstacle_test_02_trajectory.csv
    └── online_rrt_obstacle_test_02_replans.csv
```

---

## Requirements

ROS2:

```text
ROS2 Humble
Gazebo Classic
TurtleBot3 Gazebo
TurtleBot3 Navigation2 maps
RViz2
```

Python:

```text
numpy
matplotlib
pillow
pyyaml
```

Install Python dependencies:

```bash
pip install -r requirements.txt
```

---

## Build

From the workspace root:

```bash
cd ~/Desktop/Projects/github_project/ros2-gazebo-online-rrt-replanning

source /opt/ros/humble/setup.bash
colcon build --packages-select online_rrt_replanning
source install/setup.bash
```

---

## Run Gazebo

Terminal 1:

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger

ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

Do not run Nav2.

---

## Run RViz

Terminal 2:

```bash
source /opt/ros/humble/setup.bash
rviz2
```

In RViz:

```text
Fixed Frame = odom
Add → Path → /online_rrt/path
Add → MarkerArray → /online_rrt/markers
Add → LaserScan → /scan
Add → Odometry → /odom
```

Use:

```text
2D Goal Pose = set the goal
Publish Point = add dynamic obstacles
```

---

## Run Online RRT Replanner

Terminal 3:

```bash
cd ~/Desktop/Projects/github_project/ros2-gazebo-online-rrt-replanning

source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 run online_rrt_replanning online_rrt_replanner \
  --ros-args \
  -p output_dir:=results \
  -p run_name:=online_rrt_obstacle_test_02 \
  -p dynamic_obstacle_radius:=0.20 \
  -p replan_period_s:=999.0 \
  -p goal_sample_rate:=0.25 \
  -p max_iter:=6000 \
  -p step_size:=0.18 \
  -p failed_replan_cooldown_s:=2.0
```

---

## Alternative: Send Goal From Terminal

```bash
ros2 topic pub --once /goal_pose geometry_msgs/PoseStamped \
"{header: {frame_id: 'odom'}, pose: {position: {x: 2.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

---

## Alternative: Add Obstacle From Terminal

```bash
ros2 topic pub --once /clicked_point geometry_msgs/PointStamped \
"{header: {frame_id: 'odom'}, point: {x: 0.0, y: -0.4, z: 0.0}}"
```

---

## How to Know It Worked

When the goal is received:

```text
New goal received
Replan #1 reason=new_goal
```

When an obstacle is added:

```text
Added dynamic obstacle
Replan #2 reason=new_obstacle
```

When the path is blocked:

```text
Current path blocked. Replanning.
```

When the goal is reached:

```text
Goal reached.
Saved results in results
```

---

## Main Takeaway

This project demonstrates online RRT replanning in ROS2/Gazebo.

```text
The robot receives a goal.
RRT computes a path.
Pure Pursuit follows the path.
The user adds obstacles.
The current path is checked.
If blocked, RRT replans from the robot's current pose.
The robot continues toward the goal.
```

The key lesson is:

```text
Online replanning works when there is feasible free space.
If obstacles block a critical passage, replanning can fail.
```

This is a realistic limitation and an important concept in autonomous navigation.

---

## Author

Suleiman Diabat
