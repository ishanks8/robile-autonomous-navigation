# Autonomous Navigation on a KELO Robile (ROS 2)

Navigation, localisation and exploration for a real KELO Robile robot, in one ROS 2 Humble package written in Python. It was built by a team of three for the Autonomous Mobile Robots course at Hochschule Bonn-Rhein-Sieg in 2026.

- **Navigation:** an A* global planner with a potential field local planner that avoids obstacles seen by the laser scanner
- **Localisation:** our own particle filter (Monte Carlo localisation), compared with Nav2's AMCL
- **Exploration:** a frontier explorer that maps an unknown area together with `slam_toolbox`

![Map of the test corridor](docs/lab_map.png)

*Map of the test corridor. The image covers 12.5 × 6.8 m at 5 cm per cell.*

## Results

Measured on the real robot in the corridor outside the lab, with the version from before the fixes listed under [Changes since the robot tests](#changes-since-the-robot-tests).

| Task | Metric | Result |
|---|---|---|
| Navigation | Goals reached | 4 of 5 |
| Navigation | Position error at reached goals | 2.8–4.5 cm |
| Localisation | Position error, ours / AMCL | 1.8 cm / 1.4 cm |
| Localisation | Heading error, ours / AMCL | 9.5° / 5.2° |
| Localisation | Convergence time, ours / AMCL | 12.4 s / 8.5 s |
| Exploration | Duration of the run | 4.5 min |
| Exploration | Goals sent / blacklisted | 24 / 4 |

The fifth navigation goal timed out after 45 s because the robot oscillated close to the target.

## How it works

| Node | What it does |
|---|---|
| `a_star_node` | Inflates obstacles by 20 cm, runs 8-connected A* on `/map` and publishes waypoints about 40 cm apart on `/global_plan` |
| `potential_field_node` | Follows the waypoints. Each waypoint attracts the robot, laser hits within 1 m repel it, and the result is sent to `/cmd_vel` |
| `particle_filter_node` | Tracks 300 particles using an odometry motion model and a likelihood field built from the map. Scores every 12th laser beam, corrects and resamples only after the robot has moved, and publishes the `map → odom` transform |
| `frontier_explorer_node` | Makes one full turn to start the map, then drives to the nearest usable frontier. Goals need more than 22 cm of clearance, and frontiers that can't be reached are blacklisted |

The explorer sends its goals to `/goal_pose`, so exploration uses the same planners as normal navigation.

## Setup

You need Ubuntu 22.04, ROS 2 Humble and a robot (or simulation) that provides `/scan`, `/odom` and the `odom → base_link` transform.

```bash
git clone https://github.com/ishanks8/robile-autonomous-navigation.git
cd robile-autonomous-navigation
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select navigation_planners
source install/setup.bash
```

## Usage

Each launch file starts exactly one source of the `map → odom` transform, so run only one at a time.

```bash
# Navigation with our particle filter
ros2 launch navigation_planners custom_mcl.launch.py

# Navigation with Nav2's AMCL
ros2 launch navigation_planners full_nav_system.launch.py

# Exploration and mapping with slam_toolbox
ros2 launch navigation_planners exploration.launch.py

# AMCL only, without our planners
ros2 launch navigation_planners test_isolation.launch.py
```

In RViz, set the fixed frame to `map`. For the two navigation launch files, first set the start position with **2D Pose Estimate**, then send a target with **2D Goal Pose**.

Options:

- `map:=/path/to/map.yaml` uses your own map instead of the lab map (not for exploration)
- `rviz_config:=/path/to/layout.rviz` loads your RViz layout

**Safety:** `exploration.launch.py` moves the robot by itself after a few seconds, starting with a turn on the spot. Clear the area and keep the emergency stop within reach.

## Known limitations

- The planner only drives forwards and turns, although the Robile can also move sideways.
- The particle filter uses a fixed number of particles and never adds random ones, so it can't recover on its own if it gets completely lost.
- The potential field adds up the push of every laser reading, so its gains depend on the scanner, and goals close to walls can be hard to reach.
- Heading error grows during turns, partly because the wheel odometry lags when the drives change direction.
- Frontiers are chosen by distance only, which can cause extra driving back and forth.

## Changes since the robot tests

A later code review found the problems below. The fixes were tested offline with simulated sensors, **not yet on the real robot**.

- **Final heading:** the goal heading and the robot heading are now compared in the same frame. Before, the robot heading came from `odom` and the goal from `map`.
- **Laser position:** the particle filter now uses the `base_link` to laser transform. Before, it assumed the laser was at the robot centre.
- **Particle diversity:** the filter no longer corrects and resamples while the robot stands still.
- **`/cmd_vel`:** the potential field node stays silent while it has no path, so it no longer disturbs the first turn of the explorer.
- **Explorer:** full first turn, turning no longer counts as being stuck, the blacklist now compares frontier centroids, diagonal frontiers are kept in one cluster, and exploration ends when only tiny or unreachable frontiers are left.
- **Map:** `free_thresh` is 0.196, so unknown cells are no longer loaded as free space.

## Team

Vishv Raval, Bharvi Patel and Ishank Sharma.

**My part (Ishank):** getting navigation running on the real robot (TF frames, sensors, tuning and debugging) and the particle filter localisation.

We developed and ran the project on Vishv's laptop, so the original commits are under his account. The original repository is [vishv2609/amr-team-VBI](https://github.com/vishv2609/amr-team-VBI).
