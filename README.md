# autonomous-nav-ros2

A TurtleBot3 in Gazebo that drives through a list of waypoints and dodges obstacles using the LiDAR. Written as a single Python node on ROS 2 Jazzy while I was learning ROS 2.

No Nav2 and no map. The node reads `/odom` and `/scan` and publishes velocity commands on `/cmd_vel` directly.

## Demo

Waypoints with RViz markers:

[![Waypoint run](https://img.youtube.com/vi/V0O-TULP-uc/0.jpg)](https://www.youtube.com/watch?v=V0O-TULP-uc)

First version, obstacle avoidance only:

[![Obstacle avoidance](https://img.youtube.com/vi/NocbXcP8jg0/0.jpg)](https://www.youtube.com/watch?v=NocbXcP8jg0)

## How it works

The node runs a 10 Hz loop. Each tick it checks these three things in order:

1. **Obstacle within 0.5 m** in the front 60° of the scan: it backs up slowly and turns right.
2. **Heading error above 0.2 rad (about 11°)**: it turns toward the waypoint, with turn rate = 2.0 × heading error, while creeping forward.
3. **Otherwise**: it drives at 0.3 m/s with a small heading correction.

A waypoint counts as reached within 0.3 m. Yaw comes from the odometry quaternion, and the heading error is wrapped to [-π, π].

The default route is a 2 m square: (2, 0) → (2, 2) → (0, 2) → (0, 0).

Waypoints are published as markers on `/waypoint_markers`. Green means not visited yet, yellow is the current target, and red means done.

## Running it

Tested on Ubuntu 24.04 with ROS 2 Jazzy.

```bash
sudo apt install ros-jazzy-turtlebot3*

git clone https://github.com/Adhree1/autonomous-nav-ros2.git
cd autonomous-nav-ros2/ros2_ws
colcon build
source install/setup.bash
export TURTLEBOT3_MODEL=burger
```

To start Gazebo and the navigator together:

```bash
ros2 launch autonomous_navigator navigation_demo.launch.py
```

Add `use_rviz:=true` to that command to open RViz as well. In RViz, add a MarkerArray display on `/waypoint_markers`.

You can also run them separately:

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
ros2 run autonomous_navigator navigator   # in a second terminal
```

## Known issues

- Avoidance always turns right. In some spots it gets stuck going back and forth between an obstacle and the goal.
- Waypoints are hardcoded in `navigator.py`.
- It runs on raw odometry, so position drifts on longer runs.

## Next

- Load waypoints from ROS parameters
- Replace the right-turn rule with a proper local planner, or use Nav2

## Layout

```
ros2_ws/src/autonomous_navigator/
├── autonomous_navigator/navigator.py   # the node
├── launch/navigation_demo.launch.py    # Gazebo + node (+ RViz)
├── package.xml
└── setup.py
```

MIT licensed.
