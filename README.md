# color_nav_ws

A ROS 2 (Humble) + Gazebo project where a TurtleBot3 finds a **red ball** anywhere in the map and drives to it automatically, even when the ball is hidden behind pillars.

## How it works

Two ways to find and reach the ball are included.

**1. Overhead camera + path planning (`ball_navigator`) – recommended**

A fixed camera 9 m above the arena sees the whole map, so the ball can't be hidden from it.

1. Detect the red ball in the overhead image (HSV colour threshold + circularity check).
2. Convert its pixel position to world x/y coordinates.
3. Build an obstacle map from the same image (anything that is not floor colour is an obstacle, inflated by a safety margin).
4. Plan a path around the pillars with A*.
5. Follow the path with pure pursuit, using the robot's pose from `/gazebo/model_states`.
6. Stop about 0.45 m from the ball and turn to face it. If the ball is moved, replan.

**2. Front camera only (`color_search`)**

The robot spins until its own camera sees the ball, then steers towards it. It works only when the ball is in line of sight.

> Run only one of the two at a time. Both publish `/cmd_vel`.

## Requirements

- Ubuntu 22.04, ROS 2 Humble
- Gazebo Classic (gazebo_ros)
- TurtleBot3 simulation packages
- OpenCV and NumPy for Python

```bash
sudo apt install ros-humble-turtlebot3-gazebo ros-humble-gazebo-ros-pkgs \
                 ros-humble-cv-bridge python3-opencv python3-numpy
```

## Build

```bash
git clone https://github.com/AdityaNikhil2828/color_nav_ws.git
cd color_nav_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select color_nav
source install/setup.bash
```

## Run

Open three terminals. In each one, run `source ~/color_nav_ws/install/setup.bash` first.

```bash
# Terminal 1 – Gazebo, the world (with overhead camera) and a TurtleBot3 waffle_pi
ros2 launch color_nav sim.launch.py

# Terminal 2 – the navigator
ros2 launch color_nav ball_navigator.launch.py

# Terminal 3 – spawn the ball (change x and y as you like)
ros2 launch color_nav spawn_ball.launch.py x:=1.5 y:=0.5
```

The robot should plan a route around the pillars and stop in front of the ball.

### Moving the ball

- In Gazebo, pick the **Translate** tool (`T`), then click and drag the ball. The robot replans automatically.
- Or place it at exact coordinates:

```bash
ros2 service call /set_entity_state gazebo_msgs/srv/SetEntityState \
"{state: {name: red_ball, pose: {position: {x: -1.0, y: 1.0, z: 0.08}}}}"
```

### Front-camera-only mode

```bash
ros2 launch color_nav color_nav.launch.py use_sim_time:=true
```

## Useful topics

| Topic | Description |
|---|---|
| `/world_camera_sensor/image_raw` | Overhead camera image |
| `/color_nav/overhead_debug_image` | Overhead view with planned path (yellow) and obstacle margin (blue) |
| `/color_nav/ball_world` | Detected ball position in world coordinates |
| `/color_nav/front_debug_image` | Robot camera view with detection overlay (front-camera mode) |

```bash
ros2 run rqt_image_view rqt_image_view /color_nav/overhead_debug_image
```

## Parameters

Set with `ros2 run color_nav ball_navigator --ros-args -p <name>:=<value>`.

| Parameter | Default | Meaning |
|---|---|---|
| `target_distance` | 0.45 | Stop this far from the ball (m) |
| `max_linear` | 0.2 | Top speed (m/s) |
| `max_angular` | 1.0 | Top turn rate (rad/s) |
| `inflation` | 0.31 | Safety margin around obstacles (m) |
| `robot_name` | `waffle_pi` | Gazebo model name used for the robot pose |
| `camera_x`, `camera_y`, `camera_z`, `camera_hfov` | 0, 0, 9, 1.0 | Overhead camera pose and field of view (must match the world file) |

## Project layout

```
color_nav_ws/
├── worlds/                          # Gazebo world (also installed with the package)
└── src/color_nav/
    ├── color_nav/
    │   ├── ball_detector.py         # red-ball detection (OpenCV)
    │   ├── overhead_map.py          # overhead camera geometry, costmap, A* planner
    │   ├── path_follower.py         # pure-pursuit controller and arrival logic
    │   ├── ball_navigator_node.py   # ROS node: overhead camera navigation
    │   ├── ball_follower.py         # front-camera search/track controller
    │   ├── color_search_node.py     # ROS node: front camera mode
    │   └── overhead_detector.py     # overhead detection viewer
    ├── launch/                      # sim, navigator, ball spawn launch files
    ├── models/red_ball/             # 15 cm red ball model
    ├── worlds/                      # world with the overhead camera
    └── test/                        # closed-loop simulations (no ROS needed)
```

## Tests

The detection, planning and control logic is plain Python, so it can be tested without ROS or Gazebo. The tests render synthetic camera images and drive a simulated robot to the ball.

```bash
python3 -I src/color_nav/test/test_ball_follow_sim.py
python3 -I src/color_nav/test/test_overhead_nav_sim.py
```

## Troubleshooting

- **No camera image / Gazebo blank:** make sure `TURTLEBOT3_MODEL=waffle_pi`. The `burger` model has no camera. Try `killall gzserver gzclient` and relaunch.
- **"No pose for model 'waffle_pi'":** check the robot's name with `ros2 topic echo /gazebo/model_states --once` and pass it with `-p robot_name:=<name>`.
- **"No collision-free path":** the ball is outside the arena, sealed in, or too close to a pillar or wall. Move it, or lower `inflation`.
- **Ball position looks mirrored:** compare `/color_nav/ball_world` with the position you spawned the ball at.

## License

Apache-2.0
