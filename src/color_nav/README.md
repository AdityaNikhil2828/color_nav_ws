# color_nav – chase the red ball

Front camera (/camera/image_raw) -> red-ball detector -> controller -> /cmd_vel.
States: SEARCHING (spin) -> TRACKING (steer + drive) -> ARRIVED (stop ~0.45 m away).
If the ball moves away it is chased again; if it disappears the robot searches again.
The lidar (/scan) stops forward motion if something is closer than 20 cm in front.

## Run (ROS 2 Humble, TurtleBot3 waffle_pi)
Needs: sudo apt install ros-humble-turtlebot3-gazebo ros-humble-gazebo-ros-pkgs

Terminal 1 - Gazebo + robot:
    source /opt/ros/humble/setup.bash
    cd ~/color_nav_ws && colcon build --packages-select color_nav && source install/setup.bash
    ros2 launch color_nav sim.launch.py

Terminal 2 - the red-ball node:
    source ~/color_nav_ws/install/setup.bash
    ros2 launch color_nav color_nav.launch.py use_sim_time:=true

Terminal 3 - spawn the ball:
    source ~/color_nav_ws/install/setup.bash
    ros2 launch color_nav spawn_ball.launch.py x:=1.5 y:=0.5

Camera view: ros2 run rqt_image_view rqt_image_view /color_nav/front_debug_image

## Ball hidden behind pillars: overhead camera + planner (recommended)
The world file now contains a fixed camera 9 m above the arena (/world_camera_sensor/image_raw).
`ball_navigator` finds the ball in that image, converts it to world x/y, builds an obstacle map
from the same image, plans around the pillars (A*) and drives there using the robot's
ground-truth pose from /gazebo/model_states. Do NOT run it together with color_search
(both publish /cmd_vel).

    ros2 launch color_nav sim.launch.py
    ros2 launch color_nav ball_navigator.launch.py
    ros2 launch color_nav spawn_ball.launch.py x:=1.5 y:=0.5
    ros2 run rqt_image_view rqt_image_view /color_nav/overhead_debug_image
    ros2 topic echo /color_nav/ball_world      # should read ~ x 1.5, y 0.5
