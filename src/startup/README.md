# startup

Launch files for the physical rover. This package has no simulation
dependencies, so `rosdep install` on the robot does not pull in Gazebo.

- `robot_launch.py`: robot description, `ros2_control_node` with the
  rocker-bogie hardware, and the drive controllers.
- `teleop_launch.py`: the same hardware bringup used for driving tests.

Simulation lives in the `urc_sim` package (`./gazebo_deploy.sh` or
`ros2 launch urc_sim sim_launch.py`).
