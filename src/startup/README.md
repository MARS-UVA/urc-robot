# URC startup

## Launch arguments

```bash
./gazebo_deploy.sh enable_rtabmap:=true enable_rviz:=true
```

| Argument | Default | Purpose |
| --- | --- | --- |
| `choose_map` | `empty.world` | World to load: `empty.world` or `rock.world` (28 sphere obstacles of varying sizes). |
| `use_sim_time` | `true` | Use Gazebo's simulation clock. |
| `render_engine` | `ogre` with `LIBGL_ALWAYS_SOFTWARE=1`; otherwise `ogre2` | Gazebo renderer. |
| `no_gui` | `false` | Hide Gazebo, RViz, and RTAB-Map windows. |
| `enable_rviz` | `false` | Open RViz. |
| `enable_rtabmap` | `true` | Build a map using ICP odometry and RGB-D/LiDAR. Requires LiDAR. |
| `enable_rtabmap_viz` | `true` | Open the RTAB-Map UI when mapping is enabled and `no_gui` is false. |
| `rviz_config` | `startup/config/mapping.rviz` when mapping; otherwise `startup/config/sensors.rviz` | RViz configuration file. |
| `rtabmap_database_path` | `~/.ros/rtabmap/urc_gazebo.db` | Map database; automatically cleared whenever RTAB-Map starts in the Gazebo launch. |
| `enable_rgbd` | `true` | Spawn and bridge the front RGB-D camera. |
| `enable_side_cameras` | `true` | Spawn and bridge the left/right RGB cameras. |
| `enable_point_lio` (hardware only) | `true` | Start real-sensor Point-LIO in `robot_launch.py`; sensor drivers must run separately. |
| `point_lio_config` (hardware only) | Point-LIO `config/unilidar_l2.yaml` | Real sensor profile; calibrate timing and LiDAR/IMU extrinsics for your hardware. |
| `point_lio_sensor_frame` (hardware only) | `unilidar_imu` | IMU frame; supply its calibrated mounting TF to `base_link`. |
| `enable_lidar` | `true` | Spawn and bridge the rear roof 360-degree LiDAR. |

## Isaac ROS x86-64 setup

The Isaac ROS CLI builds the standard Isaac ROS 4.6, Ubuntu Noble, and ROS 2 Jazzy layers first. `docker/isaac_ros/Dockerfile.urc_nvblox` adds only the nvblox apt package and this repository's launch package on top; it is not a replacement for NVIDIA's base image or GPU runtime. This setup targets an Ubuntu 24.04 x86-64 host with a supported NVIDIA GPU/driver.

1. Install/configure Docker Engine, NVIDIA Container Toolkit, and the Isaac ROS CLI following NVIDIA's [Isaac ROS 4.6 development environment setup](https://nvidia-isaac-ros.github.io/v/release-4.6/getting_started/index.html). Verify Docker can access the GPU and initialize Docker mode once:

   ```bash
   docker run --rm --gpus all ubuntu:24.04 nvidia-smi
   sudo isaac-ros init docker
   ```

   If `isaac-ros` is already installed and initialized for Docker, keep that setup. Ensure the Isaac ROS apt source and CLI are for release 4.6.

2. In a host terminal, enter this repository and use it as the Isaac ROS workspace. Set the variable in each new shell before activating:

   ```bash
   cd /path/to/urc-robot
   export ISAAC_ROS_WS="$PWD"
   ```

   The repo's `.isaac-ros-cli/config.yaml` enables the `urc_nvblox` layer and pins the apt repository to release 4.6.

3. Configure the CLI to find the repository Dockerfile and use the repository root as the layer's build context. Edit `/etc/isaac-ros-cli/.isaac_ros_common-config`, preserving the existing entries and adding the second search directory:

   ```bash
   CONFIG_DOCKER_SEARCH_DIRS=(docker "$ISAAC_ROS_WS/docker/isaac_ros")
   ```

   Edit `/etc/isaac-ros-cli/.build_image_layers.yaml`, preserving the existing build order and context mappings. Append `.urc_nvblox` to the existing `image_key_order` chain and add this mapping:

   ```yaml
   context_overrides:
     isaac_ros: ..
     noble: ..
     urc_nvblox: ../..
   ```

   Keep any other existing context mappings. The 4.6 default image-key chain ends in `nova_carter`; its updated chain should end in `.nova_carter.urc_nvblox`. The context paths are relative to the Dockerfile search directory, `$ISAAC_ROS_WS/docker/isaac_ros`, so `../..` is the repository root. These CLI config files are machine-wide; make the same changes on each x86-64 build machine.

4. From the repository root, build the custom image layer and activate the container:

   ```bash
   docker info --format '{{.DockerRootDir}}'
   df -h "$(docker info --format '{{.DockerRootDir}}')"
   isaac-ros activate --build-local
   ```

   The first build downloads/builds Isaac ROS's base layers and can consume substantial disk space on Docker's data filesystem. Later `isaac-ros activate` calls reuse the image. After changing the Dockerfile or `src/nvblox_sim_bringup`, run `isaac-ros activate --build-local` again.

5. In the activated container, source the package overlay built into the image:

   ```bash
   source /opt/ros/jazzy/setup.bash
   source /isaacros_ws/install/setup.bash
   ```

## Testing nvblox with Gazebo

The simulation runs on the host in ROS 2 Jazzy, while Isaac ROS 4.6 runs in its Docker environment. The launch package is copied and built in the image under `/isaacros_ws`, separate from the host's workspace build outputs.

1. From the repository root on the host, start Gazebo and ICP odometry while leaving RTAB-Map off:

   ```bash
   ./gazebo_deploy.sh enable_rtabmap:=false enable_rviz:=true \
     rviz_config:="$(pwd)/src/startup/config/nvblox_sim.rviz"
   ```

   Do not disable `enable_lidar` or `enable_rgbd`. The simulation publishes the RGB-D streams and `/unilidar/cloud`; its ICP odometry continues to publish the `odom` transform even when RTAB-Map is disabled.

2. In the activated Isaac ROS container, launch nvblox:

   ```bash
   ros2 launch nvblox_sim_bringup nvblox_sim.launch.py
   ```

The Isaac ROS container must discover the host's ROS 2 graph. Leave `RMW_IMPLEMENTATION` unset to use ROS 2's default Fast DDS middleware in both environments, and use the same `ROS_DOMAIN_ID` (normally `0`). Verify from the container that `/clock`, `/unilidar/cloud`, and the `/front_rgbd/*` topics are visible before launching nvblox. If they are not, check the container's DDS network/discovery settings; Isaac ROS Docker must be able to communicate with host ROS 2 nodes. The nvblox launch uses simulation time, integrates both the front camera's depth/color and the rear LiDAR cloud, and reads sensor transforms in the `odom` frame. Its simulated LiDAR dimensions, field of view, and minimum range match `sensors.gazebo.xacro`; motion compensation is disabled because the Gazebo cloud is generated as a snapshot rather than a timed spinning scan.

The default sensor RViz config does not display nvblox output. In the running RViz, set **Fixed Frame** to `odom`, add a **Marker** display on `/nvblox_node/mesh_marker`, and optionally add a **PointCloud2** display on `/nvblox_node/tsdf_layer`. Alternatively, restart the simulation with `rviz_config:="$(pwd)/src/startup/config/nvblox_sim.rviz"` to load those displays. The first integration verifies fused reconstruction and the LiDAR/depth inputs; this does not yet configure Nav2's nvblox costmap plugin or navigation stack.

## Packages and libraries used

| Package / library | Purpose |
| --- | --- |
| ROS 2 Jazzy, `launch`, `launch_ros` | Nodes, communication, and launch configuration. |
| `startup` | Rover launch files, sensor bridges, mapping configuration, and Gazebo process supervision. |
| `robot_description`, `xacro`, `robot_state_publisher` | Robot/sensor model generation and TF publication. |
| Gazebo Sim Harmonic, OGRE/OGRE2 | Simulation and sensor rendering. |
| `ros_gz_sim`, `ros_gz_bridge` | Spawn the rover and bridge Gazebo sensor data and clock into ROS. |
| `gz_ros2_control`, `controller_manager` | Connect simulated hardware to ROS 2 controllers. |
| `diff_drive_controller`, `joint_state_broadcaster` | Drive commands and joint states; wheel-odometry TF is disabled. |
| `rocker_bogie_control`, CTRE Phoenix 6 | Real Talon FX hardware driver and shared controller settings. |
| `point_lio` | LiDAR-inertial odometry from the Point-LIO ROS 2 submodule; Unmodified submodule; `deploy.sh` supplies C++17 and debug-log build settings. Our odometry adapter fills unknown covariance axes with configurable fallback variances. |
| NumPy, `tf2_ros_py` | IMU-pose/velocity conversion to `base_link`. |
| `rtabmap_odom`, `rtabmap_slam`, `rtabmap_viz` (`ros-jazzy-rtabmap-ros`) | Gazebo ICP odometry, SLAM, map publication, and RTAB-Map UI. |
| `nvblox_sim_bringup` (`ros-jazzy-isaac-ros-nvblox`) | Isaac ROS 4.6 nvblox launch profile for fused Gazebo RGB-D and LiDAR mapping; run inside the Isaac ROS Docker environment. |
| `rviz2` | Robot, sensor, and map visualization. |
| MoveIt 2, `arm_moveit_config`, `arm_description` | Arm model, motion planning, and visualization. |
| `ament_index_python`, `ament_cmake`, `ament_python`, setuptools, CMake, colcon | Package discovery, builds, and installation. |
| Python standard library | Gazebo process supervision and cleanup. |
| pytest, `ament_lint_auto`, `ament_lint_common`, `ament_copyright`, `ament_flake8`, `ament_pep257` | Tests and lint checks. |
