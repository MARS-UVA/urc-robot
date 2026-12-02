"""Run nvblox against the URC Gazebo RGB-D camera and LiDAR topics."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Create the nvblox simulation launch description."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the Gazebo clock bridged from the host',
        ),
        Node(
            package='nvblox_ros',
            executable='nvblox_node',
            name='nvblox_node',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('nvblox_sim_bringup'),
                    'config',
                    'nvblox_sim.yaml',
                ]),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
            remappings=[
                ('camera_0/color/image', '/front_rgbd/color/image_raw'),
                ('camera_0/color/camera_info', '/front_rgbd/camera_info'),
                ('camera_0/depth/image', '/front_rgbd/depth/image_raw'),
                ('camera_0/depth/camera_info', '/front_rgbd/camera_info'),
                ('pointcloud', '/unilidar/cloud'),
            ],
            on_exit=Shutdown(
                reason='Nvblox exited',
            ),
        ),
    ])
