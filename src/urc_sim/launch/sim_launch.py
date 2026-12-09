"""Launch the URC rover in Gazebo."""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    FindExecutable,
    IfElseSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
)

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


CAD_SPAWN_YAW = 0
CAD_YAW_IN_BASE = 0


def generate_launch_description():
    """Create the Gazebo launch description for the URC rover."""
    use_sim_time = LaunchConfiguration('use_sim_time')
    no_gui = LaunchConfiguration('no_gui')

    robot_description_file = PathJoinSubstitution([
        FindPackageShare('urc_description'),
        'urc-robot',
        'urdf',
        'robot.urdf.xacro',
    ])
    robot_description = {
        'robot_description': ParameterValue(
            Command([
                FindExecutable(name='xacro'),
                ' ',
                robot_description_file,
                ' use_sim:=true',
                ' enable_rgbd:=', LaunchConfiguration('enable_rgbd'),
                ' enable_side_cameras:=', LaunchConfiguration('enable_side_cameras'),
                ' enable_lidar:=', LaunchConfiguration('enable_lidar'),
            ]),
            value_type=str,
        )
    }

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {'use_sim_time': use_sim_time},
        ],
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'urc-robot',
            '-allow_renaming', 'true',
            '-x', '1.00',
            '-y', '-1.50',
            '-z', '0.40',
            '-Y', str(CAD_SPAWN_YAW - CAD_YAW_IN_BASE),
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )
    robot_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_rviz')),
    )

    # Gamepad driver (publishes /joy) and the teleop node that turns /joy
    # into /diff_drive_controller/cmd_vel.
    joy = Node(
        package='joy',
        executable='game_controller_node',
        parameters=[{'deadzone': 0.05, 'autorepeat_rate': 20.0}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_teleop')),
    )
    teleop = Node(
        package='teleop',
        executable='teleop',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_teleop')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'render_engine',
            default_value='ogre' if os.environ.get('LIBGL_ALWAYS_SOFTWARE') == '1' else 'ogre2',
            description='Gazebo renderer; use ogre for software rendering in the container',
        ),
        DeclareLaunchArgument(
            'no_gui', default_value='false',
            description='Run simulation without Gazebo, RViz, or RTAB-Map windows',
        ),
        DeclareLaunchArgument(
            'enable_rviz',
            default_value='false',
            description='Also launch RViz',
        ),
        DeclareLaunchArgument(
            'rviz_config', default_value=PathJoinSubstitution([
                FindPackageShare('urc_sim'), 'config', 'sensors.rviz',
            ]),
            description='RViz configuration for mapping or navigation',
        ),
        DeclareLaunchArgument(
            'enable_rtabmap', default_value='false',
            description='Run RTAB-Map with the enabled RGB-D and LiDAR sensors',
        ),
        DeclareLaunchArgument(
            'rtabmap_database_path', default_value='/tmp/rgbd_visual_test.db',
            description='RTAB-Map database to save or resume',
        ),
        DeclareLaunchArgument(
            'enable_rgbd', default_value='true',
            description='Spawn and bridge the front RGB-D camera',
        ),
        DeclareLaunchArgument(
            'enable_lidar', default_value='true',
            description='Spawn and bridge the rear roof 360-degree LiDAR',
        ),
        DeclareLaunchArgument(
            'rtabmap_sync', default_value='false',
            description='Synchronize blue and orange RGB-D cameras into /rgbd_images',
        ),
        DeclareLaunchArgument(
            'enable_teleop', default_value='true',
            description='Start the gamepad driver and teleop node to drive with a controller',
        ),
        DeclareLaunchArgument('enable_side_cameras', default_value='true',
                              description='Spawn and bridge the left and right RGB cameras'),
        SetEnvironmentVariable(
            name='GZ_IP',
            value=EnvironmentVariable(name='GZ_IP', default_value='127.0.0.1'),
        ),
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=[
                PathJoinSubstitution([FindPackageShare('urc_sim'), 'models']),
                ':',
                PathJoinSubstitution([
                    FindPackageShare('urc_description'),
                    '..',
                ]),
            ],
        ),
        *[
            Node(
                package='ros_gz_bridge', executable='parameter_bridge',
                name=name + '_bridge', output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'config_file': PathJoinSubstitution([
                        FindPackageShare('urc_sim'), 'config', name + '_bridge.yaml',
                    ]),
                }],
                condition=IfCondition(LaunchConfiguration(flag)),
            )
            for name, flag in [
                ('front_rgbd', 'enable_rgbd'),
                ('side_cameras', 'enable_side_cameras'),
                ('lidar', 'enable_lidar'),
            ]
        ],
        bridge,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [PathJoinSubstitution([FindPackageShare('ros_gz_sim'),
                                       'launch',
                                       'gz_sim.launch.py'])]),
            launch_arguments=[('gz_args', [
                    ' --render-engine ', LaunchConfiguration('render_engine'),
                    IfElseSubstitution(
                        no_gui,
                        if_value=' -s --headless-rendering -r -v 1 ',
                        else_value=' -r -v 1 ',
                    ),
                    PathJoinSubstitution([
                        FindPackageShare('urc_sim'),
                        'world',
                        'empty.world',
                    ]),
                ])
            ],
        ),
        robot_state_publisher,
        RegisterEventHandler(
            OnProcessExit(
                target_action=gz_spawn_entity,
                on_exit=[
                    joint_state_broadcaster_spawner,
                    robot_controller_spawner,
                ],
            )
        ),
        gz_spawn_entity,
        rviz,
        joy,
        teleop,
    ])
