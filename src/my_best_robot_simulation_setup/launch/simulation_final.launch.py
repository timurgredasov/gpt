import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_name = 'my_best_robot_simulation_setup'
    pkg_share = get_package_share_directory(package_name)

    world_file = os.path.join(pkg_share, 'worlds', 'lab5_world.sdf')
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot_model.urdf.xacro')
    bridge_file = os.path.join(pkg_share, 'config', 'ros_gz_bridge.yaml')
    rviz_file = os.path.join(pkg_share, 'rviz', 'lab5.rviz')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'
            ])
        ),
        launch_arguments={'gz_args': f'-r -v 3 {world_file}'}.items(),
    )

    models_path = os.path.join(pkg_share, 'models')
    current_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    if current_resource_path:
        models_path += os.pathsep + current_resource_path

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': ParameterValue(
                Command(['xacro ', xacro_file]),
                value_type=str,
            ),
        }],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'lab5_world',
            '-name', 'lab5_robot',
            '-topic', 'robot_description',
            '-x', '-2.25',
            '-y', '0',
            '-z', '0.11',
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_file}],
        output='screen',
    )

    controller = Node(
        package=package_name,
        executable='robot_controller',
        name='robot_controller',
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models_path),
        gazebo,
        bridge,
        robot_state_publisher,
        TimerAction(period=5.0, actions=[spawn_robot]),
        TimerAction(period=8.0, actions=[controller, rviz]),
    ])
