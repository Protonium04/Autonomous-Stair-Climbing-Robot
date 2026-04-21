import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg        = get_package_share_directory('stair_climber_robot')
    gazebo_pkg = get_package_share_directory('gazebo_ros')
    urdf_file  = os.path.join(pkg, 'urdf',   'robot.urdf.xacro')
    world_file = os.path.join(pkg, 'worlds', 'staircase.world')

    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file, 'pause': 'false'}.items(),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': 'true'}],
        output='screen',
    )

    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'stair_climber',
                   '-x', '-3.5', '-y', '0.0', '-z', '0.3'],
        output='screen',
    )

    return LaunchDescription([gazebo, rsp, spawn])
