import os
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription, DeclareLaunchArgument,
    TimerAction, SetEnvironmentVariable
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('stair_climber_robot')
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')

    urdf_file   = os.path.join(pkg, 'urdf',   'robot.urdf.xacro')
    world_file  = os.path.join(pkg, 'worlds', 'staircase.world')
    rviz_config = os.path.join(pkg, 'config', 'robot.rviz')

    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # Suppress "Missing model.config" spam
    gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value='/usr/share/gazebo-11/models:'
              '/usr/share/gazebo/models:'
              '/opt/ros/humble/share/gazebo_ros/models'
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world_file,
            'pause': 'false',
            'verbose': 'false',
        }.items(),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
    )

    # FIX: publish joint states for the 6 continuous wheel joints so RViz
    # can compute and display wheel transforms (fl_wheel, fr_wheel, etc.)
    # Without this, RViz shows "No transform from [fl_wheel] to [odom]".
    # robot_state_publisher needs /joint_states to broadcast non-fixed joint TFs.
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
            # Publish all joints at 50 Hz so wheel TFs stay fresh during motion
            'rate': 50,
        }],
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_robot',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'stair_climber',
            '-x', '-3.5',
            '-y', '0.0',
            '-z', '0.3',
            '-Y', '3.14159',   # face toward stairs
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    stair_climber = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='stair_climber_robot',
                executable='stair_climber',
                name='stair_climber',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            )
        ]
    )

    stair_detector = TimerAction(
        period=9.0,
        actions=[
            Node(
                package='stair_climber_robot',
                executable='stair_detector',
                name='stair_detector',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            )
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulation time'),
        gazebo_model_path,
        gazebo,
        rsp,
        joint_state_publisher,   # <-- new
        spawn_robot,
        rviz,
        stair_climber,
        stair_detector,
    ])
