import os
import xacro
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Evaluate xacro
    xacro_file = os.path.join(
        get_package_share_directory('my_robot'),
        'urdf',
        'four_wheel_robot.xacro'
    )
    robot_desc = xacro.process_file(xacro_file).toxml()

    # Name for robot
    robot_name = 'four_bot'

    return LaunchDescription([
        # Launch Gazebo empty world
        ExecuteProcess(
            cmd=[
                'ign', 'gazebo', '-r', '--render-engine', 'ogre2', 'empty.sdf'
            ],
            output='screen'),

        # Launch robot_state_publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            output='screen'),

        # Spawn robot in Ignition Gazebo
        TimerAction(
            period=3.0,  # Delay to ensure Gazebo starts
            actions=[
                Node(
                    package='ros_gz_sim',
                    executable='create',
                    name='spawn_entity',
                    output='screen',
                    arguments=[
                        '-string', robot_desc,
                        '-name', robot_name,
                        '-x', '0', '-y', '0', '-z', '0.1'
                    ]
                )
            ]
        )
    ])

