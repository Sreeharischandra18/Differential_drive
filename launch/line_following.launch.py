import os
import xacro
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('my_robot')
    
    # Use the working robot URDF (without camera first to debug)
    xacro_file = os.path.join(pkg_dir, 'urdf', 'four_wheel_robot.xacro')
    robot_desc = xacro.process_file(xacro_file).toxml()
    
    # World file path
    world_file = os.path.join(pkg_dir, 'worlds', 'line_following_world.sdf')
    
    # Robot name
    robot_name = 'four_bot'
    
    return LaunchDescription([
        # Launch Gazebo with custom world
        ExecuteProcess(
            cmd=[
                'ign', 'gazebo', '-r', '--render-engine', 'ogre2', world_file
            ],
            output='screen'),
        
        # Launch robot_state_publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            output='screen'),
        
        # Joint state publisher (for movable joints)
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen'),
        
        # Spawn robot in Ignition Gazebo
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='ros_gz_sim',
                    executable='create',
                    name='spawn_entity',
                    output='screen',
                    arguments=[
                        '-string', robot_desc,
                        '-name', robot_name,
                        '-x', '0', '-y', '-3', '-z', '0.1'  # Start at bottom of track
                    ]
                )
            ]
        ),
        
        # Bridge cmd_vel topic from ROS2 to Gazebo
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='cmd_vel_bridge',
            arguments=[
                '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist'
            ],
            output='screen'
        ),
        
        # Bridge odometry from Gazebo to ROS2
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='odom_bridge',
            arguments=[
                '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry'
            ],
            output='screen'
        ),
        
        # Bridge TF from Gazebo to ROS2
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='tf_bridge',
            arguments=[
                '/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'
            ],
            output='screen'
        ),
        
        # Launch RViz with custom config
        TimerAction(
            period=4.0,
            actions=[
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name='rviz2',
                    arguments=['-d', os.path.join(pkg_dir, 'config', 'line_following.rviz')],
                    output='screen'
                )
            ]
        )
    ])