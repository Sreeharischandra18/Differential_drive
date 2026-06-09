import os
import xacro
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('my_robot')
    
    # URDF file with camera
    xacro_file = os.path.join(pkg_dir, 'urdf', 'four_wheel_robot_with_camera.xacro')
    robot_desc = xacro.process_file(xacro_file).toxml()
    
    # World file path
    world_file = os.path.join(pkg_dir, 'worlds', 'line_following_world.sdf')
    
    # RViz config file path
    rviz_config = os.path.join(pkg_dir, 'config', 'line_following.rviz')
    
    # Robot name
    robot_name = 'four_bot'
    
    return LaunchDescription([
        # Launch Gazebo with custom world
        ExecuteProcess(
            cmd=[
                'ign', 'gazebo', '-r', '--render-engine', 'ogre2', world_file
            ],
            output='screen'
        ),
        
        # Launch robot_state_publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            output='screen'
        ),
        
        # FIXED: Spawn robot at the START of the track (near green marker)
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
                        # CORRECTED: Start robot at the beginning of the line track
                        '-x', '-9.5', '-y', '0.0', '-z', '0.2',  # Just behind start marker, centered on line
                        '-R', '0', '-P', '0', '-Y', '0'   # Facing forward (toward end marker)
                    ]
                )
            ]
        ),
        
        # Bridge camera topic from Gazebo to ROS2
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='camera_bridge',
            arguments=[
                '/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image'
            ],
            output='screen'
        ),
        
        # Bridge camera info
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='camera_info_bridge',
            arguments=[
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo'
            ],
            output='screen'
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
        
        # Bridge joint states from Gazebo to ROS2
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='joint_state_bridge',
            arguments=[
                '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model'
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
        
        # Launch line detection node
        TimerAction(
            period=5.0,  # Wait for robot to spawn and camera to initialize
            actions=[
                Node(
                    package='my_robot',
                    executable='line_detection_node.py',
                    name='line_detection_node',
                    output='screen'
                )
            ]
        ),
        
        # Launch RViz with custom config
        TimerAction(
            period=6.0,
            actions=[
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name='rviz2',
                    arguments=['-d', rviz_config],
                    output='screen'
                )
            ]
        )
    ])
