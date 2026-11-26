"""Gazebo Harmonic simulation for ROS 2 Jazzy: realistic sea world, robot spawn, bridges, and GCS GUI."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

THRUSTERS = ['thruster_h_fwdport', 'thruster_h_fwdstbd', 'thruster_h_aftport', 'thruster_h_aftstbd',
             'thruster_v_port', 'thruster_v_stbd']


def generate_launch_description():
    share = get_package_share_directory('open_frame_auv_description')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    urdf = os.path.join(share, 'urdf', 'open_frame_auv.urdf')
    world = os.path.join(share, 'worlds', 'underwater.sdf')
    with open(urdf) as f:
        desc = f.read()

    bridges = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
               '/auv/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
               '/auv/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
               '/auv/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
               '/model/open_frame_auv/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry']
    for t in THRUSTERS:
        bridges.append('/model/open_frame_auv/joint/%s_joint/cmd_thrust@std_msgs/msg/Float64]gz.msgs.Double' % t)

    return LaunchDescription([
        DeclareLaunchArgument('gcs', default_value='true',
                              description='Launch the AUV Ground Control Station GUI'),

        # lets Gazebo resolve package://open_frame_auv_description/meshes/...
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(share)),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': '-r ' + world}.items()),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': desc, 'use_sim_time': True}]),

        Node(package='ros_gz_sim', executable='create',
             arguments=['-name', 'open_frame_auv', '-string', desc, '-x', '0', '-y', '0', '-z', '-2.0'],
             output='screen'),

        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridges, output='screen',
             parameters=[{'use_sim_time': True}]),

        # /cmd_vel (Twist) -> six thruster commands
        Node(package='open_frame_auv_description', executable='thrust_allocator.py', output='screen',
             parameters=[{'use_sim_time': True}]),

        # depth + pressure from the ground-truth odometry
        Node(package='open_frame_auv_description', executable='depth_sensor.py', output='screen',
             parameters=[{'use_sim_time': True}]),

        # AUV Ground Control Station (GCS) GUI with Live CV Tracker & Depth-Hold Autopilot
        Node(package='open_frame_auv_description', executable='auv_gcs_panel.py', output='screen',
             condition=IfCondition(LaunchConfiguration('gcs')),
             parameters=[{'use_sim_time': True}]),
    ])
