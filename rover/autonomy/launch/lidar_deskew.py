"""Deskew the RoboSense Airy point cloud on the rover.

    ros2 launch rover lidar_deskew.py                                   # uses config/lidar_deskew.yaml
    ros2 launch rover lidar_deskew.py odom_topic:=/Odometry             # velocity from FAST-LIO2 instead of the EKF
    ros2 launch rover lidar_deskew.py odom_topic:=''                    # rotation only (hand-held tests)
    ros2 launch rover lidar_deskew.py publish_lidar_tf:=true lidar_z:=0.6 lidar_roll:=3.1416   # base_link -> rslidar

Start rslidar_sdk first (rover_jetson.py on the lidar_jetson_test branch, or `ros2 launch rslidar_sdk start.py`).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('rover'), 'config', 'lidar_deskew.yaml')
    arg = LaunchConfiguration
    args = [
        DeclareLaunchArgument('config', default_value=cfg, description='lidar_deskew parameter file'),
        DeclareLaunchArgument('odom_topic', default_value='/odom/ekf',
                              description="nav_msgs/Odometry for translation; '' = rotation only"),
        DeclareLaunchArgument('output_topic', default_value='/rslidar_points_deskewed'),
        DeclareLaunchArgument('with_imu_si', default_value='false',
                              description='also republish the IMU in m/s^2 on /rslidar_imu_si (needed by RKO-LIO)'),
        DeclareLaunchArgument('publish_lidar_tf', default_value='false',
                              description='publish a static base_link -> rslidar transform from the lidar_* args'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('lidar_frame', default_value='rslidar'),
    ]
    for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
        args.append(DeclareLaunchArgument(f'lidar_{k}', default_value='0.0',
                                          description=f'base_link -> rslidar {k} (m / rad), MEASURE ON THE ROVER'))

    return LaunchDescription(args + [
        Node(
            package='rover',
            executable='lidar_deskew_node.py',
            name='lidar_deskew',
            output='screen',
            parameters=[arg('config'), {'odom_topic': arg('odom_topic'), 'output_topic': arg('output_topic')}],
        ),
        Node(
            package='rover',
            executable='imu_g_to_si.py',
            name='imu_g_to_si',
            output='screen',
            condition=IfCondition(arg('with_imu_si')),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_rslidar',
            condition=IfCondition(arg('publish_lidar_tf')),
            arguments=['--x', arg('lidar_x'), '--y', arg('lidar_y'), '--z', arg('lidar_z'),
                       '--roll', arg('lidar_roll'), '--pitch', arg('lidar_pitch'), '--yaw', arg('lidar_yaw'),
                       '--frame-id', arg('base_frame'), '--child-frame-id', arg('lidar_frame')],
        ),
    ])
