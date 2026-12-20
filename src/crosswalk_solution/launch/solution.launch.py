"""Rozwiązanie: EKF + rozpoznawanie świateł + śledzenie + serwer akcji /cross_street.

  ros2 launch crosswalk_solution solution.launch.py [mode:=full|naive] [autostart:=true]
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ekf = os.path.join(get_package_share_directory('crosswalk_solution'), 'config', 'ekf.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='full',
                              description='full = pełne rozwiązanie; naive, look = punkty odniesienia'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='true = od razu wyślij cel z /crosswalk/goal'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[ekf], output='screen'),
        # własne node'y biorą czas ze stempli wiadomości, więc nie subskrybują /clock (500 Hz)
        Node(package='crosswalk_solution', executable='traffic_light_node', output='screen'),
        Node(package='crosswalk_solution', executable='object_tracker_node', output='screen'),
        Node(package='crosswalk_solution', executable='crossing_server', output='screen',
             parameters=[{'mode': LaunchConfiguration('mode')}]),
        Node(package='crosswalk_solution', executable='cross_client', output='screen',
             condition=IfCondition(LaunchConfiguration('autostart'))),
    ])
