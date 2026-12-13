"""실제 PCB 로봇으로 맵핑 (slam_toolbox online async).

  ros2 launch final_project slam_mapping.launch.py
  (다른 터미널) ros2 run teleop_twist_keyboard teleop_twist_keyboard
  (맵 완성 후) ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/final_map
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    start_agent = LaunchConfiguration('start_agent')

    agent = ExecuteProcess(
        cmd=['ros2', 'run', 'micro_ros_agent', 'micro_ros_agent',
             'serial', '--dev', '/dev/ttyUSB0', '-b', '921600'],
        output='screen',
        condition=IfCondition(start_agent),
    )

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'pcb_robot_state_publisher.launch.py')))

    odom_tf = Node(package='final_project', executable='odom_dynamic_tf', output='screen')

    # slam_toolbox 기본 launch 에 내 파라미터 파일만 넘김 (use_sim_time:=false 중요!)
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'),
                         'launch', 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': 'false',
            'slam_params_file': os.path.join(
                pkg_dir, 'config', 'mapper_params_online_async.yaml'),
        }.items(),
    )

    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', os.path.expanduser(
            '~/robot_navigation/colcon_ws/rviz/final_config.rviz')],
    )

    return LaunchDescription([
        DeclareLaunchArgument('start_agent', default_value='true'),
        agent, robot_state_publisher, odom_tf, slam, rviz,
    ])
