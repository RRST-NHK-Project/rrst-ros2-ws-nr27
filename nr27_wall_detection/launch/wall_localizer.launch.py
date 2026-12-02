"""wall_localizer_node を起動する（BR。地図の線に壁を対応づけて位置と向きを出す）.

    ros2 launch nr27_wall_detection wall_localizer.launch.py
    ros2 launch nr27_wall_detection wall_localizer.launch.py use_sim_time:=true   # dev_ws のシム

LiDAR のドライバと、map -> base_link の tf（今の推定）は別に上げておくこと。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('nr27_wall_detection')
    params = os.path.join(share, 'config', 'wall_localizer.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='nr27_wall_detection',
            executable='wall_localizer_node',
            name='wall_localizer',
            parameters=[params,
                        {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            output='screen',
        ),
    ])
