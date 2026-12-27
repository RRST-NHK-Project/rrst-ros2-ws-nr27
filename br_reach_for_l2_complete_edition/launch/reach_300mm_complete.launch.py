"""
4ユニットの段差昇降を動かす: damiao_driver_node・joy_node・reach_300mm_complete をまとめて起動する.

ros2can は別のターミナルで先に起動する(ros2 run ros2can ros2can)。
値はすべて config/reach.yaml(ノード名がキー)。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# damiao のマイコンの DEVICE_ID(config/reach.yaml の damiao_driver_<ID> の節とそろえる)
DEVICE_IDS = [211]


def generate_launch_description():
    """Launch の中身を返す."""
    config_file = PathJoinSubstitution(
        [FindPackageShare('br_reach_for_l2_complete_edition'), 'config', 'reach.yaml'])

    drivers = [
        Node(
            package='damiao_ctrl',
            executable='damiao_driver_node',
            name=f'damiao_driver_{device_id}',
            output='screen',
            parameters=[config_file],
        )
        for device_id in DEVICE_IDS
    ]

    return LaunchDescription([
        # 同じ PC の中だけで通信する(他の PC の /joy が混ざらないように)。
        # ros2can も ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST で起動すること
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        DeclareLaunchArgument(
            'use_joy', default_value='true',
            description='joy_node も起動するか(別のターミナルで起動しているなら false)'),
        *drivers,
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            # autorepeat_rate: 入力に変化が無くても /joy を送り直す周期 [Hz]。生存確認に使うので 0 にしない
            parameters=[{'autorepeat_rate': 20.0, 'deadzone': 0.05}],
            condition=IfCondition(LaunchConfiguration('use_joy')),
        ),
        Node(
            package='br_reach_for_l2_complete_edition',
            executable='reach_300mm_complete',
            name='reach_300mm_complete',
            output='screen',
            parameters=[config_file],
        ),
    ])
