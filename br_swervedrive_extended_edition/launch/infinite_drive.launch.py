"""
独ステ4輪を動かす: damiao_driver_node を4つ・joy_node・infinite_drive をまとめて起動する.

ros2can は別のターミナルで先に起動する(ros2 run ros2can ros2can)。
値はすべて config/infinite.yaml(ノード名がキー)。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# 4輪の ESP32 の DEVICE_ID(config/infinite.yaml の device_ids と、damiao_driver_<ID> の節とそろえる)
DEVICE_IDS = [201, 202, 203, 204]


def generate_launch_description():
    """Launch の中身を返す."""
    config_file = PathJoinSubstitution(
        [FindPackageShare('br_swervedrive_extended_edition'), 'config', 'infinite.yaml'])
    use_joy = LaunchConfiguration('use_joy')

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
        # 同じ PC の中だけで通信する(他の PC の /joy が混ざって R1 が押す・離すを繰り返したことがある)。
        # ros2can も同じ PC で ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST を付けて起動すること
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
            condition=IfCondition(use_joy),
        ),
        Node(
            package='br_swervedrive_extended_edition',
            executable='infinite_drive',
            name='infinite_drive',
            output='screen',
            parameters=[config_file],
        ),
    ])
