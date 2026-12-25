"""
昇降(AK)と推進(damiao)の1ユニットを動かす: driver・joy_node・本体をまとめて起動する.

ros2can は別のターミナルで先に起動する(ros2 run ros2can ros2can)。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch の中身を返す."""
    config_file = PathJoinSubstitution(
        [FindPackageShare('br_reach_for_l2_extended_edition'), 'config', 'extended.yaml'])

    return LaunchDescription([
        # 同じ PC の中だけで通信する(他の PC の /joy が混ざらないように)。
        # ros2can も ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST で起動すること
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        DeclareLaunchArgument(
            'use_joy', default_value='true',
            description='joy_node も起動するか(別のターミナルで起動しているなら false)'),
        Node(
            package='damiao_ctrl',
            executable='damiao_driver_node',
            name='damiao_driver_211',
            output='screen',
            parameters=[config_file],
        ),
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
            package='br_reach_for_l2_extended_edition',
            executable='reach_300mm_damiao_patched',
            name='reach_300mm_damiao_patched',
            output='screen',
        ),
    ])
