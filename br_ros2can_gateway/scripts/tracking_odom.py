#!/usr/bin/env python3
"""
測定輪と IMU のオドメトリのノード（SW-69）.

仲介ノードが出す測定輪の通算カウントを積分して、odom 座標の姿勢を出す。計算は tracking.py。
駆動のモータの帰還ではオドメトリを取れない（DM3519 の位置はロータ側の値で、低速の動きが出ない）ので、
受動の測定輪3つ（R2 と同じ三角の配置）を読む。

入出力:
  sub  /hw/wheel_counts  (std_msgs/Int32MultiArray, 測定輪 [F, L, R] の通算カウント。仲介ノードが出す)
  sub  /imu              (sensor_msgs/Imu, --use-imu のときだけ。向きの yaw だけ使う)
  pub  /odom             (nav_msgs/Odometry, odom → base_link。速さは機体座標)
  pub  /tf               (tf2_msgs/TFMessage, odom → base_link。--no-tf のときは出さない)

--use-imu では、回転量を IMU の yaw の差から取り、並進は各輪の読みから回転の分を引いて最小二乗で解く。
IMU が --imu-timeout（設定の imu.timeout）来なければ測定輪だけに戻り、戻ってきたら基準を取り直す。

シムでは /odom と odom → base_link を Gazebo か模擬の世界が出すので、--odom /odom_wheels --no-tf で横に
動かして比べる。--hw real は tracking_odom.yaml に仮の値が1つでも残っていれば起動しない。

使い方:
  ros2 run br_ros2can_gateway tracking_odom.py --hw real
  ros2 run br_ros2can_gateway tracking_odom.py --odom /odom_wheels --no-tf
"""

import argparse
import math
import os
import sys
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32MultiArray
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import tracking as T                                                # noqa: E402, I100

STALE_WARN = 0.5        # 測定輪のカウントがこの間来なければ知らせる [s]


def yaw_of(q):
    """四元数 q（geometry_msgs/Quaternion）の yaw [rad] を返す."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TrackingOdom(Node):
    """測定輪のカウント（と IMU の yaw）から /odom と odom → base_link を出す."""

    def __init__(self, args, cfg):
        super().__init__('tracking_odom')
        self.args, self.cfg = args, cfg
        self.odo = T.Odometry(cfg)
        self.counts = None          # 最新の通算カウント（N_TRACK 個）
        self.counts_t = None        # それを受けた時刻（実時間）[s]
        self.imu_yaw = None
        self.imu_t = None
        self.warned_t = 0.0
        self.yaw_from = None
        self.jumps_logged = 0

        self.odom_pub = self.create_publisher(Odometry, args.odom, 10)
        self.tf_pub = None if args.no_tf else self.create_publisher(TFMessage, '/tf', 100)
        self.create_subscription(Int32MultiArray, args.counts, self.on_counts, 10)
        if args.use_imu:
            self.create_subscription(Imu, args.imu, self.on_imu, qos_profile_sensor_data)
        self.create_timer(1.0 / args.rate, self.tick)
        self.get_logger().info(
            f'測定輪のオドメトリ：{args.counts} -> {args.odom}'
            f'（{args.odom_frame} → {args.base_frame}、tf {"なし" if args.no_tf else "あり"}、'
            f'向きは {"IMU（" + args.imu + "）" if args.use_imu else "測定輪"}、{args.rate:g} Hz）')

    def on_counts(self, msg):
        """仲介ノードから測定輪の通算カウントを受ける."""
        if len(msg.data) != T.N_TRACK:
            self.get_logger().warn(
                f'{self.args.counts} の長さが {len(msg.data)}（{T.N_TRACK} のはず）',
                throttle_duration_sec=2.0)
            return
        self.counts, self.counts_t = list(msg.data), time.monotonic()

    def on_imu(self, msg):
        """IMU の向きから yaw を受ける（向きの符号は設定の imu.yaw_sign）."""
        self.imu_yaw = self.cfg.imu_yaw_sign * yaw_of(msg.orientation)
        self.imu_t = time.monotonic()

    def imu_now(self, now):
        """使える IMU の yaw を返す（使わない・途切れているなら None）."""
        if not self.args.use_imu or self.imu_t is None:
            return None
        if now - self.imu_t > self.cfg.imu_timeout:
            return None
        return self.imu_yaw

    def tick(self):
        """周期ごとに積分して出す."""
        now = time.monotonic()
        if self.counts is None:
            if now - self.warned_t > 5.0:
                self.warned_t = now
                self.get_logger().warn(f'測定輪のカウント（{self.args.counts}）を待っている')
            return
        if now - self.counts_t > STALE_WARN and now - self.warned_t > 2.0:
            self.warned_t = now
            self.get_logger().warn(
                f'測定輪のカウントが {now - self.counts_t:.1f} s 来ていない（姿勢は止まったまま）')
        stamp = self.get_clock().now()
        pose, twist, jumped = self.odo.step(
            self.counts, stamp.nanoseconds * 1e-9, self.imu_now(now))
        if jumped:
            self.get_logger().warn('測定輪のカウントが飛んだので、この周期は捨てた')
        if self.odo.yaw_from != self.yaw_from:
            if self.yaw_from is not None:
                self.get_logger().info(
                    f'向きを {"IMU" if self.odo.yaw_from == "imu" else "測定輪"} から取る')
            self.yaw_from = self.odo.yaw_from
        self.publish(stamp.to_msg(), pose, twist)

    def publish(self, stamp, pose, twist):
        """/odom と odom → base_link を出す."""
        x, y, yaw = pose
        qz, qw = math.sin(0.5 * yaw), math.cos(0.5 * yaw)
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.args.odom_frame
        od.child_frame_id = self.args.base_frame
        od.pose.pose.position.x, od.pose.pose.position.y = x, y
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
        od.twist.twist.linear.x, od.twist.twist.linear.y = twist[0], twist[1]
        od.twist.twist.angular.z = twist[2]
        self.odom_pub.publish(od)
        if self.tf_pub is not None:
            tf = TransformStamped()
            tf.header = od.header
            tf.child_frame_id = self.args.base_frame
            tf.transform.translation.x, tf.transform.translation.y = x, y
            tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
            self.tf_pub.publish(TFMessage(transforms=[tf]))


def main():
    """引数を読んでノードを回す."""
    ap = argparse.ArgumentParser(description='測定輪と IMU のオドメトリ（SW-69）')
    ap.add_argument('--config', default=None, help='設定（既定は config/tracking_odom.yaml）')
    ap.add_argument(
        '--hw', default='fake', choices=('real', 'fake'),
        help='real は設定に仮の値が残っていれば起動しない')
    ap.add_argument('--counts', default='/hw/wheel_counts')
    ap.add_argument('--odom', default='/odom')
    ap.add_argument('--no-tf', action='store_true', help='odom → base_link を出さない（シムで比べるとき）')
    ap.add_argument('--use-imu', action='store_true', help='回転量を IMU の yaw から取る')
    ap.add_argument('--imu', default='/imu')
    ap.add_argument('--rate', type=float, default=100.0, help='積分して出す周期 [Hz]')
    ap.add_argument('--odom-frame', default='odom')
    ap.add_argument('--base-frame', default='base_link')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    cfg = T.load(args.config)
    if args.hw == 'real' and cfg.provisional:
        print('tracking_odom.yaml に仮の値が残っているので、実機の形では起動しない：'
              + '、'.join(cfg.provisional), file=sys.stderr)
        sys.exit(2)
    print(T.describe(cfg))
    rclpy.init()
    node = TrackingOdom(args, cfg)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # 止める合図（SIGINT）で context が先に閉じると、spin の中で RCLError が出る（待ち合わせを作る所と、
        # タイマーの中の publish。2026-12-11〜12 の受入検証の片付けで終了コード 1 になった）。context が
        # 閉じた後の例外は止める合図とみなし、動いている間の例外はそのまま上げる
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
