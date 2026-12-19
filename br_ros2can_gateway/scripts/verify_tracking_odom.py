#!/usr/bin/env python3
"""
測定輪のオドメトリを、ros2can の模擬と仲介ノードを通して結合試験する（SW-69）。Gazebo は要らない.

使い方:
  python3 br_ros2can_gateway/scripts/verify_tracking_odom.py [--domain 6] [--keep-logs]
  ros2 run br_ros2can_gateway verify_tracking_odom.py

構成:
  この試験 ─/odom（動く姿勢。Gazebo の代わり）─▶ ros2can_fake ─serial_rx_101（ENC）─▶ gateway_node
  gateway_node ─/hw/wheel_counts─▶ tracking_odom ×2 ─/odom_wheels・/odom_imu─▶ この試験
  この試験 ─/imu_test（機体と違う基準の yaw）─▶ IMU の形の tracking_odom

検査項目:
  1. 仲介ノードが /hw/wheel_counts を [F, L, R] で出し、止まっている間は変わらない
  2. 前へ 6 m（L・R のカウントが int16 を折り返す）・横・その場で1回転・回りながら横へ走った後、
     /odom_wheels が /odom に 5 mm・0.2° 以内で合う
  3. IMU の yaw を使う形（/odom_imu）は、向きが 0.2° 以内・位置が 20 mm 以内で合う（IMU とカウントの時刻のずれの分）
  4. --no-tf なので /tf に odom → base_link を出していない（シムで Gazebo の tf とぶつからない）

ROS_DOMAIN_ID は走っているシムと重ならない番号にする（既定 6）。
"""

import argparse
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)

RATE = 100.0                # /odom を出す周期 [Hz]
POS_TOL, YAW_TOL = 5e-3, math.radians(0.2)
# IMU の形は、IMU の yaw とカウントの読みの時刻がずれる分（この試験では IMU がすぐ届き、カウントは模擬 → 仲介ノードで
# 約 10 ms 遅れる）だけ、回り始めと止まりで F の輪（前 0.335 m）の回転の分を引き損ねる。0.335 m × 90°/s × 20 ms ≒ 1 cm
POS_TOL_IMU = 20e-3


class Proc:
    """独立したセッションで起動・停止する子プロセス 1 つ分（数字の PGID だけを撃つ）."""

    def __init__(self, name, script, args, logdir):
        self.name = name
        self.log = open(os.path.join(logdir, f'{name}.log'), 'ab')
        self.p = subprocess.Popen(
            [sys.executable, os.path.join(HERE, script), *args],
            stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        self.pgid = self.p.pid          # start_new_session により PGID == PID

    def stop(self, wait=3.0):
        """子プロセスグループを止めて終了コードを返す."""
        if self.p.poll() is None and self.pgid > 1:
            os.killpg(self.pgid, signal.SIGINT)
        try:
            self.p.wait(wait)
        except subprocess.TimeoutExpired:
            if self.pgid > 1:
                os.killpg(self.pgid, signal.SIGKILL)
            self.p.wait(2.0)
        self.log.close()
        return self.p.returncode


def main():
    """結合試験ベンチを起動して検査する."""
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--domain', type=int, default=6, help='ROS_DOMAIN_ID（走っているシムと重ならない番号）')
    ap.add_argument('--keep-logs', action='store_true', help='子のプロセスのログを消さずに場所を出す')
    args = ap.parse_args()
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = os.environ.get('BR_DISCOVERY_RANGE', 'LOCALHOST')
    os.environ['PYTHONUNBUFFERED'] = '1'

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Int32MultiArray
    from tf2_msgs.msg import TFMessage

    import tracking as T

    ws_tmp = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'tmp'))
    logdir = tempfile.mkdtemp(
        prefix='verify_tracking_odom_', dir=ws_tmp if os.path.isdir(ws_tmp) else None)
    procs = []
    results = []

    def check(ok, name, text):
        results.append(ok)
        print(f"  {'OK' if ok else 'NG'}   {name}：{text}")

    class Bench(Node):
        """/odom と /imu_test を出し、測定輪の通算と2つのオドメトリを受ける."""

        def __init__(self):
            super().__init__('verify_tracking_odom')
            self.pose = [0.0, 0.0, 0.0]         # 真値（世界座標）
            self.vel = (0.0, 0.0, 0.0)          # 機体座標の速さ
            self.imu_off = 0.5                  # IMU は電源を入れた向きを 0 にするので、機体と基準が違う
            self.counts = None
            self.odom = {}
            self.tf_children = set()
            self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
            self.imu_pub = self.create_publisher(Imu, '/imu_test', 10)
            self.create_subscription(
                Int32MultiArray, '/hw/wheel_counts',
                lambda m: setattr(self, 'counts', list(m.data)), 10)
            for topic in ('/odom_wheels', '/odom_imu'):
                self.create_subscription(
                    Odometry, topic, lambda m, t=topic: self.odom.__setitem__(t, m), 10)
            self.create_subscription(TFMessage, '/tf', self.on_tf, 100)
            self.create_timer(1.0 / RATE, self.tick)

        def on_tf(self, msg):
            for tf in msg.transforms:
                self.tf_children.add((tf.header.frame_id, tf.child_frame_id))

        def tick(self):
            h = 1.0 / RATE
            vx, vy, wz = self.vel
            mid = self.pose[2] + 0.5 * wz * h
            c, s = math.cos(mid), math.sin(mid)
            self.pose[0] += (c * vx - s * vy) * h
            self.pose[1] += (s * vx + c * vy) * h
            self.pose[2] += wz * h
            od = Odometry()
            od.header.stamp = self.get_clock().now().to_msg()
            od.header.frame_id, od.child_frame_id = 'odom', 'base_link'
            od.pose.pose.position.x, od.pose.pose.position.y = self.pose[0], self.pose[1]
            od.pose.pose.orientation.z = math.sin(0.5 * self.pose[2])
            od.pose.pose.orientation.w = math.cos(0.5 * self.pose[2])
            self.odom_pub.publish(od)
            imu = Imu()
            imu.header.stamp = od.header.stamp
            yaw = self.pose[2] + self.imu_off
            imu.orientation.z, imu.orientation.w = math.sin(0.5 * yaw), math.cos(0.5 * yaw)
            self.imu_pub.publish(imu)

        def spin(self, sec):
            end = time.monotonic() + sec
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.01)

        def until(self, cond, sec):
            end = time.monotonic() + sec
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.01)
                if cond():
                    return True
            return False

        def got(self, topic):
            m = self.odom.get(topic)
            if m is None:
                return None
            q = m.pose.pose.orientation
            return (m.pose.pose.position.x, m.pose.pose.position.y,
                    math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    rclpy.init()
    b = Bench()
    try:
        procs.append(Proc('fake', 'ros2can_fake.py', [], logdir))
        procs.append(Proc('gw', 'gateway_node.py', [], logdir))
        procs.append(Proc(
            'odom', 'tracking_odom.py', ['--odom', '/odom_wheels', '--no-tf'], logdir))
        procs.append(Proc('odom_imu', 'tracking_odom.py', [
            '--odom', '/odom_imu', '--no-tf', '--use-imu', '--imu', '/imu_test',
            '--ros-args', '-r', '__node:=tracking_odom_imu'], logdir))

        ok = b.until(lambda: b.counts is not None and len(b.odom) == 2, 15.0)
        check(ok, '起動', '仲介ノードの /hw/wheel_counts と2つのオドメトリが出た' if ok else
              f'出ない（counts {b.counts}・odom {sorted(b.odom)}）')
        if not ok:
            raise RuntimeError('起動しない')
        b.spin(1.0)
        c0 = list(b.counts)
        b.spin(1.0)
        check(b.counts == c0 and len(c0) == T.N_TRACK, '止まっている間',
              f'通算カウント {c0}（[F, L, R]）が変わらない' if b.counts == c0 else f'{c0} → {b.counts}')

        legs = (('前へ 6 m', 4.0, (1.5, 0.0, 0.0)), ('横へ 1 m', 2.0, (0.0, 0.5, 0.0)),
                ('その場で1回転', 4.0, (0.0, 0.0, math.pi / 2.0)),
                ('回りながら横へ', 3.0, (0.0, 0.4, 1.0)))
        mpc = T.load().meters_per_count
        for name, sec, vel in legs:
            b.vel = vel
            b.spin(sec)
            b.vel = (0.0, 0.0, 0.0)
            b.spin(0.5)
            if name == '前へ 6 m':
                wrapped = abs(b.counts[1] - c0[1]) > 32767
                check(wrapped, 'カウントの折り返し',
                      f'L の通算が {b.counts[1] - c0[1]} 進んだ（{(b.counts[1] - c0[1]) * mpc:.2f} m。'
                      'int16 の 32767 を越えても展開できている）')
        b.spin(1.0)
        truth = tuple(b.pose)
        for topic in ('/odom_wheels', '/odom_imu'):
            est = b.got(topic)
            de = math.hypot(est[0] - truth[0], est[1] - truth[1])
            dy = abs(T.wrap_pi(est[2] - truth[2]))
            tol = POS_TOL_IMU if topic == '/odom_imu' else POS_TOL
            check(de < tol and dy < YAW_TOL, f'走った後の {topic}（{tol * 1000:g} mm・0.2° 以内）',
                  f'真値 ({truth[0]:.3f}, {truth[1]:.3f}, {math.degrees(truth[2]):.1f}°) に '
                  f'{de * 1000:.2f} mm・{math.degrees(dy):.3f}°')
        bad_tf = {fc for fc in b.tf_children if fc == ('odom', 'base_link')}
        check(not bad_tf, '--no-tf',
              'odom → base_link を出していない' if not bad_tf else f'出ている：{bad_tf}')
    except RuntimeError as e:
        print(f'  中断：{e}')
    finally:
        for p in procs:
            p.stop()
        b.destroy_node()
        rclpy.try_shutdown()
    bad = results.count(False)
    print()
    print(f"{'合格' if results and not bad else '不合格'} {len(results)} 項目 / 指摘 {bad} 件")
    if args.keep_logs or bad or not results:
        print(f'ログ：{logdir}')
    else:
        shutil.rmtree(logdir, ignore_errors=True)
    return 1 if bad or not results else 0


if __name__ == '__main__':
    sys.exit(main())
