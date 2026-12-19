#!/usr/bin/env python3
"""
測定輪（受動の3輪）の順運動学と積分（SW-69）。ROS に依らない純関数だけを置く.

式は dev_ws の develop の `src/mini_auto/include/mini_auto/kinematics.hpp`（R2 の `tracking_odom`）と同じ。
測定輪 i を、機体の中心からの位置 (x, y) と、正転したときに接地点が進む向き dir で表すと、
機体が (vx, vy, wz) で動くときの転がる向きの速さは

    v_i = cos(dir) * (vx - wz * y) + sin(dir) * (vy + wz * x)

行にすると J_i = [cos(dir), sin(dir), x sin(dir) - y cos(dir)]。3輪なら 3×3 なので、
各輪の移動距離 d から機体座標の微小移動を (dx, dy, dθ) = J^-1 d で一意に出せる。

R2 の元の式（`R2_odom_for_ros2can`）は横の輪 F の前後のずれを引いていなかったので、機体が回るだけで
横に動いたように読んでいた（docs/control.md）。この形はずれを J の3列目に入れているので、その場で回っても横に流れない。

IMU の yaw を使うとき（use_imu）は、回転量 dθ を IMU から取り、各輪の読みから回転の分 J_i[2] dθ を引いた残りで
(dx, dy) を最小二乗で解く。
"""

import math
import os

import yaml

N_TRACK = 3                 # 測定輪の数（並びは設定の wheels の順。BR は [F, L, R]）
TOP = ('wheels', 'signs', 'radius', 'counts_per_rev', 'max_step', 'imu', 'provisional')
DEFAULT_CONFIG = os.path.normpath(os.path.join(
    os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'tracking_odom.yaml'))


def wrap_pi(a):
    """角度を [-π, π] に収める."""
    return math.atan2(math.sin(a), math.cos(a))


def jacobian_row(x, y, dir_rad):
    """取り付け (x, y, dir) の測定輪が、機体の (vx, vy, wz) に対して転がる向きの速さの係数."""
    c, s = math.cos(dir_rad), math.sin(dir_rad)
    return (c, s, x * s - y * c)


def invert3(m):
    """3×3 の逆行列を返す。行列式がほぼ 0（配置が退化している）なら None."""
    det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
           - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
           + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    if abs(det) < 1e-9:
        return None
    k = 1.0 / det
    return (
        ((m[1][1] * m[2][2] - m[1][2] * m[2][1]) * k,
         (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * k,
         (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * k),
        ((m[1][2] * m[2][0] - m[1][0] * m[2][2]) * k,
         (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * k,
         (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * k),
        ((m[1][0] * m[2][1] - m[1][1] * m[2][0]) * k,
         (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * k,
         (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * k),
    )


class Layout:
    """測定輪3つの配置（J と J^-1 を持つ）."""

    def __init__(self, mounts):
        """
        配置を受け取って J と J^-1 を作る.

        mounts は [(x [m], y [m], dir [rad]), ...]。退化していれば ValueError。
        """
        if len(mounts) != N_TRACK:
            raise ValueError(f'測定輪は {N_TRACK} 個（{len(mounts)} 個あった）')
        self.mounts = tuple(tuple(float(v) for v in w) for w in mounts)
        self.j = tuple(jacobian_row(*w) for w in self.mounts)
        self.inv = invert3(self.j)
        if self.inv is None:
            raise ValueError('測定輪の配置が退化している（3輪の読みから vx・vy・wz が決まらない）')

    def wheel_dist(self, dx, dy, dth):
        """機体座標の微小移動 (dx, dy, dθ) で各輪が転がる距離を返す（試験と模擬の確かめ用）."""
        return [r[0] * dx + r[1] * dy + r[2] * dth for r in self.j]

    def body_delta(self, dist):
        """各輪の移動距離 [m] から機体座標の微小移動 (dx, dy, dθ) を返す."""
        return tuple(sum(row[k] * dist[k] for k in range(N_TRACK)) for row in self.inv)

    def body_delta_with_yaw(self, dist, dth):
        """回転量 dθ を外から（IMU）与えたときの (dx, dy, dθ)。並進は最小二乗で解く."""
        a00 = a01 = a11 = b0 = b1 = 0.0
        for row, d in zip(self.j, dist):
            r = d - row[2] * dth
            a00 += row[0] * row[0]
            a01 += row[0] * row[1]
            a11 += row[1] * row[1]
            b0 += row[0] * r
            b1 += row[1] * r
        det = a00 * a11 - a01 * a01     # Layout が通っていれば (dx, dy) の列は独立なので正
        return ((a11 * b0 - a01 * b1) / det, (a00 * b1 - a01 * b0) / det, dth)


def integrate(pose, delta):
    """
    姿勢 (x, y, yaw) に機体座標の微小移動 (dx, dy, dθ) を足す.

    向きは区間の真ん中（yaw + dθ/2）で回す（R2 の Integrate と同じ）。
    """
    x, y, yaw = pose
    dx, dy, dth = delta
    mid = yaw + 0.5 * dth
    c, s = math.cos(mid), math.sin(mid)
    return (x + c * dx - s * dy, y + s * dx + c * dy, wrap_pi(yaw + dth))


def body_from_world(pose0, pose1):
    """世界座標の2つの姿勢の差を、integrate の逆にあたる機体座標の微小移動で返す（模擬と試験用）."""
    dth = wrap_pi(pose1[2] - pose0[2])
    mid = pose0[2] + 0.5 * dth
    c, s = math.cos(mid), math.sin(mid)
    dxw, dyw = pose1[0] - pose0[0], pose1[1] - pose0[1]
    return (c * dxw + s * dyw, -s * dxw + c * dyw, dth)


class Config:
    """tracking_odom.yaml の中身."""

    def __init__(self, d, path='<dict>'):
        """読み込んだ辞書 d を確かめて持つ。おかしければ ValueError."""
        extra = sorted(set(d) - set(TOP))
        if extra:
            raise ValueError(f'{path}: 知らない項目 {extra}')
        wheels = d.get('wheels') or []
        mounts = []
        for i, w in enumerate(wheels):
            try:
                mounts.append((float(w['x']), float(w['y']), math.radians(float(w['dir_deg']))))
            except (KeyError, TypeError, ValueError) as e:
                raise ValueError(f'{path}: wheels[{i}] は x・y・dir_deg を持つ（{e}）') from e
        self.names = tuple(str(w.get('name', i)) for i, w in enumerate(wheels))
        self.layout = Layout(mounts)
        self.signs = tuple(int(v) for v in (d.get('signs') or []))
        if len(self.signs) != N_TRACK or any(v not in (-1, 1) for v in self.signs):
            raise ValueError(f'{path}: signs は +1 か -1 を {N_TRACK} 個（{self.signs}）')
        self.radius = float(d['radius'])
        self.counts_per_rev = float(d['counts_per_rev'])
        self.max_step = float(d['max_step'])
        imu = d.get('imu') or {}
        self.imu_yaw_sign = int(imu.get('yaw_sign', 1))
        self.imu_timeout = float(imu.get('timeout', 0.5))
        for name in ('radius', 'counts_per_rev', 'max_step', 'imu_timeout'):
            if not getattr(self, name) > 0:
                raise ValueError(f'{path}: {name} は正の値にする（{getattr(self, name)}）')
        if self.imu_yaw_sign not in (-1, 1):
            raise ValueError(f'{path}: imu.yaw_sign は +1 か -1（{self.imu_yaw_sign}）')
        self.provisional = tuple(d.get('provisional') or ())

    @property
    def meters_per_count(self):
        """1カウントで転がる距離 [m]."""
        return 2.0 * math.pi * self.radius / self.counts_per_rev

    def dist(self, d_counts):
        """各輪のカウントの差から移動距離 [m] を返す（向き signs を掛ける）."""
        return [s * c * self.meters_per_count for s, c in zip(self.signs, d_counts)]

    def counts(self, dist):
        """各輪の移動距離 [m] をカウント（小数）に戻す（模擬と試験用。dist の逆）."""
        return [s * d / self.meters_per_count for s, d in zip(self.signs, dist)]


def load(path=None):
    """tracking_odom.yaml を読む."""
    path = path or DEFAULT_CONFIG
    with open(path, encoding='utf-8') as f:
        return Config(yaml.safe_load(f) or {}, path)


class Odometry:
    """
    測定輪のカウントを積分して odom 座標の姿勢を出す（ROS に依らない部分）.

    step(counts, t, imu_yaw=None) を周期ごとに呼ぶ。counts は通算のカウント（展開済み）、imu_yaw は
    いま読めている IMU の yaw [rad]（使わない・途切れたら None）。1周期でどれかの輪が max_step を超えて動いたら
    カウントの飛びとみなしてその周期を捨てる（姿勢は動かさず、基準だけ取り直す）。
    """

    TWIST_GAIN = 0.3        # 速さの一次遅れの新しい値の重み（R2 と同じ）

    def __init__(self, cfg):
        """設定 cfg（Config）で積分を始める."""
        self.cfg = cfg
        self.reset()

    def reset(self, pose=(0.0, 0.0, 0.0)):
        """姿勢を pose にして、カウントと IMU の基準を取り直す."""
        self.pose = tuple(pose)
        self.twist = (0.0, 0.0, 0.0)
        self.last_counts = None
        self.last_t = None
        self.last_imu = None
        self.jumps = 0
        self.yaw_from = 'wheels'

    def step(self, counts, t, imu_yaw=None):
        """通算のカウントと時刻 t [s] で1周期進め、(姿勢, 速さ, 捨てたか) を返す."""
        if self.last_counts is None:
            self.last_counts, self.last_t = list(counts), t
            self.last_imu = imu_yaw
            return self.pose, self.twist, False
        d_counts = [c - p for c, p in zip(counts, self.last_counts)]
        dist = self.cfg.dist(d_counts)
        dt = t - self.last_t
        self.last_counts, self.last_t = list(counts), t
        imu_prev, self.last_imu = self.last_imu, imu_yaw
        if any(abs(d) > self.cfg.max_step for d in dist):
            self.jumps += 1
            return self.pose, self.twist, True
        if imu_yaw is not None and imu_prev is not None:
            delta = self.cfg.layout.body_delta_with_yaw(dist, wrap_pi(imu_yaw - imu_prev))
            self.yaw_from = 'imu'
        else:
            # IMU を使わない・途切れた・戻った直後（基準を取り直すだけの周期）は測定輪の向き
            delta = self.cfg.layout.body_delta(dist)
            self.yaw_from = 'wheels'
        self.pose = integrate(self.pose, delta)
        if dt > 0.0:
            g = self.TWIST_GAIN
            self.twist = tuple(v + g * (d / dt - v) for v, d in zip(self.twist, delta))
        return self.pose, self.twist, False


def describe(cfg):
    """設定を人が読む文にする."""
    lines = [f'測定輪：半径 {cfg.radius:g} m・{cfg.counts_per_rev:g} カウント／回転'
             f'（1カウント {cfg.meters_per_count * 1000:.3f} mm）']
    for name, (x, y, a), s in zip(cfg.names, cfg.layout.mounts, cfg.signs):
        lines.append(f'  {name}：({x:+.4f}, {y:+.4f}) m、転がる向き {math.degrees(a):+.0f}°、'
                     f'カウントの向き {s:+d}')
    lines.append(f'飛びとみなす1周期の動き {cfg.max_step:g} m。'
                 f'IMU の yaw の向き {cfg.imu_yaw_sign:+d}・途切れ {cfg.imu_timeout:g} s')
    lines.append('仮の値：' + ('、'.join(cfg.provisional) if cfg.provisional else '無し'))
    return '\n'.join(lines)


if __name__ == '__main__':
    print(describe(load()))
