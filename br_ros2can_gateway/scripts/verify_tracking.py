#!/usr/bin/env python3
"""
測定輪のオドメトリの単体試験（SW-69）。ROS もシムも要らない.

機体の動き（世界座標の姿勢の列）から各輪が転がった距離を試験の中で独立に出し、カウントに丸めて
tracking.Odometry に通し、積分した姿勢が元の動きに戻るかを見る。

使い方:
  python3 br_ros2can_gateway/scripts/verify_tracking.py
  ros2 run br_ros2can_gateway verify_tracking.py
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import tracking as T                                                # noqa: E402, I100

CFG = T.load()
TESTS = []
_NOTE = []
RATE = 100.0                # 積分の周期 [Hz]（ノードの既定と同じ）


def case(name):
    """試験ケースを登録するデコレータ."""
    def deco(fn):
        TESTS.append((name, fn))
        return fn
    return deco


def note(text):
    """合格メッセージの補足を記録する."""
    _NOTE.append(text)


def travel(mounts, p0, p1):
    """
    姿勢 p0 → p1 の間に各輪が転がった距離 [m]（tracking を使わずに試験の中で出す）.

    向きは区間の真ん中で回す。転がる向きの速さは cos(dir) (vx − wz y) ＋ sin(dir) (vy ＋ wz x)。
    """
    dth = math.atan2(math.sin(p1[2] - p0[2]), math.cos(p1[2] - p0[2]))
    mid = p0[2] + 0.5 * dth
    dxw, dyw = p1[0] - p0[0], p1[1] - p0[1]
    dx = math.cos(mid) * dxw + math.sin(mid) * dyw
    dy = -math.sin(mid) * dxw + math.cos(mid) * dyw
    return [math.cos(a) * (dx - dth * y) + math.sin(a) * (dy + dth * x) for x, y, a in mounts]


def path(*legs):
    """
    (秒, vx [m/s], vy [m/s], wz [rad/s]) の区間を機体座標の速さで走った姿勢の列を RATE で返す.

    ここでは細かい刻み（1 ms）で積分してから RATE に間引く（オドメトリの真ん中の近似とは別に作る）。
    """
    pose = [0.0, 0.0, 0.0]
    out = [tuple(pose)]
    sub = 10
    h = 1.0 / RATE / sub
    for sec, vx, vy, wz in legs:
        for _ in range(int(round(sec * RATE))):
            for _ in range(sub):
                c, s = math.cos(pose[2]), math.sin(pose[2])
                pose[0] += (c * vx - s * vy) * h
                pose[1] += (s * vx + c * vy) * h
                pose[2] += wz * h
            out.append(tuple(pose))
    return out


def run(poses, cfg=CFG, wheel_scale=(1.0, 1.0, 1.0), imu=None, counts_hook=None):
    """
    姿勢の列を測定輪のカウント（整数に丸めた通算）にして Odometry に通し、最後の姿勢を返す.

    wheel_scale は輪ごとの実際の大きさの比（1.02 なら設定より 2 % 大きい輪＝読みが 2 % 少ない）。
    imu は周期ごとの IMU の yaw を返す関数 i -> yaw（None なら使わない）。
    """
    odo = T.Odometry(cfg)
    acc = [0.0] * T.N_TRACK
    for i, p in enumerate(poses):
        if i:
            for k, d in enumerate(travel(cfg.layout.mounts, poses[i - 1], p)):
                acc[k] += cfg.signs[k] * d / wheel_scale[k] / cfg.meters_per_count
        counts = [int(round(c)) for c in acc]
        if counts_hook is not None:
            counts = counts_hook(i, counts)
        yaw = None if imu is None else imu(i, p)
        odo.step(counts, i / RATE, yaw)
    return odo


def err(a, b):
    """姿勢の差（位置 [m]、向き [rad]）."""
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(T.wrap_pi(a[2] - b[2]))


@case('設定が読め、仮の値が残っている間は実機の形を断る（ノードの --hw real）')
def test_load():
    assert CFG.provisional, '仮の値が無いのに試験が想定していない'
    assert CFG.names == ('F', 'L', 'R'), CFG.names
    note(f'並び {"・".join(CFG.names)}、1カウント {CFG.meters_per_count * 1000:.3f} mm、'
         f'仮の値 {len(CFG.provisional)} 件')


@case('前 1 m・横 0.5 m・斜め 1 m・その場で1回転・回りながら横へ：積分した姿勢が 1 mm・0.05° 以内で戻る')
def test_moves():
    legs = {
        '前 1 m': ((2.0, 0.5, 0.0, 0.0),),
        '横 0.5 m': ((1.0, 0.0, 0.5, 0.0),),
        '斜め 1 m': ((2.0, 0.3536, -0.3536, 0.0),),
        'その場で1回転': ((4.0, 0.0, 0.0, 2.0 * math.pi / 4.0),),
        '回りながら横へ': ((3.0, 0.0, 0.4, 1.0),),
        '前・横・回転の続き': ((1.0, 0.8, 0.0, 0.0), (1.0, 0.0, -0.6, 0.5), (1.5, -0.4, 0.3, -1.2)),
    }
    worst = (0.0, 0.0)
    for name, legs_ in legs.items():
        poses = path(*legs_)
        odo = run(poses)
        e = err(odo.pose, poses[-1])
        assert e[0] < 1e-3 and e[1] < math.radians(0.05), (name, e, odo.pose, poses[-1])
        worst = (max(worst[0], e[0]), max(worst[1], e[1]))
    note(f'{len(legs)} 通り、最大 {worst[0] * 1000:.2f} mm・{math.degrees(worst[1]):.3f}°')


@case('F の前後のずれを式に入れている：その場で1回転しても横に流れない（R2 の元の式なら 2.1 m 流れる）')
def test_f_offset():
    poses = path((4.0, 0.0, 0.0, 2.0 * math.pi / 4.0))
    odo = run(poses)
    drift = math.hypot(odo.pose[0], odo.pose[1])
    assert drift < 1e-3, drift
    # R2 の R2_odom_for_ros2can の形：横は F の読みそのまま、回転は (R − L) / 間隔
    f_x = CFG.layout.mounts[0][0]
    side = sum(abs(travel(CFG.layout.mounts, poses[i - 1], poses[i])[0])
               for i in range(1, len(poses)))
    assert abs(side - 2.0 * math.pi * f_x) < 1e-3, side
    note(f'流れ {drift * 1000:.2f} mm。F の読みをそのまま横に使うと {side:.2f} m')


@case('カウントの向き（signs）を逆にした機体は、逆にしたまま読めば同じ姿勢になり、片方だけ逆だと外れる')
def test_signs():
    poses = path((2.0, 0.4, 0.2, 0.3))
    good = run(poses).pose
    flipped = T.Config({**raw(), 'signs': [1, 1, -1]})
    bad = run(poses, cfg=flipped, counts_hook=lambda i, c: c)
    # flipped 自身で作ったカウントなら同じ姿勢に戻る
    assert err(bad.pose, good)[0] < 1e-3
    # 機体は CFG のまま、読む側だけ F の向きを逆にすると横がずれる
    odo = T.Odometry(flipped)
    acc = [0.0] * T.N_TRACK
    for i, p in enumerate(poses):
        if i:
            for k, d in enumerate(travel(CFG.layout.mounts, poses[i - 1], p)):
                acc[k] += CFG.signs[k] * d / CFG.meters_per_count
        odo.step([int(round(c)) for c in acc], i / RATE)
    e = err(odo.pose, poses[-1])
    assert e[0] > 0.3, e
    note(f'F の向きだけ逆に読むと {e[0]:.2f} m 外れる（実機で最初に確かめる所）')


@case('IMU の yaw を使うと、L の輪が 2 % 大きくても向きが崩れない（測定輪だけだと向きがずれる）')
def test_imu_scale():
    poses = path((3.0, 0.5, 0.0, 0.0), (2.0, 0.0, 0.0, math.pi / 2.0), (3.0, 0.5, 0.0, 0.0))
    scale = (1.0, 1.02, 1.0)
    wheels = run(poses, wheel_scale=scale)
    imu = run(poses, wheel_scale=scale, imu=lambda i, p: p[2])
    ew, ei = err(wheels.pose, poses[-1]), err(imu.pose, poses[-1])
    assert ei[1] < math.radians(0.05), ei
    assert ew[1] > math.radians(0.5), ew
    assert ei[0] < ew[0], (ei, ew)
    note(f'測定輪だけ {ew[0] * 1000:.0f} mm・{math.degrees(ew[1]):.2f}°、'
         f'IMU あり {ei[0] * 1000:.0f} mm・{math.degrees(ei[1]):.3f}°')


@case('IMU が途切れたら測定輪の向きに戻り、戻ったら基準を取り直す（その周期に向きが跳ばない）')
def test_imu_gap():
    poses = path((4.0, 0.3, 0.1, 0.4))
    n = len(poses)
    off = math.radians(30.0)        # IMU は機体と違う基準（電源を入れた向き）で yaw を出す

    def imu(i, p):
        if n // 3 <= i < n // 2:
            return None                             # 途切れる
        return p[2] + off + (0.2 if i >= n // 2 else 0.0)     # 戻ると基準が変わっていてもよい
    odo = T.Odometry(CFG)
    acc = [0.0] * T.N_TRACK
    froms = []
    for i, p in enumerate(poses):
        if i:
            for k, d in enumerate(travel(CFG.layout.mounts, poses[i - 1], p)):
                acc[k] += CFG.signs[k] * d / CFG.meters_per_count
        odo.step([int(round(c)) for c in acc], i / RATE, imu(i, p))
        froms.append(odo.yaw_from)
    e = err(odo.pose, poses[-1])
    assert e[0] < 2e-3 and e[1] < math.radians(0.1), e
    assert 'wheels' in froms[n // 3:n // 2] and froms[-1] == 'imu', set(froms)
    note(f'最後のずれ {e[0] * 1000:.2f} mm・{math.degrees(e[1]):.3f}°（IMU の基準の違いは効かない）')


@case('カウントの飛び（1周期で max_step を超える）はその周期だけ捨て、姿勢は動かさない')
def test_jump():
    poses = path((2.0, 0.5, 0.0, 0.0))
    jump_at = len(poses) // 2
    big = int(0.5 / CFG.meters_per_count)     # 0.5 m 分の飛び（原点の取り直しなど）

    def hook(i, c):
        return [c[0], c[1] + (big if i >= jump_at else 0), c[2]]
    odo = run(poses, counts_hook=hook)
    e = err(odo.pose, poses[-1])
    assert odo.jumps == 1, odo.jumps
    assert e[0] < 0.01, e           # 捨てた1周期（5 mm）の分だけ遅れる
    note(f'捨てた周期 {odo.jumps}、最後のずれ {e[0] * 1000:.1f} mm（1周期 {0.5 / RATE * 1000:.0f} mm 分）')


@case('ありえない設定は断る（3輪の向きが揃っている・数が違う・向きが ±1 でない・半径が 0）')
def test_refuse():
    msgs = []
    for change in (
        {'wheels': [{'x': 0.3, 'y': 0.0, 'dir_deg': 0.0}, {'x': 0.0, 'y': 0.2, 'dir_deg': 0.0},
                    {'x': 0.0, 'y': -0.2, 'dir_deg': 0.0}]},
        {'wheels': raw()['wheels'][:2]},
        {'signs': [1, 2, 1]},
        {'radius': 0.0},
        {'extra': 1},
    ):
        try:
            T.Config({**raw(), **change})
        except ValueError as e:
            msgs.append(str(e))
            continue
        raise AssertionError(f'断らなかった：{change}')
    note(f'{len(msgs)} 通りとも断った（例：{msgs[0]}）')


def raw():
    """既定の設定ファイルの中身を dict で返す."""
    import yaml
    with open(T.DEFAULT_CONFIG, encoding='utf-8') as f:
        return yaml.safe_load(f)


def main():
    """全単体試験を実行して結果を表示する."""
    bad = 0
    print(f'値：{os.path.realpath(T.DEFAULT_CONFIG)}')
    for name, fn in TESTS:
        _NOTE.clear()
        try:
            fn()
            print(f"  OK   {name}：{'／'.join(_NOTE)}")
        except Exception as e:                                     # noqa: BLE001
            bad += 1
            print(f'  NG   {name}：{type(e).__name__} {e}')
    print()
    print(f"{'合格' if not bad else '不合格'} {len(TESTS)} 項目 / 指摘 {bad} 件")
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
