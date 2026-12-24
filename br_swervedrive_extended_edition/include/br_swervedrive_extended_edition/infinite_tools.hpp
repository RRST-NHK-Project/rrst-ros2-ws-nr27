#pragma once
/*
infinite_tools : 独ステ4輪の、ROS に依存しない計算(test/test_infinite_tools.cpp で確かめる)

向きの決まり(1輪の br_swervedrive と同じ):
  車輪の向き(heading)は、前 = 0、右 = +90°(上から見て時計回りが +)[rad]。
機体の速度は ROS の決まり(x = 前、y = 左、回転は上から見て反時計回りが +)。

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/
#include <array>

namespace infinite_drive {

constexpr int kWheelCount = 4; // 輪1=左前 輪2=右前 輪3=左後 輪4=右後(配列の 0〜3)

// 機体の速度の指令
struct ChassisCmd {
    double vx = 0.0;    // 前 [m/s]
    double vy = 0.0;    // 左 [m/s]
    double omega = 0.0; // 回転(反時計回りが +)[rad/s]
};

// 1輪の目標
struct WheelTarget {
    double heading = 0.0; // 車輪の向き [rad](前 = 0、右 = +)
    double speed = 0.0;   // 車輪の速さ [m/s](0 以上)
    bool valid = false;   // 速さがほぼ 0 の時は向きが決まらないので false(今の向きのままにする)
};

using WheelTargets = std::array<WheelTarget, kWheelCount>;

// スティックから機体の速度の指令を作る
//   heading: 進む向き [rad](前 = 0、右 = +)、trans: 進む量(0〜1)、rot: 回転の量(−1〜1、右に倒すと +)
//   右スティックを右に倒すと、時計回り(上から見て)に回る
ChassisCmd stick_to_chassis(double heading, double trans, double rot, double max_mps, double max_radps);

// スティックと R2 から、機体の動き方を決める
//   stick_on・r2_on・rot_on: 左スティック・R2・右スティックが、それぞれ遊びを超えているか
//   r2: R2 の押し込み(0〜1)、rot: 右スティックの左右(−1〜1、右が +)
//   ・右スティックだけ: その場で回転(R2 は要らない。離すと止まる)
//   ・左スティック + R2 + 右スティック: 走りながら回転
//   ・左スティックだけ: 向きだけ変える。R2 だけ: 最後に左スティックを倒した向きへ走る
struct Motion {
    double trans = 1.0; // 進む量(0〜1)。stick_to_chassis に渡す
    double rot = 0.0;   // 回転の量(−1〜1)。stick_to_chassis に渡す
    double scale = 0.0; // 逆運動学で出した速さに掛ける割合(0 = 駆動しない)
    bool steer = false; // 車輪の向きの目標を変えるか
};
Motion decide_motion(bool stick_on, bool r2_on, bool rot_on, double r2, double rot);

// 逆運動学: 機体の速度から4輪の向きと速さを出す。中の計算は br_swervedrive から写した zakinema の
// SwerveDrive_IK(matrix を使う)。wheelbase_m = 前輪と後輪の距離 L、track_m = 左右の車輪の距離 W [m]
// (L = W = 0 なら4輪とも同じ向き・同じ速さ)。速さが min_speed 未満の輪は valid = false
WheelTargets inverse_kinematics(const ChassisCmd &cmd, double wheelbase_m, double track_m,
                                double min_speed = 1e-6);

// どれかの輪が max_speed を超える時、4輪を同じ割合で縮める(向きは変えない)。縮めた割合(0〜1)を返す
double normalize_speeds(WheelTargets &targets, double max_speed);

// 速度制御の操舵で、次の目標の向きを決める(1輪の br_swervedrive と同じ決まり)
//   cur: 今の目標の車輪の向き [rad](何周でも)、reversed: 今、車輪を逆転させているか
//   heading: 向けたい向き [rad]、threshold: これを超えて離れたら逆転する [rad](120°)
//   進む向き(逆転中は cur + 180°)から一番近い回り方で向ける。threshold を超えて離れていたら、
//   大きく旋回せずに車輪を逆転させ、残り(180° − threshold 未満)だけ旋回する。
struct TurnResult {
    double target = 0.0;   // 新しい目標の車輪の向き [rad](cur からの続き。何周でも)
    bool reversed = false; // 新しく逆転させているか
    bool flipped = false;  // 今回、逆転を切り替えたか
    double request = 0.0;  // 切り替える前の、進む向きからのずれ [rad](ログ用)
};
TurnResult decide_turn(double cur, bool reversed, double heading, double threshold);

// 打ち消しの分の余裕を取る: 「回したい速さ + 打ち消しの分」が ±limit に収まるように、回したい速さを縮める
double limit_for_coupling(double drive_target, double coupling, double limit);

// 加速度の制限: current を target へ step だけ近づける
double ramp(double current, double target, double step);

// ESP32 が送る「端の番号」(serial_rx_<ID> の18番)を読む。
//   下14bit = 端の回数(1〜16383 で回る)、bit14 = 1 なら原点に入った(OFF→ON)、0 なら抜けた(ON→OFF)。0 = まだ端が無い
struct EdgeSeq {
    int count = 0;
    bool on = false;
    bool valid = false; // 0(まだ端が無い・端を送らないファーム)なら false
};
EdgeSeq decode_edge_seq(int raw);

// ±wrap で一周する位置 raw を、つなぎ合わせた位置の上に置き直す。
//   ref_unwrapped・ref_raw = 同じ時の「つなぎ合わせた位置」と「±wrap の位置」(最後の帰還)。
//   raw は ref_raw から半周(wrap)より近い所にあるとして、一番近い回り方で足す
double unwrap_near(double ref_unwrapped, double ref_raw, double raw, double wrap);

} // namespace infinite_drive
