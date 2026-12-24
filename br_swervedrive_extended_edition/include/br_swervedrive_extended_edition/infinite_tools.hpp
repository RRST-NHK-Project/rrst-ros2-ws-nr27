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

// 速さ(1つの値)の S 字: 加速度に上限 accel、ジャーク(加速度の変化の速さ)に上限 accel × jerk_norm を付けて
// 目標へ寄せる。TR の tr_dokusute/jerk_limited_filter.hpp(元は tools/swerve_stack/motion_profile.py)の
// 式を1軸にしたもの。説明は tr_dokusute/CONTROL_MODEL.md の 4.2。
//   目標が毎周期変わってもよい(前もって計画を作らず、毎周期「今の差に間に合って止まれる加速度」を選ぶ)。
//   jerk_norm [1/s] = 加速度を上げ下げするのにかける時間の逆数。5 なら 0.2 秒かけて上げ下げし、5 Hz の揺れを起こさない
struct JerkLimitedSpeed {
    double v = 0.0; // 今の速さ
    double a = 0.0; // 今の加速度

    void reset() { v = a = 0.0; }
    // 速さを limit より上にしない(向きが揃っていない時などに、S 字を待たずに下げる)。加速度も上向きを捨てる
    void cap(double limit);
    // 1周期 dt 進めて、新しい速さを返す。accel・jerk_norm・dt は正にする(正でなければ target をそのまま返す)
    double step(double target, double accel, double jerk_norm, double dt);
};

// 向きのずれから、駆動にかける割合(0〜1)を決める。max_err = 4輪のずれの一番大きいもの [rad、車輪の向き]
//   use_cos = false: ずれが tol 未満なら 1、それ以外は 0(今までの決まり。1輪でもずれていたら4輪とも駆動しない)
//   use_cos = true : cos(max_err)。90°以上ずれていれば 0。4輪に同じ割合をかけるので、輪どうしの速さの比は崩れない
double align_scale(double max_err, double tol, bool use_cos);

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
