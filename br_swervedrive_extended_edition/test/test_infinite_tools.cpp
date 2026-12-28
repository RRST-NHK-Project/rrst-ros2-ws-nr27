/*
infinite_tools の単体試験(ROS 不要)

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/
#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "br_swervedrive_extended_edition/infinite_tools.hpp"
#include "br_swervedrive_extended_edition/zakinema.h"

namespace infinite_drive {

namespace {
constexpr double kDeg = M_PI / 180.0;
}

// L = W = 0 の間は、4輪とも同じ向き・同じ速さ(1輪の時と同じ動き)になる
TEST(InfiniteTools, ZeroSizeGivesSameTargetForAllWheels) {
  // 右に 30°、半分の速さ。回転の指令があっても、L = W = 0 なら効かない
  const auto cmd = stick_to_chassis(30.0 * kDeg, 0.5, 1.0, 1.5, 2.0);
  const auto t = inverse_kinematics(cmd, 0.0, 0.0);
  for (const auto &w : t) {
    EXPECT_TRUE(w.valid);
    EXPECT_NEAR(w.heading, 30.0 * kDeg, 1e-9);
    EXPECT_NEAR(w.speed, 0.75, 1e-9);
  }
}

// 回転の量が 0 で寸法が 0 でも、まっすぐ進む時は寸法によらず同じ
TEST(InfiniteTools, StraightIsSameForAnySize) {
  const auto t =
      inverse_kinematics(stick_to_chassis(0.0, 1.0, 0.0, 1.5, 2.0), 0.4, 0.3);
  for (const auto &w : t) {
    EXPECT_NEAR(w.heading, 0.0, 1e-9);
    EXPECT_NEAR(w.speed, 1.5, 1e-9);
  }
}

// 操作の決まり: 回転は右スティックだけで動き、走る時は R2 が要る
TEST(InfiniteTools, DecideMotion) {
  // 右スティックだけ: R2 が無くても、その場で回る。R2 を押していても、
  //   左スティックが無ければ進まない
  for (const bool r2_on : {false, true}) {
    const auto m = decide_motion(false, r2_on, true, r2_on ? 0.7 : 0.0, -0.5);
    EXPECT_DOUBLE_EQ(m.trans, 0.0);
    EXPECT_DOUBLE_EQ(m.rot, -0.5);
    EXPECT_DOUBLE_EQ(m.scale, 1.0);
    EXPECT_TRUE(m.steer);
  }
  // 走りながら回る: 進む量は R2、回転の量は右スティック
  const auto both = decide_motion(true, true, true, 0.7, 0.5);
  EXPECT_DOUBLE_EQ(both.trans, 0.7);
  EXPECT_DOUBLE_EQ(both.rot, 0.5);
  EXPECT_DOUBLE_EQ(both.scale, 1.0);
  // 左スティックだけ: 向きは変えるが、駆動しない
  const auto stick = decide_motion(true, false, false, 0.0, 0.1);
  EXPECT_TRUE(stick.steer);
  EXPECT_DOUBLE_EQ(stick.trans, 1.0);
  EXPECT_DOUBLE_EQ(stick.rot, 0.0);
  EXPECT_DOUBLE_EQ(stick.scale, 0.0);
  // R2 だけ: 回転の後でも、最後に倒した向きへ車輪を戻してから走る
  const auto r2 = decide_motion(false, true, false, 0.7, 0.0);
  EXPECT_TRUE(r2.steer);
  EXPECT_DOUBLE_EQ(r2.rot, 0.0);
  EXPECT_DOUBLE_EQ(r2.scale, 0.7);
  // 何も触っていない(右スティックを離した後も): 止まる
  const auto none = decide_motion(false, false, false, 0.0, 0.1);
  EXPECT_FALSE(none.steer);
  EXPECT_DOUBLE_EQ(none.scale, 0.0);
}

// zakinema の SwerveDrive_IK と同じ値になる(向きの符号だけ逆: zakinema は左が +)
TEST(InfiniteTools, SameAsZakinema) {
  const ChassisCmd c{0.3, -0.2, 0.7};
  const auto ik = SwerveDrive_IK(c.vx, c.vy, c.omega, 0.5, 0.4);
  const auto t = inverse_kinematics(c, 0.5, 0.4);
  for (int i = 0; i < kWheelCount; ++i) {
    EXPECT_NEAR(t[i].speed, ik[i].speed, 1e-12);
    EXPECT_NEAR(t[i].heading, -ik[i].angle, 1e-12);
  }
}

// その場で時計回りに回る: 車輪は円の接線の向き。左前は右前方(+45°)へ、右前は右後方(+135°)へ
TEST(InfiniteTools, RotateInPlaceClockwise) {
  const auto t =
      inverse_kinematics(stick_to_chassis(0.0, 0.0, 1.0, 1.5, 1.0), 0.4, 0.4);
  const double r = std::hypot(0.2, 0.2);
  EXPECT_NEAR(t[0].heading, 45.0 * kDeg, 1e-9);    // 左前
  EXPECT_NEAR(t[1].heading, 135.0 * kDeg, 1e-9);   // 右前
  EXPECT_NEAR(t[2].heading, -45.0 * kDeg, 1e-9);   // 左後
  EXPECT_NEAR(t[3].heading, -135.0 * kDeg, 1e-9);  // 右後
  for (const auto &w : t) {
    EXPECT_NEAR(w.speed, r * 1.0, 1e-9);
  }
}

// 速さがほぼ 0 の輪は向きが決まらないので valid = false
TEST(InfiniteTools, ZeroCommandIsInvalid) {
  const auto t = inverse_kinematics(ChassisCmd{}, 0.4, 0.3);
  for (const auto &w : t) {
    EXPECT_FALSE(w.valid);
    EXPECT_DOUBLE_EQ(w.speed, 0.0);
  }
}

// どれかの輪が上限を超えたら、4輪を同じ割合で縮める
TEST(InfiniteTools, NormalizeKeepsRatio) {
  WheelTargets t;
  t[0].speed = 2.0;
  t[1].speed = 1.0;
  t[2].speed = 0.5;
  t[3].speed = 0.0;
  const double s = normalize_speeds(t, 1.5);
  EXPECT_NEAR(s, 0.75, 1e-12);
  EXPECT_NEAR(t[0].speed, 1.5, 1e-12);
  EXPECT_NEAR(t[1].speed, 0.75, 1e-12);
  EXPECT_NEAR(t[2].speed, 0.375, 1e-12);
  // 上限以下なら変えない
  EXPECT_DOUBLE_EQ(normalize_speeds(t, 1.5), 1.0);
}

// 逆転の判定(1輪の br_swervedrive と同じ決まり。2026-11-20 の偽モータの確認と同じ値)
TEST(InfiniteTools, DecideTurnReverse) {
  const double th = 120.0 * kDeg;
  auto r =
      decide_turn(0.0, false, 119.0 * kDeg, th);  // 120° 以内: そのまま旋回
  EXPECT_FALSE(r.flipped);
  EXPECT_NEAR(r.target, 119.0 * kDeg, 1e-9);

  r = decide_turn(0.0, false, 121.0 * kDeg,
                  th);  // 120° を超えた: 逆転して −59° だけ旋回
  EXPECT_TRUE(r.flipped);
  EXPECT_TRUE(r.reversed);
  EXPECT_NEAR(r.target, -59.0 * kDeg, 1e-9);

  // 逆転中(進む向きは −59° + 180° = 121°)。そこから −61° 離れた 60° なら戻さない
  r = decide_turn(-59.0 * kDeg, true, 60.0 * kDeg, th);
  EXPECT_FALSE(r.flipped);
  EXPECT_TRUE(r.reversed);
  EXPECT_NEAR(r.target, -120.0 * kDeg, 1e-9);

  // 何周も回った後でも、一番近い回り方で向ける(360° 先の 10° へは +10° だけ)
  r = decide_turn(720.0 * kDeg, false, 10.0 * kDeg, th);
  EXPECT_FALSE(r.flipped);
  EXPECT_NEAR(r.target, 730.0 * kDeg, 1e-9);
}

// 打ち消しの余裕: 合計が上限を超える時だけ、回したい速さを縮める(打ち消しが逆向きなら縮めない)
TEST(InfiniteTools, LimitForCoupling) {
  EXPECT_DOUBLE_EQ(limit_for_coupling(36.6, 5.0, 40.0), 35.0);
  EXPECT_DOUBLE_EQ(limit_for_coupling(36.6, -5.0, 40.0), 36.6);
  EXPECT_DOUBLE_EQ(limit_for_coupling(-36.6, -5.0, 40.0), -35.0);
  EXPECT_DOUBLE_EQ(limit_for_coupling(10.0, 0.0, 40.0), 10.0);
}

// ESP32 の「端の番号」の読み方
TEST(InfiniteTools, DecodeEdgeSeq) {
  EXPECT_FALSE(decode_edge_seq(0).valid);  // まだ端が無い
  auto e = decode_edge_seq(5 | 0x4000);    // 5回目、原点に入った
  EXPECT_TRUE(e.valid);
  EXPECT_EQ(e.count, 5);
  EXPECT_TRUE(e.on);
  e = decode_edge_seq(16383);  // 一番大きい回数、原点から抜けた
  EXPECT_TRUE(e.valid);
  EXPECT_EQ(e.count, 16383);
  EXPECT_FALSE(e.on);
}

// 原点合わせの最後に正面へ向ける: センサーの所の向きが輪ごとに違っても、進む向きは4輪とも正面になる
TEST(InfiniteTools, FaceFrontAfterHoming) {
  const double th = 120.0 * kDeg;
  for (const double offset : {90.0, 180.0, -90.0, -180.0, 0.0, 45.0}) {
    const auto r = decide_turn(offset * kDeg, false, 0.0, th);
    const double travel = r.target + (r.reversed ? M_PI : 0.0);
    EXPECT_NEAR(std::remainder(travel, 2.0 * M_PI), 0.0, 1e-9) << offset;
    EXPECT_LE(std::abs(r.target - offset * kDeg), 90.0 * kDeg + 1e-9)
        << offset;  // 大きく回らない
  }
}

// ±12.5 rad の位置を、つなぎ合わせた位置の上に置き直す(折り返しをまたいでも一番近い所)
TEST(InfiniteTools, UnwrapNear) {
  // 今 つなぎ合わせて 100.0、帰還は +12.0。端は少し前の +11.9 → 99.9
  EXPECT_NEAR(unwrap_near(100.0, 12.0, 11.9, 12.5), 99.9, 1e-9);
  // 今 帰還は −12.4(折り返した直後)。端は折り返す前の +12.4 → 0.2 rad 前
  EXPECT_NEAR(unwrap_near(100.0, -12.4, 12.4, 12.5), 99.8, 1e-9);
  // 逆向き: 今 +12.4、端は折り返した先の −12.4 → 0.2 rad 先
  EXPECT_NEAR(unwrap_near(-50.0, 12.4, -12.4, 12.5), -49.8, 1e-9);
}

// 加速度の制限: 前進から後退へは必ず 0 を通る
TEST(InfiniteTools, RampPassesZero) {
  double v = 10.0;
  bool passed_zero = false;
  for (int i = 0; i < 100 && v > -10.0; ++i) {
    v = ramp(v, -10.0, 1.0);
    if (std::abs(v) < 1e-12) {
      passed_zero = true;
    }
  }
  EXPECT_TRUE(passed_zero);
  EXPECT_DOUBLE_EQ(v, -10.0);
  EXPECT_DOUBLE_EQ(ramp(0.0, 0.5, 1.0), 0.5);  // 近ければ一度で着く
}

namespace {
constexpr double kA = 1.5;   // 加速度の上限 [m/s^2]
constexpr double kAl = 5.0;  // 角加速度の上限 [rad/s^2]
constexpr double kJn = 5.0;  // J/A [1/s]
constexpr double kDt = 0.02;

JerkLimitedChassis make_profile() {
  JerkLimitedChassis f;
  EXPECT_TRUE(f.configure(kA, kAl, kJn));
  return f;
}

// 正規化した大きさ(各軸を加速度の上限で割る)
double nnorm(const ChassisCmd &c) {
  return std::sqrt(std::pow(c.vx / kA, 2) + std::pow(c.vy / kA, 2) +
                   std::pow(c.omega / kAl, 2));
}
ChassisCmd diff(const ChassisCmd &a, const ChassisCmd &b) {
  return {a.vx - b.vx, a.vy - b.vy, a.omega - b.omega};
}

// S 字で target へ寄せ、加速度・ジャークの上限を毎周期確かめる。着いた時刻 [s]
//   を返す(着かなければ負)
double run_profile(JerkLimitedChassis &f, const ChassisCmd &target, int steps) {
  double arrived = -1.0;
  ChassisCmd prev_v = f.velocity();
  ChassisCmd prev_a = f.accel();
  for (int i = 1; i <= steps; ++i) {
    const ChassisCmd v = f.step(target, kDt);
    const ChassisCmd a = scaled(diff(v, prev_v), 1.0 / kDt);
    EXPECT_LE(nnorm(a), 1.0 + 1e-9) << "周期 " << i;
    EXPECT_LE(nnorm(diff(a, prev_a)), kJn * kDt + 1e-9) << "周期 " << i;
    if (arrived < 0.0 && nnorm(diff(v, target)) == 0.0) {
      arrived = i * kDt;
    }
    prev_v = v;
    prev_a = a;
  }
  return arrived;
}
}  // namespace

// S 字: 止まった所から 1.25 m/s へ。上限を守り、T = Δv/A + 1/J_n(1.033 秒)で着く
TEST(InfiniteTools, ProfileReachesTargetWithinLimits) {
  auto f = make_profile();
  const double t = run_profile(f, {1.25, 0.0, 0.0}, 200);
  EXPECT_NEAR(t, 1.25 / kA + 1.0 / kJn, 0.04);
  EXPECT_DOUBLE_EQ(f.velocity().vx, 1.25);
}

// S 字: 0.5 m/s から止まるのに約 0.53 秒(tr_dokusute/CONTROL_MODEL.md 4.2.1 の例と同じ)。
//   台形なら 0.33 秒
TEST(InfiniteTools, ProfileStopTimeMatchesTr) {
  auto f = make_profile();
  run_profile(f, {0.5, 0.0, 0.0}, 100);
  const double t = run_profile(f, {}, 100);
  EXPECT_NEAR(t, 0.5 / kA + 1.0 / kJn, 0.04);
}

// S 字: 斜めに走りながら回る指令でも、途中の速度は目標と同じ向き(3軸が同じ割合で上がる)
TEST(InfiniteTools, ProfileKeepsDirection) {
  auto f = make_profile();
  const ChassisCmd g{0.6, -0.4, 2.0};
  for (int i = 0; i < 60; ++i) {
    const ChassisCmd v = f.step(g, kDt);
    const double r = v.vx / g.vx;
    EXPECT_NEAR(v.vy, g.vy * r, 1e-9);
    EXPECT_NEAR(v.omega, g.omega * r, 1e-9);
  }
}

// S 字: 目標が途中で変わっても(向きを変える・止める・回る)、上限は守る
TEST(InfiniteTools, ProfileKeepsLimitsWhenTargetChanges) {
  auto f = make_profile();
  const std::array<ChassisCmd, 4> goals{
      {{1.4, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 3.0}, {-0.8, 0.3, -1.0}}};
  ChassisCmd prev_v{};
  ChassisCmd prev_a{};
  for (int i = 0; i < 600; ++i) {
    const ChassisCmd v =
        f.step(goals[(i / 30) % 4], kDt);  // 0.6 秒ごとに切り替える
    const ChassisCmd a = scaled(diff(v, prev_v), 1.0 / kDt);
    EXPECT_LE(nnorm(a), 1.0 + 1e-9);
    EXPECT_LE(nnorm(diff(a, prev_a)), kJn * kDt + 1e-9);
    prev_v = v;
    prev_a = a;
  }
}

// cap: 向きが崩れた時はすぐ下げ、加速度を捨てる。その後は 0 から S 字で上げ直す。
//   上限より下なら何もしない
TEST(InfiniteTools, ProfileCapThenRestartsSmoothly) {
  auto f = make_profile();
  for (int i = 0; i < 20; ++i) {
    f.step({1.0, 0.0, 0.0}, kDt);
  }
  ASSERT_GT(f.velocity().vx, 0.1);
  f.cap({});
  EXPECT_DOUBLE_EQ(nnorm(f.velocity()), 0.0);
  EXPECT_DOUBLE_EQ(nnorm(f.accel()), 0.0);
  const ChassisCmd v1 = f.step({1.0, 0.0, 0.0}, kDt);
  EXPECT_NEAR(v1.vx, kA * kJn * kDt * kDt,
              1e-12);  // 1周期目の加速度は J dt まで
  f.cap({2.0, 0.0, 0.0});
  EXPECT_DOUBLE_EQ(f.velocity().vx, v1.vx);
  // cos で半分にする時: 同じ向きのまま大きさだけ半分
  for (int i = 0; i < 100; ++i) {
    f.step({1.0, 0.0, 1.0}, kDt);
  }
  f.cap({0.5, 0.0, 0.5});
  EXPECT_NEAR(f.velocity().vx, 0.5, 1e-9);
  EXPECT_NEAR(f.velocity().omega, 0.5, 1e-9);
}

// S 字: 値が正でなければ configure は false で、設定は変わらない
TEST(InfiniteTools, ProfileRejectsInvalidParams) {
  JerkLimitedChassis f;
  EXPECT_FALSE(f.configure(0.0, 5.0, 5.0));
  EXPECT_FALSE(f.configure(1.5, -1.0, 5.0));
  EXPECT_FALSE(f.configure(1.5, 5.0, 0.0));
  EXPECT_DOUBLE_EQ(f.step({1.0, 0.0, 0.0}, 0.0).vx,
                   0.0);  // dt が正でなければ動かない
}

// 向きのずれでの絞り方: 切る(今まで)か cos か
TEST(InfiniteTools, AlignScale) {
  EXPECT_DOUBLE_EQ(align_scale(0.29, 0.3, false), 1.0);
  EXPECT_DOUBLE_EQ(align_scale(0.30, 0.3, false), 0.0);
  EXPECT_DOUBLE_EQ(align_scale(0.0, 0.3, true), 1.0);
  EXPECT_NEAR(align_scale(60.0 * kDeg, 0.3, true), 0.5, 1e-12);
  EXPECT_DOUBLE_EQ(align_scale(90.0 * kDeg, 0.3, true), 0.0);
  EXPECT_DOUBLE_EQ(align_scale(200.0 * kDeg, 0.3, true),
                   0.0);  // 半周を超えても cos が戻らない
}

// 向きが変わる速さ: 逆運動学の向きを数値で微分したものと同じ(4輪とも。走りながら回り、
//   加速もしている時)
TEST(InfiniteTools, HeadingRateMatchesNumericalDerivative) {
  const double L = 0.36, W = 0.36, h = 1e-6;
  const ChassisCmd v0{0.8, -0.3, 1.2};
  const ChassisCmd a{1.0, 0.7, -2.0};
  auto at = [&](double t) {
    return ChassisCmd{v0.vx + a.vx * t, v0.vy + a.vy * t,
                      v0.omega + a.omega * t};
  };
  const auto pos = wheel_positions(L, W);
  const auto t0 = inverse_kinematics(at(-h), L, W);
  const auto t1 = inverse_kinematics(at(h), L, W);
  for (int i = 0; i < kWheelCount; ++i) {
    const double num =
        std::remainder(t1[i].heading - t0[i].heading, 2.0 * M_PI) / (2.0 * h);
    EXPECT_NEAR(heading_rate(at(0.0), a, pos[i], 0.05), num, 1e-5)
        << "輪" << i + 1;
  }
}

// 向きが変わる速さ: まっすぐ加速するだけなら 0。遅い輪(0.05 m/s 未満)は 0
TEST(InfiniteTools, HeadingRateZeroCases) {
  const auto pos = wheel_positions(0.36, 0.36);
  EXPECT_DOUBLE_EQ(heading_rate({0.5, 0.2, 0.0}, {1.0, 0.4, 0.0}, pos[0], 0.05),
                   0.0);
  EXPECT_DOUBLE_EQ(
      heading_rate({0.01, 0.0, 0.0}, {0.0, 1.0, 0.0}, pos[0], 0.05), 0.0);
  // 前へ走りながら左へ加速すると、車輪は左(−)へ向きを変えていく
  EXPECT_LT(heading_rate({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, pos[0], 0.05), 0.0);
}

// 喧嘩率: 機体の動きと合う力なら 0、前後の輪が逆に引っ張り合うなら 1
TEST(InfiniteTools, FightRatio) {
  const double L = 0.36, W = 0.36;
  const std::array<double, kWheelCount> front{0.0, 0.0, 0.0, 0.0};
  EXPECT_NEAR(fight_ratio(front, {20.0, 20.0, 20.0, 20.0}, L, W), 0.0,
              1e-6);  // 直進
  EXPECT_NEAR(fight_ratio(front, {20.0, 20.0, -20.0, -20.0}, L, W), 1.0,
              1e-6);  // 前後が逆向き
  EXPECT_NEAR(fight_ratio(front, {25.0, 25.0, 15.0, 15.0}, L, W),
              10.0 / std::sqrt(1700.0), 1e-6);  // 一部だけ食い違う(±5 N)
  // その場で時計回り: 車輪は円の接線(左前 +45°、右前 +135°、左後 −45°、右後 −135°)、力は同じ大きさ
  const double d = 45.0 * kDeg;
  EXPECT_NEAR(
      fight_ratio({d, 3 * d, -d, -3 * d}, {10.0, 10.0, 10.0, 10.0}, L, W), 0.0,
      1e-6);
  // 力がほぼ 0 なら −1
  EXPECT_DOUBLE_EQ(fight_ratio(front, {0.1, 0.0, 0.0, 0.0}, L, W), -1.0);
}

// /drive/module_cmd の δ(反時計回り)と s(負もある)を、車輪の向き(時計回り)と速さにする
TEST(ModuleCmd, ConvertsDeltaAndSpeed) {
  const auto left = module_to_wheel(M_PI / 2.0, 1.0, 1e-3);  // 左へ
  EXPECT_NEAR(left.heading, -M_PI / 2.0, 1e-12);
  EXPECT_NEAR(left.speed, 1.0, 1e-12);
  EXPECT_TRUE(left.valid);
  const auto back = module_to_wheel(0.0, -0.5, 1e-3);  // 前向きのまま後ろへ
  EXPECT_NEAR(std::abs(back.heading), M_PI, 1e-12);
  EXPECT_NEAR(back.speed, 0.5, 1e-12);
  const auto right =
      module_to_wheel(M_PI / 2.0, -1.0, 1e-3);  // 左向きで負 = 右へ
  EXPECT_NEAR(right.heading, M_PI / 2.0, 1e-12);
  EXPECT_FALSE(
      module_to_wheel(1.0, 0.0, 1e-3).valid);  // 止まっている輪は向きを変えない
  EXPECT_NEAR(heading_to_delta(M_PI / 2.0), -M_PI / 2.0,
              1e-12);  // 右向き = δ −90°
  EXPECT_NEAR(heading_to_delta(-3.0 * M_PI / 2.0), -M_PI / 2.0, 1e-12);
  EXPECT_NEAR(heading_from_delta(M_PI / 4.0), -M_PI / 4.0, 1e-12);
  EXPECT_NEAR(heading_from_delta(heading_to_delta(2.0)), 2.0, 1e-12);
}

}  // namespace infinite_drive
