/*
infinite_tools の単体試験(ROS 不要)

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/
#include <gtest/gtest.h>

#include <cmath>

#include "br_swervedrive_extended_edition/infinite_tools.hpp"
#include "br_swervedrive_extended_edition/zakinema.h"

using namespace infinite_drive;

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
    const auto t = inverse_kinematics(stick_to_chassis(0.0, 1.0, 0.0, 1.5, 2.0), 0.4, 0.3);
    for (const auto &w : t) {
        EXPECT_NEAR(w.heading, 0.0, 1e-9);
        EXPECT_NEAR(w.speed, 1.5, 1e-9);
    }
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
    const auto t = inverse_kinematics(stick_to_chassis(0.0, 0.0, 1.0, 1.5, 1.0), 0.4, 0.4);
    const double r = std::hypot(0.2, 0.2);
    EXPECT_NEAR(t[0].heading, 45.0 * kDeg, 1e-9);   // 左前
    EXPECT_NEAR(t[1].heading, 135.0 * kDeg, 1e-9);  // 右前
    EXPECT_NEAR(t[2].heading, -45.0 * kDeg, 1e-9);  // 左後
    EXPECT_NEAR(t[3].heading, -135.0 * kDeg, 1e-9); // 右後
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
    auto r = decide_turn(0.0, false, 119.0 * kDeg, th); // 120° 以内: そのまま旋回
    EXPECT_FALSE(r.flipped);
    EXPECT_NEAR(r.target, 119.0 * kDeg, 1e-9);

    r = decide_turn(0.0, false, 121.0 * kDeg, th); // 120° を超えた: 逆転して −59° だけ旋回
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
    EXPECT_FALSE(decode_edge_seq(0).valid); // まだ端が無い
    auto e = decode_edge_seq(5 | 0x4000);   // 5回目、原点に入った
    EXPECT_TRUE(e.valid);
    EXPECT_EQ(e.count, 5);
    EXPECT_TRUE(e.on);
    e = decode_edge_seq(16383); // 一番大きい回数、原点から抜けた
    EXPECT_TRUE(e.valid);
    EXPECT_EQ(e.count, 16383);
    EXPECT_FALSE(e.on);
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
    EXPECT_DOUBLE_EQ(ramp(0.0, 0.5, 1.0), 0.5); // 近ければ一度で着く
}

namespace {
// S 字で target へ寄せ、加速度・ジャークの上限を毎周期確かめる。着いた時刻 [s] を返す(着かなければ負)
double run_profile(JerkLimitedSpeed &f, double target, double accel, double jn, double dt, int steps) {
    double arrived = -1.0;
    double prev_v = f.v;
    double prev_a = f.a;
    const double overshoot_tol = 1e-3;
    for (int i = 1; i <= steps; ++i) {
        const double v = f.step(target, accel, jn, dt);
        const double a = (v - prev_v) / dt;
        EXPECT_LE(std::abs(a), accel + 1e-9) << "周期 " << i;
        EXPECT_LE(std::abs(a - prev_a), accel * jn * dt + 1e-9) << "周期 " << i;
        // 行き過ぎない(上げる時は target を超えない、下げる時は下回らない)
        EXPECT_LE((v - target) * (prev_v < target ? 1.0 : -1.0), overshoot_tol) << "周期 " << i;
        if (arrived < 0.0 && v == target) {
            arrived = i * dt;
        }
        prev_v = v;
        prev_a = a;
    }
    return arrived;
}
} // namespace

// S 字: 止まった所から 1.25 m/s へ。加速度とジャークの上限を守り、T = Δv/A + 1/J_n(1.033 秒)で着く
TEST(InfiniteTools, ProfileReachesTargetWithinLimits) {
    JerkLimitedSpeed f;
    const double t = run_profile(f, 1.25, 1.5, 5.0, 0.02, 200);
    EXPECT_NEAR(t, 1.25 / 1.5 + 1.0 / 5.0, 0.04);
    EXPECT_DOUBLE_EQ(f.v, 1.25);
    EXPECT_DOUBLE_EQ(f.a, 0.0);
}

// S 字: 0.5 m/s から止まるのに約 0.53 秒(tr_dokusute/CONTROL_MODEL.md 4.2.1 の例と同じ)。台形なら 0.33 秒
TEST(InfiniteTools, ProfileStopTimeMatchesTr) {
    JerkLimitedSpeed f;
    f.v = 0.5;
    const double t = run_profile(f, 0.0, 1.5, 5.0, 0.02, 100);
    EXPECT_NEAR(t, 0.5 / 1.5 + 0.2, 0.04);
    EXPECT_DOUBLE_EQ(f.v, 0.0);
}

// S 字: 目標が途中で変わっても(R2 を押したり戻したり)、上限は守る
TEST(InfiniteTools, ProfileKeepsLimitsWhenTargetChanges) {
    JerkLimitedSpeed f;
    double prev_v = 0.0;
    double prev_a = 0.0;
    for (int i = 0; i < 500; ++i) {
        const double target = (i / 30) % 2 ? 0.2 : 1.4; // 0.6 秒ごとに切り替える
        const double v = f.step(target, 1.5, 5.0, 0.02);
        const double a = (v - prev_v) / 0.02;
        EXPECT_LE(std::abs(a), 1.5 + 1e-9);
        EXPECT_LE(std::abs(a - prev_a), 1.5 * 5.0 * 0.02 + 1e-9);
        prev_v = v;
        prev_a = a;
    }
}

// cap: 向きが崩れた時はすぐ下げ、上向きの加速度を捨てる。その後は 0 から S 字で上げ直す
TEST(InfiniteTools, ProfileCapThenRestartsSmoothly) {
    JerkLimitedSpeed f;
    for (int i = 0; i < 20; ++i) {
        f.step(1.0, 1.5, 5.0, 0.02);
    }
    ASSERT_GT(f.v, 0.1);
    ASSERT_GT(f.a, 0.0);
    f.cap(0.0);
    EXPECT_DOUBLE_EQ(f.v, 0.0);
    EXPECT_DOUBLE_EQ(f.a, 0.0);
    const double v1 = f.step(1.0, 1.5, 5.0, 0.02);
    EXPECT_NEAR(v1, 1.5 * 5.0 * 0.02 * 0.02, 1e-12); // 1周期目の加速度は J dt まで
    f.cap(2.0);                                      // 上限より下なら何もしない
    EXPECT_DOUBLE_EQ(f.v, v1);
}

// S 字: 値が正でなければ、そのまま目標を返す(止まらずに台形の制限だけが残る)
TEST(InfiniteTools, ProfileInvalidParamsPassThrough) {
    JerkLimitedSpeed f;
    EXPECT_DOUBLE_EQ(f.step(0.7, 0.0, 5.0, 0.02), 0.7);
    EXPECT_DOUBLE_EQ(f.step(0.3, 1.5, 5.0, 0.0), 0.3);
}

// 向きのずれでの絞り方: 切る(今まで)か cos か
TEST(InfiniteTools, AlignScale) {
    EXPECT_DOUBLE_EQ(align_scale(0.29, 0.3, false), 1.0);
    EXPECT_DOUBLE_EQ(align_scale(0.30, 0.3, false), 0.0);
    EXPECT_DOUBLE_EQ(align_scale(0.0, 0.3, true), 1.0);
    EXPECT_NEAR(align_scale(60.0 * kDeg, 0.3, true), 0.5, 1e-12);
    EXPECT_DOUBLE_EQ(align_scale(90.0 * kDeg, 0.3, true), 0.0);
    EXPECT_DOUBLE_EQ(align_scale(200.0 * kDeg, 0.3, true), 0.0); // 半周を超えても cos が戻らない
}
