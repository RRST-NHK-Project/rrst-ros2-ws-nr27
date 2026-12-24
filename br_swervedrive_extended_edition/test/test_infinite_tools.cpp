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

// 操作の決まり: 回転は右スティックだけで動き、走る時は R2 が要る
TEST(InfiniteTools, DecideMotion) {
    // 右スティックだけ: R2 が無くても、その場で回る。R2 を押していても、左スティックが無ければ進まない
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

// 原点合わせの最後に正面へ向ける: センサーの所の向きが輪ごとに違っても、進む向きは4輪とも正面になる
TEST(InfiniteTools, FaceFrontAfterHoming) {
    const double th = 120.0 * kDeg;
    for (const double offset : {90.0, 180.0, -90.0, -180.0, 0.0, 45.0}) {
        const auto r = decide_turn(offset * kDeg, false, 0.0, th);
        const double travel = r.target + (r.reversed ? M_PI : 0.0);
        EXPECT_NEAR(std::remainder(travel, 2.0 * M_PI), 0.0, 1e-9) << offset;
        EXPECT_LE(std::abs(r.target - offset * kDeg), 90.0 * kDeg + 1e-9) << offset; // 大きく回らない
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
    EXPECT_DOUBLE_EQ(ramp(0.0, 0.5, 1.0), 0.5); // 近ければ一度で着く
}
