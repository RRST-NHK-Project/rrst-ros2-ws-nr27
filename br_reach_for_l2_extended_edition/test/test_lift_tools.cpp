// lift_tools.hpp の計算の確認(ROS・実機なしで動く)

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "br_reach_for_l2_extended_edition/lift_tools.hpp"

using lift_tools::degToHeight;
using lift_tools::heightToDeg;
using lift_tools::LiftProfile;

namespace {
constexpr double kRadius = 0.012; // [m]
constexpr double kVel = 0.030;    // [m/s]
constexpr double kAcc = 0.060;    // [m/s^2]
constexpr double kDt = 0.02;      // [s]
} // namespace

// 1回転で 2π × 0.012 = 0.075398 m。0.300 m は 1432.4度(約4回転)
TEST(Convert, HeightAndAngle) {
    EXPECT_NEAR(degToHeight(360.0, kRadius), 0.075398, 1e-6);
    EXPECT_NEAR(heightToDeg(0.300, kRadius), 1432.39, 0.01);
    EXPECT_NEAR(degToHeight(heightToDeg(0.1234, kRadius), kRadius), 0.1234, 1e-12);
}

// 上り・下りとも、速度と加速度の上限を守り、行き過ぎずに目標で止まる
TEST(Profile, ReachesTargetWithinLimits) {
    LiftProfile p(kVel, kAcc);
    for (const double target : {0.300, 0.002, 0.0025}) {
        const double start = p.height();
        double last_vel = p.velocity();
        int steps = 0;
        while ((p.height() != target || p.velocity() != 0.0) && steps < 2000) {
            p.moveTo(target, kDt);
            EXPECT_LE(std::fabs(p.velocity()), kVel + 1e-12);
            EXPECT_LE(std::fabs(p.velocity() - last_vel), 2.0 * kAcc * kDt + 1e-12);
            EXPECT_GE(p.height(), std::min(start, target) - 1e-9);
            EXPECT_LE(p.height(), std::max(start, target) + 1e-9);
            last_vel = p.velocity();
            ++steps;
        }
        EXPECT_DOUBLE_EQ(p.height(), target);
        // 台形の速度で動いた時の理論値(距離 ÷ 速さ + 速さ ÷ 加速度)に近い時間で着く
        EXPECT_LT(steps * kDt, std::fabs(target - start) / kVel + kVel / kAcc + 0.2);
    }
}

// L1を離した時: 速さ^2 ÷ (2 × 加速度) = 0.0075 m ほどで止まり、その後は動かない
TEST(Profile, StopsAndHolds) {
    LiftProfile p(kVel, kAcc);
    for (int i = 0; i < 100; ++i) {
        p.moveTo(0.300, kDt);
    }
    const double released = p.height();
    for (int i = 0; i < 100; ++i) {
        p.stop(kDt);
    }
    EXPECT_DOUBLE_EQ(p.velocity(), 0.0);
    EXPECT_NEAR(p.height() - released, 0.0075, 0.0005);
    const double held = p.height();
    p.stop(kDt);
    EXPECT_DOUBLE_EQ(p.height(), held);
}

// 上っている途中で下りに変えても、速度が急に変わらない
TEST(Profile, ReversesSmoothly) {
    LiftProfile p(kVel, kAcc);
    for (int i = 0; i < 100; ++i) {
        p.moveTo(0.300, kDt);
    }
    double last_vel = p.velocity();
    for (int i = 0; i < 1000; ++i) {
        p.moveTo(0.002, kDt);
        EXPECT_LE(std::fabs(p.velocity() - last_vel), 2.0 * kAcc * kDt + 1e-12);
        last_vel = p.velocity();
    }
    EXPECT_DOUBLE_EQ(p.height(), 0.002);
}
