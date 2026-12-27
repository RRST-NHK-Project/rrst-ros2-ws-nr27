/*
reach_tools の単体試験(ROS 不要)

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "br_reach_for_l2_complete_edition/reach_tools.hpp"

using namespace reach_complete;

namespace lift {
constexpr double kRadius = 0.012; // [m]
constexpr double kVel = 0.030;    // [m/s]
constexpr double kAcc = 0.060;    // [m/s^2]
constexpr double kDt = 0.02;      // [s]

// 1回転で 2π × 0.012 = 0.075398 m。0.300 m は 1432.4度(約4回転)
TEST(Convert, HeightAndAngle) {
    EXPECT_NEAR(deg_to_height(360.0, kRadius), 0.075398, 1e-6);
    EXPECT_NEAR(height_to_deg(0.300, kRadius), 1432.39, 0.01);
    EXPECT_NEAR(deg_to_height(height_to_deg(0.1234, kRadius), kRadius), 0.1234, 1e-12);
}

// 上り・下りとも、速度と加速度の上限を守り、行き過ぎずに目標で止まる
TEST(Profile, ReachesTargetWithinLimits) {
    LiftProfile p(kVel, kAcc);
    for (const double target : {0.300, 0.002, 0.0025}) {
        const double start = p.height();
        double last_vel = p.velocity();
        int steps = 0;
        while ((p.height() != target || p.velocity() != 0.0) && steps < 2000) {
            p.move_to(target, kDt);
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
        p.move_to(0.300, kDt);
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
        p.move_to(0.300, kDt);
    }
    double last_vel = p.velocity();
    for (int i = 0; i < 1000; ++i) {
        p.move_to(0.002, kDt);
        EXPECT_LE(std::fabs(p.velocity() - last_vel), 2.0 * kAcc * kDt + 1e-12);
        last_vel = p.velocity();
    }
    EXPECT_DOUBLE_EQ(p.height(), 0.002);
}

} // namespace lift

namespace leg {
constexpr double kTop = 0.300;    // [m]
constexpr double kBottom = 0.002; // [m]
constexpr double kDt = 0.02;      // [s]

LegSequence make() {
    return LegSequence(0.030, 0.060, kTop, kBottom);
}

void run(LegSequence &s, Command c, double sec) {
    for (int i = 0; i < static_cast<int>(sec / kDt); ++i) {
        s.update(c, kDt);
    }
}

// 登る順番の通りに動き、推進してよい姿勢が正しい
TEST(Leg, ClimbSequence) {
    LegSequence s = make();
    EXPECT_FALSE(s.drive_ok());
    for (int i = 0; i < 600; ++i) {
        s.update(Command::kUp, kDt);
        ASSERT_DOUBLE_EQ(s.front(), s.rear()); // 4本そろって伸びる
    }
    EXPECT_DOUBLE_EQ(s.front(), kTop);
    EXPECT_TRUE(s.drive_ok());
    run(s, Command::kFrontDown, 3.0);
    EXPECT_LT(s.front(), kTop);
    EXPECT_DOUBLE_EQ(s.rear(), kTop);
    EXPECT_FALSE(s.drive_ok()); // 前を縮めている途中は進まない
    run(s, Command::kFrontDown, 10.0);
    EXPECT_DOUBLE_EQ(s.front(), kBottom);
    EXPECT_TRUE(s.drive_ok());
    run(s, Command::kRearDown, 12.0);
    EXPECT_DOUBLE_EQ(s.rear(), kBottom);
    EXPECT_FALSE(s.drive_ok());
}

// 倒れる順番は受け付けない
TEST(Leg, RefusesUnsafeOrder) {
    LegSequence s = make();
    run(s, Command::kUp, 5.0); // 途中まで
    run(s, Command::kHold, 1.0);
    const double mid = s.front();
    EXPECT_NE(s.refuse(Command::kFrontDown), nullptr);
    EXPECT_NE(s.refuse(Command::kRearDown), nullptr);
    run(s, Command::kFrontDown, 1.0);
    run(s, Command::kRearDown, 1.0);
    EXPECT_DOUBLE_EQ(s.front(), mid);
    EXPECT_DOUBLE_EQ(s.rear(), mid);

    run(s, Command::kUp, 12.0);
    EXPECT_NE(s.refuse(Command::kRearDown), nullptr); // 後ろを先には縮めない
    run(s, Command::kFrontDown, 3.0);
    run(s, Command::kHold, 1.0);
    EXPECT_NE(s.refuse(Command::kRearDown), nullptr); // 前が縮みきるまで後ろは縮めない
    EXPECT_NE(s.refuse(Command::kAllDown), nullptr);
}

// 縮めている途中でUPにすると、逆の順(後ろ → 前)で伸ばし直す
TEST(Leg, UpRecoversInReverseOrder) {
    LegSequence s = make();
    run(s, Command::kUp, 12.0);
    run(s, Command::kFrontDown, 12.0);
    run(s, Command::kRearDown, 4.0);
    bool front_moved_early = false;
    for (int i = 0; i < 1000; ++i) {
        const double front = s.front();
        const bool rear_top = s.rear_top();
        s.update(Command::kUp, kDt);
        front_moved_early |= !rear_top && s.front() != front;
    }
    EXPECT_FALSE(front_moved_early);
    EXPECT_DOUBLE_EQ(s.front(), kTop);
    EXPECT_DOUBLE_EQ(s.rear(), kTop);
}

// ○ボタン: 伸ばす → 前 → 後ろ → 伸ばす … の順に進み、終わるまでは次へ進まない
TEST(Leg, NextFollowsOrder) {
    LegSequence s = make();
    EXPECT_EQ(s.step_number(), 0);
    const Command order[] = {Command::kUp, Command::kFrontDown, Command::kRearDown};
    for (int i = 0; i < 6; ++i) { // 2周
        const Command c = order[i % 3];
        ASSERT_EQ(s.next(), c);
        run(s, c, 2.0);
        EXPECT_EQ(s.next(), c); // 動いている途中
        run(s, Command::kHold, 1.0);
        EXPECT_EQ(s.next(), c); // 途中で止めた後は続き
        EXPECT_EQ(s.step_number(), i % 3 + 1);
        run(s, c, 12.0);
    }
    EXPECT_EQ(s.next(), Command::kUp);
}

// やり直し(UP)・やめる(DOWN)の後も、回数と脚の姿勢が食い違わない
TEST(Leg, NextAfterRedoAndCancel) {
    LegSequence s = make();
    run(s, Command::kFrontDown, 1.0); // 受け付けない操作では回数が進まない
    EXPECT_EQ(s.step_number(), 0);
    run(s, Command::kUp, 12.0);
    run(s, Command::kFrontDown, 4.0);
    run(s, Command::kAllDown, 1.0); // 前後の高さが違うので受け付けない
    EXPECT_EQ(s.next(), Command::kFrontDown);
    run(s, Command::kUp, 2.0);
    EXPECT_EQ(s.next(), Command::kUp);
    run(s, Command::kUp, 12.0);
    EXPECT_EQ(s.next(), Command::kFrontDown);
    run(s, Command::kAllDown, 2.0);
    EXPECT_EQ(s.next(), Command::kAllDown);
    run(s, Command::kAllDown, 12.0);
    EXPECT_EQ(s.step_number(), 0);
    EXPECT_EQ(s.next(), Command::kUp);
}

// 4本そろえて縮められる。起動直後の「縮める」では動かない
TEST(Leg, AllDown) {
    LegSequence s = make();
    run(s, Command::kAllDown, 1.0);
    run(s, Command::kFrontDown, 1.0);
    run(s, Command::kRearDown, 1.0);
    EXPECT_DOUBLE_EQ(s.front(), 0.0);
    EXPECT_DOUBLE_EQ(s.rear(), 0.0);
    run(s, Command::kUp, 6.0);
    for (int i = 0; i < 600; ++i) {
        s.update(Command::kAllDown, kDt);
        ASSERT_DOUBLE_EQ(s.front(), s.rear());
    }
    EXPECT_DOUBLE_EQ(s.front(), kBottom);
}

} // namespace leg

namespace drive {
constexpr double kDt = 0.02;      // [s]
constexpr double kAcc = 10.0;     // [rad/s^2]
constexpr double kStopVel = 0.5;  // [rad/s]
constexpr double kStopTime = 0.5; // [s]

DriveLogic make_logic() {
    return DriveLogic(kAcc, kStopVel, kStopTime);
}

// 動かしてよい条件がすべてそろった入力
DriveInput ready(double wanted_vel) {
    DriveInput in;
    in.l1 = true;
    in.pose_ok = true;
    in.lift_ok = true;
    in.motor_ok = true;
    in.wanted_vel = wanted_vel;
    return in;
}

// L2を離してから押し、動いている状態にする
DriveLogic running() {
    DriveLogic d = make_logic();
    d.update(ready(0.0), kDt);
    for (int i = 0; i < 50; ++i) {
        d.update(ready(5.0), kDt);
    }
    return d;
}

TEST(Trigger, DeadzoneAndScale) {
    EXPECT_DOUBLE_EQ(trigger_to_velocity(0.1, 0.1, 5.0), 0.0);
    EXPECT_DOUBLE_EQ(trigger_to_velocity(1.0, 0.1, 5.0), 5.0);
    EXPECT_DOUBLE_EQ(trigger_to_velocity(0.0, 0.1, 5.0), 0.0);
    EXPECT_NEAR(trigger_to_velocity(0.55, 0.1, 5.0), 2.5, 1e-9);
    EXPECT_NEAR(trigger_to_velocity(0.1001, 0.1, 5.0), 0.0, 1e-3);
}

// 加速度の上限を守って、目標の速度に着く
TEST(Drive, RampsToTarget) {
    DriveLogic d = make_logic();
    d.update(ready(0.0), kDt);
    EXPECT_FALSE(d.active());
    double last = 0.0;
    for (int i = 0; i < 50; ++i) {
        d.update(ready(5.0), kDt);
        EXPECT_TRUE(d.active());
        EXPECT_LE(d.velocity() - last, kAcc * kDt + 1e-9);
        last = d.velocity();
    }
    EXPECT_DOUBLE_EQ(d.velocity(), 5.0);
}

// 条件が1つでも欠けていれば動かない
TEST(Drive, NeedsAllConditions) {
    for (int missing = 0; missing < 4; ++missing) {
        DriveLogic d = make_logic();
        for (const double l2 : {0.0, 5.0, 5.0}) {
            DriveInput in = ready(l2);
            in.l1 = missing != 0;
            in.pose_ok = missing != 1;
            in.lift_ok = missing != 2;
            in.motor_ok = missing != 3;
            d.update(in, kDt);
            EXPECT_FALSE(d.active()) << "missing=" << missing;
        }
        EXPECT_FALSE(d.fault());
    }
}

// L2を押したまま上がりきっても走り出さず、一度離してから動く
TEST(Drive, TriggerMustBeReleasedFirst) {
    DriveLogic d = make_logic();
    DriveInput in = ready(5.0);
    in.pose_ok = false;
    d.update(in, kDt);
    for (int i = 0; i < 10; ++i) {
        d.update(ready(5.0), kDt);
        EXPECT_FALSE(d.active());
        EXPECT_FALSE(d.armed());
    }
    d.update(ready(0.0), kDt);
    EXPECT_TRUE(d.armed());
    d.update(ready(5.0), kDt);
    EXPECT_TRUE(d.active());
}

// L1を離すと減速し、止まってから脱力する
TEST(Drive, ReleaseSlowsThenDisables) {
    DriveLogic d = running();
    DriveInput in = ready(5.0);
    in.l1 = false;
    double last = d.velocity();
    int steps = 0;
    while (d.active() && steps < 200) {
        in.motor_vel = d.velocity();
        d.update(in, kDt);
        EXPECT_LE(last - d.velocity(), kAcc * kDt + 1e-9);
        last = d.velocity();
        ++steps;
    }
    EXPECT_FALSE(d.active());
    EXPECT_NEAR(steps * kDt, 5.0 / kAcc, 0.05);
    // もう一度L1を押しても、L2を離すまでは動かない
    d.update(ready(5.0), kDt);
    EXPECT_FALSE(d.active());
}

// 止まったと読めなくても、stop_time で脱力する
TEST(Drive, DisablesEvenIfStillMoving) {
    DriveLogic d = running();
    DriveInput in = ready(0.0);
    in.motor_vel = 3.0;
    int steps = 0;
    while (d.active() && steps < 500) {
        d.update(in, kDt);
        ++steps;
    }
    EXPECT_NEAR(steps * kDt, 5.0 / kAcc + kStopTime, 0.05);
}

// 昇降の異常では、なまさずすぐ速度0
TEST(Drive, LiftFaultStopsAtOnce) {
    DriveLogic d = running();
    DriveInput in = ready(5.0);
    in.lift_ok = false;
    in.motor_vel = 5.0;
    d.update(in, kDt);
    EXPECT_DOUBLE_EQ(d.velocity(), 0.0);
    EXPECT_TRUE(d.active()); // 止まるまでは速度0でブレーキをかける
}

// 動いている間の故障は、直っても動かさない
TEST(Drive, MotorFaultLatches) {
    DriveLogic d = running();
    DriveInput in = ready(5.0);
    in.motor_ok = false;
    d.update(in, kDt);
    EXPECT_TRUE(d.fault());
    EXPECT_FALSE(d.active());
    d.update(ready(0.0), kDt);
    d.update(ready(5.0), kDt);
    EXPECT_FALSE(d.active());
}

} // namespace drive
