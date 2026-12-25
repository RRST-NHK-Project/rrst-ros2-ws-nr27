// drive_tools.hpp の計算の確認(ROS・実機なしで動く)

#include <gtest/gtest.h>

#include <cmath>

#include "br_reach_for_l2_extended_edition/drive_tools.hpp"

using drive_tools::DriveInput;
using drive_tools::DriveLogic;
using drive_tools::stickToVelocity;

namespace {
constexpr double kDt = 0.02;      // [s]
constexpr double kAcc = 10.0;     // [rad/s^2]
constexpr double kStopVel = 0.5;  // [rad/s]
constexpr double kStopTime = 0.5; // [s]

DriveLogic makeLogic() {
    return DriveLogic(kAcc, kStopVel, kStopTime);
}

// 動かしてよい条件がすべてそろった入力
DriveInput ready(double stick_vel) {
    DriveInput in;
    in.l1 = true;
    in.at_top = true;
    in.lift_ok = true;
    in.motor_ok = true;
    in.stick_vel = stick_vel;
    return in;
}

// スティックを真ん中に戻してから倒し、動いている状態にする
DriveLogic running() {
    DriveLogic d = makeLogic();
    d.update(ready(0.0), kDt);
    for (int i = 0; i < 50; ++i) {
        d.update(ready(5.0), kDt);
    }
    return d;
}
} // namespace

TEST(Stick, DeadzoneAndScale) {
    EXPECT_DOUBLE_EQ(stickToVelocity(0.1, 0.1, 5.0), 0.0);
    EXPECT_DOUBLE_EQ(stickToVelocity(1.0, 0.1, 5.0), 5.0);
    EXPECT_DOUBLE_EQ(stickToVelocity(-1.0, 0.1, 5.0), -5.0);
    EXPECT_NEAR(stickToVelocity(0.55, 0.1, 5.0), 2.5, 1e-9);
    EXPECT_NEAR(stickToVelocity(0.1001, 0.1, 5.0), 0.0, 1e-3);
}

// 加速度の上限を守って、目標の速度に着く
TEST(Drive, RampsToTarget) {
    DriveLogic d = makeLogic();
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
        DriveLogic d = makeLogic();
        for (const double stick : {0.0, 5.0, 5.0}) {
            DriveInput in = ready(stick);
            in.l1 = missing != 0;
            in.at_top = missing != 1;
            in.lift_ok = missing != 2;
            in.motor_ok = missing != 3;
            d.update(in, kDt);
            EXPECT_FALSE(d.active()) << "missing=" << missing;
        }
        EXPECT_FALSE(d.fault());
    }
}

// スティックを倒したまま上がりきっても走り出さず、一度戻してから動く
TEST(Drive, StickMustReturnToCenterFirst) {
    DriveLogic d = makeLogic();
    DriveInput in = ready(5.0);
    in.at_top = false;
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
    // もう一度L1を押しても、スティックを戻すまでは動かない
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
