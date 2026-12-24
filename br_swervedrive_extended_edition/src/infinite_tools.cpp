/*
infinite_tools : 独ステ4輪の、ROS に依存しない計算(説明は include/br_swervedrive_extended_edition/infinite_tools.hpp)

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/
#include "br_swervedrive_extended_edition/infinite_tools.hpp"
#include "br_swervedrive_extended_edition/zakinema.h"
#include <algorithm>
#include <cmath>

namespace infinite_drive {

ChassisCmd stick_to_chassis(double heading, double trans, double rot, double max_mps, double max_radps) {
    ChassisCmd c;
    // heading は右が +(時計回り)。ROS の y は左が + なので符号を変える
    c.vx = trans * max_mps * std::cos(heading);
    c.vy = -trans * max_mps * std::sin(heading);
    // 右に倒すと時計回り = ROS の回転では −
    c.omega = -rot * max_radps;
    return c;
}

Motion decide_motion(bool stick_on, bool r2_on, bool rot_on, double r2, double rot) {
    Motion m;
    m.steer = stick_on || r2_on || rot_on;
    if (rot_on) {
        // 回転の速さは右スティック、進む速さは R2。向きは2つの合成で決まるので、ここで混ぜておく
        m.trans = (stick_on && r2_on) ? r2 : 0.0;
        m.rot = rot;
        m.scale = 1.0;
    } else {
        // 向きだけ先に決められるように、進む量は1のまま、速さは後で掛ける
        m.scale = r2_on ? r2 : 0.0;
    }
    return m;
}

WheelTargets inverse_kinematics(const ChassisCmd &cmd, double wheelbase_m, double track_m, double min_speed) {
    // zakinema の並び(0=左前 1=右前 2=左後 3=右後)は、このパッケージの輪1〜輪4 と同じ
    const std::array<WheelCmd, 4> ik = SwerveDrive_IK(cmd.vx, cmd.vy, cmd.omega, wheelbase_m, track_m);
    WheelTargets out;
    for (int i = 0; i < kWheelCount; ++i) {
        out[i].speed = ik[i].speed;
        out[i].valid = out[i].speed >= min_speed;
        // zakinema の向きは左が +(ROS の決まり)。このパッケージの車輪の向きは右が + なので符号を変える
        out[i].heading = out[i].valid ? -ik[i].angle : 0.0;
        if (!out[i].valid) {
            out[i].speed = 0.0;
        }
    }
    return out;
}

double normalize_speeds(WheelTargets &targets, double max_speed) {
    double top = 0.0;
    for (const auto &t : targets) {
        top = std::max(top, t.speed);
    }
    if (max_speed <= 0.0 || top <= max_speed) {
        return 1.0;
    }
    const double scale = max_speed / top;
    for (auto &t : targets) {
        t.speed *= scale;
    }
    return scale;
}

TurnResult decide_turn(double cur, bool reversed, double heading, double threshold) {
    TurnResult r;
    const double travel = cur + (reversed ? M_PI : 0.0); // 今の進む向き
    double d = std::remainder(heading - travel, 2.0 * M_PI);
    r.request = d;
    r.reversed = reversed;
    if (std::abs(d) > threshold) {
        r.reversed = !reversed;
        r.flipped = true;
        d = std::remainder(d + M_PI, 2.0 * M_PI); // 逆転した後の、進む向きからのずれ
    }
    r.target = cur + d;
    return r;
}

double limit_for_coupling(double drive_target, double coupling, double limit) {
    return std::clamp(drive_target, -limit - coupling, limit - coupling);
}

EdgeSeq decode_edge_seq(int raw) {
    EdgeSeq e;
    if (raw <= 0) {
        return e;
    }
    e.count = raw & 0x3FFF;
    e.on = (raw & 0x4000) != 0;
    e.valid = e.count != 0;
    return e;
}

double unwrap_near(double ref_unwrapped, double ref_raw, double raw, double wrap) {
    return ref_unwrapped + std::remainder(raw - ref_raw, 2.0 * wrap);
}

double ramp(double current, double target, double step) {
    if (target > current + step) {
        return current + step;
    }
    if (target < current - step) {
        return current - step;
    }
    return target;
}

} // namespace infinite_drive
