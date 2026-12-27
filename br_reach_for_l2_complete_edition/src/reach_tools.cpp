/*
reach_tools : 段差昇降の、ROS に依存しない計算と判断
  (説明は include/br_reach_for_l2_complete_edition/reach_tools.hpp)

Copyright (c) 2026 RRST-NHK-Project
SPDX-License-Identifier: MIT
*/
#include "br_reach_for_l2_complete_edition/reach_tools.hpp"
#include <algorithm>
#include <cmath>

namespace reach_complete {

double height_to_deg(double height, double pitch_radius_m) {
    return height * 360.0 / (2.0 * M_PI * pitch_radius_m);
}

double deg_to_height(double deg, double pitch_radius_m) {
    return deg * (2.0 * M_PI * pitch_radius_m) / 360.0;
}

double trigger_to_velocity(double trigger, double deadzone, double max_vel) {
    if (trigger <= deadzone) {
        return 0.0;
    }
    return std::min((trigger - deadzone) / (1.0 - deadzone), 1.0) * max_vel;
}

// ---------------------------------------------------------------------
// LiftProfile(指令する高さ)
// ---------------------------------------------------------------------
void LiftProfile::reset(double height) {
    height_ = height;
    vel_ = 0.0;
}

void LiftProfile::move_to(double target, double dt) {
    const double error = target - height_;
    const double dv = max_acc_ * dt;
    // 目標のすぐ近くでは目標にそろえる(行き過ぎを繰り返さないため)
    if (std::abs(error) <= dv * dt && std::abs(vel_) <= 2.0 * dv) {
        reset(target);
        return;
    }
    // 残りの距離で止まりきれる速さ(周期 dt ごとに動く分も含めた式)
    const double stoppable = dv * (-0.5 + std::sqrt(0.25 + 2.0 * std::abs(error) / (dv * dt)));
    advance(std::copysign(std::min(stoppable, max_vel_), error), dt);
}

void LiftProfile::stop(double dt) {
    advance(0.0, dt);
}

void LiftProfile::advance(double wanted_vel, double dt) {
    const double dv = max_acc_ * dt;
    vel_ += std::clamp(wanted_vel - vel_, -dv, dv);
    height_ += vel_ * dt;
}

// ---------------------------------------------------------------------
// LegSequence(脚を動かす順番)
// ---------------------------------------------------------------------
const char *LegSequence::refuse(Command c) const {
    switch (c) {
    case Command::kAllDown:
        return level() ? nullptr : "前後の高さが違います(後ろだけ縮めるか、UPで伸ばし直す)";
    case Command::kFrontDown:
        return rear_top() ? nullptr : "先に4本とも伸ばしきってください";
    case Command::kRearDown:
        return front_down() ? nullptr : "先に前の脚を縮めきってください";
    default:
        return nullptr;
    }
}

void LegSequence::update(Command c, double dt) {
    if (refuse(c) != nullptr) {
        c = Command::kHold;
    }
    if (c != Command::kHold) {
        last_ = c;
    }
    bool front_moves = false;
    bool rear_moves = false;
    double target = bottom_;
    switch (c) {
    case Command::kUp:
        // 高さが違う時は、縮めた時と逆の順(後ろ → 前)で伸ばし直す
        target = top_;
        rear_moves = level() || !rear_top();
        front_moves = level() || rear_top();
        break;
    case Command::kAllDown:
        front_moves = rear_moves = true;
        break;
    case Command::kFrontDown:
        front_moves = true;
        break;
    case Command::kRearDown:
        rear_moves = true;
        break;
    case Command::kHold:
        break;
    }
    step(front_, front_moves, target, dt);
    step(rear_, rear_moves, target, dt);
}

void LegSequence::reset(double height) {
    front_.reset(height);
    rear_.reset(height);
    last_ = Command::kHold;
}

Command LegSequence::next() const {
    switch (last_) {
    case Command::kUp:
        return front_top() && rear_top() ? Command::kFrontDown : Command::kUp;
    case Command::kFrontDown:
        return front_down() ? Command::kRearDown : Command::kFrontDown;
    case Command::kRearDown:
    case Command::kAllDown:
        return front_down() && rear_down() ? Command::kUp : last_;
    default:
        return Command::kUp;
    }
}

int LegSequence::step_number() const {
    switch (last_) {
    case Command::kUp:
        return 1;
    case Command::kFrontDown:
        return 2;
    case Command::kRearDown:
        return 3;
    default:
        return 0;
    }
}

// 前後が同じ動きをしているか。そろって動く間は同じ計算をするので、ぴったり同じ値になる
bool LegSequence::level() const {
    return front_.height() == rear_.height() && front_.velocity() == rear_.velocity();
}

void LegSequence::step(LiftProfile &leg, bool moves, double target, double dt) {
    // 起動直後(0 m)の「縮める」で bottom まで伸びないよう、縮める時は上にいる時だけ動かす
    if (moves && (target == top_ || leg.height() > bottom_)) {
        leg.move_to(target, dt);
    } else {
        leg.stop(dt);
    }
}

// ---------------------------------------------------------------------
// DriveLogic(推進の判断)
// ---------------------------------------------------------------------
void DriveLogic::update(const DriveInput &in, double dt) {
    // 動かしている間の故障・返事の途絶は、ノードを起動し直すまで動かさない
    if (active_ && !in.motor_ok) {
        fault_ = true;
    }
    if (fault_) {
        disable();
        return;
    }

    const bool allowed = in.l1 && in.pose_ok && in.lift_ok;
    // 条件がそろった後に、L2を一度離すまで受け付けない
    // (L2を押したまま伸ばしきった瞬間やL1を押した瞬間に、急に走り出さないため)
    if (!allowed) {
        armed_ = false;
    } else if (in.wanted_vel == 0.0) {
        armed_ = true;
    }

    const double target = armed_ && in.motor_ok ? in.wanted_vel : 0.0;
    if (target != 0.0) {
        active_ = true;
    }
    if (!active_) {
        return;
    }

    if (!in.lift_ok) {
        vel_ = 0.0; // 昇降の異常。なまさず、すぐ速度0にする
    } else {
        const double dv = max_acc_ * dt;
        vel_ += std::clamp(target - vel_, -dv, dv);
    }

    if (target == 0.0 && vel_ == 0.0) {
        stopping_time_ += dt;
        if (std::abs(in.motor_vel) < stop_vel_ || stopping_time_ >= stop_time_) {
            disable();
        }
    } else {
        stopping_time_ = 0.0;
    }
}

void DriveLogic::disable() {
    active_ = false;
    vel_ = 0.0;
    stopping_time_ = 0.0;
}

} // namespace reach_complete
